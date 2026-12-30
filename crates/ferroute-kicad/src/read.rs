// SPDX-License-Identifier: AGPL-3.0-only
//! `.kicad_pcb` S-expression tree to [`Board`].

use crate::KicadError;
use crate::copper::{copper_polygons, is_copper_graphic};
use crate::layers::Layers;
use crate::outline::{EdgeBuilder, Gfx, parse_gfx, point_child, poly_points};
use crate::pad::{build_shape, offset_shape, shape_offset};
use crate::sexpr::SExpr;
use crate::util::{circumscribed_polygon, float, mm, same_angle};
use ferroute_board::constraints::{Dielectric, Stackup};
use ferroute_board::rails::PinKind;
use ferroute_board::regions::{MaskOpening, NamedArea, PartCopper};
use ferroute_board::{
    ArcTrack, Board, Drill, Footprint, FootprintId, IslandRemoval, Keepout, LayerId, LayerSet,
    Mobility, Net, NetId, Origin, Pad, PadConnection, PadId, Placement, Rings, Side, Track, Via,
    ViaKind, Zone, ZoneFill,
};
use ferroute_geom::{Angle, Coord, Point, Polygon, Rect, convex_hull, units::mm_to_nm};
use std::collections::{BTreeMap, HashMap};

/// Courtyard margin around the pad bounding box when a footprint has no courtyard (nm).
const FALLBACK_COURTYARD_MARGIN: Coord = 250_000;

/// How nets are referenced from items.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum NetDialect {
    /// KiCad 10 (file version >= 20251028): items reference nets by name, no net table.
    Names,
    /// KiCad <= 9: top-level `(net N "name")` table; items carry the numeric code.
    Codes(BTreeMap<String, i64>),
}

pub(crate) struct Parsed {
    pub board: Board,
    pub version: u32,
    pub dialect: NetDialect,
    /// Index in the root list of every footprint, in `Board::footprints` order.
    pub fp_nodes: Vec<usize>,
    /// Root-list index of the source node of every `Board::tracks` entry (a degenerate,
    /// collinear arc node appears once per straight piece).
    pub track_nodes: Vec<usize>,
    /// Root-list index of the source node of every `Board::arcs` entry.
    pub arc_nodes: Vec<usize>,
    /// Root-list index of the source node of every `Board::vias` entry.
    pub via_nodes: Vec<usize>,
    pub warnings: Vec<String>,
    pub mask_openings: Vec<MaskOpening>,
}

struct Reader {
    layers: Layers,
    nets: Vec<Net>,
    by_name: HashMap<String, NetId>,
    by_code: HashMap<i64, NetId>,
    warnings: Vec<String>,
    board: Board,
    edge: EdgeBuilder,
    /// Copper graphics as fixed zones; appended after the file's pours so zone indices
    /// of `(zone ...)` nodes stay positional.
    fixed_zones: Vec<Zone>,
    mask_openings: Vec<MaskOpening>,
}

fn is_locked(node: &SExpr) -> bool {
    node.items().unwrap_or(&[]).iter().skip(1).any(|c| {
        c.is_sym("locked") || (c.head() == Some("locked") && c.atom(1).is_none_or(|v| v != "no"))
    })
}

fn num_at(node: &SExpr, i: usize) -> Result<Coord, KicadError> {
    node.atom(i)
        .ok_or_else(|| {
            KicadError::Format(format!("({}) is missing value #{i}", node.head().unwrap_or("?")))
        })
        .and_then(mm)
}

/// `(zone_connect N)` override of a pad or footprint node.
fn zone_connect_of(node: &SExpr) -> Option<PadConnection> {
    let code: i64 = node.child("zone_connect")?.atom(1)?.parse().ok()?;
    PadConnection::from_zone_connect(code)
}

/// Optional `(<key> <mm>)` child value in nanometres.
fn opt_mm(node: &SExpr, key: &str) -> Result<Option<Coord>, KicadError> {
    node.child(key).and_then(|c| c.atom(1)).map(mm).transpose()
}

impl Reader {
    fn net_new(&mut self, name: &str) -> NetId {
        let id = NetId(u32::try_from(self.nets.len()).unwrap_or(u32::MAX));
        self.nets.push(Net::new(name.to_owned(), 0));
        self.by_name.insert(name.to_owned(), id);
        id
    }

    /// Resolves a `(net ...)` node in either dialect.
    fn resolve_net(&mut self, node: &SExpr) -> NetId {
        let items = node.items().unwrap_or(&[]);
        let first = items.get(1);
        let code = first.and_then(|f| match f {
            SExpr::Atom(a) if !a.quoted => a.text.parse::<i64>().ok(),
            _ => None,
        });
        if let Some(code) = code {
            if code == 0 {
                return NetId::NONE;
            }
            if let Some(&id) = self.by_code.get(&code) {
                return id;
            }
            if let Some(name) = items.get(2).and_then(SExpr::text).filter(|n| !n.is_empty()) {
                let name = name.to_owned();
                let id = self.by_name.get(&name).copied().unwrap_or_else(|| self.net_new(&name));
                self.by_code.insert(code, id);
                return id;
            }
            self.warnings
                .push(format!("reference to unknown net code {code}, treated as unconnected"));
            return NetId::NONE;
        }
        match first.and_then(SExpr::text) {
            None | Some("") => NetId::NONE,
            Some(name) => {
                let name = name.to_owned();
                self.by_name.get(&name).copied().unwrap_or_else(|| self.net_new(&name))
            }
        }
    }

    fn net_of(&mut self, node: &SExpr) -> NetId {
        match node.child("net") {
            Some(n) => self.resolve_net(n),
            None => NetId::NONE,
        }
    }

    fn read_pad(
        &mut self,
        fp: FootprintId,
        fp_rot: f64,
        reference: &str,
        node: &SExpr,
    ) -> Result<Pad, KicadError> {
        let number = node.atom(1).unwrap_or("").to_owned();
        let label = format!("{reference} pad {number}");
        let kind = node.atom(2).unwrap_or("smd");
        let at =
            node.child("at").ok_or_else(|| KicadError::Format(format!("{label} has no (at)")))?;
        let local_pos = Point::new(num_at(at, 1)?, num_at(at, 2)?);
        // KiCad stores the pad's ABSOLUTE orientation (footprint rotation included).
        let abs = at.atom(3).map(float).transpose()?.unwrap_or(0.0);
        let local_rot =
            if same_angle(abs, fp_rot) { Angle::ZERO } else { Angle::from_degrees(abs - fp_rot) };

        let shape = build_shape(node, &mut self.warnings, &label)?;
        let shape = offset_shape(&shape, shape_offset(node)?);

        let layers = self.layers.mask_of(node);
        let drill = match node.child("drill") {
            Some(d) => {
                let items = d.items().unwrap_or(&[]);
                let nums: Vec<Coord> = items
                    .iter()
                    .skip(1)
                    .filter(|n| n.text().is_some_and(|t| mm(t).is_ok()) && n.items().is_none())
                    .filter_map(|n| n.text().and_then(|t| mm(t).ok()))
                    .collect();
                let dia = nums.iter().copied().max().unwrap_or(0);
                // Oval drill `(drill oval w h)`: keep the long side as the (superset) hole
                // diameter and the short side as the slot width.
                let slot = match nums.as_slice() {
                    &[w, h] if w > 0 && h > 0 && w != h => Some([w, h]),
                    _ => None,
                };
                (dia > 0).then_some(Drill { diameter: dia, plated: kind != "np_thru_hole", slot })
            }
            None => None,
        };
        let net = self.net_of(node);
        let zone_connect = zone_connect_of(node);
        let thermal_gap = opt_mm(node, "thermal_gap")?;
        let thermal_bridge_width = opt_mm(node, "thermal_bridge_width")?;
        let last = self.layers.copper.len().saturating_sub(1);
        let ends =
            LayerSet::single(LayerId(0)).with(LayerId(u8::try_from(last).unwrap_or_default()));
        let rings = self.rings_of(node, ends);
        let text = |k: &str| node.child(k).and_then(|n| n.atom(1)).unwrap_or("");
        Ok(Pad {
            footprint: fp,
            number,
            net,
            pin: PinKind::of(text("pintype"), text("pinfunction")),
            local_pos,
            local_rot,
            shape,
            layers,
            drill,
            zone_connect,
            thermal_gap,
            thermal_bridge_width,
            clearance: None,
            rings,
        })
    }

    /// A zone, at board level (`fp == None`) or inside footprint `fp`. KiCad stores the
    /// outline of a footprint's zone in *board* coordinates (unlike its pads and
    /// graphics), so the points are used as they are.
    fn read_zone(
        &mut self,
        node: &SExpr,
        fp: Option<FootprintId>,
        owner: &str,
    ) -> Result<(), KicadError> {
        let layers = self.layers.mask_of(node);
        let name = node.child("name").and_then(|n| n.atom(1)).unwrap_or("");
        if !name.is_empty()
            && let Some(pts) = node.child("polygon").and_then(|p| p.child("pts"))
        {
            self.board.areas.push(NamedArea {
                name: name.to_owned(),
                layers,
                area: Polygon::new(poly_points(pts)?),
            });
        }
        let Some(ko) = node.child("keepout") else {
            return self.read_copper_zone(node, fp.is_some(), owner, layers);
        };
        let denied = |k: &str| ko.child(k).and_then(|c| c.atom(1)) == Some("not_allowed");
        let (no_tracks, no_vias, no_pads, no_footprints) =
            (denied("tracks"), denied("vias"), denied("pads"), denied("footprints"));
        let no_pours = denied("copperpour");
        if !(no_tracks || no_vias || no_pads || no_footprints || no_pours) || layers.is_empty() {
            return Ok(());
        }
        let Some(poly) = node.child("polygon").and_then(|p| p.child("pts")) else {
            return Err(KicadError::Format("rule area without (polygon (pts ...))".into()));
        };
        let pts = poly_points(poly)?;
        if fp.is_some() {
            self.warnings.push(format!(
                "rule area inside {owner} is treated as static; {owner} is never nudged"
            ));
        }
        if pts.len() >= 3 {
            self.board.keepouts.push(Keepout {
                area: Polygon::new(pts),
                layers,
                no_tracks,
                no_vias,
                no_pads,
                no_footprints,
                no_pours,
                owner: fp,
            });
        }
        Ok(())
    }

    /// A copper pour: outline, rules and the stored `(filled_polygon ...)` copper.
    fn read_copper_zone(
        &mut self,
        node: &SExpr,
        in_footprint: bool,
        owner: &str,
        layers: LayerSet,
    ) -> Result<(), KicadError> {
        if in_footprint {
            self.warnings.push(format!(
                "copper zone inside {owner} ignored for routing; footprint-embedded pours are not modelled"
            ));
            return Ok(());
        }
        let Some(outline) = node.child("polygon").and_then(|p| p.child("pts")) else {
            return Err(KicadError::Format("copper zone without (polygon (pts ...))".into()));
        };
        let outline = Polygon::new(poly_points(outline)?);
        // Further (polygon ...) rings inside the outline are its cut-outs (holes).
        let mut cutouts = Vec::new();
        for p in node.children("polygon").skip(1) {
            let Some(pts) = p.child("pts") else { continue };
            let ring = Polygon::new(poly_points(pts)?);
            if ring.pts.len() >= 3 && ring.pts.iter().all(|&q| outline.contains(q)) {
                cutouts.push(ring);
            }
        }
        let name = node.child("name").and_then(|n| n.atom(1)).unwrap_or("").to_owned();
        let net = self.net_of(node);
        let connect = node.child("connect_pads");
        let pad_connection = match connect.and_then(|c| c.atom(1)) {
            Some("yes") => PadConnection::Solid,
            Some("no") => PadConnection::None,
            Some("thru_hole_only") => PadConnection::ThruHoleOnly,
            _ => PadConnection::ThermalRelief,
        };
        let clearance = match connect.and_then(|c| c.child("clearance")) {
            Some(c) => num_at(c, 1)?,
            None => 0,
        };
        let min_thickness = match node.child("min_thickness") {
            Some(c) => num_at(c, 1)?,
            None => 0,
        };
        let priority =
            node.child("priority").and_then(|c| c.atom(1)).map_or(0, |t| t.parse().unwrap_or(0));
        let mut fills: Vec<ZoneFill> = Vec::new();
        for f in node.children("filled_polygon") {
            let Some(layer) = self.layers.mask_of(f).iter().next() else { continue };
            let Some(pts) = f.child("pts") else { continue };
            let poly = Polygon::new(poly_points(pts)?);
            if poly.pts.len() < 3 {
                continue;
            }
            match fills.iter_mut().find(|z| z.layer == layer) {
                Some(z) => z.polys.push(poly),
                None => fills.push(ZoneFill { layer, polys: vec![poly] }),
            }
        }
        let islands = match node.child("fill") {
            Some(f) => match f.child("island_removal_mode").and_then(|c| c.atom(1)) {
                Some("1") => IslandRemoval::Never,
                Some("2") => {
                    let mm2: f64 = f
                        .child("island_area_min")
                        .and_then(|c| c.atom(1))
                        .and_then(|t| t.parse().ok())
                        .unwrap_or(10.0);
                    #[allow(clippy::cast_possible_truncation)]
                    IslandRemoval::BelowArea((mm2 * 1e12).round() as i128)
                }
                _ => IslandRemoval::Always,
            },
            None => IslandRemoval::Always,
        };
        let fill_node = node.child("fill");
        let thermal_gap = match fill_node {
            Some(f) => opt_mm(f, "thermal_gap")?.unwrap_or(Zone::DEFAULT_THERMAL_GAP),
            None => Zone::DEFAULT_THERMAL_GAP,
        };
        let thermal_bridge_width = match fill_node {
            Some(f) => {
                opt_mm(f, "thermal_bridge_width")?.unwrap_or(Zone::DEFAULT_THERMAL_BRIDGE_WIDTH)
            }
            None => Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
        };
        let zone = Zone {
            name,
            net,
            layers,
            outline,
            cutouts,
            fills,
            clearance,
            min_thickness,
            priority,
            pad_connection,
            thermal_gap,
            thermal_bridge_width,
            islands,
            yields: false,
            fixed: false,
        };
        if zone.is_unfilled() {
            let name = self.nets.get(net.idx()).map_or("", |n| n.name.as_str());
            self.warnings
                .push(format!("zone {name:?} has no fill; refill in KiCad before routing"));
        }
        if node.child("attr").is_some_and(|a| a.child("teardrop").is_some()) {
            self.board.teardrops.push(u32::try_from(self.board.zones.len()).unwrap_or(u32::MAX));
        }
        self.board.zones.push(zone);
        Ok(())
    }

    /// A `gr_*` / `fp_*` shape or text on a copper layer becomes a fixed zone (copper of
    /// the graphic's net, or of no net). Footprint graphics stay at the original placement.
    fn read_copper_graphic(
        &mut self,
        node: &SExpr,
        pl: Option<Placement>,
        owner: &str,
    ) -> Result<(), KicadError> {
        let layers = self.layers.mask_of(node);
        if layers.is_empty() {
            return Ok(());
        }
        let polys = copper_polygons(node, pl)?;
        if polys.is_empty() {
            return Ok(());
        }
        if pl.is_some() {
            self.warnings.push(format!(
                "copper graphic inside {owner} is treated as static; {owner} is never nudged"
            ));
        }
        let net = self.net_of(node);
        let outline = polys.iter().max_by_key(|p| p.area2().abs()).cloned().unwrap_or_default();
        let fills = layers.iter().map(|layer| ZoneFill { layer, polys: polys.clone() }).collect();
        self.fixed_zones.push(Zone {
            name: String::new(),
            net,
            layers,
            outline,
            cutouts: Vec::new(),
            fills,
            clearance: 0,
            min_thickness: 0,
            priority: 0,
            // Drawn copper joins every pad it touches, except where its shape here is much
            // larger than the drawn one.
            pad_connection: if matches!(
                node.head(),
                Some(
                    "gr_curve" | "fp_curve" | "gr_text" | "fp_text" | "gr_text_box" | "fp_text_box"
                )
            ) {
                PadConnection::None
            } else {
                PadConnection::Solid
            },
            thermal_gap: Zone::DEFAULT_THERMAL_GAP,
            thermal_bridge_width: Zone::DEFAULT_THERMAL_BRIDGE_WIDTH,
            islands: IslandRemoval::Never,
            yields: false,
            fixed: true,
        });
        Ok(())
    }

    /// A shape on a solder-mask layer lays the copper below it bare.
    fn read_mask_opening(
        &mut self,
        node: &SExpr,
        pl: Option<Placement>,
        owner: Option<FootprintId>,
    ) -> Result<(), KicadError> {
        let names = ["layer", "layers"].iter().filter_map(|k| node.child(k));
        let names: Vec<&str> = names.flat_map(|n| (1..).map_while(|i| n.atom(i))).collect();
        let last = LayerId(u8::try_from(self.layers.copper.len()).unwrap_or(1).saturating_sub(1));
        for (mask, layer) in [("F.Mask", LayerId(0)), ("B.Mask", last)] {
            if names.contains(&mask) || names.contains(&"*.Mask") {
                let polys = copper_polygons(node, pl)?;
                self.mask_openings.push(MaskOpening { polys, layer, owner });
            }
        }
        Ok(())
    }

    #[allow(clippy::too_many_lines)]
    fn read_footprint(&mut self, node: &SExpr) -> Result<(), KicadError> {
        let lib_id = node.atom(1).unwrap_or("").to_owned();
        let id = FootprintId(u32::try_from(self.board.footprints.len()).unwrap_or(u32::MAX));
        let locked = is_locked(node);
        let side = match node.child("layer").and_then(|l| l.atom(1)) {
            Some("B.Cu") => Side::Back,
            _ => Side::Front,
        };
        let at = node
            .child("at")
            .ok_or_else(|| KicadError::Format(format!("footprint {lib_id} has no (at)")))?;
        let pos = Point::new(num_at(at, 1)?, num_at(at, 2)?);
        let rot_deg = at.atom(3).map(float).transpose()?.unwrap_or(0.0);
        let placement = Placement { pos, rot: Angle::from_degrees(rot_deg) };

        let reference = node
            .children("property")
            .find(|p| p.atom(1) == Some("Reference"))
            .and_then(|p| p.atom(2))
            .or_else(|| {
                node.children("fp_text")
                    .find(|t| t.atom(1) == Some("reference"))
                    .and_then(|t| t.atom(2))
            })
            .unwrap_or("")
            .to_owned();

        let mut pad_ids: Vec<PadId> = Vec::new();
        for p in node.children("pad") {
            let mut pad = self.read_pad(id, rot_deg, &reference, p)?;
            // A pad's 0 means "none", also of its footprint's.
            let own = opt_mm(p, "clearance")?.or(opt_mm(node, "clearance")?);
            pad.clearance = own.filter(|&c| c > 0);
            pad_ids.push(PadId(u32::try_from(self.board.pads.len()).unwrap_or(u32::MAX)));
            self.board.pads.push(pad);
            let margin = |n: &SExpr| {
                n.child("solder_mask_margin").and_then(|m| m.atom(1)).and_then(|v| mm(v).ok())
            };
            self.board.mask.pad_margins.push(margin(p).or_else(|| margin(node)));
        }

        // Courtyard (any side) and Edge.Cuts shapes inside the footprint.
        let mut court: Vec<Point> = Vec::new();
        let mut drawn = Vec::new();
        let mut court_edges = [Some(Vec::new()), Some(Vec::new())];
        let first_graphic = self.fixed_zones.len();
        for g in node.items().unwrap_or(&[]).iter().skip(1) {
            let Some(h) = g.head() else { continue };
            if !h.starts_with("fp_") {
                continue;
            }
            let layer = g.child("layer").and_then(|l| l.atom(1)).unwrap_or("");
            match layer {
                "F.CrtYd" | "B.CrtYd" => {
                    collect_courtyard(g, &mut court)?;
                    drawn.push(Drawn::of(g, layer == "B.CrtYd")?);
                    straight_edges(g, &mut court_edges[usize::from(layer == "B.CrtYd")])?;
                }
                "Edge.Cuts" => {
                    if let Some(gfx) = parse_gfx(g)? {
                        self.edge.add(&gfx, Some(placement));
                    }
                }
                _ if is_copper_graphic(h) => {
                    self.read_copper_graphic(g, Some(placement), &reference)?;
                    self.read_mask_opening(g, Some(placement), Some(id))?;
                }
                _ => {}
            }
        }
        let has_courtyard = court.len() >= 3;
        let ring = drawn_ring(&court_edges).filter(|_| has_courtyard);
        let (courtyard_parts, parts_exact) = if ring.is_none() && has_courtyard {
            separate_rings(drawn)
        } else {
            (Vec::new(), true)
        };
        let courtyard_exact = has_courtyard
            && parts_exact
            && (ring.is_some()
                || !courtyard_parts.is_empty()
                || traces_hull(&Polygon::new(convex_hull(&court)), &court_edges));
        let courtyard_local = if let Some(ring) = ring {
            ring
        } else if has_courtyard {
            Polygon::new(convex_hull(&court))
        } else {
            let mut bb: Option<Rect> = None;
            for &pid in &pad_ids {
                let p = &self.board.pads[pid.idx()];
                let b = p
                    .hull(Placement { pos: Point::ORIGIN, rot: Angle::ZERO })
                    .bbox()
                    .translate(Point::ORIGIN);
                bb = Some(bb.map_or(b, |a| a.union(b)));
            }
            let r = bb.unwrap_or(Rect::new(Point::ORIGIN, Point::ORIGIN));
            Polygon::from_rect(r.inflate(FALLBACK_COURTYARD_MARGIN))
        };

        for z in node.children("zone") {
            self.read_zone(z, Some(id), &reference)?;
        }

        let jumpers = self.jumpers(node, &pad_ids);
        self.board.footprints.push(Footprint {
            reference,
            lib_id,
            placement,
            original: placement,
            side,
            locked,
            mobility: if locked { Mobility::Locked } else { Mobility::Fixed },
            courtyard_local,
            courtyard_parts,
            has_courtyard,
            courtyard_exact,
            pads: pad_ids,
            jumpers,
            zone_connect: zone_connect_of(node),
            thermal_gap: opt_mm(node, "thermal_gap")?,
            thermal_bridge_width: opt_mm(node, "thermal_width")?,
        });
        self.tie_copper(node, id, first_graphic);
        Ok(())
    }

    /// The pads KiCad takes for joined inside the part: those of a `jumper_pad_groups` group,
    /// and those with the same number where `duplicate_pad_numbers_are_jumpers` says so.
    fn jumpers(&self, node: &SExpr, pads: &[PadId]) -> Vec<Vec<PadId>> {
        let number = |p: PadId| self.board.pad(p).number.as_str();
        let named = node.child("jumper_pad_groups").and_then(SExpr::items).unwrap_or_default();
        let mut names: Vec<Vec<&str>> = named
            .iter()
            .filter_map(SExpr::items)
            .map(|g| g.iter().filter_map(SExpr::text).collect())
            .collect();
        let duplicates = node.child("duplicate_pad_numbers_are_jumpers");
        if duplicates.and_then(|d| d.atom(1)) == Some("yes") {
            let all: std::collections::BTreeSet<&str> = pads.iter().map(|&p| number(p)).collect();
            names.extend(all.into_iter().filter(|n| !n.is_empty()).map(|n| vec![n]));
        }
        names
            .iter()
            .map(|g| pads.iter().copied().filter(|&p| g.contains(&number(p))).collect::<Vec<_>>())
            .filter(|g| g.len() > 1)
            .collect()
    }

    /// Records the copper graphics of footprint `id` (fixed zones from `first` on) and the
    /// pads its net-tie groups let them join.
    fn tie_copper(&mut self, node: &SExpr, id: FootprintId, first: usize) {
        let groups = node.child("net_tie_pad_groups");
        let tied: Vec<&str> = (1..groups.and_then(SExpr::items).map_or(0, <[_]>::len))
            .filter_map(|i| groups.and_then(|g| g.atom(i)))
            .flat_map(|g| g.split(',').map(str::trim))
            .collect();
        for (i, z) in self.fixed_zones.iter().enumerate().skip(first) {
            let touches = |p: PadId| {
                let (pad, hull) = (self.board.pad(p), self.board.pad_hull(p));
                z.fills.iter().any(|f| {
                    pad.layers.contains(f.layer)
                        && f.polys.iter().any(|q| q.hull_violates(&hull, 0))
                })
            };
            let pads = self.board.footprint(id).pads.iter().copied();
            self.board.part_copper.push(PartCopper {
                zone: u32::try_from(i).unwrap_or(u32::MAX),
                footprint: id,
                pads: pads
                    .filter(|&p| tied.contains(&self.board.pad(p).number.as_str()) && touches(p))
                    .collect(),
            });
        }
    }

    fn read_track(&mut self, node: &SExpr) -> Result<(), KicadError> {
        let head = node.head().unwrap_or("");
        let width = num_at(
            node.child("width")
                .ok_or_else(|| KicadError::Format(format!("({head}) without width")))?,
            1,
        )?;
        let layer_name = node.child("layer").and_then(|l| l.atom(1)).unwrap_or("");
        let Some(layer) = self.layers.id(layer_name) else {
            self.warnings.push(format!("({head}) on non-copper layer {layer_name:?} ignored"));
            return Ok(());
        };
        let net = self.net_of(node);
        let locked = is_locked(node);
        let push = |board: &mut Board, a: Point, b: Point, w: Coord| {
            board.tracks.push(Track {
                start: a,
                end: b,
                width: w,
                layer,
                net,
                locked,
                origin: Origin::Existing,
            });
        };
        let (s, e) = (point_child(node, "start")?, point_child(node, "end")?);
        if head == "arc" {
            let m = point_child(node, "mid")?;
            let geom = ferroute_geom::arc::Arc::new(s, m, e);
            if geom.circle().is_some() {
                // One exact arc track: its DRC cover is a tight superset of the copper.
                self.board.arcs.push(ArcTrack {
                    start: s,
                    mid: m,
                    end: e,
                    width,
                    layer,
                    net,
                    locked,
                    origin: Origin::Existing,
                });
            } else {
                // Collinear (degenerate) arc: the straight pieces.
                push(&mut self.board, s, m, width);
                push(&mut self.board, m, e, width);
            }
        } else {
            push(&mut self.board, s, e, width);
        }
        Ok(())
    }

    fn read_via(&mut self, node: &SExpr) -> Result<(), KicadError> {
        let at = point_child(node, "at")?;
        let mut diameter = num_at(
            node.child("size").ok_or_else(|| KicadError::Format("via without size".into()))?,
            1,
        )?;
        // KiCad 9+ padstack vias may have larger inner/back copper: take the maximum.
        for l in node.child("padstack").map(|p| p.children("layer")).into_iter().flatten() {
            if let Some(s) = l.child("size").and_then(|s| s.atom(1)) {
                diameter = diameter.max(mm(s)?);
            }
        }
        let drill = node.child("drill").and_then(|d| d.atom(1)).map(mm).transpose()?.unwrap_or(0);
        let names: Vec<&str> = node
            .child("layers")
            .map(|l| l.items().unwrap_or(&[]).iter().skip(1).filter_map(SExpr::text).collect())
            .unwrap_or_default();
        let ids: Vec<LayerId> = names.iter().filter_map(|n| self.layers.id(n)).collect();
        let (Some(&a), Some(&b)) = (ids.first(), ids.last()) else {
            self.warnings.push("via without copper layers ignored".into());
            return Ok(());
        };
        let net = self.net_of(node);
        // KiCad writes `blind` / `buried` / `micro` right after `(via`; through vias have none.
        let kind = node
            .items()
            .unwrap_or(&[])
            .iter()
            .skip(1)
            .find_map(|c| c.text().and_then(ViaKind::parse))
            .unwrap_or_default();
        self.board.vias.push(Via {
            pos: at,
            diameter,
            drill,
            layers: LayerSet::span(a, b),
            kind,
            net,
            locked: is_locked(node),
            origin: Origin::Existing,
            rings: self.rings_of(node, LayerSet::single(a).with(b)),
        });
        Ok(())
    }

    /// The rings of a via or pad that ends on `ends`: KiCad lists the layers where a pour
    /// needs one.
    fn rings_of(&self, node: &SExpr, ends: LayerSet) -> Rings {
        let on = |key| node.child(key).is_some_and(|c| c.atom(1) != Some("no"));
        if !on("remove_unused_layers") {
            return Rings::Every;
        }
        let names = node.child("zone_layer_connections").and_then(SExpr::items).unwrap_or(&[]);
        let ids = names.iter().skip(1).filter_map(|n| self.layers.id(n.text()?));
        let keep = ids.fold(LayerSet::EMPTY, LayerSet::with);
        Rings::Used { keep: if on("keep_end_layers") { LayerSet(keep.0 | ends.0) } else { keep } }
    }
}

/// Adds the edges of a straight-sided courtyard graphic to `out`; `None` for a curved one.
fn straight_edges(g: &SExpr, out: &mut Option<Vec<(Point, Point)>>) -> Result<(), KicadError> {
    let ring = |v: &[Point]| -> Vec<(Point, Point)> {
        (0..v.len()).map(|i| (v[i], v[(i + 1) % v.len()])).collect()
    };
    let more = match parse_gfx(g)? {
        Some(Gfx::Line(a, b)) => vec![(a, b)],
        Some(Gfx::Rect(a, b)) => ring(&Rect::new(a, b).corners()),
        Some(Gfx::Poly(v)) => ring(&v),
        None => Vec::new(),
        Some(_) => {
            *out = None;
            return Ok(());
        }
    };
    if let Some(v) = out {
        v.extend(more);
    }
    Ok(())
}

/// `true` when the edges of each side trace the convex `hull` once and nothing else.
fn traces_hull(hull: &Polygon, sides: &[Option<Vec<(Point, Point)>>]) -> bool {
    let len =
        |it: &mut dyn Iterator<Item = (Point, Point)>| it.map(|(a, b)| a.dist(b)).sum::<f64>();
    let around = len(&mut hull.edges().map(|e| (e.a, e.b)));
    sides.iter().all(|s| {
        s.as_ref().is_some_and(|v| {
            v.is_empty()
                || ((len(&mut v.iter().copied()) - around).abs() < 100.0
                    && v.iter().all(|&(a, b)| {
                        hull.edges()
                            .any(|e| [a, b].iter().all(|&p| (e.b - e.a).cross(p - e.a) == 0))
                    }))
        })
    })
}

/// Widest gap in a courtyard's outline that KiCad closes (nm).
const COURTYARD_GAP_NM: Coord = 20_000;

/// The outline that the edges drawn on one side make, where the other side is empty and they
/// close to one simple ring, gaps of up to [`COURTYARD_GAP_NM`] included.
fn drawn_ring(sides: &[Option<Vec<(Point, Point)>>; 2]) -> Option<Polygon> {
    let mut left = match sides {
        [Some(a), Some(b)] if b.is_empty() => a.clone(),
        [Some(a), Some(b)] if a.is_empty() => b.clone(),
        _ => return None,
    };
    left.retain(|(a, b)| a != b);
    let (first, mut at) = left.pop()?;
    let mut pts = vec![first];
    while at != first {
        pts.push(at);
        let near = |p: Point| p.dist(at);
        #[allow(clippy::cast_precision_loss)]
        let next = (0..left.len())
            .min_by(|&i, &j| {
                let gap = |k: usize| near(left[k].0).min(near(left[k].1));
                gap(i).total_cmp(&gap(j))
            })
            .filter(|&k| near(left[k].0).min(near(left[k].1)) <= COURTYARD_GAP_NM as f64);
        let Some(next) = next else {
            #[allow(clippy::cast_precision_loss)]
            if near(first) <= COURTYARD_GAP_NM as f64 {
                break;
            }
            return None;
        };
        let (a, b) = left.swap_remove(next);
        let (from, to) = if near(a) <= near(b) { (a, b) } else { (b, a) };
        if from != at {
            pts.push(from);
        }
        at = to;
    }
    // Corners on a straight line say nothing, and a line that overshoots its corner turns back.
    let mut k = 0;
    while pts.len() > 3 && k < pts.len() {
        let n = pts.len();
        let (a, b, c) = (pts[(k + n - 1) % n], pts[k], pts[(k + 1) % n]);
        if (b - a).cross(c - b) == 0 {
            pts.remove(k);
            k = k.saturating_sub(1);
        } else {
            k += 1;
        }
    }
    let ring = Polygon::new(pts);
    let edges: Vec<_> = ring.edges().collect();
    let n = edges.len();
    let crosses = |i: usize, j: usize| {
        let next = j == i + 1 || (i == 0 && j + 1 == n);
        !next && ferroute_geom::segments_intersect(edges[i], edges[j])
    };
    let simple = (0..n).all(|i| (i + 1..n).all(|j| !crosses(i, j)));
    (left.is_empty() && (3..=200).contains(&n) && ring.area2() != 0 && simple).then_some(ring)
}

/// One courtyard graphic.
struct Drawn {
    back: bool,
    /// A superset of the shape.
    points: Vec<Point>,
    /// Its edges, unless some are curved.
    edges: Option<Vec<(Point, Point)>>,
    /// The two ends of a graphic that is no closed shape by itself.
    ends: Option<[Point; 2]>,
}

impl Drawn {
    fn of(g: &SExpr, back: bool) -> Result<Self, KicadError> {
        let (mut points, mut edges) = (Vec::new(), Some(Vec::new()));
        collect_courtyard(g, &mut points)?;
        straight_edges(g, &mut edges)?;
        let ends = match parse_gfx(g)? {
            Some(Gfx::Line(a, b) | Gfx::Arc(a, _, b)) => Some([a, b]),
            Some(Gfx::Curve(c)) => Some([c[0], c[3]]),
            _ => None,
        };
        Ok(Self { back, points, edges, ends })
    }

    /// Whether the outlines of the two go on into each other.
    fn meets(&self, o: &Self) -> bool {
        let (Some(a), Some(b)) = (self.ends, o.ends) else { return false };
        #[allow(clippy::cast_precision_loss)]
        let near = |p: Point, q: Point| p.dist(q) <= COURTYARD_GAP_NM as f64;
        self.back == o.back && a.iter().any(|&p| b.iter().any(|&q| near(p, q)))
    }
}

/// The rings of a courtyard drawn as more than one, and whether all of them are exactly what
/// was drawn. Rings inside others count as part of them. Empty where there is only one.
fn separate_rings(mut left: Vec<Drawn>) -> (Vec<Polygon>, bool) {
    let (mut out, mut exact): (Vec<Polygon>, bool) = (Vec::new(), true);
    while let Some(first) = left.pop() {
        let mut group = vec![first];
        while let Some(k) = left.iter().position(|d| group.iter().any(|g| g.meets(d))) {
            group.push(left.remove(k));
        }
        let points: Vec<Point> = group.iter().flat_map(|d| d.points.iter().copied()).collect();
        if points.len() < 3 {
            continue;
        }
        let edges: Option<Vec<_>> = group.into_iter().map(|d| d.edges).collect();
        let ring = drawn_ring(&[edges.map(|v| v.concat()), Some(Vec::new())]);
        exact &= ring.is_some();
        out.push(ring.unwrap_or_else(|| Polygon::new(convex_hull(&points))));
    }
    out.reverse();
    for k in (0..out.len()).rev() {
        let inside = |o: &Polygon| out[k].pts.iter().all(|&p| o.contains(p));
        if (0..out.len()).any(|j| j != k && inside(&out[j])) {
            out.remove(k);
        }
    }
    if out.len() > 1 { (out, exact) } else { (Vec::new(), true) }
}

/// Points of a courtyard graphic (a superset of the drawn shape).
fn collect_courtyard(g: &SExpr, out: &mut Vec<Point>) -> Result<(), KicadError> {
    match parse_gfx(g)? {
        Some(Gfx::Line(a, b)) => out.extend([a, b]),
        Some(Gfx::Rect(a, b)) => out.extend(Rect::new(a, b).corners()),
        Some(Gfx::Poly(v)) => out.extend(v),
        Some(Gfx::Circle(c, e)) => {
            #[allow(clippy::cast_precision_loss)]
            out.extend(circumscribed_polygon(c.x as f64, c.y as f64, c.dist(e), 64));
        }
        Some(Gfx::Arc(s, m, e)) => out.extend(crate::outline::flatten_arc(s, m, e, 0.0).0),
        Some(Gfx::ArcLegacy(c, s)) => {
            #[allow(clippy::cast_precision_loss)]
            out.extend(circumscribed_polygon(c.x as f64, c.y as f64, c.dist(s), 64));
        }
        Some(Gfx::Curve(c)) => out.extend(c),
        None => {}
    }
    Ok(())
}

/// Legacy (pre-KiCad 6) `(net_class ...)` blocks inside the board file.
fn legacy_net_classes(root: &SExpr, board: &mut Board) {
    let mut classes: Vec<(ferroute_board::NetClass, Vec<String>)> = Vec::new();
    for nc in root.children("net_class") {
        let mut c = ferroute_board::NetClass {
            name: nc.atom(1).unwrap_or("Default").to_owned(),
            ..Default::default()
        };
        let val = |k: &str| nc.child(k).and_then(|n| n.atom(1)).and_then(|v| v.parse::<f64>().ok());
        if let Some(v) = val("clearance") {
            c.clearance = mm_to_nm(v);
        }
        if let Some(v) = val("trace_width") {
            c.track_width = mm_to_nm(v);
        }
        if let Some(v) = val("via_dia") {
            c.via_diameter = mm_to_nm(v);
        }
        if let Some(v) = val("via_drill") {
            c.via_drill = mm_to_nm(v);
        }
        let nets = nc.children("add_net").filter_map(|n| n.atom(1)).map(str::to_owned).collect();
        classes.push((c, nets));
    }
    if classes.is_empty() {
        return;
    }
    // The class called "Default" is class 0.
    if let Some(pos) = classes.iter().position(|(c, _)| c.name == "Default") {
        classes.swap(0, pos);
    }
    board.rules.classes = classes.iter().map(|(c, _)| c.clone()).collect();
    for (i, (_, nets)) in classes.iter().enumerate() {
        for n in nets {
            if let Some(id) = board.net_by_name(n) {
                board.nets[id.idx()].class = u16::try_from(i).unwrap_or(0);
            }
        }
    }
}

/// Parses `(setup (stackup …))` into a [`Stackup`]; `None` when absent. Sub-layers of one
/// dielectric (`addsublayer`) are merged (thickness summed, εr thickness-weighted); mask,
/// paste and silk entries are ignored. Anything inconsistent with `n_copper` copper layers
/// yields a warning and `None` (defaults stay).
fn read_stackup(
    root: &SExpr,
    n_copper: usize,
    board_thickness: Option<Coord>,
    warnings: &mut Vec<String>,
) -> Option<Stackup> {
    let node = root.child("setup")?.child("stackup")?;
    let mut copper = Vec::new();
    let mut dielectrics: Vec<Dielectric> = Vec::new();
    let mut after_copper = false;
    for layer in node.children("layer") {
        let name = layer.atom(1).unwrap_or("");
        let ty = layer.child("type").and_then(|t| t.atom(1)).unwrap_or("");
        // Items with sub-layers repeat `(thickness)`/`(epsilon_r)` after `addsublayer`.
        let mut parts: Vec<(Option<Coord>, Option<f64>)> = vec![(None, None)];
        for item in layer.items().unwrap_or(&[]).iter().skip(2) {
            if item.is_sym("addsublayer") {
                parts.push((None, None));
                continue;
            }
            let Some(cur) = parts.last_mut() else { continue };
            match item.head() {
                Some("thickness") => cur.0 = item.atom(1).and_then(|v| mm(v).ok()),
                Some("epsilon_r") => cur.1 = item.atom(1).and_then(|v| v.parse::<f64>().ok()),
                _ => {}
            }
        }
        if ty == "copper" || name.ends_with(".Cu") {
            if !after_copper && !copper.is_empty() {
                warnings.push("stackup: two copper layers without a dielectric; ignored".into());
                return None;
            }
            copper.push(parts[0].0.unwrap_or(0));
            after_copper = false;
        } else if matches!(ty, "core" | "prepreg") || name.starts_with("dielectric") {
            if after_copper || copper.is_empty() {
                warnings.push("stackup: consecutive dielectrics; ignored".into());
                return None;
            }
            let mut total: Coord = 0;
            let mut weighted = 0.0_f64;
            for (t, e) in &parts {
                let t = t.unwrap_or(0);
                total += t;
                #[allow(clippy::cast_precision_loss)]
                {
                    weighted += t as f64 * e.unwrap_or(4.3);
                }
            }
            #[allow(
                clippy::cast_precision_loss,
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss
            )]
            let er_milli =
                if total > 0 { (weighted / total as f64 * 1000.0).round() as u32 } else { 0 };
            dielectrics.push(Dielectric {
                thickness: total,
                epsilon_r_milli: er_milli,
                between: (LayerId(0), LayerId(0)),
            });
            after_copper = true;
        }
    }
    if copper.len() != n_copper {
        warnings.push(format!(
            "stackup lists {} copper layers but the board has {n_copper}; using defaults",
            copper.len()
        ));
        return None;
    }
    let s = Stackup::from_layers(copper, dielectrics, board_thickness);
    if s.is_none() {
        warnings.push("stackup is malformed (missing thickness or εr < 1); using defaults".into());
    }
    s
}

pub(crate) fn parse_board(root: &SExpr) -> Result<Parsed, KicadError> {
    if root.head() != Some("kicad_pcb") {
        return Err(KicadError::Format(
            "not a kicad_pcb file (top-level list is not kicad_pcb)".into(),
        ));
    }
    let version = root
        .child("version")
        .and_then(|v| v.atom(1))
        .and_then(|v| v.parse::<u32>().ok())
        .unwrap_or(0);
    let layers = Layers::from_root(root)?;
    let mut r = Reader {
        layers: layers.clone(),
        nets: vec![Net::new(String::new(), 0)],
        by_name: HashMap::new(),
        by_code: HashMap::new(),
        warnings: Vec::new(),
        board: Board::default(),
        edge: EdgeBuilder::default(),
        fixed_zones: Vec::new(),
        mask_openings: Vec::new(),
    };
    // Net table (KiCad <= 9). Items reference it by code.
    let mut table: BTreeMap<i64, String> = BTreeMap::new();
    for n in root.children("net") {
        if let (Some(code), Some(name)) = (n.atom(1).and_then(|c| c.parse::<i64>().ok()), n.atom(2))
        {
            table.insert(code, name.to_owned());
        }
    }
    let dialect = if table.is_empty() {
        NetDialect::Names
    } else {
        let mut names = BTreeMap::new();
        r.by_code.insert(0, NetId::NONE);
        for (&code, name) in &table {
            names.insert(name.clone(), code);
            if code == 0 || name.is_empty() {
                continue;
            }
            let id = r.net_new(name);
            r.by_code.insert(code, id);
        }
        NetDialect::Codes(names)
    };

    let mut fp_nodes = Vec::new();
    for (i, child) in root.items().unwrap_or(&[]).iter().enumerate() {
        if child.head() == Some("footprint") && child.items().is_some() {
            fp_nodes.push(i);
            r.read_footprint(child)?;
        }
    }
    let (mut track_nodes, mut arc_nodes, mut via_nodes) = (Vec::new(), Vec::new(), Vec::new());
    for (i, child) in root.items().unwrap_or(&[]).iter().enumerate().skip(1) {
        match child.head() {
            Some("segment" | "arc") => {
                r.read_track(child)?;
                track_nodes.resize(r.board.tracks.len(), i);
                arc_nodes.resize(r.board.arcs.len(), i);
            }
            Some("via") => {
                r.read_via(child)?;
                via_nodes.resize(r.board.vias.len(), i);
            }
            Some("zone") => r.read_zone(child, None, "")?,
            Some(h) if h.starts_with("gr_") => {
                if child.child("layer").and_then(|l| l.atom(1)) == Some("Edge.Cuts") {
                    if let Some(g) = parse_gfx(child)? {
                        r.edge.add(&g, None);
                    }
                } else if is_copper_graphic(h) {
                    r.read_copper_graphic(child, None, "")?;
                    r.read_mask_opening(child, None, None)?;
                }
            }
            _ => {}
        }
    }

    let (outline, edge_warn) = std::mem::take(&mut r.edge).finish()?;
    r.warnings.extend(edge_warn);
    let mut board = r.board;
    // KiCad's default; the project file may say otherwise.
    board.rules.length_counts_vias = true;
    let first = u32::try_from(board.zones.len()).unwrap_or(u32::MAX);
    board.part_copper.iter_mut().for_each(|c| c.zone += first);
    board.zones.append(&mut r.fixed_zones);
    board.copper_layers = layers.copper;
    board.nets = r.nets;
    board.outline = outline;
    legacy_net_classes(root, &mut board);
    if let Some(setup) = root.child("setup") {
        let get = |k: &str| setup.child(k).and_then(|n| n.atom(1)).and_then(|v| mm(v).ok());
        board.mask.margin = get("pad_to_mask_clearance").unwrap_or(0);
        board.mask.min_width = get("solder_mask_min_width").unwrap_or(0).max(0);
    }
    let general_t = root
        .child("general")
        .and_then(|g| g.child("thickness"))
        .and_then(|t| t.atom(1))
        .and_then(|v| mm(v).ok())
        .filter(|&t| t > 0);
    if let Some(s) = read_stackup(root, board.copper_layers.len(), general_t, &mut r.warnings) {
        board.stackup = s;
    } else if let Some(t) = general_t {
        board.stackup.board_thickness = t;
    }
    ferroute_board::policy::open_bare_outer_layers(&mut board);
    board.validate().map_err(|e| KicadError::Format(e.to_string()))?;
    Ok(Parsed {
        board,
        version,
        dialect,
        fp_nodes,
        track_nodes,
        arc_nodes,
        via_nodes,
        warnings: r.warnings,
        mask_openings: r.mask_openings,
    })
}
