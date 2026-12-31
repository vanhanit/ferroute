// SPDX-License-Identifier: AGPL-3.0-only
//! Lattice routes → board copper (tracks merged along straight runs, through vias, stubs).

use crate::access::Stub;
use crate::grid::Grid;
use crate::legality::ClassGeom;
use crate::negotiate::NetRoute;
use crate::vspan::ViaSite;
use ferroute_board::{Board, LayerId, LayerSet, NetId, Origin, Track, Via, ViaKind};
use ferroute_geom::Point;

/// Converts one net's lattice route into tracks and vias.
#[must_use]
pub fn emit(
    board: &Board,
    grid: &Grid,
    stubs: &[Stub],
    net: NetId,
    cg: &ClassGeom,
    r: &NetRoute,
) -> (Vec<Track>, Vec<Via>) {
    let mut tracks = Vec::new();
    let track = |a: Point, b: Point, layer: LayerId| Track {
        start: a,
        end: b,
        width: cg.on(layer).track_width,
        layer,
        net,
        locked: false,
        origin: Origin::Routed,
    };
    for path in &r.paths {
        let mut run_start = 0usize;
        for k in 1..=path.len() {
            let end_run = if k == path.len() {
                true
            } else {
                let (a, b) = (grid.coords(path[k - 1]), grid.coords(path[k]));
                let layer_change = a.2 != b.2;
                let dir_change = k >= run_start + 2 && {
                    let p = grid.coords(path[k - 2]);
                    let d0 = (i64::from(a.0) - i64::from(p.0), i64::from(a.1) - i64::from(p.1));
                    let d1 = (i64::from(b.0) - i64::from(a.0), i64::from(b.1) - i64::from(a.1));
                    d0 != d1
                };
                layer_change || dir_change
            };
            if end_run {
                let (s, e) = (path[run_start], path[k - 1]);
                if s != e {
                    let l = grid.layers[grid.coords(s).2 as usize];
                    tracks.push(track(grid.pos(s), grid.pos(e), l));
                }
                // A layer change starts the next run at the via's far side.
                run_start = k - 1;
                if k < path.len() && grid.coords(path[k - 1]).2 != grid.coords(path[k]).2 {
                    run_start = k;
                }
            }
        }
    }
    for &s in &r.stubs {
        let st = &stubs[s as usize];
        for w in st.path.windows(2) {
            if w[0] != w[1] {
                let t = track(w[0], w[1], st.layer);
                tracks.push(Track { width: st.neck.unwrap_or(t.width), ..t });
            }
        }
    }
    let layers = board.all_layers();
    let via = |pos: Point| Via {
        pos,
        diameter: cg.via_diameter,
        drill: cg.via_drill,
        layers,
        kind: ViaKind::Through,
        net,
        locked: false,
        origin: Origin::Routed,
        rings: ferroute_board::Rings::Every,
    };
    // A lattice via of the kind and span its layer change resolved to.
    let lattice = |s: &ViaSite| {
        let pos = grid.pos_ij(s.planar % grid.nx, s.planar / grid.nx);
        if s.kind == ViaKind::Through {
            return via(pos);
        }
        let (diameter, drill) = match s.kind {
            ViaKind::Micro => (cg.micro_diameter, cg.micro_drill),
            _ => (cg.via_diameter, cg.via_drill),
        };
        Via {
            diameter,
            drill,
            layers: LayerSet::span(grid.layers[s.lo as usize], grid.layers[s.hi as usize]),
            kind: s.kind,
            ..via(pos)
        }
    };
    // The vias of via-in-pad break-outs, at their pad centres: one through via per pad, however
    // many break-outs it feeds, and in place of a lattice via that happens to sit there.
    let mut in_pad: Vec<Point> = r
        .stubs
        .iter()
        .map(|&s| &stubs[s as usize])
        .filter(|st| st.is_via())
        .map(|st| st.path[0])
        .collect();
    in_pad.sort_unstable();
    in_pad.dedup();
    let mut vias: Vec<Via> = r.via_sites.iter().map(lattice).collect();
    vias.retain(|v| in_pad.binary_search(&v.pos).is_err());
    vias.extend(in_pad.into_iter().map(via));
    (tracks, vias)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::access::{Entry, Stub};
    use ferroute_board::builder::{BoardBuilder, mm};
    use ferroute_board::{LayerId, PadId};
    use ferroute_geom::{Dir8, Rect};

    /// A pad via used by break-outs on two layers, and by a layer change of the lattice right
    /// at the pad centre, is one through via.
    #[test]
    fn a_pad_via_is_written_once() {
        let board = BoardBuilder::new(mm(10), mm(10), 4).build();
        let area = Rect::new(Point::ORIGIN, Point::new(mm(10), mm(10)));
        let layers = (0..4).map(LayerId).collect();
        let grid = Grid::covering(area, 500_000, layers);
        let (net, at) = (NetId(0), grid.pos_ij(5, 5));
        let cg = ClassGeom {
            on: ferroute_board::LayerSet(u64::MAX),
            narrower: Default::default(),
            track_width: 200_000,
            track_radius: 100_000,
            clearance: 200_000,
            via_diameter: 600_000,
            via_radius: 300_000,
            via_drill: 300_000,
            micro_diameter: 300_000,
            micro_drill: 100_000,
            class: 0,
        };
        let stub = |layer: u8| Stub {
            neck: None,
            path: vec![at, at],
            layer: LayerId(layer),
            reserved: Vec::new(),
            via_reserved: Vec::new(),
            apart: Vec::new(),
            node: grid.idx(5, 5, u32::from(layer)),
            net,
            radius: 100_000,
            class: 0,
            pad: PadId(0),
            dir: Dir8::ALL[0],
            keepout_nodes: Vec::new(),
            keepout_edges: Vec::new(),
            bend: 0,
            kink: false,
            via_radius: 300_000,
            tap: false,
            entry: Entry::Middle,
            capped: false,
        };
        let site = |i: u32, kind| ViaSite { planar: 5 * grid.nx + i, lo: 0, hi: 3, kind };
        let route = NetRoute {
            stubs: vec![0, 1],
            via_sites: vec![site(5, ViaKind::Buried), site(9, ViaKind::Through)],
            ..NetRoute::default()
        };
        let (_, vias) = emit(&board, &grid, &[stub(0), stub(2)], net, &cg, &route);
        let found: Vec<_> = vias.iter().map(|v| (v.pos, v.kind)).collect();
        let want = [(grid.pos_ij(9, 5), ViaKind::Through), (at, ViaKind::Through)];
        assert_eq!(found, want);
    }
}
