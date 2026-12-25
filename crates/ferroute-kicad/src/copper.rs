// SPDX-License-Identifier: AGPL-3.0-only
//! Copper graphics (`gr_*` / `fp_*` shapes and text on copper layers) as obstacle polygons.
//!
//! Every returned polygon is a **superset** of the true copper (INV-DRC-1): strokes are
//! capsule hulls of circumscribed polygons, circles and arcs are circumscribed / pushed
//! outwards, Bezier curves use the convex hull of their control points, and text uses a
//! generous bounding box (the glyph outlines are never rasterised).

use crate::KicadError;
use crate::outline::{Gfx, MAX_SAG, flatten_arc, parse_gfx, point_child, poly_points};
use crate::sexpr::SExpr;
use crate::util::{circumscribed_polygon, dist, float, mm};
use ferroute_board::Placement;
use ferroute_geom::{Angle, Coord, Point, Polygon, Rect, convex_hull};

/// Corners per circle (end caps, circles).
const CIRCLE_SIDES: usize = 32;
/// Corners per capsule end cap.
const CAP_SIDES: usize = 16;
/// Glyph advance as a multiple of the font width (generous; KiCad's stroke font stays below).
const ADVANCE: f64 = 1.25;
/// Line pitch as a multiple of the font height (generous).
const LINE_PITCH: f64 = 1.8;

/// `true` for graphic kinds that can carry copper.
pub(crate) fn is_copper_graphic(head: &str) -> bool {
    matches!(
        head,
        "gr_poly"
            | "gr_rect"
            | "gr_circle"
            | "gr_line"
            | "gr_arc"
            | "gr_curve"
            | "gr_text"
            | "gr_text_box"
            | "fp_poly"
            | "fp_rect"
            | "fp_circle"
            | "fp_line"
            | "fp_arc"
            | "fp_curve"
            | "fp_text"
            | "fp_text_box"
    )
}

fn stroke_width(n: &SExpr) -> Result<Coord, KicadError> {
    let w = n
        .child("stroke")
        .and_then(|s| s.child("width"))
        .or_else(|| n.child("width"))
        .and_then(|w| w.atom(1));
    w.map_or(Ok(0), mm)
}

/// `(fill yes|solid|none|no)`; `default` when absent.
fn is_filled(n: &SExpr, default: bool) -> bool {
    match n.child("fill").and_then(|f| f.atom(1)) {
        Some("yes" | "solid") => true,
        Some("none" | "no") => false,
        _ => default,
    }
}

/// Convex capsule around `a`-`b` with radius `r` (a superset of the true capsule).
fn capsule(a: Point, b: Point, r: f64) -> Polygon {
    #[allow(clippy::cast_precision_loss)]
    let c = |p: Point| circumscribed_polygon(p.x as f64, p.y as f64, r, CAP_SIDES);
    let mut pts = c(a);
    pts.extend(c(b));
    Polygon::new(convex_hull(&pts))
}

/// Stroke of a polyline (closed adds the last-to-first segment), one capsule per segment.
fn stroke(pts: &[Point], closed: bool, width: Coord, out: &mut Vec<Polygon>) {
    #[allow(clippy::cast_precision_loss)]
    let r = (width as f64 / 2.0).max(1.0);
    let n = pts.len();
    if n == 1 {
        out.push(capsule(pts[0], pts[0], r));
    }
    let last = if closed { n } else { n.saturating_sub(1) };
    for i in 0..last {
        out.push(capsule(pts[i], pts[(i + 1) % n], r));
    }
}

/// Filled polygon plus its outline stroke (copper extends `width / 2` beyond the outline).
fn shape(pts: Vec<Point>, filled: bool, width: Coord, out: &mut Vec<Polygon>) {
    if pts.len() < 2 {
        return;
    }
    // The area alone is the copper when its outline has no width.
    if width > 0 || !filled || pts.len() < 3 {
        stroke(&pts, true, width, out);
    }
    if filled && pts.len() >= 3 {
        out.push(Polygon::new(pts));
    }
}

fn disc(c: Point, r: f64) -> Vec<Point> {
    #[allow(clippy::cast_precision_loss)]
    circumscribed_polygon(c.x as f64, c.y as f64, r, CIRCLE_SIDES)
}

/// Copper polygons of one non-text graphic; `pl` maps footprint-local to board coordinates.
fn graphic(g: &Gfx, filled: bool, width: Coord, pl: Option<Placement>, out: &mut Vec<Polygon>) {
    let xf = |p: Point| pl.map_or(p, |pl| pl.apply(p));
    #[allow(clippy::cast_precision_loss)]
    let half = width as f64 / 2.0;
    match g {
        Gfx::Line(a, b) => stroke(&[xf(*a), xf(*b)], false, width, out),
        Gfx::Rect(a, b) => {
            shape(Rect::new(*a, *b).corners().iter().map(|&p| xf(p)).collect(), filled, width, out);
        }
        Gfx::Poly(v) => shape(v.iter().map(|&p| xf(p)).collect(), filled, width, out),
        Gfx::Circle(c, e) | Gfx::ArcLegacy(c, e) => {
            let r = dist(*c, *e);
            if filled {
                out.push(Polygon::new(disc(xf(*c), r + half)));
            } else {
                // Vertices of a circumscribed polygon: every chord lies outside the circle.
                stroke(&disc(xf(*c), r), true, width, out);
            }
        }
        Gfx::Arc(s, m, e) => {
            // Interior vertices are pushed out by MAX_SAG: chords never dip inside the arc.
            let (pts, _) = flatten_arc(*s, *m, *e, MAX_SAG);
            let pts: Vec<Point> = pts.into_iter().map(xf).collect();
            stroke(&pts, false, width, out);
        }
        Gfx::Curve(c) => {
            // A Bezier curve lies inside the convex hull of its control points.
            let pts: Vec<Point> = c.iter().map(|&p| xf(p)).collect();
            let hull = convex_hull(&pts);
            shape(hull, true, width, out);
        }
    }
}

/// Offset `(at x y [rot])` of a node.
fn at_of(n: &SExpr) -> Result<(Point, f64), KicadError> {
    let at = n.child("at").ok_or_else(|| KicadError::Format("text without (at)".into()))?;
    let (Some(x), Some(y)) = (at.atom(1), at.atom(2)) else {
        return Err(KicadError::Format("malformed text (at)".into()));
    };
    let rot = at.atom(3).and_then(|v| float(v).ok()).unwrap_or(0.0);
    Ok((Point::new(mm(x)?, mm(y)?), rot))
}

/// Bounding box of a text item (`gr_text`, `fp_text`): generous, never smaller than the
/// stroked glyphs. Footprint text (unknown rotation convention) uses the circumscribed disc.
fn text_polys(n: &SExpr, pl: Option<Placement>, out: &mut Vec<Polygon>) -> Result<(), KicadError> {
    let in_fp = n.head() == Some("fp_text");
    let hidden =
        |c: &SExpr| c.is_sym("hide") || (c.head() == Some("hide") && c.atom(1) != Some("no"));
    if n.items().unwrap_or(&[]).iter().any(hidden)
        || n.child("effects").is_some_and(|e| e.items().unwrap_or(&[]).iter().any(hidden))
    {
        return Ok(());
    }
    let text = if in_fp { n.atom(2) } else { n.atom(1) }.unwrap_or("");
    let font = n.child("effects").and_then(|e| e.child("font"));
    let size = |i| {
        font.and_then(|f| f.child("size"))
            .and_then(|s| s.atom(i))
            .and_then(|v| mm(v).ok())
            .filter(|&v| v > 0)
            .unwrap_or(1_000_000)
    };
    let (fw, fh) = (size(1), size(2));
    let thick = font
        .and_then(|f| f.child("thickness"))
        .and_then(|s| s.atom(1))
        .and_then(|v| mm(v).ok())
        .unwrap_or(0)
        .max(fw / 5);
    let lines: Vec<&str> = text.split("\\n").flat_map(|l| l.split('\n')).collect();
    let chars = lines.iter().map(|l| l.chars().count()).max().unwrap_or(0).max(1);
    #[allow(clippy::cast_precision_loss)]
    let (w, h) = (
        chars as f64 * fw as f64 * ADVANCE + thick as f64,
        lines.len() as f64 * fh as f64 * LINE_PITCH + thick as f64,
    );
    let just = n.child("effects").and_then(|e| e.child("justify"));
    let has = |k: &str| {
        just.is_some_and(|j| j.items().unwrap_or(&[]).iter().skip(1).any(|c| c.is_sym(k)))
    };
    let (x0, x1) = if has("mirror") {
        (-w, w)
    } else if has("left") {
        (0.0, w)
    } else if has("right") {
        (-w, 0.0)
    } else {
        (-w / 2.0, w / 2.0)
    };
    let (y0, y1) = if has("top") {
        (0.0, h)
    } else if has("bottom") {
        (-h, 0.0)
    } else {
        (-h / 2.0, h / 2.0)
    };
    let (anchor, rot) = at_of(n)?;
    let corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    if in_fp {
        let reach =
            corners.iter().map(|&(x, y)| ferroute_geom::detmath::hypot(x, y)).fold(0.0, f64::max);
        let c = pl.map_or(anchor, |pl| pl.apply(anchor));
        out.push(Polygon::new(disc(c, reach)));
        return Ok(());
    }
    let pts: Vec<Point> = corners
        .iter()
        .map(|&(x, y)| {
            #[allow(clippy::cast_possible_truncation)]
            let local = Point::new(x.ceil() as Coord, y.ceil() as Coord);
            let p = local.rotated(Angle::from_degrees(rot)) + anchor;
            pl.map_or(p, |pl| pl.apply(p))
        })
        .collect();
    out.push(Polygon::new(pts));
    Ok(())
}

/// `gr_text_box` / `fp_text_box`: its rectangle (`(start)(end)` or four `(pts)`) with border.
fn text_box_polys(
    n: &SExpr,
    pl: Option<Placement>,
    out: &mut Vec<Polygon>,
) -> Result<(), KicadError> {
    let xf = |p: Point| pl.map_or(p, |pl| pl.apply(p));
    let width = stroke_width(n)?;
    let pts: Vec<Point> = if let Some(p) = n.child("pts") {
        poly_points(p)?
    } else {
        let (a, b) = (point_child(n, "start")?, point_child(n, "end")?);
        Rect::new(a, b).corners().to_vec()
    };
    shape(pts.into_iter().map(xf).collect(), true, width, out);
    Ok(())
}

/// Copper obstacle polygons of one `gr_*` / `fp_*` node (empty for non-geometry).
pub(crate) fn copper_polygons(
    n: &SExpr,
    pl: Option<Placement>,
) -> Result<Vec<Polygon>, KicadError> {
    let mut out = Vec::new();
    match n.head() {
        Some("gr_text" | "fp_text") => text_polys(n, pl, &mut out)?,
        Some("gr_text_box" | "fp_text_box") => text_box_polys(n, pl, &mut out)?,
        Some(head) => {
            let Some(g) = parse_gfx(n)? else { return Ok(out) };
            // Before KiCad 7 `gr_poly` carried no fill flag and was always solid.
            let filled = is_filled(n, head.ends_with("poly"));
            graphic(&g, filled, stroke_width(n)?, pl, &mut out);
        }
        None => {}
    }
    out.retain(|p| p.pts.len() >= 3);
    Ok(out)
}
