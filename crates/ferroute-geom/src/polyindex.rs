// SPDX-License-Identifier: AGPL-3.0-only
//! Spatial index over one [`Polygon`] for fast exact queries on large polygons (copper
//! pours with thousands of vertices). Every method returns exactly what the naive
//! [`Polygon`] method returns; the index only narrows *which* edges are examined.
//!
//! * **Strips** — horizontal y-strips holding every edge whose closed y-range overlaps
//!   the strip: a point-in-polygon test examines one strip only.
//! * **Grid** — a uniform grid of edge bounding boxes for proximity queries.
//!
//! All decisions use integers only (INV-GEOM-1); sizes are performance parameters.

use crate::{Coord, Hull, Point, Polygon, Rect, Segment, crossing_contains, segments_intersect};
use std::borrow::Cow;
use std::sync::Arc;

const MAX_STRIPS: i64 = 1 << 16;
const MAX_GRID_DIM: i64 = 2048;

/// Compressed-sparse-row buckets of edge indices.
#[derive(Debug)]
struct Csr {
    start: Vec<u32>,
    items: Vec<u32>,
}

impl Csr {
    /// `buckets_of(i)` yields the bucket ids edge `i` is registered in.
    fn build<I: Iterator<Item = usize>>(
        buckets: usize,
        edges: usize,
        buckets_of: impl Fn(usize) -> I,
    ) -> Self {
        let mut start = vec![0u32; buckets + 1];
        for i in 0..edges {
            for b in buckets_of(i) {
                start[b + 1] += 1;
            }
        }
        for b in 0..buckets {
            start[b + 1] += start[b];
        }
        let mut fill = start.clone();
        let mut items = vec![0u32; start[buckets] as usize];
        for i in 0..edges {
            for b in buckets_of(i) {
                items[fill[b] as usize] = i as u32;
                fill[b] += 1;
            }
        }
        Self { start, items }
    }

    fn bucket(&self, b: usize) -> &[u32] {
        &self.items[self.start[b] as usize..self.start[b + 1] as usize]
    }
}

#[derive(Debug)]
struct Data {
    bbox: Rect,
    edges: Vec<Segment>,
    /// Strip height (nm, >= 1) and strip table.
    strip_h: Coord,
    strips: Csr,
    /// Grid cell size (nm, >= 1), width and cell table.
    cell: Coord,
    nx: usize,
    grid: Csr,
}

fn isqrt(n: u128) -> u128 {
    if n < 2 {
        return n;
    }
    let mut x = 1u128 << (n.ilog2() / 2 + 1);
    loop {
        let y = (x + n / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}

fn edge_bbox(e: Segment) -> Rect {
    Rect::new(e.a, e.b)
}

/// Spatial index over a borrowed (or, via [`PolyIndex::owned`], owned) polygon. Cheap to
/// clone the tables (shared); an owned polygon is cloned with it.
#[derive(Clone, Debug)]
pub struct PolyIndex<'a> {
    poly: Cow<'a, Polygon>,
    data: Option<Arc<Data>>,
}

impl<'a> PolyIndex<'a> {
    /// Builds the index in O(V) (plus edge-bbox registrations).
    #[must_use]
    pub fn new(poly: &'a Polygon) -> Self {
        let edges: Vec<Segment> = poly.edges().collect();
        let Some(bbox) = poly.bbox().filter(|_| !edges.is_empty()) else {
            return Self { poly: Cow::Borrowed(poly), data: None };
        };
        let n = edges.len();
        let w = bbox.max.x - bbox.min.x;
        let h = bbox.max.y - bbox.min.y;

        let rows = (n as i64 / 4).clamp(1, MAX_STRIPS);
        let strip_h = h / rows + 1;
        let nstrips = (h / strip_h + 1) as usize;
        let strip_of = |y: Coord| ((y - bbox.min.y) / strip_h) as usize;
        let strips = Csr::build(nstrips, n, |i| {
            let r = edge_bbox(edges[i]);
            strip_of(r.min.y)..=strip_of(r.max.y)
        });

        let target = (n as u128 / 2).max(1);
        let area = (w as u128 + 1) * (h as u128 + 1);
        let cell = (isqrt(area / target) as i64).max((w.max(h) + 1) / MAX_GRID_DIM).max(1);
        let nx = (w / cell + 1) as usize;
        let ny = (h / cell + 1) as usize;
        let cx = |x: Coord| ((x - bbox.min.x) / cell) as usize;
        let cy = |y: Coord| ((y - bbox.min.y) / cell) as usize;
        let grid = Csr::build(nx * ny, n, |i| {
            let r = edge_bbox(edges[i]);
            let (x0, x1, y0, y1) = (cx(r.min.x), cx(r.max.x), cy(r.min.y), cy(r.max.y));
            (y0..=y1).flat_map(move |y| (x0..=x1).map(move |x| y * nx + x))
        });
        Self {
            poly: Cow::Borrowed(poly),
            data: Some(Arc::new(Data { bbox, edges, strip_h, strips, cell, nx, grid })),
        }
    }

    /// Indexes an owned polygon (for structures that cannot borrow it).
    #[must_use]
    pub fn owned(poly: Polygon) -> PolyIndex<'static> {
        let data = PolyIndex::new(&poly).data;
        PolyIndex { poly: Cow::Owned(poly), data }
    }

    /// The indexed polygon.
    #[must_use]
    pub fn polygon(&self) -> &Polygon {
        &self.poly
    }

    /// Calls `f` once per edge whose bounding box intersects `q` (closed); stops and
    /// returns `true` as soon as `f` does.
    fn any_edge_near(&self, q: Rect, mut f: impl FnMut(Segment) -> bool) -> bool {
        let Some(d) = &self.data else { return false };
        if !d.bbox.intersects(q) {
            return false;
        }
        let lo = Point::new(q.min.x.max(d.bbox.min.x), q.min.y.max(d.bbox.min.y));
        let hi = Point::new(q.max.x.min(d.bbox.max.x), q.max.y.min(d.bbox.max.y));
        let cx = |x: Coord| ((x - d.bbox.min.x) / d.cell) as usize;
        let cy = |y: Coord| ((y - d.bbox.min.y) / d.cell) as usize;
        for y in cy(lo.y)..=cy(hi.y) {
            for x in cx(lo.x)..=cx(hi.x) {
                for &i in d.grid.bucket(y * d.nx + x) {
                    let e = d.edges[i as usize];
                    let r = edge_bbox(e);
                    if !r.intersects(q) {
                        continue;
                    }
                    // Report each edge only from the cell holding the lower-left corner
                    // of its overlap with `q` (no duplicates, no state).
                    if cx(r.min.x.max(lo.x)) != x || cy(r.min.y.max(lo.y)) != y {
                        continue;
                    }
                    if f(e) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Same as [`Polygon::contains`] (boundary counts as inside).
    #[must_use]
    pub fn contains(&self, p: Point) -> bool {
        let Some(d) = &self.data else { return false };
        if self.poly.pts.len() < 3 || p.y < d.bbox.min.y || p.y > d.bbox.max.y {
            return false;
        }
        let s = ((p.y - d.bbox.min.y) / d.strip_h) as usize;
        crossing_contains(d.strips.bucket(s).iter().map(|&i| d.edges[i as usize]), p)
    }

    /// Same as [`Polygon::hull_violates`].
    #[must_use]
    pub fn hull_violates(&self, h: &Hull, clearance: Coord) -> bool {
        h.pts.iter().any(|&p| self.contains(p)) || self.edge_violates(h, clearance)
    }

    /// Any boundary edge strictly closer than `clearance` to the hull. An edge whose
    /// bbox is farther than `clearance` from the hull bbox (which includes its radius)
    /// cannot violate; the +2 margin covers the strict comparison and rounding.
    fn edge_violates(&self, h: &Hull, clearance: Coord) -> bool {
        self.any_edge_near(h.bbox().inflate(clearance + 2), |e| {
            h.segment_clearance_violated(e, clearance)
        })
    }

    /// Distance from the hull to the boundary, where that is less than `within`; otherwise
    /// some value of at least `within`. For reports: it is rounded.
    #[must_use]
    pub fn edge_distance(&self, h: &Hull, within: Coord) -> f64 {
        let mut best = f64::INFINITY;
        self.any_edge_near(h.bbox().inflate(within + 2), |e| {
            best = best.min(h.distance(&Hull::capsule(e.a, e.b, 0)));
            false
        });
        best
    }

    /// Same as [`Polygon::contains_hull_with_clearance`].
    #[must_use]
    pub fn contains_hull_with_clearance(&self, h: &Hull, clearance: Coord) -> bool {
        h.pts.iter().all(|&p| self.contains(p)) && !self.edge_violates(h, clearance)
    }

    /// Same as [`Polygon::contains_disk`].
    #[must_use]
    pub fn contains_disk(&self, c: Point, radius: Coord) -> bool {
        self.contains(c) && !self.edge_violates(&Hull::disk(c, radius), 1)
    }

    /// Same as [`Polygon::intersects`].
    #[must_use]
    pub fn intersects(&self, o: &PolyIndex<'_>) -> bool {
        let (a, b): (&Polygon, &Polygon) = (&self.poly, &o.poly);
        if a.pts.len() < 3 || b.pts.len() < 3 {
            return false;
        }
        match (a.bbox(), b.bbox()) {
            (Some(x), Some(y)) if !x.intersects(y) => return false,
            _ => {}
        }
        // Iterate the smaller polygon's edges against the other's grid.
        let (small, big) = if a.pts.len() <= b.pts.len() { (a, o) } else { (b, self) };
        small.edges().any(|e| big.any_edge_near(edge_bbox(e), |f| segments_intersect(e, f)))
            || self.contains(b.pts[0])
            || o.contains(a.pts[0])
    }
}

#[cfg(test)]
mod tests;
