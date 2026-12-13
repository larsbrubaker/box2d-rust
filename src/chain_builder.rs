// Polygon boundary extraction from Box2D chain_builder.c (#1129).
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use crate::{collision::Polygon, constants::linear_slop, math_functions::*};
use std::collections::HashMap;

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChainStatus {
    #[default]
    Success,
    CornerTouch,
    Overlap,
}
#[derive(Default, Debug)]
pub struct ChainResult {
    pub chains: Vec<Vec<Vec2>>,
    pub status: ChainStatus,
}

type Grid = HashMap<(i32, i32), Vec<usize>>;
type Edge = (usize, usize);

// Weld to the nearest existing point, using the reference cell traversal
// order to break equal-distance ties.
fn weld(polys: &[Polygon], eps: f32) -> (Vec<Vec2>, Vec<Edge>) {
    let mut points = vec![];
    let mut edges = vec![];
    let mut grid = Grid::new();
    let cell = |v: f32| (v / (2. * eps)).floor() as i32;
    for poly in polys {
        let mut vertices = vec![];
        for &p in &poly.vertices[..poly.count as usize] {
            let (x, y) = (cell(p.x), cell(p.y));
            let mut nearest = None;
            let mut best = f32::MAX;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(indices) = grid.get(&(x.saturating_add(dx), y.saturating_add(dy))) {
                        for &i in indices.iter().rev() {
                            let d = distance_squared(points[i], p);
                            if d < best {
                                nearest = Some(i);
                                best = d;
                            }
                        }
                    }
                }
            }
            let i = nearest.filter(|_| best <= eps * eps).unwrap_or_else(|| {
                let id = points.len();
                points.push(p);
                grid.entry((x, y)).or_default().push(id);
                id
            });
            vertices.push(i);
        }
        for i in 0..vertices.len() {
            let a = vertices[i];
            let b = vertices[(i + 1) % vertices.len()];
            if a != b {
                edges.push((a, b));
            }
        }
    }
    (points, edges)
}
fn split(points: &[Vec2], edges: &[Edge], eps: f32) -> Vec<Edge> {
    if edges.is_empty() {
        return vec![];
    }
    let mean = edges
        .iter()
        .map(|&(a, b)| distance(points[a], points[b]))
        .sum::<f32>()
        / edges.len() as f32;
    let size = mean.max(4. * eps);
    let inv = 1. / size;
    let cell = |v: f32| (v * inv).floor() as i32;
    let mut grid = Grid::new();
    for (i, p) in points.iter().enumerate() {
        grid.entry((cell(p.x), cell(p.y))).or_default().push(i);
    }
    let mut out = vec![];
    let mut cuts = vec![];
    for &(a, b) in edges {
        let (p, q) = (points[a], points[b]);
        let d = sub(q, p);
        let dd = dot(d, d);
        let min = p.x.min(q.x);
        let max = p.x.max(q.x);
        cuts.clear();
        // Only visit cells along the edge. A long diagonal should cost linear time.
        for col in cell(min - eps)..=cell(max + eps) {
            let y = |x: f32| p.y + ((x.clamp(min, max) - p.x) / d.x).clamp(0., 1.) * d.y;
            let (l, h) = if d.x == 0. {
                (p.y, q.y)
            } else {
                (
                    y(col as f32 * size - eps),
                    y((col as f32 + 1.) * size + eps),
                )
            };
            for row in cell(l.min(h) - eps)..=cell(l.max(h) + eps) {
                let Some(ids) = grid.get(&(col, row)) else {
                    continue;
                };
                for &k in ids {
                    if k == a || k == b {
                        continue;
                    }
                    let f = dot(sub(points[k], p), d);
                    if f <= 0. || f >= dd {
                        continue;
                    }
                    let t = f / dd;
                    if distance_squared(points[k], mul_add(p, t, d)) <= eps * eps {
                        cuts.push((t, k));
                    }
                }
            }
        }
        cuts.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut prev = a;
        for &(_, k) in &cuts {
            out.push((prev, k));
            prev = k;
        }
        out.push((prev, b));
    }
    out
}

// Intersect the cones of directions that pass within slop of every skipped
// point. Preserve reversals even if they are collinear.
fn reduce(points: &[Vec2]) -> Vec<Vec2> {
    let n = points.len();
    let eps = linear_slop();
    let e2 = eps * eps;
    let Some(start) = (0..n).find(|&i| {
        let a = points[(i + n - 1) % n];
        let d = sub(points[(i + 1) % n], a);
        let dd = dot(d, d);
        let t = if dd == 0. {
            0.
        } else {
            (dot(sub(points[i], a), d) / dd).clamp(0., 1.)
        };
        distance_squared(points[i], mul_add(a, t, d)) > e2
    }) else {
        return vec![];
    };
    let mut anchor = points[start];
    let mut out = vec![anchor];
    let mut cone = None;
    let mut reach = 0f32;
    for j in 1..n {
        let p = points[(start + j) % n];
        let next = points[(start + j + 1) % n];
        let v = sub(p, anchor);
        let dd = dot(v, v);
        if dd > e2 {
            let dist = dd.sqrt();
            let u = mul_sv(1. / dist, v);
            let s = eps / dist;
            let c = (1. - s * s).sqrt();
            let l = rotate_vector(Rot { c, s }, u);
            let r = inv_rotate_vector(Rot { c, s }, u);
            let (mut left, mut right) = cone.unwrap_or((l, r));
            if cross(l, left) > 0. {
                left = l;
            }
            if cross(right, r) > 0. {
                right = r;
            }
            cone = Some((left, right));
        }
        let delta = sub(next, anchor);
        reach = reach.max(dd);
        if dot(delta, delta) >= reach
            && cone.map_or(true, |(l, r)| {
                cross(r, delta) >= 0. && cross(delta, l) >= 0.
            })
        {
            continue;
        }
        if distance_squared(p, *out.last().unwrap()) > e2 {
            out.push(p);
        }
        anchor = p;
        cone = None;
        reach = 0.;
    }
    if out.len() > 1 && distance_squared(*out.last().unwrap(), out[0]) <= e2 {
        out.pop();
    }
    out
}

/// Merge adjoining convex polygons into oriented loops. Interior edges cancel
/// after splitting T-junctions. Polygon radii do not affect the outline.
pub fn compute_chains(polys: &[Polygon], weld_tolerance: f32) -> ChainResult {
    let mut result = ChainResult::default();
    if !weld_tolerance.is_finite() {
        return result;
    }
    let eps = weld_tolerance.max(linear_slop());
    let (points, input) = weld(polys, eps);
    let edges = split(&points, &input, eps);
    let mut pending: HashMap<Edge, Vec<usize>> = HashMap::new();
    let mut used = vec![false; edges.len()];
    for (i, &(a, b)) in edges.iter().enumerate() {
        if let Some(other) = pending.get_mut(&(b, a)).and_then(Vec::pop) {
            used[other] = true;
            used[i] = true;
        } else {
            let list = pending.entry((a, b)).or_default();
            if !list.is_empty() {
                result.status = ChainStatus::Overlap;
            }
            list.push(i);
        }
    }
    let mut outgoing = vec![Vec::<usize>::new(); points.len()];
    for (i, &(a, b)) in edges.iter().enumerate() {
        if used[i] {
            continue;
        }
        if result.status == ChainStatus::Success && outgoing[a].iter().any(|&k| edges[k].1 != b) {
            result.status = ChainStatus::CornerTouch;
        }
        outgoing[a].push(i);
    }
    for first in 0..edges.len() {
        if used[first] {
            continue;
        }
        let mut path = vec![];
        let mut current = first;
        loop {
            used[current] = true;
            let (a, b) = edges[current];
            path.push(points[a]);
            let dir = sub(points[b], points[a]);
            let mut best = f32::MAX;
            let mut next = None;
            for &k in &outgoing[b] {
                if used[k] && k != first {
                    continue;
                }
                let v = sub(points[edges[k].1], points[b]);
                let angle = atan2(cross(dir, v), dot(dir, v));
                if angle < best {
                    best = angle;
                    next = Some(k);
                }
            }
            let Some(k) = next else { break };
            if k == first {
                let chain = reduce(&path);
                if chain.len() >= 3 {
                    result.chains.push(chain);
                }
                break;
            }
            current = k;
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{make_box, make_offset_box};
    #[test]
    fn boundaries() {
        let a = make_box(1., 1.);
        let offset = |x, y, h| make_offset_box(h, 1., Vec2 { x, y }, ROT_IDENTITY);
        for (x, y, h, n, status) in [
            (2., 0., 1., 4, ChainStatus::Success),
            (0., 2., 0.4, 8, ChainStatus::Success),
            (2., 2., 1., 8, ChainStatus::CornerTouch),
            (0., 0., 1., 8, ChainStatus::Overlap),
            (2.001, 0., 1., 4, ChainStatus::Success),
        ] {
            let r = compute_chains(&[a, offset(x, y, h)], 0.);
            assert_eq!(r.status, status);
            assert_eq!(r.chains.iter().map(Vec::len).sum::<usize>(), n);
        }
    }
}
