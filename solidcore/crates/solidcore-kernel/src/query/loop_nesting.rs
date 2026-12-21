//! Which of an opening's picked loops is its rim and which are its holes, and where the seams
//! between them end (T-spline Surface, step 3 design §2.1 R10, §3.3): how Fill reads several loops
//! picked together.
//!
//! Upstream: none (not in SMLib).
//!
//! # Nesting ([`loop_nesting`])
//!
//! Each loop is a closed chain of curves, each with whether the loop runs along it, and its vector
//! area `A` is [`loop_area`]'s. **The rim** is the loop of the largest `|A|` (the first on a tie);
//! the others are its holes when the following is certified, and the answer says which step failed
//! where it is not:
//! 1. **Projection.** Every loop is projected along the rim's `Â` onto the plane through the origin
//!    spanned by a frame `e₁, e₂` square to it (`e₁` from `Â` and the coordinate axis it is least
//!    along, `e₂ = Â × e₁`). The projection is linear in homogeneous coordinates, so each curve's
//!    Bézier pieces (`eval::query::bezier_spans`) project to planar rational Bézier pieces of the
//!    same degree, their weights unchanged. One frame serves every loop, so every answer below is
//!    an answer for that one linear map.
//! 2. **Outlines apart.** Every two loops' outlines are shown apart: each pair of pieces is halved
//!    (de Casteljau, `eval::query::halves`, the larger box's piece first) until the boxes of their
//!    control points, each widened by the rounding below, are disjoint. A rational piece with
//!    positive weights lies in the hull of its points, so in their box. A pair still meeting after
//!    [`MAX_DEPTH`] halvings of one piece, or past [`MAX_PAIRS`] pairs in all, is undecided: two
//!    outlines that touch, cross or come within rounding of each other never come apart.
//! 3. **Holds.** Each hole's first vertex is held by the rim's outline or not, by the even–odd rule
//!    on the pieces themselves (`eval::query::ray_crossings`); by step 2 it is clear of every
//!    outline. A hole the rim does not hold lies apart from it: separate openings. A hole whose
//!    first vertex another hole's outline holds lies inside that hole. Either answer undecided
//!    (rounding): undecided.
//! 4. **Ways round.** A hole runs the other way round from the rim, the opening on its left
//!    (design §2.1, R19): a hole whose `A` points the rim's way (`A_h · A_rim > 0`) is to be walked
//!    the other way round; `A_h · A_rim = 0` gives it no way round: undecided.
//!
//! With the outlines apart and every hole held by the rim and by no other hole, the loops bound one
//! region of the projection's plane, the rim's inside less the holes': one opening with holes,
//! which Fill lays out. The rim's projection is not shown free of crossing itself: a saddle's is,
//! and a loop round more than half a ball, whose projection folds over, has its holes read by the
//! even–odd rule (the design's F37 sphere).
//!
//! **Rounding (the widening).** A projected coordinate `h · e` of a homogeneous control point is
//! three products and two sums, within `γ₃ Σ|hᵢ||eᵢ|` of the projection by the rounded frame, and
//! its division by the weight rounds the quotient once; each halving rounds every coordinate once
//! more (and is off by at most `HALVING_UNDERFLOW` where a half underflows). With `S` the largest
//! `(|x| + |y| + |z|)/w` of the loops' control points, a box at depth `d` is widened on every side
//! by `(8 + 4d)·u·S + d·HALVING_UNDERFLOW`, `u` the unit roundoff: above those counts (4u·S for
//! the projection and the division, `u·S` a level with the weights' own rounding) with room.
//!
//! # Seams ([`opening_seams`])
//!
//! Where the seams between the loops end (design §3.3), at the loops' vertices: record points, so
//! each seam end is a stop of the attachment's runs (a closed run's anchor must be a chain vertex).
//! These are choices of quality, not certificates: any choice builds a valid layout, and the
//! distances are compared as computed, the first on a tie.
//! - **One hole** (a ring): the ring's start pair, the nearest pair of vertices, one on each loop
//!   (the first in order, the rim's then the hole's, on a tie).
//! - **More holes** (two pieces): the seams O–H₁, H₁–H₂, …, `H_h`–O. The holes are visited in
//!   order along the line through the two hole centres farthest apart (a centre is the mean of a
//!   loop's vertices; the first pair on a tie; ties along it by the holes' order), so the seams
//!   between holes run one way across the opening and do not cross. Then each loop's two seam ends
//!   (incoming, outgoing) are chosen together, the seams' whole length (between their ends'
//!   points) the least, the first such on a tie: two different vertices of each hole, and two of
//!   the rim, its outgoing one among the [`RIM_STARTS`] vertices nearest the first hole's centre.
//!   Two seams that share a hole and cross, taken straight between their ends, are never the
//!   least: swapping their ends on the hole shortens them together (the triangle inequality). On a loop of one vertex (a loop of one edge) the
//!   other end is `None`, left to the layout, which places it by count, halfway round its loop's
//!   run from the vertex; such an end counts at the loop's centre.
//!
//! # Work
//!
//! [`loop_nesting`]: the loops' pieces once each, the pairs of step 2 at most [`MAX_PAIRS`] in all,
//! each piece halved at most [`MAX_DEPTH`] times; [`opening_seams`]: the ring's pair quadratic in
//! its two loops' vertices; the pieces' choice, per rim start (at most [`RIM_STARTS`]), linear in
//! the products of consecutive loops' vertex counts. At most [`MAX_LOOPS`] loops. No recursion:
//! the halvings work on an explicit stack.
//!
//! Not upstream. Deviations from the design: the seam ends are the loops' vertices, not their
//! nearest points (a point inside an edge is no stop of a run), chosen by the seams' least whole
//! length rather than seam by seam, and the holes' order is the one above, which the design leaves
//! open; whether these are good on real parts is the design's open question Q3. A pick the projection cannot decide is answered undecided, which
//! Fill refuses with a tip, where the design takes it as picked: the owner's rule, refuse clearly
//! first and loosen after testing.

use crate::error::{Result, SolidError};
use crate::eval::query::{bezier_spans, halves, ray_crossings, HALVING_UNDERFLOW};
use crate::math::{Vec2, Vec3};
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::query::rim_turn::loop_area;

const OP: &str = "query::loop_nesting";

/// Most loops one call reads.
pub const MAX_LOOPS: usize = 64;
/// Most halvings of one piece while two outlines are shown apart.
pub const MAX_DEPTH: u32 = 48;
/// Most pairs of pieces looked at while every two outlines are shown apart.
pub const MAX_PAIRS: usize = 1 << 17;

fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// How picked loops make an opening (module notes, Nesting).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Nesting {
    /// One opening: loop `outer` is the rim and every other loop one of its holes. `reversed[i]`
    /// says loop `i` runs round the rim's way and is to be walked the other way round to be a
    /// hole (`false` for the rim).
    Holes {
        /// The rim, by its place in the call's list.
        outer: usize,
        /// Per loop, whether it is to be walked the other way round.
        reversed: Vec<bool>,
    },
    /// Loop `apart` lies clear outside the rim `outer`: separate openings.
    Apart {
        /// The rim.
        outer: usize,
        /// The loop outside it.
        apart: usize,
    },
    /// Loop `inner` lies inside the hole `hole`: a hole in a hole.
    Nested {
        /// The hole.
        hole: usize,
        /// The loop inside it.
        inner: usize,
    },
    /// Loops `a` and `b` could not be told apart or placed: their outlines meet, overlap or come
    /// within rounding of each other seen along the rim's area, or a hold was undecided.
    Undecided {
        /// One loop.
        a: usize,
        /// The other.
        b: usize,
    },
}

/// A planar rational Bézier piece: homogeneous control points `[x w, y w, 0, w]`.
type Piece2 = Vec<[f64; 4]>;

/// A curve's control point as `[x w, y w, z w, w]` (a polynomial curve's weight 1, a planar
/// curve's `z` 0).
fn hom(c: &CPoint) -> [f64; 4] {
    let z = if c.z == NOZ { 0.0 } else { c.z };
    if c.w == NOW {
        [c.x, c.y, z, 1.0]
    } else {
        [c.x, c.y, z, c.w]
    }
}

/// A frame square to the unit `n`: `e₁` from `n` and the coordinate axis it is least along,
/// `e₂ = n × e₁`.
fn frame(n: Vec3) -> Option<(Vec3, Vec3)> {
    let (ax, ay, az) = (n.x.abs(), n.y.abs(), n.z.abs());
    let axis = if ax <= ay && ax <= az {
        Vec3::new(1.0, 0.0, 0.0)
    } else if ay <= az {
        Vec3::new(0.0, 1.0, 0.0)
    } else {
        Vec3::new(0.0, 0.0, 1.0)
    };
    let (_, e1) = n.cross(axis).length_and_unit()?;
    Some((e1, n.cross(e1)))
}

/// A homogeneous point projected onto the frame's plane, its weight kept.
fn project(h: [f64; 4], e1: Vec3, e2: Vec3) -> [f64; 4] {
    let [x, y, z, w] = h;
    [
        x * e1.x + y * e1.y + z * e1.z,
        x * e2.x + y * e2.y + z * e2.z,
        0.0,
        w,
    ]
}

/// The box `[x_min, x_max, y_min, y_max]` of a planar piece's points, widened by `margin`; `None`
/// for a weight that is not positive or a point that is not finite.
fn bounds(piece: &[[f64; 4]], margin: f64) -> Option<[f64; 4]> {
    let mut b = [
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    ];
    for h in piece {
        if !(h[3].is_finite() && h[3] > 0.0) {
            return None;
        }
        let (x, y) = (h[0] / h[3], h[1] / h[3]);
        if !(x.is_finite() && y.is_finite()) {
            return None;
        }
        b = [b[0].min(x), b[1].max(x), b[2].min(y), b[3].max(y)];
    }
    let out = [b[0] - margin, b[1] + margin, b[2] - margin, b[3] + margin];
    out.iter().all(|v| v.is_finite()).then_some(out)
}

/// The widening of a box at halving depth `depth` (module notes, Rounding).
fn widening(scale: f64, depth: u32) -> f64 {
    let d = f64::from(depth);
    (8.0 + 4.0 * d) * (f64::EPSILON * 0.5) * scale + d * HALVING_UNDERFLOW
}

/// Whether the outlines `a` and `b` are shown apart (module notes, step 2); `false` where that is
/// undecided. `pairs` counts the pairs looked at, across calls.
fn apart(a: &[Piece2], b: &[Piece2], scale: f64, pairs: &mut usize) -> bool {
    if a.len().saturating_mul(b.len()) > MAX_PAIRS {
        return false;
    }
    let mut todo: Vec<(Piece2, u32, Piece2, u32)> = Vec::new();
    for p in a {
        for q in b {
            todo.push((p.clone(), 0, q.clone(), 0));
        }
    }
    while let Some((p, dp, q, dq)) = todo.pop() {
        *pairs += 1;
        if *pairs > MAX_PAIRS {
            return false;
        }
        let (Some(bp), Some(bq)) = (
            bounds(&p, widening(scale, dp)),
            bounds(&q, widening(scale, dq)),
        ) else {
            return false;
        };
        if bp[1] < bq[0] || bq[1] < bp[0] || bp[3] < bq[2] || bq[3] < bp[2] {
            continue;
        }
        let size = |b: [f64; 4]| (b[1] - b[0]).max(b[3] - b[2]);
        if size(bp) >= size(bq) {
            if dp >= MAX_DEPTH {
                return false;
            }
            let (l, r) = halves(&p);
            todo.push((r, dp + 1, q.clone(), dq));
            todo.push((l, dp + 1, q, dq));
        } else {
            if dq >= MAX_DEPTH {
                return false;
            }
            let (l, r) = halves(&q);
            todo.push((p.clone(), dp, r, dq + 1));
            todo.push((p, dp, l, dq + 1));
        }
    }
    true
}

/// Whether the outline `pieces` holds `p` by the even–odd rule; `None` where a piece's crossings
/// are undecided.
fn holds(pieces: &[Piece2], p: Vec2) -> Option<bool> {
    let mut count = 0usize;
    for piece in pieces {
        count += ray_crossings(piece, p)?;
    }
    Some(count % 2 == 1)
}

/// How the loops `loops` make an opening (module notes, Nesting): each a closed chain of curves,
/// each with whether the loop runs along it.
///
/// # Errors
/// `InvalidInput` for fewer than two loops or more than [`MAX_LOOPS`], a loop of no curve, or a
/// curve whose pieces cannot be read (not a valid spline, a weight not positive); [`loop_area`]'s.
pub fn loop_nesting(loops: &[Vec<(&Curve, bool)>]) -> Result<Nesting> {
    let n = loops.len();
    if !(2..=MAX_LOOPS).contains(&n) {
        return Err(invalid(
            "fewer than two loops, or more than a nesting reads",
        ));
    }
    let mut areas = Vec::new();
    for l in loops {
        areas.push(loop_area(l)?);
    }
    // the rim: the largest |A|, the first on a tie
    let mut outer = 0usize;
    let mut best = f64::NEG_INFINITY;
    for (i, a) in areas.iter().enumerate() {
        let size = a.length_squared();
        if size > best {
            best = size;
            outer = i;
        }
    }
    let other = usize::from(outer == 0);
    let undecided = |a: usize, b: usize| Ok(Nesting::Undecided { a, b });
    let rim_area = areas.get(outer).copied().ok_or_else(|| invalid("no rim"))?;
    let Some((e1, e2)) = rim_area
        .length_and_unit()
        .map(|(_, u)| u)
        .filter(|u| u.x.is_finite() && u.y.is_finite() && u.z.is_finite())
        .and_then(frame)
    else {
        return undecided(outer, other);
    };
    // 1. the projection
    let mut projected: Vec<Vec<Piece2>> = Vec::new();
    let mut scale = 0.0f64;
    for l in loops {
        let mut pieces: Vec<Piece2> = Vec::new();
        for &(c, _) in l {
            let ctrl: Vec<[f64; 4]> = c.cpts().iter().map(hom).collect();
            let (lo, hi) = c.param_bounds();
            let spans = bezier_spans(c.knots(), &ctrl, [lo, hi])
                .ok_or_else(|| invalid("a loop's curve whose pieces cannot be read"))?;
            for (_, piece) in spans {
                for h in &piece {
                    scale = scale.max((h[0].abs() + h[1].abs() + h[2].abs()) / h[3]);
                }
                pieces.push(piece.iter().map(|&h| project(h, e1, e2)).collect());
            }
        }
        if pieces.is_empty() {
            return Err(invalid("a loop of no curve"));
        }
        projected.push(pieces);
    }
    if !scale.is_finite() {
        return Err(invalid("a loop's control points are not finite"));
    }
    // 2. the outlines apart
    let mut pairs = 0usize;
    for i in 0..n {
        for j in i + 1..n {
            let (Some(a), Some(b)) = (projected.get(i), projected.get(j)) else {
                return undecided(i, j);
            };
            if !apart(a, b, scale, &mut pairs) {
                return undecided(i, j);
            }
        }
    }
    // 3. the holds, at each hole's first vertex
    let first_vertex = |l: usize| -> Option<Vec2> {
        let h = projected.get(l)?.first()?.first()?;
        let (x, y) = (h[0] / h[3], h[1] / h[3]);
        (x.is_finite() && y.is_finite()).then(|| Vec2::new(x, y))
    };
    let outline = |l: usize| projected.get(l).map(Vec::as_slice).unwrap_or_default();
    for h in (0..n).filter(|&h| h != outer) {
        let Some(p) = first_vertex(h) else {
            return undecided(outer, h);
        };
        match holds(outline(outer), p) {
            Some(true) => {}
            Some(false) => return Ok(Nesting::Apart { outer, apart: h }),
            None => return undecided(outer, h),
        }
    }
    for h in (0..n).filter(|&h| h != outer) {
        for g in (0..n).filter(|&g| g != outer && g != h) {
            let Some(p) = first_vertex(g) else {
                return undecided(h, g);
            };
            match holds(outline(h), p) {
                Some(false) => {}
                Some(true) => return Ok(Nesting::Nested { hole: h, inner: g }),
                None => return undecided(h, g),
            }
        }
    }
    // 4. the ways round
    let mut reversed = vec![false; n];
    for (i, a) in areas.iter().enumerate() {
        if i == outer {
            continue;
        }
        let way = a.dot(rim_area);
        if !(way.is_finite() && way != 0.0) {
            return undecided(outer, i);
        }
        if let Some(slot) = reversed.get_mut(i) {
            *slot = way > 0.0;
        }
    }
    Ok(Nesting::Holes { outer, reversed })
}

/// Where one seam ends (module notes, Seams).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SeamEnds {
    /// Its two loops, by their places in the call's list (0 the rim).
    pub loops: [usize; 2],
    /// The vertex of each loop it ends at, by its place in that loop's list; `None` where the
    /// loop has no vertex left that is no seam's end (module notes).
    pub ends: [Option<usize>; 2],
}

/// The nearest pair of points, one of `a` and one of `b`, by squared distance (the first in order
/// on a tie): their places.
fn nearest_pair(a: &[Vec3], b: &[Vec3]) -> Option<(usize, usize)> {
    let mut best: Option<(usize, usize, f64)> = None;
    for (i, &p) in a.iter().enumerate() {
        for (j, &q) in b.iter().enumerate() {
            let d = (p - q).length_squared();
            if best.is_none_or(|(_, _, x)| d < x) {
                best = Some((i, j, d));
            }
        }
    }
    best.map(|(i, j, _)| (i, j))
}

/// The mean of `points` (not empty).
fn centre(points: &[Vec3]) -> Vec3 {
    let sum = points.iter().fold(Vec3::new(0.0, 0.0, 0.0), |s, &p| s + p);
    sum * (1.0 / f64::from(u32::try_from(points.len()).unwrap_or(u32::MAX).max(1)))
}

/// Most of the rim's vertices tried as the first seam's end (module notes, Seams): its nearest to
/// the first hole's centre.
pub const RIM_STARTS: usize = 16;

/// A loop's choices of its two seam ends (incoming, outgoing): two different vertices, or, on a
/// loop of one vertex, that vertex at one end and the other end left to the layout.
fn end_pairs(count: usize) -> Vec<[Option<usize>; 2]> {
    if count == 1 {
        return vec![[Some(0), None], [None, Some(0)]];
    }
    let mut out = Vec::new();
    for i in 0..count {
        for j in 0..count {
            if i != j {
                out.push([Some(i), Some(j)]);
            }
        }
    }
    out
}

/// Where the seams between an opening's loops end (module notes, Seams): `vertices` each loop's
/// vertices' points in loop order, the rim's first. None for a rim alone; the ring's start pair
/// for one hole; the seams O–H₁, …, `H_h`–O for more, in that order.
///
/// # Errors
/// `InvalidInput` for no loop, more than [`MAX_LOOPS`], a loop with no vertex, or a point that is
/// not finite.
#[allow(clippy::too_many_lines)]
pub fn opening_seams(vertices: &[Vec<Vec3>]) -> Result<Vec<SeamEnds>> {
    let n = vertices.len();
    if !(1..=MAX_LOOPS).contains(&n) {
        return Err(invalid("no loop, or more than an opening reads"));
    }
    if vertices.iter().any(|v| {
        v.is_empty()
            || v.iter()
                .any(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()))
    }) {
        return Err(invalid(
            "a loop with no vertex, or a vertex that is not finite",
        ));
    }
    let points = |l: usize| vertices.get(l).map(Vec::as_slice).unwrap_or_default();
    if n == 1 {
        return Ok(Vec::new());
    }
    if n == 2 {
        let (i, j) =
            nearest_pair(points(0), points(1)).ok_or_else(|| invalid("a loop with no vertex"))?;
        return Ok(vec![SeamEnds {
            loops: [0, 1],
            ends: [Some(i), Some(j)],
        }]);
    }
    // the holes' order: along the line through the two hole centres farthest apart
    let centres: Vec<Vec3> = (0..n).map(|l| centre(points(l))).collect();
    let at = |l: usize| centres.get(l).copied().unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    let mut far = (1usize, 2usize, f64::NEG_INFINITY);
    for a in 1..n {
        for b in a + 1..n {
            let d = (at(a) - at(b)).length_squared();
            if d > far.2 {
                far = (a, b, d);
            }
        }
    }
    let (from, way) = (at(far.0), at(far.1) - at(far.0));
    let mut holes: Vec<(f64, usize)> = (1..n).map(|h| ((at(h) - from).dot(way), h)).collect();
    holes.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
    let mut chain = vec![0usize];
    chain.extend(holes.iter().map(|x| x.1));
    chain.push(0);
    // each loop's two ends, the seams' whole length the least (the first such on a tie): a seam
    // end left to the layout counts as its loop's centre
    let point_of = |l: usize, e: Option<usize>| {
        e.and_then(|v| points(l).get(v).copied())
            .unwrap_or_else(|| at(l))
    };
    let rim = points(0);
    let first = chain.get(1).copied().unwrap_or(1);
    let mut starts: Vec<(f64, usize)> = rim
        .iter()
        .enumerate()
        .map(|(i, &p)| ((p - at(first)).length_squared(), i))
        .collect();
    starts.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
    let mut rim_out: Vec<Option<usize>> =
        starts.iter().take(RIM_STARTS).map(|x| Some(x.1)).collect();
    if rim.len() == 1 {
        rim_out.push(None);
    }
    let mut best: Option<(f64, Vec<[Option<usize>; 2]>)> = None;
    for &out0 in &rim_out {
        // per loop of the chain, its states (incoming, outgoing) with the least length so far and
        // the state before it
        let mut layers: Vec<Vec<SeamState>> = vec![vec![([None, out0], 0.0, 0)]];
        for w in chain.windows(2).take(n.saturating_sub(1)) {
            let [prev, l] = w else {
                continue;
            };
            let Some(last) = layers.last() else {
                break;
            };
            let mut next = Vec::new();
            for pair in end_pairs(points(*l).len()) {
                let mut pick: Option<(f64, usize)> = None;
                for (k, &(state, cost, _)) in last.iter().enumerate() {
                    let d = cost + (point_of(*prev, state[1]) - point_of(*l, pair[0])).length();
                    if pick.is_none_or(|(c, _)| d < c) {
                        pick = Some((d, k));
                    }
                }
                if let Some((d, k)) = pick {
                    next.push((pair, d, k));
                }
            }
            layers.push(next);
        }
        // back to the rim, at a vertex other than the first seam's end
        let last_hole = chain.get(n.saturating_sub(1)).copied().unwrap_or(0);
        let Some(last) = layers.last() else {
            continue;
        };
        let mut ins: Vec<Option<usize>> = (0..rim.len()).map(Some).collect();
        if rim.len() == 1 {
            ins.push(None);
        }
        for in_rim in ins.into_iter().filter(|&e| e != out0) {
            for (k, &(state, cost, _)) in last.iter().enumerate() {
                let d = cost + (point_of(last_hole, state[1]) - point_of(0, in_rim)).length();
                if best.as_ref().is_none_or(|(c, _)| d < *c) {
                    // the states back from here
                    let mut states = vec![[in_rim, out0]];
                    let mut at_k = k;
                    for layer in layers.iter().skip(1).rev() {
                        let Some(&(s, _, before)) = layer.get(at_k) else {
                            break;
                        };
                        states.push(s);
                        at_k = before;
                    }
                    states.reverse();
                    best = Some((d, states));
                }
            }
        }
    }
    let Some((_, states)) = best else {
        return Err(invalid("an opening whose seams have no ends"));
    };
    // states: per hole in chain order its (incoming, outgoing), then the rim's (incoming, outgoing)
    let rim_state = states.last().copied().unwrap_or([None, None]);
    let mut seams = Vec::new();
    for (t, w) in chain.windows(2).enumerate() {
        let [x, y] = w else {
            continue;
        };
        let out = if t == 0 {
            rim_state[1]
        } else {
            states.get(t - 1).and_then(|s| s[1])
        };
        let inc = if *y == 0 {
            rim_state[0]
        } else {
            states.get(t).and_then(|s| s[0])
        };
        seams.push(SeamEnds {
            loops: [*x, *y],
            ends: [out, inc],
        });
    }
    Ok(seams)
}

/// A loop's seam ends (incoming, outgoing), the least length so far and the state before it.
type SeamState = ([Option<usize>; 2], f64, usize);
