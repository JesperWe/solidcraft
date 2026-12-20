//! A chain of curves as an attached side reads it: a conic edge as an exact spline, which way
//! the side runs along the chain, and where the chain's vertices fall on the side.
//!
//! Not upstream.
//!
//! **A conic as an exact spline** ([`conic_nurbs`]). A circle or an ellipse
//! `C(t) = O + r_1 cos t X + r_2 sin t Y` on an interval of its angle `t` is cut into the fewest
//! equal arcs of at most a quarter turn, and each arc `[t_k, t_(k+1)]` of sweep `Δ` is the
//! rational quadratic with end points `C(t_k)`, `C(t_(k+1))` of weight 1 and middle point
//! `(O + (r_1 cos m X + r_2 sin m Y) / cos(Δ/2))` of weight `cos(Δ/2)`, `m` the arc's middle
//! angle (Piegl and Tiller, *The NURBS Book*, §7.5, for the circle; an ellipse is the affine
//! image of a circle, which keeps a rational curve's weights). The arcs join on a knot of
//! multiplicity 2 at each `t_k`, so the spline's knots are the arcs' end angles and its range is
//! the interval itself. The curve is the conic exactly; its parameter is the angle only at the
//! knots ([`conic_angle`]).
//!
//! **The angle at a parameter** ([`conic_angle`]). On one arc with local parameter
//! `τ = (s - t_k) / Δ`, the rational quadratic above meets the conic at the angle `t` with
//! `tan((t - m) / 2) = tan(Δ/4) (2τ - 1)` (with `u = 2τ - 1` the arc's point is
//! `(cos θ (1 + u^2) + 1 - u^2, 2u sin θ) / D` in the frame of its middle, `θ = Δ/2`, and
//! `tan ψ = 2 k u / (1 - k^2 u^2)` with `k = tan(θ/2)` is the double-angle formula of
//! `tan(ψ/2) = k u`). Its derivatives follow: with `x = tan(Δ/4) (2τ - 1)`,
//! `dt/ds = 4 tan(Δ/4) / ((1 + x^2) Δ)` and `d²t/ds² = -16 tan²(Δ/4) x / ((1 + x^2)^2 Δ^2)`.
//!
//! **Which way the side runs** ([`runs_with_chain`]): the pairing of the side's ends with the
//! chain's ends whose distances add up to less (design §3.3).
//!
//! **Where the vertices fall** ([`split_points`]): proportional to arc length along the side's
//! range, each edge then an affine change of parameter of its piece (design §3.3). The lengths
//! need only be close: the faces are exact whatever the split. With stops
//! ([`split_points_pinned`]; T-spline Surface step 3 design §5.4) some vertices are pinned to given
//! parameters of the side and arc length is proportional between consecutive stops.
//!
//! **Which way a side runs round a closed chain** ([`runs_with_cycle`]; step 3 design §5.1): a
//! closed chain has no ends to pair, its start being the side's anchor; the chain's points at
//! eighths of each edge are paired with the side's points where the split puts them, once for
//! each way round, and the way whose distances add up to less is taken, as [`runs_with_chain`]
//! pairs ends. Its check is the loops' turning ([`cycles_turn_alike`], design §2.3's vector area):
//! the side's and the chain's sampled loops have vector areas `A = ½ Σ (p_i − p_0) × (p_(i+1) − p_0)`
//! whose dot product is positive when they go round the same way. Either can be fooled by a side
//! far from its loop or turned against it, in different ways, so the caller refuses where they
//! disagree.
//!
//! Deviations: none (no upstream counterpart). Bounded: at most [`MAX_ARCS`] arcs.

#![allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing tests

use crate::error::{Result, SolidError};
use crate::math::{det, Vec3};
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_geom::ToleranceKind;
use crate::nurbs::math::CPoint;

const OP: &str = "nurbs::srf_attach::chain";

/// The most arcs of a quarter turn [`conic_nurbs`] makes: two whole turns. No edge turns
/// further round its conic.
pub const MAX_ARCS: usize = 8;

/// The relative accuracy the chain's arc lengths are integrated to ([`split_points`]): the
/// split points need only be close, since the faces are exact whatever the split.
pub const ARC_TOL: f64 = 1e-9;

fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// The circle or ellipse `O + r_1 cos t X + r_2 sin t Y` on `interval` of its angle `t`
/// (radians) as an exact rational quadratic spline on the same interval: arcs of at most a
/// quarter turn, joined at knots of multiplicity 2 at their end angles (module notes). A circle
/// has `radii = [r, r]`. `X` and `Y` are used as given (a record's frame is orthonormal).
///
/// Refused: an interval that is empty, not finite or longer than [`MAX_ARCS`] quarter turns,
/// a radius that is not positive, and a point or axis that is not finite.
pub fn conic_nurbs(
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    radii: [f64; 2],
    interval: [f64; 2],
) -> Result<Curve> {
    let [a, b] = interval;
    let [r1, r2] = radii;
    if !(a.is_finite() && b.is_finite() && a < b) {
        return Err(invalid("an empty or unbounded interval of a conic"));
    }
    if !(r1 > 0.0 && r2 > 0.0 && r1.is_finite() && r2.is_finite()) {
        return Err(invalid("a conic whose radius is not positive"));
    }
    if !(finite(origin) && finite(x) && finite(y)) {
        return Err(invalid("a conic whose centre or axes are not finite"));
    }
    let len = b - a;
    let quarter = std::f64::consts::FRAC_PI_2;
    let mut n = 1usize;
    while (n as f64) * quarter < len {
        if n >= MAX_ARCS {
            return Err(invalid(
                "an edge that turns more than twice round its conic",
            ));
        }
        n += 1;
    }
    // the point at angle `t` with weight `w`, homogeneous: `(w O + r_1 cos t X + r_2 sin t Y, w)`
    let at = |t: f64, w: f64| -> CPoint {
        let (s, c) = det::sin_cos(t);
        let p = origin * w + x * (r1 * c) + y * (r2 * s);
        CPoint::new(p.x, p.y, p.z, w)
    };
    let joint = |k: usize| -> f64 {
        if k == 0 {
            a
        } else if k == n {
            b
        } else {
            a + len * (k as f64 / n as f64)
        }
    };
    let mut pts = vec![at(a, 1.0)];
    let mut knots = vec![a, a, a];
    for k in 0..n {
        let (t0, t1) = (joint(k), joint(k + 1));
        let half = (t1 - t0) / 2.0;
        let w = det::cos(half);
        pts.push(at(t0 + half, w));
        pts.push(at(t1, 1.0));
        if k + 1 < n {
            knots.extend([t1, t1]);
        }
    }
    knots.extend([b, b, b]);
    Curve::new(pts, 2, knots)
}

/// The conic's angle `t` at the parameter `s` of its exact spline from [`conic_nurbs`], with
/// `dt/ds` and `d²t/ds²` (module notes): `[t, t', t'']`. At a knot, the arc before it is read
/// (they agree there in `t`). The angle is exact at the knots and kept within the arc.
///
/// Refused: a parameter outside the curve's knots, and an arc of no length.
pub fn conic_angle(c: &Curve, s: f64) -> Result<[f64; 3]> {
    let mut ends: Vec<f64> = c.knots().to_vec();
    ends.dedup();
    let arc = ends
        .windows(2)
        .find(|w| matches!(w, [lo, hi] if *lo <= s && s <= *hi));
    let Some([lo, hi]) = arc else {
        return Err(invalid("a parameter outside the conic"));
    };
    let (lo, hi) = (*lo, *hi);
    let d = hi - lo;
    if !(d > 0.0 && d.is_finite()) {
        return Err(invalid("a conic's arc of no length"));
    }
    let tau = (s - lo) / d;
    let q = det::tan(d / 4.0);
    let x = q * (2.0 * tau - 1.0);
    let g = 1.0 + x * x;
    let t = if s == lo {
        lo
    } else if s == hi {
        hi
    } else {
        (lo + d / 2.0 + 2.0 * det::atan(x)).max(lo).min(hi)
    };
    let dt = 4.0 * q / (g * d);
    let ddt = -16.0 * q * q * x / (g * g * d * d);
    Ok([t, dt, ddt])
}

/// Whether a side runs along a chain: its start `side[0]` paired with the chain's start
/// `chain[0]` and its end with the chain's end, when those distances add up to no more than the
/// crossed pairing's (design §3.3).
#[must_use]
pub fn runs_with_chain(side: [Vec3; 2], chain: [Vec3; 2]) -> bool {
    let [p0, p1] = side;
    let [c0, c1] = chain;
    let d = |a: Vec3, b: Vec3| (a - b).length();
    d(p0, c0) + d(p1, c1) <= d(p0, c1) + d(p1, c0)
}

/// The side's parameters at the chain's vertices, its ends included (`curves.len() + 1`
/// values, from exactly `range[0]` to exactly `range[1]`): each curve, on its own parameter
/// range, gets a share of `range` proportional to its arc length (integrated to [`ARC_TOL`]).
///
/// Refused: no curve, a range that is empty or not finite, a total length that is not positive
/// and finite; the arc length's own refusals.
pub fn split_points(curves: &[&Curve], range: [f64; 2]) -> Result<Vec<f64>> {
    let [lo, hi] = range;
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Err(invalid("an empty or unbounded range for a side"));
    }
    if curves.is_empty() {
        return Err(invalid("a chain with no curve"));
    }
    let mut lengths = Vec::new();
    for c in curves {
        let (a, b) = c.param_bounds();
        lengths.push(c.arc_length(a, b, ARC_TOL, ToleranceKind::Relative)?);
    }
    let total: f64 = lengths.iter().sum();
    if !(total > 0.0 && total.is_finite()) {
        return Err(invalid("a chain of no length"));
    }
    let count = lengths.len();
    let mut out = vec![lo];
    let mut run = 0.0;
    for (i, l) in lengths.iter().enumerate() {
        run += l;
        out.push(if i + 1 == count {
            hi
        } else {
            lo + (hi - lo) * (run / total)
        });
    }
    Ok(out)
}

/// [`split_points`] with stops: `pins` are `(k, u)`, the chain's vertex `k` (0 its start, the
/// curves' count its end) pinned to the side's parameter `u`, and each curve between two
/// consecutive stops (the side's ends among them) gets a share of their interval proportional to
/// its arc length. With no pin it is [`split_points`]. A pin at a vertex of the side's ends must be
/// at that end's parameter.
///
/// Refused: [`split_points`]' refusals; a pin past the chain's vertices, pins not increasing in
/// both the vertex and the parameter, a pin outside the range or at an end vertex other than its
/// end, and a stretch between stops of no length.
pub fn split_points_pinned(
    curves: &[&Curve],
    range: [f64; 2],
    pins: &[(usize, f64)],
) -> Result<Vec<f64>> {
    if pins.is_empty() {
        return split_points(curves, range);
    }
    let [lo, hi] = range;
    if !(lo.is_finite() && hi.is_finite() && lo < hi) {
        return Err(invalid("an empty or unbounded range for a side"));
    }
    if curves.is_empty() {
        return Err(invalid("a chain with no curve"));
    }
    let count = curves.len();
    let mut lengths = Vec::new();
    for c in curves {
        let (a, b) = c.param_bounds();
        lengths.push(c.arc_length(a, b, ARC_TOL, ToleranceKind::Relative)?);
    }
    let mut stops: Vec<(usize, f64)> = vec![(0, lo)];
    for &(k, u) in pins {
        if k > count {
            return Err(invalid("a stop at a vertex past the chain"));
        }
        if (k == 0 && u != lo) || (k == count && u != hi) {
            return Err(invalid(
                "a stop at an end of the chain away from the side's end",
            ));
        }
        if k == 0 || k == count {
            continue;
        }
        if !(lo < u && u < hi) {
            return Err(invalid("a stop outside the side's range"));
        }
        stops.push((k, u));
    }
    stops.push((count, hi));
    if stops
        .windows(2)
        .any(|w| matches!(w, [(ka, ua), (kb, ub)] if !(ka < kb && ua < ub)))
    {
        return Err(invalid("stops out of order along the chain"));
    }
    let mut out = vec![lo];
    for w in stops.windows(2) {
        let [(ka, ua), (kb, ub)] = w else {
            continue;
        };
        let (ka, kb, ua, ub) = (*ka, *kb, *ua, *ub);
        let stretch = lengths.get(ka..kb).unwrap_or_default();
        let total: f64 = stretch.iter().sum();
        if !(total > 0.0 && total.is_finite()) {
            return Err(invalid("a stretch of the chain between stops of no length"));
        }
        let mut run = 0.0;
        for (i, l) in stretch.iter().enumerate() {
            run += l;
            out.push(if ka + i + 1 == kb {
                ub
            } else {
                ua + (ub - ua) * (run / total)
            });
        }
    }
    Ok(out)
}

/// Whether a side runs round a closed chain its own way (module notes): `side_forward[i]` is the
/// side's point where the chain's point `chain_forward[i]` falls when the side runs with the chain,
/// and `side_backward`, `chain_backward` the same when it runs against it. True when the forward
/// distances add up to no more than the backward ones.
#[must_use]
pub fn runs_with_cycle(
    side_forward: &[Vec3],
    chain_forward: &[Vec3],
    side_backward: &[Vec3],
    chain_backward: &[Vec3],
) -> bool {
    let sum =
        |a: &[Vec3], b: &[Vec3]| -> f64 { a.iter().zip(b).map(|(p, q)| (*p - *q).length()).sum() };
    sum(side_forward, chain_forward) <= sum(side_backward, chain_backward)
}

/// Whether two sampled closed loops go round the same way (module notes): the dot product of their
/// polygons' vector areas, `Some(true)` positive, `Some(false)` negative, `None` when it is 0 or
/// not finite (a loop with no area, such as a figure of eight, says nothing).
#[must_use]
pub fn cycles_turn_alike(side: &[Vec3], chain: &[Vec3]) -> Option<bool> {
    let area = |p: &[Vec3]| -> Vec3 {
        let Some(&o) = p.first() else {
            return Vec3::ZERO;
        };
        let mut sum = Vec3::ZERO;
        for w in p.windows(2) {
            if let [a, b] = w {
                sum += (*a - o).cross(*b - o);
            }
        }
        sum * 0.5
    };
    let d = area(side).dot(area(chain));
    if !d.is_finite() || d == 0.0 {
        None
    } else {
        Some(d > 0.0)
    }
}

#[cfg(test)]
mod tests;
