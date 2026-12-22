//! The turn of an opening's rim at a vertex, and the rim's vector area: what Fill's layout classes
//! a rim vertex by.
//!
//! Upstream: none (not in SMLib).
//!
//! # The vector area
//!
//! [`loop_area`]: `A = ½ ∮ x × dx` round a closed chain of curves, each with whether the loop
//! runs along it. Each curve's knot spans are integrated by the 8-point Gauss–Legendre rule
//! (exact for polynomial integrands of degree 15, so for `x × x'` of a polynomial curve of degree
//! up to 8; a rational curve's integrand is integrated to the rule's accuracy, far inside what the
//! fold band and the convexity sign need). The opening lies on the loop's left about `A`.
//!
//! # The speed across
//!
//! [`speed_across`]: how fast a curve across the opening, on one unit of parameter from rim to rim,
//! leaves the rim at a point `P` in a given direction `d`. The plane through `P` square to the rim
//! meets the closed rim again (a closed curve crosses a plane an even number of times), at `Q`; let
//! `L = |PQ|` and `θ` be the angle between `d` and `PQ`. The curve taken is the circular arc from `P`
//! along `d` to `Q`: its radius is `R = L / (2 sin θ)`, it sweeps `2θ`, and the cubic that meets it
//! at its ends and its middle has handles `4/3 tan(θ/2) R` (Goldapp, "Approximation of circular arcs
//! by cubic polynomials", *CAGD* 8, 1991), so its end speed, three handles, is
//!
//! ```text
//! 4 tan(θ/2) R = 2 L tan(θ/2) / sin θ = 2 L / (1 + cos θ) = 2 L² / (L + PQ · d).
//! ```
//!
//! `L` for a flat opening, more the further the face beside the rim has to be turned back. A longer
//! pull overshoots the arc and a shorter one falls short of it. The arc is a choice: of the curves
//! that leave along `d` and reach `Q` it is the one of constant curvature, and it is the face's own
//! section where the face is a ball or a cylinder cut across. The least over the meetings `Q` is
//! taken, the nearest rim ahead. It scales with the opening and moves with it.
//!
//! # The turn
//!
//! [`rim_turn`] at a vertex with the incoming and outgoing tangents `t_−`, `t_+` (along the loop)
//! and the loop's `A`:
//! - `φ`, the angle between `−t_−` and `t_+` (the face check's own quantity), in `[0°, 180°]`;
//! - **pinched**: `φ` below the check's [`ANG_TOL_DEG`]: a cusp (convex, a corner whose two
//!   derivatives are parallel) or a slit (reflex): refused by the caller, naming the vertex;
//! - **smooth**: `φ` within [`ANG_TOL_DEG`] of 180° (`srf_attach::loops::runs_on`, the one test a
//!   kink's bisector uses too): a straight point, `θ = 180°` exactly. Its
//!   convexity is not read (the corner plane there is rounding's). This does decide something:
//!   such a vertex reads as exactly straight, so a reflex turn of up to 180° + [`ANG_TOL_DEG`]
//!   (180.3° snaps to 180°) never draws a split point to itself as a reflex vertex would. Both its
//!   readings are straight, so its class does not depend on the snap;
//! - **fold**: the corner plane nearly contains `A`, the angle between `A` and that plane below the
//!   fold band [`FOLD_BAND_DEG`] (`|Â · n̂_c| < sin 30° = 1/2`), or `A = 0`: the rim folds over a
//!   crease, and `θ` is the unfolded material angle, which this query does not
//!   measure: refused by the caller, naming the vertex. [`rim_turn_on_face`] never reports one;
//! - **ordinary**: convex when `A · (t_− × t_+) > 0`, `θ = φ`; reflex otherwise, `θ = 360° − φ`.
//!   A corner when `θ` is below the caller's corner band ([`CORNER_BAND_DEG`] for Fill), else
//!   straight; a straight point whose two region corners `θ/2` would lie within [`ANG_TOL_DEG`] of
//!   180° (`θ > 360° − 2·ANG_TOL_DEG = 359°`) is a slit.
//!
//! The two bands are named choices; [`ANG_TOL_DEG`] is the face
//! check's. Near a band's edge a vertex reads one class or the other, and either fills: the corner
//! band only chooses between a corner of the layout and a straight point inside a region's side
//! (both build, the second with a split point or a kink), and the fold band between a turn measured
//! about `A` and a fold. Which one is read is deterministic: the same rim gives the same class bit
//! for bit.
//!
//! # On a face
//!
//! [`rim_turn_on_face`]: where both edges at the vertex bound one face of the body (a pocket's
//! corner on the top face, a window's corner on a pipe's outer face), the rim turns on that face,
//! so its turn is measured in the face's tangent plane about the face's normal at the vertex,
//! turned to agree with `A`. The corner plane is then the tangent plane, so such a vertex is never
//! a fold, whatever `A`'s direction: a window cut through a third of a pipe's wall has `A` far from
//! each corner's normal, which the fold band alone would read as folds. The fold band decides only
//! where the two edges share no face: the rim passes from one face of the body to another there.
//!
//! Deviations: no upstream counterpart. The unfolded material angle at a fold is not measured
//! yet: a fold is reported, and Fill refuses it, naming the vertex.

use crate::error::{Result, SolidError};
use crate::eval::query::bezier_spans;
use crate::geom::tol::ANG_TOL_DEG;
use crate::math::Vec3;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::knots::Side;
use crate::nurbs::srf_attach::loops::runs_on;
use crate::query::edge_turn::angle_between_deg;
use crate::query::loop_nesting::hom;
use crate::query::tangent_edge::{bernstein_roots, MAX_DEPTH, MAX_SUBDIVISIONS};

const OP: &str = "query::rim_turn";

/// Fill's corner band: a rim vertex whose turn is below it is a corner.
pub const CORNER_BAND_DEG: f64 = 135.0;
/// The fold band: a vertex whose corner plane lies within it of the loop's
/// vector area folds over a crease. Its sine is 1/2, which [`rim_turn`] compares with.
pub const FOLD_BAND_DEG: f64 = 30.0;
/// The sine of [`FOLD_BAND_DEG`], exactly.
const FOLD_BAND_SIN: f64 = 0.5;

/// Gauss–Legendre nodes and weights on `[−1, 1]`, 8 points (Abramowitz and Stegun, table 25.4).
const GAUSS: [(f64, f64); 8] = [
    (-0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
    (-0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (-0.525_532_409_916_329_0, 0.313_706_645_877_887_3),
    (-0.183_434_642_495_649_8, 0.362_683_783_378_362_0),
    (0.183_434_642_495_649_8, 0.362_683_783_378_362_0),
    (0.525_532_409_916_329_0, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
];

fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// A rim vertex's turn (module notes).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RimTurn {
    /// A corner: `θ`, degrees, below the corner band.
    Corner {
        /// The turn.
        theta: f64,
    },
    /// A straight point: `θ`, degrees (180 at a smooth point; above 180 reflex).
    Straight {
        /// The turn.
        theta: f64,
    },
    /// The two tangents within the check's angle of running back on each other: a cusp where
    /// convex, a slit where reflex (refused). `φ` in degrees.
    Pinched {
        /// The angle between `−t_−` and `t_+`.
        phi: f64,
        /// Whether it reads reflex (a slit) rather than convex (a cusp).
        reflex: bool,
    },
    /// A reflex straight point whose region corners would be flat by the check: `θ > 359°` (a
    /// slit by the r = 2 test, refused).
    Slit {
        /// The turn.
        theta: f64,
    },
    /// The rim folds over a crease (module notes): its turn is the unfolded material angle, not
    /// measured here. `φ` in degrees.
    Fold {
        /// The angle between `−t_−` and `t_+`.
        phi: f64,
    },
}

/// The turn of a rim at a vertex (module notes): `t_in` and `t_out` the incoming and outgoing
/// tangents along the loop, `area` the loop's vector area, `corner_band` the caller's corner band
/// in degrees ([`CORNER_BAND_DEG`] for Fill).
///
/// # Errors
/// `InvalidInput` for a tangent that is zero or not finite, an area that is not finite, or a band
/// outside (0°, 180°].
pub fn rim_turn(t_in: Vec3, t_out: Vec3, area: Vec3, corner_band: f64) -> Result<RimTurn> {
    if !(corner_band > 0.0 && corner_band <= 180.0) {
        return Err(invalid("a corner band outside (0°, 180°]"));
    }
    let unit = |v: Vec3| {
        v.length_and_unit()
            .map(|(_, u)| u)
            .filter(|u| u.x.is_finite() && u.y.is_finite() && u.z.is_finite())
    };
    let (Some(a), Some(b)) = (unit(t_in), unit(t_out)) else {
        return Err(invalid("a rim tangent that is zero or not finite"));
    };
    if !(area.x.is_finite() && area.y.is_finite() && area.z.is_finite()) {
        return Err(invalid("a rim's vector area that is not finite"));
    }
    let phi = angle_between_deg(-a, b);
    let cross = a.cross(b);
    let convex = area.dot(cross) > 0.0;
    if phi < ANG_TOL_DEG {
        return Ok(RimTurn::Pinched {
            phi,
            reflex: !convex,
        });
    }
    if runs_on(a, b) {
        return Ok(RimTurn::Straight { theta: 180.0 });
    }
    let (Some(n_c), Some(n_a)) = (unit(cross), unit(area)) else {
        return Ok(RimTurn::Fold { phi });
    };
    if n_a.dot(n_c).abs() < FOLD_BAND_SIN {
        return Ok(RimTurn::Fold { phi });
    }
    let theta = if convex { phi } else { 360.0 - phi };
    Ok(if theta < corner_band {
        RimTurn::Corner { theta }
    } else if theta > 360.0 - 2.0 * ANG_TOL_DEG {
        RimTurn::Slit { theta }
    } else {
        RimTurn::Straight { theta }
    })
}

/// The turn of a rim at a vertex where both its edges bound one face of the body (module notes,
/// On a face): `su`, `sv` that face's partial derivatives at the vertex, the rest as [`rim_turn`].
/// The turn is measured about the face's normal `su × sv`, turned to agree with `area` (the side
/// of the face the opening lies on), with both tangents taken into the face's tangent plane: a
/// vertex on a face is a corner or a straight point there, never a fold. Where the normal is
/// perpendicular to `area` (no side to agree with), [`rim_turn`] decides.
///
/// # Errors
/// As [`rim_turn`]; `InvalidInput` for partials that are not finite or are parallel (no normal).
pub fn rim_turn_on_face(
    t_in: Vec3,
    t_out: Vec3,
    su: Vec3,
    sv: Vec3,
    area: Vec3,
    corner_band: f64,
) -> Result<RimTurn> {
    let Some((_, n)) = su
        .cross(sv)
        .length_and_unit()
        .filter(|(_, n)| n.x.is_finite() && n.y.is_finite() && n.z.is_finite())
    else {
        return Err(invalid("a face with no normal at a rim vertex"));
    };
    let side = n.dot(area);
    if side == 0.0 || !side.is_finite() {
        return rim_turn(t_in, t_out, area, corner_band);
    }
    let n = if side > 0.0 { n } else { -n };
    let flat = |t: Vec3| t - n * t.dot(n);
    rim_turn(flat(t_in), flat(t_out), n, corner_band)
}

/// Whether a hole's vertex of turn `theta` about the opening (degrees, [`rim_turn`]'s `θ`) is a
/// corner of the hole: the hole's own turn there, `360° − θ`, below `corner_band`
/// (a corner of the island the hole is round, where the opening's turn is reflex), or `θ` itself
/// below it (where the island's outline turns inward, a corner of the opening).
#[must_use]
pub fn hole_corner(theta: f64, corner_band: f64) -> bool {
    theta < corner_band || 360.0 - theta < corner_band
}

/// The speed a curve across an opening leaves its rim with (module notes, The speed across): at the
/// rim's point `at`, whose tangent is `along`, leaving in the direction `leave`, `curves` the
/// opening's curves. The least over the points the rim meets the plane square to it at `at` in;
/// `None` where it meets it nowhere else, or only straight behind, and where a curve is past the
/// sizes `bezier_spans` takes: no room is known then, and the caller keeps its speed. A meeting within `tolerance` of
/// `at` is `at` itself.
///
/// # Errors
/// `InvalidInput` for a direction of no length, `leave` along the rim; the curves' evaluation errors.
pub fn speed_across(
    curves: &[&Curve],
    at: Vec3,
    along: Vec3,
    leave: Vec3,
    tolerance: f64,
) -> Result<Option<f64>> {
    let unit = |v: Vec3| {
        v.length_and_unit()
            .map(|(_, u)| u)
            .ok_or_else(|| invalid("a direction at the rim that has no length"))
    };
    let along = unit(along)?;
    let out = unit(leave - along * leave.dot(along))?;
    let mut least: Option<f64> = None;
    for curve in curves {
        let (lo, hi) = curve.param_bounds();
        let ctrl: Vec<[f64; 4]> = curve.cpts().iter().map(hom).collect();
        let Some(spans) = bezier_spans(curve.knots(), &ctrl, [lo, hi]) else {
            return Ok(None);
        };
        for ([a, b], piece) in spans {
            // the piece's height over the plane, times its weight
            let height: Vec<f64> = piece
                .iter()
                .map(|&[x, y, z, w]| (Vec3::new(x, y, z) - at * w).dot(along))
                .collect();
            let (mut found, mut work) = (Vec::new(), MAX_SUBDIVISIONS);
            // a touch it cannot part is given as its small interval's ends: on the plane too
            let _ = bernstein_roots(&height, 0.0, 1.0, MAX_DEPTH, &mut work, &mut found);
            for x in found {
                let u = (a + x * (b - a)).clamp(lo, hi);
                let side = if u >= hi { Side::Left } else { Side::Right };
                let p = curve.derivs(u, side, 0)?;
                let Some(&p) = p.first() else {
                    return Err(invalid("a curve with no point"));
                };
                let chord = p - at;
                let length = chord.length();
                let ahead = length + chord.dot(out);
                if length <= tolerance || !(ahead > 0.0) {
                    continue;
                }
                let speed = 2.0 * length * length / ahead;
                if speed.is_finite() && least.is_none_or(|l| speed < l) {
                    least = Some(speed);
                }
            }
        }
    }
    Ok(least)
}

/// A link's derivative `d` along its own parameter as the rim's tangent along the loop: `d` where
/// the loop runs along the link, `−d` where it runs against it.
#[must_use]
pub fn along_loop(d: Vec3, along: bool) -> Vec3 {
    if along {
        d
    } else {
        -d
    }
}

/// The vector area `½ ∮ x × dx` of a closed chain of curves (module notes), each with whether the
/// loop runs along it (from its parameter's start to its end).
///
/// # Errors
/// `InvalidInput` for no curve or a result that is not finite; the curves' evaluation errors.
pub fn loop_area(curves: &[(&Curve, bool)]) -> Result<Vec3> {
    if curves.is_empty() {
        return Err(invalid("a loop with no curve"));
    }
    let mut sum = Vec3::new(0.0, 0.0, 0.0);
    for &(curve, along) in curves {
        let (lo, hi) = curve.param_bounds();
        let mut breaks: Vec<f64> = vec![lo];
        breaks.extend(curve.knots().iter().copied().filter(|&k| lo < k && k < hi));
        breaks.push(hi);
        breaks.dedup();
        let mut part = Vec3::new(0.0, 0.0, 0.0);
        for w in breaks.windows(2) {
            let [a, b] = w else {
                continue;
            };
            let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
            if half.is_nan() || half <= 0.0 {
                continue;
            }
            for (x, weight) in GAUSS {
                let d = curve.derivs(mid + half * x, Side::Left, 1)?;
                let (Some(&p), Some(&dp)) = (d.first(), d.get(1)) else {
                    return Err(invalid("a curve with no derivative"));
                };
                part += p.cross(dp) * (0.5 * weight * half);
            }
        }
        sum = if along { sum + part } else { sum - part };
    }
    if !(sum.x.is_finite() && sum.y.is_finite() && sum.z.is_finite()) {
        return Err(invalid("a loop's vector area that is not finite"));
    }
    Ok(sum)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nurbs::math::CPoint;

    /// The speed across (module notes): a circle of radius 2 as two rational half circles, left
    /// at `(2, 0, 0)`. Across its plane the opposite point is 4 away, straight ahead: 4. Rising out
    /// of the plane at 60°: `2 · 4 / (1 + 1/2) = 16/3`; the arc there has radius
    /// `4 / (2 sin 60°)` and its cubic's end speed `4 tan(30°) R` is the same. Straight back out of
    /// the circle there is no arc: none. A copy ten times as large: ten times each.
    #[test]
    fn the_speed_across_is_the_arcs_end_speed() {
        for k in [1.0, 10.0] {
            let half = |s: f64| {
                let h = 0.5f64.sqrt();
                let pts = [
                    [2.0, 0.0, 1.0],
                    [2.0 * h, 2.0 * h, h],
                    [0.0, 2.0, 1.0],
                    [-2.0 * h, 2.0 * h, h],
                    [-2.0, 0.0, 1.0],
                ];
                let pts = pts
                    .iter()
                    .map(|[x, y, w]| CPoint::new(s * k * x, s * k * y, 0.0, *w))
                    .collect();
                Curve::new(pts, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0]).unwrap()
            };
            let (a, b) = (half(1.0), half(-1.0));
            let at = Vec3::new(2.0 * k, 0.0, 0.0);
            let y = Vec3::new(0.0, 1.0, 0.0);
            let speed = |d: Vec3| speed_across(&[&a, &b], at, y, d, 1e-9).unwrap();
            let flat = speed(Vec3::new(-1.0, 0.0, 0.0)).unwrap();
            assert!((flat - 4.0 * k).abs() < 1e-12 * k, "{flat}");
            let risen = speed(Vec3::new(-0.5, 0.3, 0.75f64.sqrt())).unwrap();
            let (tan, sin) = ((1.0f64 / 3.0).sqrt(), 0.75f64.sqrt());
            assert!((risen - 16.0 / 3.0 * k).abs() < 1e-12 * k, "{risen}");
            assert!((risen - 4.0 * tan * 4.0 * k / (2.0 * sin)).abs() < 1e-12 * k);
            assert!(speed(Vec3::new(1.0, 0.0, 0.0)).is_none());
        }
    }

    /// A fold: the rim's tangents at a right angle, as at a box's corner, but
    /// the loop's vector area along the corner plane, as where a rim crosses a box's crease
    /// straight; with the area square to it (the open box's rim), the same tangents make a
    /// corner of 90°. On a face both edges bound (the plane `z = 0`, its partials `x`, `y`), the
    /// same tangents with an area tilted about 10° out of the corner plane (`x + y/2 + z/5`, a
    /// window's corner on a pipe) are measured about the face's normal: a corner of 90°, not a
    /// fold. The fill's ops tests reach every other answer.
    #[test]
    fn a_vector_area_in_the_corner_plane_is_a_fold() {
        let (x, y, z) = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        assert!(matches!(
            rim_turn(x, y, x + y * 0.5, CORNER_BAND_DEG).unwrap(),
            RimTurn::Fold { .. }
        ));
        let tilted = x + y * 0.5 + z * 0.2;
        assert!(matches!(
            rim_turn(x, y, tilted, CORNER_BAND_DEG).unwrap(),
            RimTurn::Fold { .. }
        ));
        assert_eq!(
            rim_turn_on_face(x, y, x, y, tilted, CORNER_BAND_DEG).unwrap(),
            RimTurn::Corner { theta: 90.0 }
        );
        assert_eq!(
            rim_turn(x, y, z, CORNER_BAND_DEG).unwrap(),
            RimTurn::Corner { theta: 90.0 }
        );
    }
}
