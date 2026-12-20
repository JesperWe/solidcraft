//! The turn of an opening's rim at a vertex, and the rim's vector area (T-spline Surface, step 3
//! design §2.3): what Fill's layout classes a rim vertex by.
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
//! # The turn (design §2.3)
//!
//! [`rim_turn`] at a vertex with the incoming and outgoing tangents `t_−`, `t_+` (along the loop)
//! and the loop's `A`:
//! - `φ`, the angle between `−t_−` and `t_+` (the face check's own quantity), in `[0°, 180°]`;
//! - **pinched**: `φ` below the check's [`ANG_TOL_DEG`]: a cusp (convex, a corner whose two
//!   derivatives are parallel) or a slit (reflex): refused by the caller, naming the vertex (D2);
//! - **smooth**: `φ` within [`ANG_TOL_DEG`] of 180°: a straight point, `θ = 180°`. Its convexity
//!   is not read (the corner plane there is rounding's), and nothing is decided by it: both
//!   readings are straight;
//! - **fold**: the corner plane nearly contains `A`, the angle between `A` and that plane below the
//!   fold band [`FOLD_BAND_DEG`] (`|Â · n̂_c| < sin 30° = 1/2`), or `A = 0`: the rim folds over a
//!   crease, and `θ` is the unfolded material angle (§2.3, rule 2), which this query does not
//!   measure: refused by the caller unless the vertex's class is given;
//! - **ordinary**: convex when `A · (t_− × t_+) > 0`, `θ = φ`; reflex otherwise, `θ = 360° − φ`.
//!   A corner when `θ` is below the caller's corner band ([`CORNER_BAND_DEG`] for Fill), else
//!   straight; a straight point whose two region corners `θ/2` would lie within [`ANG_TOL_DEG`] of
//!   180° (`θ > 360° − 2·ANG_TOL_DEG = 359°`) is a slit (§2.3, the r = 2 test).
//!
//! The two bands are the design's named, owner-approved choices (D14); [`ANG_TOL_DEG`] is the face
//! check's.
//!
//! Deviations: no upstream counterpart. The unfolded material angle at a fold is not measured
//! yet (step 3 milestone F1a): a fold is reported, and Fill refuses it unless its class is forced.

use crate::error::{Result, SolidError};
use crate::geom::tol::ANG_TOL_DEG;
use crate::math::Vec3;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::knots::Side;
use crate::query::edge_turn::angle_between_deg;

const OP: &str = "query::rim_turn";

/// Fill's corner band (design §3.1, D14): a rim vertex whose turn is below it is a corner.
pub const CORNER_BAND_DEG: f64 = 135.0;
/// The fold band (design §2.3, D14): a vertex whose corner plane lies within it of the loop's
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
    /// convex, a slit where reflex (refused, D2). `φ` in degrees.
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
    if phi > 180.0 - ANG_TOL_DEG {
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
            if !(half > 0.0) {
                continue;
            }
            for (x, weight) in GAUSS {
                let d = curve.derivs(mid + half * x, Side::Left, 1)?;
                let (Some(&p), Some(&dp)) = (d.first(), d.get(1)) else {
                    return Err(invalid("a curve with no derivative"));
                };
                part = part + p.cross(dp) * (0.5 * weight * half);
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

    /// The square corner, the L's inner corner and a smooth point, against the design's table
    /// (§2.3), a fold by the band, and a slit.
    #[test]
    fn rim_turns_read_corners_reflex_points_folds_and_slits() {
        let (x, y, z) = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        assert_eq!(
            rim_turn(x, y, z, CORNER_BAND_DEG).unwrap(),
            RimTurn::Corner { theta: 90.0 }
        );
        assert_eq!(
            rim_turn(x, -y, z, CORNER_BAND_DEG).unwrap(),
            RimTurn::Straight { theta: 270.0 }
        );
        assert_eq!(
            rim_turn(x, x, z, CORNER_BAND_DEG).unwrap(),
            RimTurn::Straight { theta: 180.0 }
        );
        // A along the corner plane (F11: a rim crossing a crease)
        assert!(matches!(
            rim_turn(x, y, x + y * 0.5, CORNER_BAND_DEG).unwrap(),
            RimTurn::Fold { .. }
        ));
        // a notch at 359.4°: the tangents 0.6° from running back, reflex
        let (s, c) = crate::math::det::sin_cos(0.6_f64.to_radians());
        let back = Vec3::new(-c, -s, 0.0);
        assert!(matches!(
            rim_turn(x, back, z, CORNER_BAND_DEG).unwrap(),
            RimTurn::Slit { .. }
        ));
    }
}
