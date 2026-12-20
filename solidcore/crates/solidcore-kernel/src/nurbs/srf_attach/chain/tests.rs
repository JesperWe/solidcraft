//! A chain as a side reads it: a circle's and an ellipse's exact splines lie on them at the
//! angle `conic_angle` gives, with its derivative, on the record's interval; the side's
//! orientation by the smaller sum of distances; the split points by arc length.

use super::*;
use crate::nurbs::knots::Side;

/// The Euclidean point of `c` at `s`.
fn point(c: &Curve, s: f64) -> Vec3 {
    let (_, hi) = c.param_bounds();
    let side = if s >= hi { Side::Right } else { Side::Left };
    let p = c.eval_pt(s, side).unwrap();
    Vec3::new(p.x, p.y, p.z) / p.w
}

#[test]
fn a_conics_spline_lies_on_it_at_the_angle_given() {
    let origin = Vec3::new(1.0, -2.0, 3.0);
    let (x, y) = (Vec3::new(0.6, 0.8, 0.0), Vec3::new(-0.8, 0.6, 0.0));
    for (radii, interval, arcs) in [
        ([5.0, 5.0], [0.3, 3.3], 2),
        ([7.0, 2.0], [-1.0, 4.0], 4),
        ([3.0, 3.0], [0.0, std::f64::consts::TAU], 4),
        ([4.0, 1.0], [2.0, 2.5], 1),
    ] {
        let c = conic_nurbs(origin, x, y, radii, interval).unwrap();
        assert_eq!(c.degree(), 2);
        assert_eq!(c.param_bounds(), (interval[0], interval[1]));
        assert_eq!(c.cpts().len(), 2 * arcs + 1, "{interval:?}");
        assert!(c.cpts().iter().all(|p| p.w > 0.0));
        let on = |t: f64| {
            let (s, co) = det::sin_cos(t);
            origin + x * (radii[0] * co) + y * (radii[1] * s)
        };
        let [a, b] = interval;
        for i in 0..=40 {
            let s = a + (b - a) * f64::from(i) / 40.0;
            let [t, dt, _] = conic_angle(&c, s).unwrap();
            assert!(t >= a && t <= b);
            let p = point(&c, s);
            assert!(
                (p - on(t)).length() <= 1e-12 * radii[0],
                "s = {s}: {p:?} {:?}",
                on(t)
            );
            // the angle's derivative, against a central difference
            if i > 0 && i < 40 {
                let h = 1e-6;
                let fd = (conic_angle(&c, s + h).unwrap()[0] - conic_angle(&c, s - h).unwrap()[0])
                    / (2.0 * h);
                assert!((fd - dt).abs() <= 1e-6 * dt.abs(), "s = {s}: {fd} {dt}");
            }
        }
        assert_eq!(conic_angle(&c, a).unwrap()[0], a);
        assert_eq!(conic_angle(&c, b).unwrap()[0], b);
    }
    assert!(conic_nurbs(origin, x, y, [1.0, 1.0], [0.0, 30.0]).is_err());
    assert!(conic_nurbs(origin, x, y, [0.0, 1.0], [0.0, 1.0]).is_err());
}

#[test]
fn a_side_runs_with_the_chain_whose_ends_are_nearer() {
    let side = [Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)];
    let near = [Vec3::new(0.0, -1.0, 0.0), Vec3::new(9.0, 0.0, 0.0)];
    assert!(runs_with_chain(side, near));
    assert!(!runs_with_chain(side, [near[1], near[0]]));
}

#[test]
fn the_vertices_fall_on_the_side_by_arc_length() {
    let line = |a: Vec3, b: Vec3| {
        Curve::new(
            vec![CPoint::from_point(a), CPoint::from_point(b)],
            1,
            vec![0.0, 0.0, 1.0, 1.0],
        )
        .unwrap()
    };
    let a = line(Vec3::ZERO, Vec3::new(0.0, 2.0, 0.0));
    let b = line(Vec3::new(0.0, 2.0, 0.0), Vec3::new(10.0, 2.0, 0.0));
    let at = split_points(&[&a, &b], [0.0, 4.0]).unwrap();
    assert_eq!(at.len(), 3);
    assert_eq!((at[0], at[2]), (0.0, 4.0));
    assert!((at[1] - 4.0 / 6.0).abs() <= 1e-9, "{at:?}");
    assert!(split_points(&[], [0.0, 1.0]).is_err());
}
