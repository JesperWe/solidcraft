//! The targets of a side: one value at a vertex where the neighbours agree (no residual, no fade
//! reported), a crease faded (G1 outside the fade, G0 at the vertex, the fade reported), `α > 0`
//! whatever the free row, the pieces' curves made one point at a vertex, the jet across a high
//! side, and no lean along the curve at a joint inside a piece. The corners are
//! [`super::super::corner`]'s tests.

use super::*;
use crate::nurbs::srf_attach::field::{plane, Sense};

/// A straight edge from `a` to `b`, cubic.
fn line(a: Vec3, b: Vec3) -> Curve {
    let pts = (0..4)
        .map(|i| {
            let t = f64::from(i) / 3.0;
            CPoint::from_point(a + (b - a) * t)
        })
        .collect();
    Curve::new(pts, 3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]).unwrap()
}

fn piece(field: &CrossField, u: [f64; 2]) -> Piece<'_> {
    Piece {
        field,
        range: [0.0, 1.0],
        reversed: false,
        side_range: u,
    }
}

fn vertex(d: Vec3) -> Vertex {
    Vertex {
        d_free: d,
        fade: 0.25,
        bisect: None,
    }
}

/// The Euclidean cross derivative of a piece at `u`.
fn cross(t: &PieceTargets, u: f64) -> Vec3 {
    euclidean_jet(&t.rows, u).unwrap()[1]
}

/// The two pieces' rows at their shared vertex, and the vertex's end values.
fn at_vertex(side: &SideInput<'_>) -> [EndValues; 2] {
    let rows: Vec<Rows> = side
        .pieces
        .iter()
        .map(|p| Rows::of(p, side.order).unwrap())
        .collect();
    let l = rows[0].end(true).unwrap();
    let r = rows[1].end(false).unwrap();
    let [a, b] = solve_vertex([Some(&l), Some(&r)], &side.vertices[1], side.order, false).unwrap();
    [a.unwrap(), b.unwrap()]
}

fn len4(c: CPoint) -> f64 {
    (c.x * c.x + c.y * c.y + c.z * c.z + c.w * c.w).sqrt()
}

/// Two edges on the plane z = 0 meeting at 120 degrees, the face beside them on their right:
/// both pieces' `T_1` end on one value at the vertex, the residual is rounding, and `T_1` is in
/// the plane and leaves it everywhere.
#[test]
fn a_vertex_inside_one_plane_has_one_value_and_no_residual() {
    let v = Vec3::ZERO;
    let a = line(Vec3::new(-1.0, 0.0, 0.0), v);
    let d = Vec3::new(0.5, 0.75f64.sqrt(), 0.0);
    let b = line(v, d);
    let fa = plane(&a, Vec3::Z, Sense::Reversed, 2).unwrap();
    let fb = plane(&b, Vec3::Z, Sense::Reversed, 2).unwrap();
    let pieces = [piece(&fa, [0.0, 1.0]), piece(&fb, [1.0, 2.0])];
    let free = Vec3::new(-0.2, 1.0, 0.1);
    let vertices = [vertex(free), vertex(free), vertex(free)];
    for order in [1, 2] {
        let side = SideInput {
            pieces: &pieces,
            order,
            vertices: &vertices,
            corners: [false, false],
        };
        let [l, r] = at_vertex(&side);
        let scale = len4(l.c1);
        assert!(len4(l.r1) <= 1e-14 * scale, "{:?}", l.r1);
        assert!(len4(r.r1) <= 1e-14 * scale, "{:?}", r.r1);
        if order == 2 {
            let scale = 1.0 + len4(l.c2);
            assert!(len4(l.r2) <= 1e-13 * scale, "{:?}", l.r2);
            assert!(len4(r.r2) <= 1e-13 * scale, "{:?}", r.r2);
        }
        let made = side_targets(&side, None).unwrap();
        assert!(!made.faded, "G{order}: one plane, no fade");
        let t = made.pieces;
        assert_eq!(t.len(), 2);
        let last = *t[0].rows[1].cpts().last().unwrap();
        let first = *t[1].rows[1].cpts().first().unwrap();
        assert_eq!(last, first);
        for (p, leave) in [(&t[0], Vec3::Y), (&t[1], Vec3::new(-d.y, d.x, 0.0))] {
            for i in 0..=20 {
                let u = p.range[0] + f64::from(i) / 20.0;
                let c = cross(p, u.min(p.range[1]));
                assert!(c.z.abs() <= 1e-14 * c.length(), "u = {u}: {c:?}");
                assert!(c.dot(leave) > 0.0, "u = {u}: {c:?}");
            }
        }
    }
}

/// A chain over a box's corner: the first edge has the top (z = 0) beside it, the second the
/// front (y = 0). `T_1` has one value at the corner, holds G1 exactly outside the fade on each
/// piece, and at the corner only G0: it leaves the front's plane there.
#[test]
fn a_crease_fades_to_g0_at_the_vertex_and_holds_g1_beyond() {
    let v = Vec3::ZERO;
    let a = line(Vec3::new(-1.0, 0.0, 0.0), v);
    let b = line(v, Vec3::new(0.0, 0.0, -1.0));
    // the top lies at y < 0 (on the edge's right), the front at x < 0
    let fa = plane(&a, Vec3::Z, Sense::Reversed, 1).unwrap();
    let fb = plane(&b, Vec3::Y, Sense::Natural, 1).unwrap();
    let probe = |f: &CrossField| {
        let nu = f.n_u.as_ref().unwrap().cpts()[0];
        Vec3::new(nu.x, nu.y, nu.z)
    };
    assert!(probe(&fa).y < 0.0, "{:?}", probe(&fa));
    assert!(probe(&fb).x < 0.0, "{:?}", probe(&fb));
    let pieces = [piece(&fa, [0.0, 1.0]), piece(&fb, [1.0, 2.0])];
    let free = Vec3::new(1.0, 1.0, -0.5);
    let vertices = [vertex(free), vertex(free), vertex(free)];
    let side = SideInput {
        pieces: &pieces,
        order: 1,
        vertices: &vertices,
        corners: [false, false],
    };
    let made = side_targets(&side, None).unwrap();
    assert!(made.faded, "a crease fades");
    let t = made.pieces;
    let last = *t[0].rows[1].cpts().last().unwrap();
    let first = *t[1].rows[1].cpts().first().unwrap();
    assert_eq!(last, first);
    // G1 outside the fade: in the neighbour's plane, leaving it
    for i in 0..=15 {
        let u = 0.75 * f64::from(i) / 15.0;
        let c = cross(&t[0], u);
        assert!(c.z.abs() <= 1e-14 * c.length(), "u = {u}: {c:?}");
        assert!(c.y > 0.0, "u = {u}: {c:?}");
        let u = 1.25 + 0.75 * f64::from(i) / 15.0;
        let c = cross(&t[1], u);
        assert!(c.y.abs() <= 1e-14 * c.length(), "u = {u}: {c:?}");
        assert!(c.x > 0.0, "u = {u}: {c:?}");
    }
    // at the vertex only G0: the common value leaves the front's plane
    let c = cross(&t[1], 1.0);
    assert!(c.y.abs() > 0.1 * c.length(), "{c:?}");
}

/// A free row pointing into the neighbour is reflected, and one along the edge gives the leave
/// direction: either way `α > 0`, and `T_1` leaves everywhere.
#[test]
fn alpha_is_positive_whatever_the_free_row() {
    let a = line(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let fa = plane(&a, Vec3::Z, Sense::Reversed, 1).unwrap();
    let pieces = [piece(&fa, [0.0, 1.0])];
    for (d0, d1) in [
        (Vec3::new(0.3, -1.0, 0.2), Vec3::new(-0.4, -2.0, 0.0)),
        (Vec3::new(1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.5)),
    ] {
        let vertices = [vertex(d0), vertex(d1)];
        let side = SideInput {
            pieces: &pieces,
            order: 1,
            vertices: &vertices,
            corners: [false, false],
        };
        let rows = Rows::of(&pieces[0], 1).unwrap();
        for (k, at_end) in [(0, false), (1, true)] {
            let e = rows.end(at_end).unwrap();
            let ends = if at_end {
                [Some(&e), None]
            } else {
                [None, Some(&e)]
            };
            let vals = solve_vertex(ends, &vertices[k], 1, false).unwrap();
            let x = vals.iter().flatten().next().unwrap();
            assert!(x.alpha > 0.0, "{x:?}");
        }
        let t = side_targets(&side, None).unwrap().pieces;
        for i in 0..=20 {
            let u = f64::from(i) / 20.0;
            let c = cross(&t[0], u);
            assert!(c.y > 0.0, "u = {u}: {c:?}");
        }
    }
}

/// Two pieces whose curves end a little apart: their `T_0` ends become one point, the
/// homogeneous mean, and every other control point stays.
#[test]
fn the_pieces_curves_meet_at_their_mean() {
    let v = Vec3::ZERO;
    let a = line(Vec3::new(-1.0, 0.0, 0.0), v);
    let b = line(Vec3::new(1e-7, 2e-7, 0.0), Vec3::new(1.0, 0.0, 0.0));
    let fa = plane(&a, Vec3::Z, Sense::Reversed, 1).unwrap();
    let fb = plane(&b, Vec3::Z, Sense::Reversed, 1).unwrap();
    let pieces = [piece(&fa, [0.0, 1.0]), piece(&fb, [1.0, 2.0])];
    let vertices = [vertex(Vec3::Y), vertex(Vec3::Y), vertex(Vec3::Y)];
    let side = SideInput {
        pieces: &pieces,
        order: 1,
        vertices: &vertices,
        corners: [false, false],
    };
    let mut t = side_targets(&side, None).unwrap().pieces;
    let before: Vec<Vec<CPoint>> = t.iter().map(|p| p.rows[0].cpts().to_vec()).collect();
    meet_at_vertices(&mut t).unwrap();
    let last = *t[0].rows[0].cpts().last().unwrap();
    let first = *t[1].rows[0].cpts().first().unwrap();
    assert_eq!(last, first);
    assert_eq!(last, CPoint::new(0.5e-7, 1e-7, 0.0, 1.0));
    let n0 = before[0].len();
    assert_eq!(t[0].rows[0].cpts()[..n0 - 1], before[0][..n0 - 1]);
    assert_eq!(t[1].rows[0].cpts()[1..], before[1][1..]);
}

/// The jet across a high side turns its first derivative round and keeps the rest.
#[test]
fn the_jet_across_a_high_side_turns_the_first_derivative() {
    let a = line(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let fa = plane(&a, Vec3::Z, Sense::Reversed, 2).unwrap();
    let pieces = [piece(&fa, [0.0, 1.0])];
    let vertices = [vertex(Vec3::Y), vertex(Vec3::Y)];
    let side = SideInput {
        pieces: &pieces,
        order: 2,
        vertices: &vertices,
        corners: [false, false],
    };
    let t = side_targets(&side, None).unwrap().pieces;
    let [s, sv, svv] = euclidean_jet(&t[0].rows, 0.5).unwrap();
    let low = jet_across(&t[0].rows, 0.5, false).unwrap();
    let high = jet_across(&t[0].rows, 0.5, true).unwrap();
    assert_eq!(low, [s.to_array(), sv.to_array(), svv.to_array()]);
    assert_eq!(high, [s.to_array(), (-sv).to_array(), svv.to_array()]);
}

/// A C1 chain of two cubic Béziers (a joint of multiplicity 3 at s = 1) on the plane z = 0, the
/// free row leaning along it: at the joint, a stretch cut, `T_1` has no component along the
/// curve (`β = 0`) and nothing is faded; at the free start the lean stays.
#[test]
fn a_joint_inside_a_piece_has_no_lean() {
    let pts = [
        [0.0, 0.0],
        [1.0, 0.0],
        [2.0, 0.5],
        [3.0, 1.0],
        [4.0, 1.5],
        [5.0, 1.5],
        [6.0, 1.0],
    ]
    .iter()
    .map(|&[x, y]| CPoint::from_point(Vec3::new(x, y, 0.0)))
    .collect();
    let e = Curve::new(
        pts,
        3,
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0],
    )
    .unwrap();
    let f = plane(&e, Vec3::Z, Sense::Natural, 2).unwrap();
    let pieces = [Piece {
        field: &f,
        range: [0.0, 2.0],
        reversed: false,
        side_range: [0.0, 1.0],
    }];
    let lean = Vec3::new(1.0, 1.0, 0.0);
    let vertices = [vertex(lean), vertex(lean)];
    for order in [1, 2] {
        let side = SideInput {
            pieces: &pieces,
            order,
            vertices: &vertices,
            corners: [false, false],
        };
        let made = side_targets(&side, None).unwrap();
        assert!(!made.faded, "G{order}: one plane along a smooth curve");
        let t = &made.pieces[0];
        // the curve's tangent at the joint, (1, 0.5), and at the start, (1, 0)
        let along = Vec3::new(1.0, 0.5, 0.0) / 1.25f64.sqrt();
        let c = cross(t, 0.5);
        assert!(c.dot(along).abs() <= 1e-12 * c.length(), "G{order}: {c:?}");
        let c0 = cross(t, 0.0);
        assert!(
            c0.x.abs() > 0.1 * c0.length(),
            "G{order}: the lean at the start {c0:?}"
        );
    }
}
