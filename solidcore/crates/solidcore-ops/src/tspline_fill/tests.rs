//! Fill on one strong case per layout family (design §3.3, §11): a round hole in a plate (the
//! O-grid), a teardrop (the corner ring, refused), a lens, a triangle (a fan of 3), a square (one
//! chart), a pentagon (a fan of 5), an L-shaped hole (a reflex split point, D1 A), and a slit,
//! refused. Most rims are the top of an uncapped prism whose profile lies at z = 0, extruded down:
//! the walls are the neighbours, the rim's plane z = 0 a coordinate plane, so the start is planar
//! exactly where the rim's record is (design §4.1, §10). Each case checks the layout's structure
//! against §3.3, the cage's star points, that every kink's first inner point is `e + λ b` with `λ`
//! the mean arc length per knot unit (§4.2), that the start minimises its energy (no free point
//! moves it lower), and, through `attached_sheet_ordered` at G0, that the cage's sides run along
//! the rim (every seam's gap at rounding).
//!
//! The result (design §6, milestone F1b) rides on the same cases, one per path: the round hole
//! filled beside its rim (Join off) and refused joined (R9: the lid bounds no space with the
//! plate); the triangle joined onto its tube (the rim split at the fill's breaks, left open below)
//! and the tube then closed by filling its bottom rim (a solid, its volume derived); a lid joined
//! onto a solid's pocket rim (the pocket filled, the volume and history derived); and two openings
//! picked together, refused (R10).

// Every test runs under the app's fix set on its own thread (`test_corpus::rig_fixes`, SolidCraft's
// preset, as the app's kernel runs): what the app runs is what is tested, and a test that sets
// the process's fixes cannot change these.
//
// Test oracles: closed forms and measures of the result, not ops geometry.
#![allow(clippy::disallowed_methods)]

use super::*;
use crate::body::{make_box, make_cylinder};
use crate::boolean::{boolean, BooleanOp};
use crate::eval_curve::ExactCurve;
use crate::history::{Change, FaceOrigin, History};
use crate::sweep::{extrude, Curve as Profile, DraftCorner};
use crate::tspline_sheet::sheet_record;
use solidcore::math::det;
use solidcore_nurbs::layout::{Family, Point};
use solidcore_nurbs::tspline::attach::Side;
use solidcore_nurbs::tspline::start::Role;
use solidcore_record::brep::{Curve, Edge, Loop};
use std::collections::BTreeSet;
use std::f64::consts::PI;

/// The uncapped prism of `profile` (at z = 0) 10 deep below it, and its rim at z = 0 as a closed
/// chain from its lowest edge ([`rim_loop`]). The rim's edges are those whose vertices lie above
/// the prism's middle, z = −5: its top and bottom vertices lie at 0 and −10 to the kernel's
/// rounding, which may leave a top vertex a rounding off z = 0 (an arc's end under the app's
/// fixes), so no vertex is picked by an exact height.
fn rim_of(profile: &[Profile]) -> (Body, Vec<(usize, bool)>) {
    let body = extrude(
        profile,
        [0.0, 0.0, -1.0],
        10.0,
        0.0,
        DraftCorner::Round,
        false,
    )
    .unwrap();
    let rec = body.to_record().unwrap().0;
    let top = |v: u32| rec.vertices[v as usize].point[2] > -5.0;
    let on_top: Vec<usize> = (0..rec.edges.len())
        .filter(|&e| rec.edges[e].vertices.iter().all(|&v| top(v)))
        .collect();
    let chain = rim_loop(&rec, &on_top).unwrap();
    (body, chain)
}

/// The closed polygon through `points` (at z = 0) as lines.
fn polygon(points: &[[f64; 2]]) -> Vec<Profile> {
    let k = points.len();
    (0..k)
        .map(|i| {
            let [x0, y0] = points[i];
            let [x1, y1] = points[(i + 1) % k];
            Profile::Line {
                start: [x0, y0, 0.0],
                end: [x1, y1, 0.0],
            }
        })
        .collect()
}

/// An arc about `centre` (at z = 0) of radius `r` from angle `a` to `b`, anticlockwise.
fn arc(centre: [f64; 2], r: f64, a: f64, b: f64) -> Profile {
    Profile::Arc {
        center: [centre[0], centre[1], 0.0],
        axis: [0.0, 0.0, 1.0],
        reference: [1.0, 0.0, 0.0],
        radius: r,
        start: a,
        end: b,
    }
}

fn rim<'a>(body: &'a Body, chain: &[(usize, bool)]) -> FillRim<'a> {
    FillRim {
        body,
        chain: chain.to_vec(),
        order: 0,
        orders: Vec::new(),
        pins: Vec::new(),
        classes: Vec::new(),
        spans: 2,
        degree: 3,
    }
}

/// The largest height off z = 0 of the rim's record: its edges' control points (a rational
/// curve's projected), a circle's frame. A curve lies in the hull of its control points, positive
/// weights, so the rim's points at the stations are no higher.
fn rim_height(s: &FillStart) -> f64 {
    let mut h = 0.0f64;
    for side in &s.sides {
        for &(e, _) in &side.chain {
            let edge = &s.record.edges[e];
            match edge.parameters() {
                Curve::Spline { points, .. } => {
                    for p in points {
                        h = h.max(p[2].abs());
                    }
                }
                Curve::RationalSpline { homogeneous, .. } => {
                    for p in homogeneous {
                        h = h.max((p[2] / p[3]).abs());
                    }
                }
                Curve::Line { start, end } => h = h.max(start[2].abs()).max(end[2].abs()),
                Curve::Circle { frame, radius } => {
                    h = h.max(
                        frame.origin[2].abs()
                            + radius * (frame.x_axis[2].abs() + frame.y_axis[2].abs()),
                    );
                }
                _ => {}
            }
        }
    }
    h
}

/// `cage` with its points at `points` (weights 1), its T-mesh, frames or charts kept.
fn with_points(cage: &TSpline, points: &[solidcore_record::Vec3]) -> TSpline {
    let ctrl = points
        .iter()
        .map(|&v| solidcore_nurbs::spline::HPoint::weighted(v, 1.0))
        .collect();
    if cage.chart_count() == 1 {
        TSpline::with_frames(cage.mesh().clone(), cage.degree(), cage.frames(), ctrl)
    } else {
        TSpline::from_charts(cage.degree(), &cage.chart_defs(), cage.joins(), ctrl)
    }
    .unwrap()
}

/// The start's promises (module notes of the test file): planar (below), every kink's first inner
/// point `e + λ b` with `|b| = 1` in the plane, and no free point able to lower the energy. Returns
/// the kinks' λ.
///
/// **Planar.** Every step of the start keeps z = 0 exactly when its data has it: the G0 fit and
/// the start's solve work coordinate by coordinate (λ fixed), the bisectors lie in the plane of
/// tangents and vector area that have z = 0 exactly, and the initial cage is a bilinear map of
/// points with z = 0. So a rim whose record lies exactly in z = 0 gives z = 0.0 exactly, which is
/// asserted. A rim whose record carries a height of its own (a circle whose control points are
/// rounded where its quarter arcs are built) passes it on through the start's solve, whose gain
/// is not derived, so no bound is asserted there: the seams' gaps (`assert_attaches`) check that
/// sheet against its rim.
fn assert_start(s: &FillStart) -> Vec<f64> {
    let cage = &s.cage;
    let points = cage.points();
    let rim = rim_height(s);
    if rim == 0.0 {
        let high = points.iter().fold(0.0f64, |h, p| h.max(p.z.abs()));
        assert_eq!(high, 0.0, "the start stands off the rim's plane");
    }
    let mut lambdas = Vec::new();
    for k in &s.plan.kinks {
        let col = cage
            .side_columns(k.chart, k.side)
            .unwrap()
            .into_iter()
            .find(|c| c.along == k.along)
            .unwrap();
        let step = points[col.inner] - points[col.edge];
        let len = (step.x * step.x + step.y * step.y).sqrt();
        assert!(
            (len - k.lambda).abs() <= 1e-12 * k.lambda.max(1.0),
            "kink at {:?}: the inner point is {len} from the edge, λ is {}",
            k.at,
            k.lambda
        );
        lambdas.push(k.lambda);
    }
    // the energy is a minimum: E is quadratic, so it may not drop under ±δ on any free point
    let e0 = cage.start_energy();
    let free: Vec<usize> = (0..points.len())
        .filter(|&p| s.roles[p] == Role::Free)
        .collect();
    assert!(!free.is_empty());
    for &p in free.iter().step_by(free.len().div_ceil(6).max(1)) {
        for d in [-1e-3, 1e-3] {
            let mut moved = points.clone();
            moved[p].x += d;
            for (q, r) in s.roles.iter().enumerate() {
                if let Role::Follows { coef, of, .. } = r {
                    if *of == p {
                        moved[q].x += coef * d;
                    }
                }
            }
            let other = with_points(cage, &moved);
            assert!(
                other.start_energy() >= e0 - 1e-12 * e0.max(1.0),
                "moving free point {p} by {d} lowers the energy from {e0} to {}",
                other.start_energy()
            );
        }
    }
    lambdas
}

/// The sheet attached at G0 on the start: every side meets the rim at rounding.
fn assert_attaches(f: &Filled) {
    for seam in &f.sheet.seams {
        assert!(seam.exact, "{seam:?}");
        assert!(seam.gap < 1e-9, "the side runs off the rim by {}", seam.gap);
    }
}

fn valences(s: &FillStart) -> Vec<usize> {
    let mut v: Vec<usize> = s.cage.star_points().iter().map(|p| p.valence).collect();
    v.sort_unstable();
    v
}

/// F14 (c = 1): a teardrop, two lines from a 60° corner tangent to a circle of radius 10, lays out
/// as the corner ring: six charts, X of valence 4, Y, Z, W of 3, one run from the corner round to
/// it, the spans raised to 3. Its charts turn round the centre (the turns of the joins round it add
/// up to the 3 × 90° that its three valence-3 points leave, not a whole turn), which step 2's atlas
/// does not build yet: the fill is refused once it is laid out, with the owner's tip (add a split
/// point, or make a second corner), and the plan refuses it too, when it counts the cage's points.
#[test]
fn a_teardrop_lays_out_as_a_corner_ring_which_the_atlas_refuses() {
    crate::test_corpus::rig_fixes();
    let corner = [0.0, -20.0];
    let (s30, c30) = det::sin_cos(PI / 6.0);
    let t1 = [10.0 * c30, -10.0 * s30];
    let t2 = [-10.0 * c30, -10.0 * s30];
    let profile = vec![
        Profile::Line {
            start: [corner[0], corner[1], 0.0],
            end: [t1[0], t1[1], 0.0],
        },
        arc([0.0, 0.0], 10.0, -PI / 6.0, 7.0 * PI / 6.0),
        Profile::Line {
            start: [t2[0], t2[1], 0.0],
            end: [corner[0], corner[1], 0.0],
        },
    ];
    let (body, chain) = rim_of(&profile);
    let refused = fill_start(&rim(&body, &chain)).unwrap_err();
    assert!(
        matches!(&refused, Error::Declined { words, .. } if words.contains("turn")
            && words.contains("not yet built")
            && words.contains("add a split point on the rim, or make a second corner")),
        "{refused:?}"
    );
    // the layout and the plan, which come before the atlas: the teardrop's numbers (one corner of
    // 60°, two smooth joints; the arc of 240° between the two lines of 10√3)
    let line = 10.0 * 3f64.sqrt();
    let vertices = [
        (Class::Corner, 60.0, line),
        (Class::Straight, 180.0, 10.0 * 4.0 * PI / 3.0),
        (Class::Straight, 180.0, line),
    ]
    .map(|(class, turn, length)| LoopVertex {
        class,
        turn,
        length,
    });
    let layout = quad_layout(&vertices, 8, &mut |_| Ok(Lands::Inside)).unwrap();
    assert_eq!(layout.family, Family::CornerRing);
    let mut inner = layout.inner.clone();
    inner.sort_unstable();
    assert_eq!(inner, [3, 3, 3, 4]);
    assert_eq!(layout.runs.len(), 1);
    // the plan counts the cage's points on its charts and joins, which is where step 2's atlas
    // refuses the ring whose charts turn
    let refused = fill_plan(layout, 2, 3).unwrap_err();
    assert!(
        matches!(&refused, SplineError::Unsupported(m) if m.contains("turn") && m.contains("not yet built")),
        "{refused:?}"
    );
}

/// F14 (c = 2): a lens of two arcs of radius 10 about (∓6, 0), meeting at (0, ±8) at 106°: four
/// charts, two star points of valence 3, two runs each split at thirds.
#[test]
fn a_lens_fills_with_two_star_points() {
    crate::test_corpus::rig_fixes();
    let a = det::atan2(8.0, 6.0);
    let (body, chain) = rim_of(&[
        arc([-6.0, 0.0], 10.0, -a, a),
        arc([6.0, 0.0], 10.0, PI - a, PI + a),
    ]);
    let f = filled_sheet(&rim(&body, &chain)).unwrap();
    let s = &f.start;
    assert_eq!(s.layout().family, Family::Lens);
    assert_eq!(s.layout().regions.len(), 4);
    assert_eq!(valences(s), [3, 3]);
    assert_eq!(s.sides.len(), 2);
    assert_eq!(assert_start(s).len(), 4);
    assert_attaches(&f);
}

/// c = 4: a square of side 20 is one chart with no star point and no kink.
#[test]
fn a_square_fills_as_one_chart() {
    crate::test_corpus::rig_fixes();
    let (body, chain) = rim_of(&polygon(&[
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 20.0],
        [0.0, 20.0],
    ]));
    let f = filled_sheet(&rim(&body, &chain)).unwrap();
    let s = &f.start;
    assert_eq!(s.layout().family, Family::OneChart);
    assert_eq!(s.cage.chart_count(), 1);
    assert_eq!(s.sides.len(), 4);
    assert!(assert_start(s).is_empty());
    assert_attaches(&f);
}

/// F2 (c = 5): a regular pentagon is a fan of five round a star point of valence 5 (the layout
/// numbers its charts as `polygon_cage`). Laid out again with a twelve-pointed star (twelve sharp
/// corners and twelve reflex points between) it is cut in two pieces of 8 corners, each a fan
/// (design §3.3, the cut above 8), its seam's middle a regular point.
#[test]
fn a_pentagon_fills_as_a_fan_of_five_and_a_star_is_cut() {
    crate::test_corpus::rig_fixes();
    let corners: Vec<[f64; 2]> = (0..5)
        .map(|k| {
            let (s, c) = det::sin_cos(2.0 * PI * f64::from(k) / 5.0);
            [-10.0 * s, 10.0 * c]
        })
        .collect();
    let (body, chain) = rim_of(&polygon(&corners));
    let f = filled_sheet(&rim(&body, &chain)).unwrap();
    let s = &f.start;
    assert_eq!(s.layout().family, Family::Fan(5));
    assert_eq!(valences(s), [5]);
    assert_eq!(assert_start(s).len(), 5);
    assert_attaches(&f);
    // the twelve-pointed star, laid out alone
    let star: Vec<LoopVertex> = (0..24)
        .map(|k| LoopVertex {
            class: if k % 2 == 0 {
                Class::Corner
            } else {
                Class::Straight
            },
            turn: if k % 2 == 0 { 60.0 } else { 270.0 },
            length: 1.0,
        })
        .collect();
    let cut = quad_layout(&star, 8, &mut |_| Ok(Lands::Inside)).unwrap();
    assert_eq!(cut.family, Family::Cut(2));
    let mut inner = cut.inner.clone();
    inner.sort_unstable();
    assert_eq!(inner, [4, 8, 8]);
    assert!(cut.splits.iter().filter(|p| p.vertex.is_some()).count() >= 12);
    assert!(cut.regions.iter().all(|q| q
        .iter()
        .all(|p| !matches!(p, Point::Corner(v) if v % 2 == 1))));
}

/// F6 (D1 A): an L-shaped hole has five corners and one reflex vertex, which is its side's split
/// point: a fan of five. There the bisector is (−1, −1)/√2 into the hole (§5.5), the region corners
/// 135° each, and λ the arc length per knot unit beside it, 10 over 2 spans.
#[test]
fn an_l_shaped_hole_splits_at_its_reflex_vertex() {
    crate::test_corpus::rig_fixes();
    let (body, chain) = rim_of(&polygon(&[
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 10.0],
        [10.0, 10.0],
        [10.0, 20.0],
        [0.0, 20.0],
    ]));
    let f = filled_sheet(&rim(&body, &chain)).unwrap();
    let s = &f.start;
    assert_eq!(s.layout().family, Family::Fan(5));
    assert_eq!(valences(s), [5]);
    let reflex = s
        .plan
        .kinks
        .iter()
        .find(|k| k.vertex.is_some())
        .expect("the reflex vertex is a kink on its vertex");
    assert!((reflex.lambda - 5.0).abs() < 1e-9, "λ {}", reflex.lambda);
    let cage = &s.cage;
    let col = cage
        .side_columns(reflex.chart, reflex.side)
        .unwrap()
        .into_iter()
        .find(|c| c.along == reflex.along)
        .unwrap();
    let points = cage.points();
    let d = points[col.inner] - points[col.edge];
    // into the hole: the rim reaches (10, 10) along −x from (20, 10) and leaves along +y to
    // (10, 20) (or the other way round), and the square the L lacks, x, y > 10, is outside the
    // hole; the interior angle of 270° is bisected by (−1, −1)/√2 (design §5.5's L corner, its
    // `t₋ = x`, `t₊ = −y`, is the same corner turned half round: there `(1, 1)/√2`)
    let r = -(0.5f64.sqrt());
    assert!(
        (d.x / reflex.lambda - r).abs() < 1e-12 && (d.y / reflex.lambda - r).abs() < 1e-12,
        "the bisector at the reflex vertex: {d:?}"
    );
    assert_start(s);
    assert_attaches(&f);
}

/// F8 (D2): a notch at 359.5° (a wall poking into the hole, its two sides 0.5° apart) is a slit,
/// refused naming its tip.
#[test]
fn a_slit_is_refused_naming_its_tip() {
    crate::test_corpus::rig_fixes();
    let (body, chain) = rim_of(&polygon(&[
        [0.0, 0.0],
        [10.0, 0.0],
        [10.0, 10.0],
        [5.04, 10.0],
        [5.0, 1.0],
        [4.96, 10.0],
        [0.0, 10.0],
    ]));
    let refused = fill_start(&rim(&body, &chain)).unwrap_err();
    assert!(
        matches!(&refused, Error::Declined { words, .. } if words.contains("slit") && words.contains("[5.0, 1.0, 0.0]")),
        "{refused:?}"
    );
}

/// The vertices a record face's loops reach.
fn face_vertices(rec: &Brep, f: usize) -> Vec<u32> {
    rec.faces[f]
        .loops
        .iter()
        .flat_map(|l| match l {
            Loop::Edges { edges } => edges
                .iter()
                .flat_map(|u| rec.edges[u.edge as usize].vertices)
                .collect::<Vec<_>>(),
            Loop::Vertex { vertex } => vec![*vertex],
        })
        .collect()
}

/// A joined fill's face history: every face of the target kept, each the one face of one target
/// face (`kept` of them, all of them once), and `generated` faces made by the fill, from nothing.
fn assert_faces(history: &History, kept: usize, generated: usize) {
    let mut from = BTreeSet::new();
    let mut made = 0;
    for f in &history.faces {
        match f.change {
            Change::Generated => {
                assert!(f.origins.is_empty(), "{f:?}");
                made += 1;
            }
            Change::Kept => {
                let [FaceOrigin::Face(i)] = f.origins[..] else {
                    panic!("{f:?}")
                };
                assert!(from.insert(i), "face {i} kept twice");
            }
            other => panic!("{other:?}: {f:?}"),
        }
    }
    assert_eq!(made, generated);
    assert_eq!(from, (0..kept).collect::<BTreeSet<_>>());
}

/// The open edges of a fill's sheet record: its boundary.
fn sheet_boundary(made: &FillBody, tolerance: f64) -> usize {
    sheet_record(&made.filled.sheet.faces, tolerance)
        .unwrap()
        .edges
        .iter()
        .filter(|e| e.uses.len() == 1)
        .count()
}

/// F15 (R9, D3): a lid joined onto a solid's pocket rim fills the pocket. A box 40 × 40 × 20 with
/// a square pocket 20 × 20 × 10 deep from its top (z = 20), volume 32000 − 4000 = 28000; its rim
/// filled at G0 with Join on. The rim is planar at z = 20 exactly, so the lid is too (§10), and the
/// pocket becomes material: a valid closed solid of the whole box's volume, 40 · 40 · 20 = 32000.
/// History (§6.5): the box's six outer faces kept, the pocket's four walls and floor gone (inside
/// the material), the fill's faces generated; every rim piece glued to a fill edge and from its
/// rim edge, the fill's boundary edges and the rim pieces one to one.
///
/// At Tangent (G1, the app's default) the same lid is a closed solid of the same volume: each rim
/// edge's neighbour is the top face (its continuation, horizontal, is nearest the flat start's free
/// row; the walls' runs down), so the lid continues the plane z = 20 tangentially and stays in it:
/// every control point of its faces at z = 20 to rounding (a surface lies in the hull of its
/// control points, positive weights).
///
/// Shaped and edited (design §4.3): at 4 spans, one free point of the start lifted 1 mm and the
/// cage filled on with Join ([`fill_on`]) gives a closed solid whose volume is larger than the
/// box's (the lid's basis functions are not negative, so lifting a point moves no part of the lid
/// down and the part over that point up). Then a square in the cage's middle split and the sides'
/// attach rule applied (as the app does), the start solved on that cage ([`fill_start_on`]): one
/// finite start point per cage point, and `start + (absolute − start)` gives each absolute point
/// back within the two roundings of that sum: with `d = fl(x − s)`, `fl(s + d) − x` is at most
/// `u|x − s| + u(|x| + u|x − s|) ≤ 2u(|x − s| + |x|)`, `u` the unit roundoff.
#[test]
fn a_lid_on_a_pocket_rim_fills_the_pocket_solid() {
    crate::test_corpus::rig_fixes();
    let block = make_box([0.0; 3], [40.0, 40.0, 20.0]).unwrap();
    let tool = make_box([10.0, 10.0, 10.0], [20.0, 20.0, 20.0]).unwrap();
    let body = boolean(block, tool, BooleanOp::Subtract).unwrap().unwrap();
    let before = body.volume(1e-9).unwrap();
    assert!(
        (before - 28000.0).abs() <= 1e-6 * 28000.0,
        "the pocketed box: {before}"
    );
    let rec = body.to_record().unwrap().0;
    let within = |v: u32, z: [f64; 2]| {
        let p = rec.vertices[v as usize].point;
        let inside = |x: f64, [lo, hi]: [f64; 2]| x >= lo - 1e-9 && x <= hi + 1e-9;
        inside(p[0], [10.0, 30.0]) && inside(p[1], [10.0, 30.0]) && inside(p[2], z)
    };
    let picked: Vec<usize> = (0..rec.edges.len())
        .filter(|&e| {
            rec.edges[e]
                .vertices
                .iter()
                .all(|&v| within(v, [20.0, 20.0]))
        })
        .collect();
    assert_eq!(picked.len(), 4, "the pocket's rim");
    let chain = rim_loop(&rec, &picked).unwrap();
    let made = fill(&rim(&body, &chain), true).unwrap();
    assert!(made.join && made.closed);
    made.body.check_solid().unwrap();
    let after = made.body.volume(1e-9).unwrap();
    assert!(
        (after - 32000.0).abs() <= 1e-6 * 32000.0,
        "the filled box: {after}"
    );
    // the faces: the outer six kept, the fill's generated, the pocket's gone
    let pocket: BTreeSet<usize> = (0..rec.faces.len())
        .filter(|&f| {
            face_vertices(&rec, f)
                .iter()
                .all(|&v| within(v, [10.0, 20.0]))
        })
        .collect();
    assert_eq!(pocket.len(), 5, "four walls and a floor");
    let faces = &made.history.faces;
    let generated = faces
        .iter()
        .filter(|f| f.change == Change::Generated)
        .count();
    assert_eq!(generated, made.filled.sheet.faces.len());
    let mut kept = BTreeSet::new();
    for f in faces.iter().filter(|f| f.change != Change::Generated) {
        assert_eq!(f.change, Change::Kept, "{f:?}");
        assert_eq!(f.origins.len(), 1, "{f:?}");
        let FaceOrigin::Face(i) = f.origins[0] else {
            panic!("{f:?}")
        };
        assert!(kept.insert(i), "face {i} kept twice");
    }
    let outer: BTreeSet<usize> = (0..rec.faces.len())
        .filter(|f| !pocket.contains(f))
        .collect();
    assert_eq!(kept, outer);
    // the edges: every rim piece glued, from its rim edge, one per boundary edge of the fill
    let tolerance = body.tolerance().unwrap();
    assert_eq!(made.glued.len(), sheet_boundary(&made, tolerance));
    let glued: BTreeSet<usize> = made.glued.iter().map(|g| g.target).collect();
    assert_eq!(glued, picked.iter().copied().collect());
    for g in &made.glued {
        assert_eq!(made.history.edges[g.edge], [g.target], "{g:?}");
    }
    for (e, list) in &made.pieces {
        assert!(picked.contains(e) && list.len() >= 2, "{e}: {list:?}");
    }
    // Tangent (G1), the app's default: each rim edge's neighbour is the top face, so the lid
    // continues that plane and stays flat
    let tangent = FillRim {
        order: 1,
        ..rim(&body, &chain)
    };
    let smooth = fill(&tangent, true).unwrap();
    assert!(smooth.closed);
    smooth.body.check_solid().unwrap();
    for f in &smooth.filled.sheet.faces {
        for h in f.surface.homogeneous() {
            let z = h.z / h.w;
            assert!(
                (z - 20.0).abs() < 1e-9,
                "a G1 lid's control point at z = {z}"
            );
        }
    }
    let flat = smooth.body.volume(1e-9).unwrap();
    assert!(
        (flat - 32000.0).abs() <= 1e-6 * 32000.0,
        "the G1 lid's box: {flat}"
    );
    // shaped: a free point lifted, filled on with Join
    let shaped = FillRim {
        spans: 4,
        ..rim(&body, &chain)
    };
    let plain = filled_sheet(&shaped).unwrap();
    let free = plain
        .start
        .roles
        .iter()
        .position(|r| *r == Role::Free)
        .unwrap();
    let mut points = plain.cage.points();
    points[free].z += 1.0;
    let lifted = with_points(&plain.cage, &points);
    let bumped = fill_on(&shaped, true, Some(&lifted)).unwrap();
    assert!(bumped.closed);
    bumped.body.check_solid().unwrap();
    let bulged = bumped.body.volume(1e-9).unwrap();
    assert!(
        bulged > 32000.0 * (1.0 + 1e-6),
        "the lifted lid holds {bulged}, the box 32000"
    );
    // edited: a middle square split, the attach rule applied, the start solved on it
    let split = lifted.split_squares(&[[1.5, 1.5]]).unwrap();
    let sides: Vec<(usize, Side, usize)> = plain
        .start
        .sides
        .iter()
        .map(|s| (s.chart, s.side, s.order))
        .collect();
    let (edited, _) = split.attach_rule_report(&sides).unwrap();
    assert!(
        edited.points().len() > lifted.points().len(),
        "the split added points"
    );
    let (start, roles) = fill_start_on(&shaped, &edited).unwrap();
    let (absolute, starts) = (edited.points(), start.points());
    assert_eq!(starts.len(), absolute.len());
    assert_eq!(roles.len(), absolute.len());
    let u = f64::EPSILON / 2.0;
    for (a, s) in absolute.iter().zip(&starts) {
        for (x, y) in [(a.x, s.x), (a.y, s.y), (a.z, s.z)] {
            assert!(y.is_finite(), "a start point {s:?}");
            let back = y + (x - y);
            assert!(
                (back - x).abs() <= 2.0 * u * ((x - y).abs() + x.abs()),
                "{y} + ({x} − {y}) = {back}"
            );
        }
    }
}

/// F3 (c = 0), beside its rim and refused joined: a plate 40 × 40 × 5, its top at z = 0, with a
/// round hole of radius 10 drilled through it. The hole's top rim is an O-grid: five charts, four
/// star points of valence 3, one closed run. The 2 spans asked are raised to 3, the ring rule's
/// least for the O-grid (`atlas_layout` notes: a line one square in from the centre is read `n + 2`
/// lines apart across it, and a cubic's knots span 4). Each split point is at a quarter of the rim,
/// its λ a quarter of the circumference over 3 spans, `2π·10/12`.
///
/// Join off (§6.1): a sheet of its own; the target is not changed (nor split); every face of the
/// sheet is generated, every edge new; its open edges lie on the rim: at eighths of each, the point
/// is on the circle of radius 10 at z = 0 to rounding, the strips' first row being the rim's own
/// record (§6.1, §10). Join on: the hole is open below, so the lid bounds no space with the plate
/// and the stitch glues nothing to the solid's edges: refused, naming the rim's edge, with the tip
/// to set Join off (R9, D3); the target is not changed.
#[test]
fn a_round_hole_fills_as_an_o_grid_beside_its_rim_and_is_refused_joined() {
    crate::test_corpus::rig_fixes();
    let plate = make_box([-20.0, -20.0, -5.0], [40.0, 40.0, 5.0]).unwrap();
    let drill = make_cylinder([0.0, 0.0, -10.0], 10.0, 20.0).unwrap();
    let body = boolean(plate, drill, BooleanOp::Subtract).unwrap().unwrap();
    let rec = body.to_record().unwrap().0;
    let on_rim = |v: u32| {
        let p = rec.vertices[v as usize].point;
        p[2].abs() < 1e-9 && ((p[0] * p[0] + p[1] * p[1]).sqrt() - 10.0).abs() < 1e-9
    };
    let picked: Vec<usize> = (0..rec.edges.len())
        .filter(|&e| rec.edges[e].vertices.iter().all(|&v| on_rim(v)))
        .collect();
    let chain = rim_loop(&rec, &picked).unwrap();
    let made = fill(&rim(&body, &chain), false).unwrap();
    let s = &made.filled.start;
    assert_eq!(s.layout().family, Family::OGrid);
    assert_eq!(s.layout().regions.len(), 5);
    assert_eq!(valences(s), [3, 3, 3, 3]);
    assert_eq!(s.sides.len(), 1);
    assert_eq!(s.plan.spans, 3, "raised to the ring rule's least");
    let lambdas = assert_start(s);
    assert_eq!(lambdas.len(), 4);
    for l in lambdas {
        assert!((l - 2.0 * PI * 10.0 / 12.0).abs() < 1e-6, "λ {l}");
    }
    assert!(!made.join && !made.closed);
    assert!(made.pieces.is_empty() && made.glued.is_empty());
    assert_eq!(
        body.to_record().unwrap().0,
        rec,
        "the target is not changed"
    );
    assert!(made
        .history
        .faces
        .iter()
        .all(|f| f.change == Change::Generated && f.origins.is_empty()));
    assert!(made.history.edges.iter().all(Vec::is_empty));
    assert_attaches(&made.filled);
    let sheet = made.body.to_record().unwrap().0;
    let open: Vec<&Edge> = sheet.edges.iter().filter(|e| e.uses.len() == 1).collect();
    assert!(!open.is_empty());
    for e in open {
        let c = ExactCurve::new(e.parameters()).unwrap();
        for k in 0..=8 {
            let (p, _) = c.at(e.interval, f64::from(k) / 8.0).unwrap();
            let r = (p.x * p.x + p.y * p.y).sqrt();
            assert!(
                (r - 10.0).abs() < 1e-9 && p.z.abs() < 1e-9,
                "the sheet's edge leaves the rim at {p:?}"
            );
        }
    }
    let refused = fill(&rim(&body, &chain), true).unwrap_err();
    assert!(
        matches!(&refused, Error::Declined { words, .. }
            if words.contains("could not be joined to the body") && words.contains("set Join off")),
        "{refused:?}"
    );
    assert_eq!(
        body.to_record().unwrap().0,
        rec,
        "a refused join does not change the target"
    );
}

/// F1 (c = 3), joined onto a sheet and then closed (F35's second case, D16): the tube of an
/// equilateral triangle of side 20 (its walls a sheet, open at both ends). Its top rim is a fan of
/// three kites round a star point of valence 3, each side split at its middle: λ = 10 / 2. Joined:
/// every break of the fill's sides becomes a vertex of the rim, each side's middle among them, so
/// each rim edge is cut, and its pieces and the fill's boundary edges are glued one to one; the
/// three walls are kept, the fill's faces generated; the bottom rim stays open (three open edges,
/// not closed). Its bottom rim filled and joined next closes the tube: a valid solid of volume
/// area × height = (√3/4 · 20²) · 10 = 1000√3, every face of the first result kept and the second
/// fill's generated.
#[test]
fn a_triangle_fills_as_a_fan_of_three_joined_onto_its_tube_and_closes_it() {
    crate::test_corpus::rig_fixes();
    let h = 10.0 * 3f64.sqrt();
    let corners = [[-10.0, 0.0], [10.0, 0.0], [0.0, h]];
    let (body, chain) = rim_of(&polygon(&corners));
    let walls = body.to_record().unwrap().0.faces.len();
    assert_eq!(walls, 3);
    let made = fill(&rim(&body, &chain), true).unwrap();
    let s = &made.filled.start;
    assert_eq!(s.layout().family, Family::Fan(3));
    assert_eq!(valences(s), [3]);
    assert_eq!(s.sides.len(), 3);
    for l in assert_start(s) {
        assert!((l - 5.0).abs() < 1e-9, "λ {l}");
    }
    assert_attaches(&made.filled);
    assert!(made.join && !made.closed);
    assert_faces(&made.history, walls, made.filled.sheet.faces.len());
    let rec = made.body.to_record().unwrap().0;
    for (i, &[x0, y0]) in corners.iter().enumerate() {
        let [x1, y1] = corners[(i + 1) % 3];
        let m = [(x0 + x1) / 2.0, (y0 + y1) / 2.0];
        assert!(
            rec.vertices.iter().any(|v| {
                let [x, y, z] = v.point;
                (x - m[0]).abs() < 1e-9 && (y - m[1]).abs() < 1e-9 && z.abs() < 1e-9
            }),
            "side {i}'s middle {m:?} is a vertex"
        );
    }
    let mut cut: Vec<usize> = made.pieces.iter().map(|(e, _)| *e).collect();
    cut.sort_unstable();
    let mut rim_edges: Vec<usize> = chain.iter().map(|c| c.0).collect();
    rim_edges.sort_unstable();
    assert_eq!(cut, rim_edges, "every rim edge cut");
    let boundary = sheet_boundary(&made, body.tolerance().unwrap());
    let pieces: usize = made.pieces.iter().map(|(_, l)| l.len()).sum();
    assert_eq!(pieces, boundary);
    assert_eq!(made.glued.len(), boundary);
    for (e, list) in &made.pieces {
        assert!(list.len() >= 2, "{e}: {list:?}");
        for &r in list {
            assert_eq!(made.history.edges[r], [*e]);
        }
    }
    assert_eq!(crate::stitch::open_edges(&made.body).unwrap().len(), 3);
    // the bottom rim, at z = −10: its vertices below the middle
    let low = |v: u32| rec.vertices[v as usize].point[2] < -5.0;
    let bottom: Vec<usize> = (0..rec.edges.len())
        .filter(|&e| rec.edges[e].vertices.iter().all(|&v| low(v)))
        .collect();
    let chain = rim_loop(&rec, &bottom).unwrap();
    let shut = fill(&rim(&made.body, &chain), true).unwrap();
    assert!(shut.closed);
    shut.body.check_solid().unwrap();
    let volume = shut.body.volume(1e-9).unwrap();
    let want = 1000.0 * 3f64.sqrt();
    assert!(
        (volume - want).abs() <= 1e-6 * want,
        "volume {volume}, want {want}"
    );
    assert_faces(
        &shut.history,
        rec.faces.len(),
        shut.filled.sheet.faces.len(),
    );
}

/// R10: a tube's top and bottom rims picked together are two separate openings, refused naming a
/// point of each, with the tip to fill each on its own.
#[test]
fn two_openings_picked_together_are_refused() {
    crate::test_corpus::rig_fixes();
    let (body, _) = rim_of(&polygon(&[
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 20.0],
        [0.0, 20.0],
    ]));
    let rec = body.to_record().unwrap().0;
    let level = |v: u32| rec.vertices[v as usize].point[2];
    let flat: Vec<usize> = (0..rec.edges.len())
        .filter(|&e| {
            let [a, b] = rec.edges[e].vertices;
            (level(a) - level(b)).abs() < 5.0
        })
        .collect();
    assert_eq!(flat.len(), 8, "the tube's two rims");
    let refused = rim_loop(&rec, &flat).unwrap_err();
    assert!(
        matches!(&refused, Error::Declined { words, .. }
            if words.contains("2 separate openings")
                && words.contains("fill each on its own")
                && words.contains(", 0.0]")
                && words.contains(", -10.0]")),
        "{refused:?}"
    );
}
