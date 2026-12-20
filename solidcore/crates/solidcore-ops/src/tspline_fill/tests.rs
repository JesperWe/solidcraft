//! Fill's layout and start on one strong case per layout family (design §3.3, §11): a circle (the
//! O-grid), a teardrop (the corner ring), a lens, a triangle (a fan of 3), a square (one chart), a
//! pentagon (a fan of 5), an L-shaped hole (a reflex split point, D1 A), and a slit, refused. Each
//! rim is the top of an uncapped prism whose profile lies at z = 0, extruded down: the walls are
//! the neighbours, the rim's plane z = 0 a coordinate plane, so the start is planar exactly where
//! the rim's record is (design §4.1, §10), and within the record's own height where it is not. Each case checks the layout's structure against §3.3, the cage's star points, that
//! every kink's first inner point is `e + λ b` with `λ` the mean arc length per knot unit (§4.2),
//! that the start minimises its energy (no free point moves it lower), and, through
//! `attached_sheet_ordered` at G0, that the cage's sides run along the rim (every seam's gap at
//! rounding).

// Test oracles: closed forms and measures of the result, not ops geometry.
#![allow(clippy::disallowed_methods)]

use super::*;
use crate::sweep::{extrude, Curve as Profile, DraftCorner};
use solidcore::math::det;
use solidcore_nurbs::layout::{Family, Point};
use solidcore_nurbs::tspline::start::Role;
use std::f64::consts::PI;

/// The uncapped prism of `profile` (at z = 0) 10 deep below it, and its rim at z = 0 as a closed
/// chain from its lowest vertex.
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
    let top = |v: u32| rec.vertices[v as usize].point[2] == 0.0;
    let on_top: Vec<usize> = (0..rec.edges.len())
        .filter(|&e| rec.edges[e].vertices.iter().all(|&v| top(v)))
        .collect();
    let start = rec.edges[on_top[0]].vertices[0];
    let mut chain = Vec::new();
    let mut at = start;
    while chain.len() < on_top.len() {
        let e = *on_top
            .iter()
            .find(|&&e| !chain.iter().any(|&(c, _)| c == e) && rec.edges[e].vertices.contains(&at))
            .unwrap();
        let [a, b] = rec.edges[e].vertices;
        let runs = a == at;
        chain.push((e, runs));
        at = if runs { b } else { a };
    }
    assert_eq!(at, start, "the rim closes");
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
                    points.iter().for_each(|p| h = h.max(p[2].abs()));
                }
                Curve::RationalSpline { homogeneous, .. } => {
                    homogeneous
                        .iter()
                        .for_each(|p| h = h.max((p[2] / p[3]).abs()));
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

/// The start's promises (module notes of the test file): planar (below), every kink's first inner
/// point `e + λ b` with `|b| = 1` in the plane, and no free point able to lower the energy. Returns
/// the kinks' λ.
///
/// **Planar.** Every step of the start keeps z = 0 exactly when its data has it: the G0 fit and
/// the start's solve work coordinate by coordinate (λ fixed), the bisectors lie in the plane of
/// tangents and vector area that have z = 0 exactly, and the initial cage is a bilinear map of
/// points with z = 0. So a rim whose record lies exactly in z = 0 gives z = 0.0 exactly, which the
/// polygons and the lens do. A rim whose record carries a height of its own (the kernel's circle,
/// its control points rounded where its quarter arcs are built) passes it on linearly: the jets at
/// most that height (hull), the fit's coefficients at most 3 times it (the periodic cubic
/// interpolation at the knots, `(1, 4, 1)/6`, diagonally dominant by 1/3) and the start's points a
/// bounded multiple of those. The bound asked, 100 times the record's height, is that chain with
/// room for the start's solve, whose gain is not derived; it is exact (0) where the record is.
fn assert_start(s: &FillStart) -> Vec<f64> {
    let cage = &s.cage;
    let points = cage.points();
    let rim = rim_height(s);
    let high = points.iter().fold(0.0f64, |h, p| h.max(p.z.abs()));
    assert!(
        high <= 100.0 * rim,
        "the start stands {high} off the rim's plane; the rim's record {rim}"
    );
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
            let ctrl = moved
                .iter()
                .map(|&v| solidcore_nurbs::spline::HPoint::weighted(v, 1.0))
                .collect();
            let other = if cage.chart_count() == 1 {
                TSpline::with_frames(cage.mesh().clone(), cage.degree(), cage.frames(), ctrl)
            } else {
                TSpline::from_charts(cage.degree(), &cage.chart_defs(), cage.joins(), ctrl)
            }
            .unwrap();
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

/// F3 (c = 0): a circle of radius 10 is an O-grid: five charts, four star points of valence 3,
/// one closed run anchored at its vertex by a stop. The 2 spans asked are raised to 3, the ring
/// rule's least for the O-grid (`atlas_layout` notes: a line one square in from the centre is
/// read `n + 2` lines apart across it, and a cubic's knots span 4). Each split point is at a
/// quarter of the rim, its λ a quarter of the circumference over 3 spans, `2π·10/12`.
#[test]
fn a_circle_fills_as_an_o_grid() {
    let (body, chain) = rim_of(&[arc([0.0, 0.0], 10.0, 0.0, 2.0 * PI)]);
    let f = filled_sheet(&rim(&body, &chain)).unwrap();
    let s = &f.start;
    assert_eq!(s.layout().family, Family::OGrid);
    assert_eq!(s.layout().regions.len(), 5);
    assert_eq!(valences(s), [3, 3, 3, 3]);
    assert_eq!(s.sides.len(), 1);
    assert_eq!(s.sides[0].layout.stops.len(), 1, "the anchor");
    assert_eq!(s.plan.spans, 3, "raised to the ring rule's least");
    let lambdas = assert_start(s);
    assert_eq!(lambdas.len(), 4);
    for l in lambdas {
        assert!((l - 2.0 * PI * 10.0 / 12.0).abs() < 1e-6, "λ {l}");
    }
    assert_attaches(&f);
}

/// F14 (c = 1): a teardrop, two lines from a 60° corner tangent to a circle of radius 10, lays out
/// as the corner ring: six charts, X of valence 4, Y, Z, W of 3, one run from the corner round to
/// it, the spans raised to 3. Its charts turn round the centre (the turns of the joins round it add
/// up to the 3 × 90° that its three valence-3 points leave, not a whole turn), which step 2's atlas
/// does not build yet: the fill is refused there by name, when the plan counts the cage's points,
/// before any start (reported).
#[test]
fn a_teardrop_lays_out_as_a_corner_ring_which_the_atlas_refuses() {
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
        matches!(&refused, Error::Declined { words, .. } if words.contains("turn") && words.contains("not yet built")),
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
    .map(
        |(class, turn, length)| solidcore_nurbs::layout::LoopVertex {
            class,
            turn,
            length,
        },
    );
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

/// F1 (c = 3): an equilateral triangle of side 20 is a fan of three kites round a star point of
/// valence 3, each side split at its middle: λ = 10 / 2.
#[test]
fn a_triangle_fills_as_a_fan_of_three() {
    let h = 10.0 * 3f64.sqrt();
    let (body, chain) = rim_of(&polygon(&[[-10.0, 0.0], [10.0, 0.0], [0.0, h]]));
    let f = filled_sheet(&rim(&body, &chain)).unwrap();
    let s = &f.start;
    assert_eq!(s.layout().family, Family::Fan(3));
    assert_eq!(valences(s), [3]);
    assert_eq!(s.sides.len(), 3);
    for l in assert_start(s) {
        assert!((l - 5.0).abs() < 1e-9, "λ {l}");
    }
    assert_attaches(&f);
}

/// c = 4: a square of side 20 is one chart with no star point and no kink.
#[test]
fn a_square_fills_as_one_chart() {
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
    let star: Vec<solidcore_nurbs::layout::LoopVertex> = (0..24)
        .map(|k| solidcore_nurbs::layout::LoopVertex {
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
