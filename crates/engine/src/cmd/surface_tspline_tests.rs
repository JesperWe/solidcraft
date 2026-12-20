//! `surface.tspline` and its edits (#446): a flat grid is its rectangle; a moved control point
//! lifts the sheet by its blending function's value; refining keeps the sheet; hostile edits are
//! refused and leave the design as it was.

use serde_json::Value;
use solidcraft_derive::json;

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

fn f(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

/// A 4 × 4 bicubic grid over 120 × 120 mm with its corner at the origin, and its feature's name.
fn grid(s: &mut Session) -> String {
    let r = run(s, "surface.tspline", json!({"size": [120, 120], "spans": [4, 4], "centred": false}));
    r["name"].as_str().unwrap_or_default().to_string()
}

#[test]
fn a_new_grid_is_its_flat_rectangle() {
    let mut s = Session::default();
    let r = run(&mut s, "surface.tspline", json!({"size": [100, 60], "spans": [4, 3]}));
    let body = r["created_bodies"][0].as_str().unwrap().to_string();
    let faces = run(&mut s, "model.faces", json!({"body": body}));
    assert_eq!(faces["faces"].as_array().map(Vec::len), Some(1), "a grid without T-junctions is one face: {faces}");
    let m = run(&mut s, "inspect.measure", json!({}));
    assert!((f(&m["total"]["area_mm2"]) - 6000.0).abs() < 1e-6, "{m}");
    // Centred on the XY origin.
    let (lo, hi) = (&m["bodies"][0]["bbox"]["min"], &m["bodies"][0]["bbox"]["max"]);
    for (got, want) in [(f(&lo[0]), -50.0), (f(&lo[1]), -30.0), (f(&hi[0]), 50.0), (f(&hi[1]), 30.0), (f(&lo[2]), 0.0), (f(&hi[2]), 0.0)] {
        assert!((got - want).abs() < 1e-9, "{m}");
    }
}

/// The middle control point of a 4 × 4 bicubic grid (number 24 of 7 × 7) sits at the grid's middle,
/// (60, 60). Its blending function is the uniform cubic B-spline on knots 0…4 each way, which is 2/3
/// at its middle, so lifting the point by 9 mm lifts the sheet's middle by 9 · (2/3)² = 4 mm, its
/// highest point.
#[test]
fn moving_the_middle_point_lifts_the_sheet_by_its_blending_value() {
    let mut s = Session::default();
    let name = grid(&mut s);
    let r = run(&mut s, "surface.tspline.move_points", json!({"feature": name, "points": [[60, 60, 0]], "by": [0, 0, 9]}));
    assert_eq!(r["points"], json!(49), "{r}");
    let m = run(&mut s, "inspect.measure", json!({}));
    let top = f(&m["bodies"][0]["bbox"]["max"][2]);
    assert!((top - 4.0).abs() < 1e-3, "the sheet's highest point is {top}, not 4: {m}");
    // `to` puts a point where it is asked to go: the same lift.
    run(&mut s, "edit.undo", json!({}));
    run(&mut s, "surface.tspline.move_points", json!({"feature": name, "points": [[60, 60, 0]], "to": [[60, 60, 9]]}));
    let m = run(&mut s, "inspect.measure", json!({}));
    assert!((f(&m["bodies"][0]["bbox"]["max"][2]) - 4.0).abs() < 1e-3, "{m}");
    // Undo puts the flat sheet back.
    run(&mut s, "edit.undo", json!({}));
    let m = run(&mut s, "inspect.measure", json!({}));
    assert!(f(&m["bodies"][0]["bbox"]["max"][2]).abs() < 1e-9, "{m}");
}

/// Splitting a square of the flat 120 × 120 sheet adds 5 points (its middle and one on each side)
/// and keeps the sheet flat and one face, its area within 1 % of 14400 mm² (its outline moves a
/// little near the split). Merging its four quarters gives the sheet back exactly; merging two
/// squares that make no rectangle is refused.
#[test]
fn a_split_and_a_merge_keep_a_flat_sheet_one_face() {
    let mut s = Session::default();
    let name = grid(&mut s);
    let r = run(&mut s, "surface.tspline.split", json!({"feature": name, "squares": [[1.5, 1.5]]}));
    assert_eq!(r["points"], json!(49 + 5), "{r}");
    let m = run(&mut s, "inspect.measure", json!({}));
    assert!((f(&m["total"]["area_mm2"]) - 14400.0).abs() < 144.0, "{m}");
    assert_eq!(m["bodies"][0]["faces"], json!(1), "the sheet is one face: {m}");
    assert!(f(&m["bodies"][0]["bbox"]["max"][2]).abs() < 1e-9, "{m}");
    let r = run(&mut s, "surface.tspline.merge", json!({"feature": name, "squares": [[1.25, 1.25], [1.75, 1.25], [1.25, 1.75], [1.75, 1.75]]}));
    assert_eq!(r["points"], json!(49), "{r}");
    let m = run(&mut s, "inspect.measure", json!({}));
    assert!((f(&m["total"]["area_mm2"]) - 14400.0).abs() < 1e-6, "{m}");
    assert!(s.execute("surface.tspline.merge", &json!({"feature": name, "squares": [[0.5, 0.5], [2.5, 2.5]]})).is_err());
}

/// `cut` on the 4 × 4 bicubic sheet (grid lines −1…5 each way, 49 points): squares (0, 1) and
/// (1, 1) make a row along s. Lengthwise, one row of lines at t = 1.5 from s = 0 to 2: 3 points on
/// the cage and one hidden in the frame band at s = −1, 7 lines along s by 8 along t. Crosswise,
/// columns at s = 0.5 and 1.5 from t = 1 to 2: 4 points, 9 by 7. `both` is the split in four (5
/// points). A 2 × 2 block makes no one row, refused with the tip, and an unknown cut is refused;
/// neither changes the design. With side t0 attached, merging the two middle squares (1, 1) and
/// (2, 1), whose line at s = 2 runs on through the side's band and which the side's rule would put
/// back, is refused with the kernel's tip in the reply, not kept as a change that changes nothing.
#[test]
fn a_split_in_two_follows_its_row_and_a_merge_the_rule_undoes_is_refused() {
    let mut s = Session::default();
    block_then_sheet(&mut s, 3);
    for (cut, points, lines) in [("lengthwise", 49 + 4, [7, 8]), ("crosswise", 49 + 4, [9, 7]), ("both", 49 + 5, [8, 8])] {
        let squares = if cut == "both" { json!([[1.5, 1.5]]) } else { json!([[0.5, 1.5], [1.5, 1.5]]) };
        let r = run(&mut s, "surface.tspline.split", json!({"feature": "Sheet", "squares": squares, "cut": cut}));
        assert_eq!((&r["points"], &r["lines"]), (&json!(points), &json!(lines)), "{cut}: {r}");
        run(&mut s, "edit.undo", json!({}));
    }
    let before = s.doc.clone();
    let block = json!({"feature": "Sheet", "squares": [[0.5, 0.5], [1.5, 0.5], [0.5, 1.5], [1.5, 1.5]], "cut": "lengthwise"});
    let error = s.execute("surface.tspline.split", &block).map_or_else(|e| e.to_string(), |r| format!("split: {r}"));
    assert!(error.contains("no one row") && error.contains("Tip: select one row"), "{error}");
    assert!(s.execute("surface.tspline.split", &json!({"feature": "Sheet", "squares": [[1.5, 1.5]], "cut": "diagonal"})).is_err());
    assert_eq!(s.doc, before, "a refused split changes nothing");

    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "edges": [[60, 0, 20]], "order": "g0"}));
    let before = s.doc.clone();
    let middle = json!({"feature": "Sheet", "squares": [[1.5, 1.5], [2.5, 1.5]]});
    let error = s.execute("surface.tspline.merge", &middle).map_or_else(|e| e.to_string(), |r| format!("merged: {r}"));
    assert!(error.contains("can't be merged on their own") && error.contains("Tip:"), "{error}");
    assert_eq!(s.doc, before, "a refused merge changes nothing");
}

/// The net of a 4 × 4 bicubic grid: 7 × 7 control points, of which the cage shows 5 × 5 (the ring
/// round it is the hidden frame), 5 rows and 5 columns of 4 lines each, and 16 squares of 4 corners. Square (1, 2) is named by its middle, (1.5, 2.5), where the flat sheet's point
/// is (30 · 1.5, 30 · 2.5, 0) = (45, 75, 0).
#[test]
fn the_net_lists_points_lines_and_squares_in_the_world() {
    let mut s = Session::default();
    let name = grid(&mut s);
    let n = run(&mut s, "surface.tspline.net", json!({"feature": name}));
    assert_eq!(n["points"].as_array().map(Vec::len), Some(49), "{n}");
    assert_eq!(n["frame"].as_array().map(Vec::len), Some(49 - 25), "{n}");
    assert_eq!(n["lines"].as_array().map(Vec::len), Some(40), "{n}");
    let squares = n["squares"].as_array().cloned().unwrap_or_default();
    assert_eq!(squares.len(), 16);
    let sq = squares.iter().find(|q| q["at"] == json!([1.5, 2.5])).expect("square (1, 2)");
    assert_eq!(sq["outline"].as_array().map(Vec::len), Some(4), "{sq}");
    assert!((f(&sq["point"][0]) - 45.0).abs() < 1e-9 && (f(&sq["point"][1]) - 75.0).abs() < 1e-9 && f(&sq["point"][2]).abs() < 1e-9, "{sq}");
}

/// A cubic cage over grid lines −1…7 along s and −1…5 along t (unit knots), its points
/// `(10 s, 10 t, 0)`, cut along the full column s = 3 into two charts joined there (T-spline
/// Surface step 2, case S2): chart 1's rows are carried from chart 0 (`null` but its first), and
/// the 7 points on the join are listed once, chart 0's first: 35 + 28 = 63 points, chart 0's
/// domain s 0…3 and chart 1's 3…6, t 0…4 in both.
fn two_charts() -> solidcraft_doc::tspline_surface::Definition {
    use solidcraft_doc::tspline_surface::{Chart, Definition, Join, Run, Side};
    let lines = |a: i32, b: i32| (a..=b).map(f64::from).collect::<Vec<_>>();
    let tensor = |ns: usize, nt: usize| {
        let columns = (0..ns).map(|i| Run::Column([i, 0, nt - 1]));
        columns.chain((0..nt).map(|j| Run::Row([j, 0, ns - 1]))).collect::<Vec<_>>()
    };
    let (rows, left, right) = (lines(-1, 5), lines(-1, 3), lines(4, 7));
    let at = |s: f64, t: f64| solidcraft_kernel::api::Vec3::new(10.0 * s, 10.0 * t, 0.0);
    let points: Vec<_> = rows
        .iter()
        .flat_map(|&t| left.iter().map(move |&s| at(s, t)))
        .chain(rows.iter().flat_map(|&t| right.iter().map(move |&s| at(s, t))))
        .collect();
    Definition {
        placement: solidcraft_doc::forms::Placement::default(),
        degree: [3, 3],
        s: left,
        t: rows,
        runs: tensor(5, 7),
        charts: vec![Chart {
            s: lines(3, 7).into_iter().map(Some).collect(),
            t: std::iter::once(Some(-1.0)).chain(std::iter::repeat_n(None, 6)).collect(),
            runs: tensor(5, 7),
        }],
        joins: vec![Join { a: (0, Side::S1), b: (1, Side::S0) }],
        weights: vec![1.0; points.len()],
        points,
    }
}

/// The saved definition of the T-spline Surface named `name`.
fn saved_definition(s: &Session, name: &str) -> Option<solidcraft_doc::tspline_surface::Definition> {
    match s.doc.features.iter().find(|f| f.name == name).map(|f| &f.kind) {
        Some(solidcraft_doc::FeatureKind::SurfaceTspline { definition, .. }) => Some((**definition).clone()),
        _ => None,
    }
}

/// A cage of two charts: the net names each square's chart (and no star point), a square is split
/// in its own chart as `{chart, at}` and in chart 0 as a plain `[s, t]`, and merging the quarters
/// back gives the saved cage back. A chart the cage lacks, squares of two charts in one merge and
/// sides that are not attached, or are no sides of the sheet, are refused and change nothing. A
/// side is named by its run: chart 1's `t0` runs on from chart 0's through the join, so it is
/// chart 0's `t0`, and chart 0's `s1` is the join itself.
#[test]
fn squares_are_split_and_merged_in_their_chart() {
    let mut s = Session::default();
    let name = grid(&mut s);
    let set = serde_json::to_value(two_charts()).unwrap_or_default();
    run(&mut s, "timeline.edit", json!({"feature": name, "set": {"definition": set}}));
    let cut = saved_definition(&s, &name);
    assert_eq!(cut, Some(two_charts()), "timeline.edit sets the charts");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": name}));
    let squares = n["squares"].as_array().cloned().unwrap_or_default();
    assert_eq!(squares.len(), 6 * 4, "6 × 4 squares in all: {n}");
    assert_eq!(squares.iter().filter(|q| q["chart"] == json!(1)).count(), 3 * 4, "half in chart 1: {n}");
    assert!(squares.iter().all(|q| q["star"].is_null()), "no star point: {n}");

    let r = run(&mut s, "surface.tspline.split", json!({"feature": name, "squares": [{"chart": 1, "at": [4.5, 1.5]}, [1.5, 1.5]]}));
    assert_eq!(r["points"], json!(63 + 5 + 5), "a cross in a square of each chart: {r}");
    let quarters =
        |chart: u64, s: f64| [[0.25, 0.25], [0.75, 0.25], [0.25, 0.75], [0.75, 0.75]].map(|[a, b]| json!({"chart": chart, "at": [s + a, 1.0 + b]}));
    run(&mut s, "surface.tspline.merge", json!({"feature": name, "squares": quarters(1, 4.0)}));
    let plain = [[1.25, 1.25], [1.75, 1.25], [1.25, 1.75], [1.75, 1.75]];
    let r = run(&mut s, "surface.tspline.merge", json!({"feature": name, "squares": plain}));
    assert_eq!(r["points"], json!(63), "{r}");
    assert_eq!(saved_definition(&s, &name), cut, "the merges give the cage back");

    let before = s.doc.clone();
    for (id, p) in [
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": 2, "at": [4.5, 1.5]}]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": u64::MAX, "at": [4.5, 1.5]}]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": -1, "at": [4.5, 1.5]}]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": 1.5, "at": [4.5, 1.5]}]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": 1, "at": [4.5, 1.5], "side": "s0"}]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": 1}]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [{"chart": 1, "at": [1.5, 1.5]}]})),
        ("surface.tspline.merge", json!({"feature": name, "squares": [{"chart": 0, "at": [2.5, 1.5]}, {"chart": 1, "at": [3.5, 1.5]}]})),
        ("surface.tspline.attach", json!({"feature": name, "side": "s1", "chart": 1, "edges": [[0, 0, 0]], "order": "g0"})),
        ("surface.tspline.attach", json!({"feature": name, "side": "s1", "chart": usize::MAX, "edges": [[0, 0, 0]], "order": "g0"})),
        ("surface.tspline.detach", json!({"feature": name, "side": "s1", "chart": 1})),
        ("surface.tspline.continue", json!({"feature": name, "side": "s1", "chart": 1, "edge": [0, 0, 0], "face": null})),
    ] {
        assert!(s.execute(id, &p).is_err(), "{id} {p} should be refused");
        assert_eq!(s.doc, before, "{id} {p} changed the design");
    }
    let refusal = |s: &mut Session, p: Value| s.execute("surface.tspline.detach", &p).map_or_else(|e| e.to_string(), |r| format!("ran: {r}"));
    let own = refusal(&mut s, json!({"feature": name, "side": "s1", "chart": 1}));
    assert!(own.contains("side s1 of chart 1 is not attached"), "{own}");
    let carried = refusal(&mut s, json!({"feature": name, "side": "t0", "chart": 1}));
    assert!(carried.contains("side t0 is not attached"), "chart 1's t0 is chart 0's: {carried}");
    let joined = refusal(&mut s, json!({"feature": name, "side": "s1", "chart": 0}));
    assert!(!joined.contains("ran:") && !joined.contains("not attached"), "the join is no side of the sheet: {joined}");
    assert_eq!(s.doc, before, "the refusals changed the design");
}

/// A pentagon start (`sides: 5`, step 2 design §8.1): five kites of 3 × 3 squares round one star
/// point of valence 5 at the plane's origin (centred by default), flat, its outline the regular
/// pentagon inscribed in the 40 × 30 ellipse with a corner on +y. Its area is that pentagon's,
/// the affine image of the unit circle's: 20 · 15 · (5/2) sin 72°. Its sheet is three faces per
/// kite (two core rectangles and a star face), and the net lists the star point, the squares at
/// it, and two sheet sides per kite of 4 cage points each.
#[test]
fn a_pentagon_start_has_one_star_point() {
    let mut s = Session::default();
    let r = run(&mut s, "surface.tspline", json!({"size": [40, 30], "spans": [3, 3], "sides": 5, "name": "Pentagon"}));
    let body = r["created_bodies"][0].as_str().unwrap_or_default().to_string();
    let faces = run(&mut s, "model.faces", json!({"body": body}));
    assert_eq!(faces["faces"].as_array().map(Vec::len), Some(15), "three faces per kite: {faces}");
    let m = run(&mut s, "inspect.measure", json!({}));
    let area = 20.0 * 15.0 * 2.5 * 72f64.to_radians().sin();
    assert!((f(&m["total"]["area_mm2"]) - area).abs() < 1e-4 * area, "the pentagon's area is {area}: {m}");
    let (lo, hi) = (&m["bodies"][0]["bbox"]["min"], &m["bodies"][0]["bbox"]["max"]);
    assert!(f(&lo[2]).abs() < 1e-9 && f(&hi[2]).abs() < 1e-9, "flat: {m}");

    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(n["stars"].as_array().map(Vec::len), Some(1), "{n}");
    assert_eq!(n["stars"][0]["valence"], json!(5), "{n}");
    let star = n["stars"][0]["point"].clone();
    let at = &n["points"][star.as_u64().unwrap_or(u64::MAX) as usize];
    assert!((0..3).all(|i| f(&at[i]).abs() < 1e-9), "the star point is the plane's origin: {at}");
    let squares = n["squares"].as_array().cloned().unwrap_or_default();
    assert!(squares.iter().any(|q| q["star"] == star), "the squares at it name it: {n}");
    let sides = n["sides"].as_array().cloned().unwrap_or_default();
    assert_eq!(sides.len(), 10, "{n}");
    assert!(sides.iter().all(|q| q["points"].as_array().map(Vec::len) == Some(4) && (q["side"] == "s1" || q["side"] == "t1")), "{n}");

    // A rectangle's net lists its four sides and no star point.
    let name = grid(&mut s);
    let n = run(&mut s, "surface.tspline.net", json!({"feature": name}));
    assert_eq!(n["stars"], json!([]), "{n}");
    assert_eq!(n["sides"].as_array().map(Vec::len), Some(4), "{n}");
}

/// A split of a square at the star point of a pentagon of 4 × 4 kites splits the rings round it,
/// and the reply names the star point, as the net numbers it after the split; one square of the
/// rings merges the ring split back, giving the cage back as it was. A plain split outside the
/// rings says nothing of star points.
#[test]
fn a_split_at_a_star_point_splits_its_rings_and_merges_back() {
    let mut s = Session::default();
    run(&mut s, "surface.tspline", json!({"size": [40, 30], "spans": [4, 4], "sides": 5, "name": "Pentagon"}));
    let before = saved_definition(&s, "Pentagon");
    let r = run(&mut s, "surface.tspline.split", json!({"feature": "Pentagon", "squares": [[0.5, 0.5]]}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(r["round_star"], Value::Array(vec![n["stars"][0]["point"].clone()]), "{r} {n}");
    assert_eq!(n["stars"][0]["valence"], json!(5), "{n}");
    run(&mut s, "surface.tspline.merge", json!({"feature": "Pentagon", "squares": [[0.25, 0.25]]}));
    assert_eq!(saved_definition(&s, "Pentagon"), before, "the merge gives the cage back");

    let r = run(&mut s, "surface.tspline.split", json!({"feature": "Pentagon", "squares": [[3.5, 3.5]]}));
    assert!(r.get("round_star").is_none(), "a split outside the rings: {r}");
}

/// `sides` takes a whole number from 3 to 8: every other value is refused and changes nothing, as
/// are a cubic polygon of one span (its star point would stand 1 square from the side) and an
/// octagon of more points than a cage may have. Four sides is the rectangle, as without `sides`.
#[test]
fn the_sides_of_a_start_are_checked() {
    let mut s = Session::default();
    let before = s.doc.clone();
    for sides in [json!(0), json!(2), json!(9), json!(-1), json!(5.5), json!(1e308), json!(u64::MAX), json!("five"), json!([5]), json!({"n": 5})] {
        let p = json!({"size": [40, 30], "sides": sides});
        assert!(s.execute("surface.tspline", &p).is_err(), "{p} should be refused");
        assert_eq!(s.doc, before, "{p} changed the design");
    }
    for p in [json!({"size": [40, 30], "spans": [1, 1], "sides": 5}), json!({"size": [40, 30], "spans": [64, 64], "sides": 8})] {
        assert!(s.execute("surface.tspline", &p).is_err(), "{p} should be refused");
        assert_eq!(s.doc, before, "{p} changed the design");
    }
    run(&mut s, "surface.tspline", json!({"size": [40, 30], "sides": 4, "name": "Four"}));
    run(&mut s, "surface.tspline", json!({"size": [40, 30], "name": "Plain"}));
    assert!(saved_definition(&s, "Four").is_some());
    assert_eq!(saved_definition(&s, "Four"), saved_definition(&s, "Plain"), "four sides is the rectangle");
}

/// A picked face's plane is in world coordinates. In a component's second occurrence, placed
/// 80 mm along x, a 2 × 2 sheet made on a plane through (85, 5, 10) has its middle cage point
/// there, once: not 80 mm further on, as the occurrence's placement applied a second time would
/// put it. Grid lines −1…3 each way, vertex (i, j) number 5j + i: the middle is vertex 12.
#[test]
fn a_picked_plane_places_the_sheet_once_in_a_moved_occurrence() {
    let mut s = Session::default();
    let part = run(&mut s, "component.create", json!({"name": "Part", "grounded": false}))["component"].as_u64().unwrap_or_default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10}));
    let second = run(&mut s, "occurrence.copy", json!({"component": part, "translate": [80, 0, 0]}))["occurrence"].as_u64().unwrap_or_default();
    run(&mut s, "component.activate", json!({"component": part, "occurrence": second, "path": [second]}));
    run(
        &mut s,
        "surface.tspline",
        json!({"size": [20, 20], "spans": [2, 2], "plane": {"origin": [85, 5, 10], "normal": [0, 0, 1]}, "name": "Sheet"}),
    );
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    let middle = &n["points"][12];
    for (axis, want) in [(0, 85.0), (1, 5.0), (2, 10.0)] {
        assert!((f(&middle[axis]) - want).abs() < 1e-9, "the middle cage point is at {middle}, not (85, 5, 10)");
    }
}

#[test]
fn hostile_edits_are_refused_and_change_nothing() {
    let mut s = Session::default();
    let name = grid(&mut s);
    run(&mut s, "solid.box", json!({"corner": [0, 0, 50], "length": 10, "width": 10, "height": 10}));
    let before = s.doc.clone();
    for (id, p) in [
        ("surface.tspline", json!({"size": [0, 10]})),
        ("surface.tspline", json!({"size": [10, 10], "spans": [0, 4]})),
        ("surface.tspline", json!({"size": [10, 10], "spans": [65, 4]})),
        ("surface.tspline", json!({"size": [10, 10], "degree": 2})),
        ("surface.tspline", json!({"size": [10, 10], "plane": "nowhere"})),
        ("surface.tspline.move_points", json!({"feature": "Box1", "points": [[0, 0, 0]], "by": [0, 0, 1]})),
        ("surface.tspline.move_points", json!({"feature": name, "points": [[0, 0, 0]], "by": [0, 0, 1], "to": [[0, 0, 1]]})),
        ("surface.tspline.move_points", json!({"feature": name, "points": [[0, 0, 0]]})),
        ("surface.tspline.move_points", json!({"feature": name, "points": [[0, 0, 0], [0.1, 0, 0]], "by": [0, 0, 1]})),
        ("surface.tspline.move_points", json!({"feature": name, "points": [[0, 0, 0]], "to": [[0, 0, 1], [0, 0, 2]]})),
        ("surface.tspline.move_points", json!({"feature": name, "points": [[0, 0, 0]], "by": [0, 0, 1e300]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [[1, 1.5]]})),
        ("surface.tspline.split", json!({"feature": name, "squares": [[9, 1.5]]})),
        ("surface.tspline.split", json!({"feature": name, "squares": []})),
        ("surface.tspline.merge", json!({"feature": name, "squares": [[0.5, 0.5]]})),
        ("surface.tspline.attach", json!({"feature": name, "side": "u0", "edges": [[0, 0, 0]], "order": "g0"})),
        ("surface.tspline.attach", json!({"feature": name, "side": "t0", "edges": [], "order": "g0"})),
        ("surface.tspline.attach", json!({"feature": name, "side": "t0", "edges": [[0, 0, 0]], "order": "g9"})),
        ("surface.tspline.attach", json!({"feature": name, "side": "t0", "edges": [[0, 0, 0]], "order": "g0", "body": "Nowhere"})),
        ("surface.tspline.attach", json!({"feature": "Box1", "side": "t0", "edges": [[0, 0, 50]], "order": "g0"})),
        ("surface.tspline.detach", json!({"feature": name, "side": "t0"})),
        ("surface.tspline.continue", json!({"feature": name, "side": "t0", "edge": [0, 0, 0], "face": null})),
    ] {
        assert!(s.execute(id, &p).is_err(), "{id} {p} should be refused");
        assert_eq!(s.doc, before, "{id} {p} changed the design");
    }
}

/// A 120 × 120 × 20 mm block in front of the sheet (y from −120 to 0), made before it, whose top
/// edge along y = 0 runs from (0, 0, 20) to (120, 0, 20); then the 4 × 4 bicubic grid (or a linear
/// one) over 120 × 120 mm with its corner at the origin, named `Sheet`. Its side t0 (t's first grid
/// line) is the grid's edge along y = 0, below the block's top edge. Returns the sheet's body.
fn block_then_sheet(s: &mut Session, degree: u64) -> String {
    run(s, "solid.box", json!({"corner": [0, -120, 0], "length": 120, "width": 120, "height": 20, "body_name": "Block"}));
    let r = run(s, "surface.tspline", json!({"size": [120, 120], "spans": [4, 4], "degree": degree, "centred": false, "name": "Sheet"}));
    r["created_bodies"][0].as_str().unwrap_or_default().to_string()
}

/// Whether `body` has an edge from `a` to `b` (either way round) within `tol`, as the kernel
/// measures its ends.
fn has_edge(s: &mut Session, body: &str, a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let e = run(s, "model.edges", json!({"body": body}));
    let near = |p: &Value, q: [f64; 3]| (0..3).all(|i| (f(&p[i]) - q[i]).abs() < tol);
    e["edges"].as_array().into_iter().flatten().any(|edge| {
        let (start, end) = (&edge["start"], &edge["end"]);
        (near(start, a) && near(end, b)) || (near(start, b) && near(end, a))
    })
}

/// Side t0 attached at G0 to the block's top edge runs along it: the sheet has an edge from
/// (0, 0, 20) to (120, 0, 20), the block's own vertices, and the net lists the attachment and
/// locks points. The block made 30 mm tall, the sheet follows its top edge up to z = 30, and the
/// net shows the cage as fitted there, not as the last edit saved it at z = 20. Detached, the cage
/// keeps the points the sheet shown has, so the edge stays at z = 30, within the fit's closeness,
/// and nothing is locked.
#[test]
fn a_side_attached_at_g0_runs_along_the_edge_and_keeps_its_fit_when_detached() {
    let mut s = Session::default();
    let body = block_then_sheet(&mut s, 3);
    assert!(!has_edge(&mut s, &body, [0.0, 0.0, 20.0], [120.0, 0.0, 20.0], 1e-3), "the flat sheet starts at z = 0");
    let r = run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "edges": [[60, 0, 20]], "order": "g0"}));
    assert_eq!(r["side"], json!({"chart": 0, "side": "t0"}), "a cage of one chart names its side by itself: {r}");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert_eq!(n["attached"], json!([{"chart": 0, "side": "t0", "order": "g0", "to": "edges"}]), "{n}");
    assert!(n["locked"].as_array().is_some_and(|l| l.iter().any(|x| *x == Value::Bool(true))), "{n}");
    assert_eq!(n["flips"], Value::Array(Vec::new()), "a G0 side continues no face: {n}");
    assert!(has_edge(&mut s, &body, [0.0, 0.0, 20.0], [120.0, 0.0, 20.0], 1e-6), "the side runs along the block's top edge");

    // The side keeps its edge by name, one per pick.
    let saved = |s: &Session| match s.doc.features.iter().find(|f| f.name == "Sheet").map(|f| &f.kind) {
        Some(solidcraft_doc::FeatureKind::SurfaceTspline { attached, .. }) => attached.clone(),
        _ => Vec::new(),
    };
    let names = match saved(&s).first().map(|a| a.to.clone()) {
        Some(solidcraft_doc::tspline_surface::AttachTo::Edges { edge_names, .. }) => edge_names,
        _ => Vec::new(),
    };
    assert!(names.len() == 1 && !names[0].is_empty(), "the pick's edge is named: {names:?}");

    // The editor's Cancel puts attachments back with timeline.edit: here a pin onto the block's
    // top face, named as the attach command names it. Attached again with only a new order, the
    // side keeps its body, edges, names and pins.
    let (id, component) = s.doc.features.iter().find(|f| f.name == "Sheet").map(|f| (f.id, f.component)).unwrap_or_default();
    let mut pinned = saved(&s);
    pinned[0].pins = vec![solidcraft_doc::tspline_surface::FacePin {
        edge: solidcraft_doc::Position(solidcraft_kernel::api::Vec3::new(60.0, 0.0, 20.0)),
        edge_name: String::new(),
        face: solidcraft_doc::Position(solidcraft_kernel::api::Vec3::new(60.0, -10.0, 20.0)),
        face_name: String::new(),
    }];
    let st = s.model.state_before(id);
    let pinned = match solidcraft_doc::tspline_surface::named(&s.doc, &st, component, &pinned) {
        Ok(named) => named,
        Err(e) => panic!("the pin is named: {e}"),
    };
    assert!(!pinned[0].pins[0].edge_name.is_empty() && !pinned[0].pins[0].face_name.is_empty(), "{pinned:?}");
    let pinned = serde_json::to_value(pinned).unwrap_or_default();
    run(&mut s, "timeline.edit", json!({"feature": "Sheet", "set": {"attached": pinned}}));
    let before = saved(&s);
    assert_eq!(before.first().map(|a| a.pins.len()), Some(1), "timeline.edit sets the attachments: {before:?}");
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "order": "g1"}));
    let after = saved(&s);
    assert_eq!(after.len(), 1, "{after:?}");
    assert_eq!(after[0].order, solidcraft_kernel::Continuity::G1, "{after:?}");
    assert_eq!((&after[0].to, &after[0].pins), (&before[0].to, &before[0].pins), "{after:?}");
    let before = s.doc.clone();
    assert!(s.execute("surface.tspline.attach", &json!({"feature": "Sheet", "side": "s0", "order": "g1"})).is_err(), "s0 has no edges");
    assert_eq!(s.doc, before, "a refused attachment changes nothing");

    // Back to G0 (order only), where the locked edge points are the side curve's own
    // coefficients, so they lie on the edge; at G1 they are solved with the hidden frame row.
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "order": "g0"}));

    // The block grows from 20 to 30 mm upstream; the saved cage is not edited, but the sheet
    // finds its edge by name, 10 mm from the saved pick, follows it, and the net shows the cage it
    // is built from.
    let block = s.doc.features[0].id;
    run(&mut s, "timeline.edit", json!({"feature": block.to_string(), "set": {"height": 30}}));
    assert!(has_edge(&mut s, &body, [0.0, 0.0, 30.0], [120.0, 0.0, 30.0], 1e-3), "the side follows the block's top edge up");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    let locked_at = |n: &Value, z: f64| {
        let locked = n["locked"].as_array().cloned().unwrap_or_default();
        n["points"].as_array().into_iter().flatten().zip(locked).any(|(p, l)| l == Value::Bool(true) && (f(&p[2]) - z).abs() < 1e-3)
    };
    assert!(locked_at(&n, 30.0), "the net's locked points are fitted to the edge at z = 30, not as last saved at z = 20: {n}");

    run(&mut s, "surface.tspline.detach", json!({"feature": "Sheet", "side": "t0"}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert_eq!(n["attached"], Value::Array(Vec::new()), "{n}");
    assert!(n["locked"].as_array().is_some_and(|l| l.iter().all(|x| *x == Value::Bool(false))), "{n}");
    assert!(has_edge(&mut s, &body, [0.0, 0.0, 30.0], [120.0, 0.0, 30.0], 1e-3), "the detached side keeps the shape the sheet had, at z = 30");
    assert!(!has_edge(&mut s, &body, [0.0, 0.0, 20.0], [120.0, 0.0, 20.0], 1e-3), "not the stale fit at z = 20");
}

/// The chain is kept by its edges' names: a fillet on the block's top edge, put in before the
/// sheet, takes that edge away, and the sheet fails asking for side t0's edges to be picked
/// again. The saved points never stand in for the lost name, and the sheet keeps its attachment
/// and cage as saved.
#[test]
fn a_side_whose_edge_is_gone_asks_for_its_edges_again() {
    let mut s = Session::default();
    block_then_sheet(&mut s, 3);
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "edges": [[60, 0, 20]], "order": "g0"}));
    let sheet = |s: &Session| s.doc.features.iter().find(|f| f.name == "Sheet").map(|f| (f.id, f.kind.clone()));
    let Some((id, kind)) = sheet(&s) else { panic!("no sheet") };
    run(&mut s, "timeline.roll_to", json!({"position": 1}));
    run(&mut s, "solid.fillet", json!({"edges": [[60, 0, 20]], "radius": 5}));
    run(&mut s, "timeline.roll_to", json!({}));
    let error = s.model.result(id).and_then(|r| r.error.clone()).unwrap_or_default();
    let lost = solidcraft_doc::reselect_parts(&error);
    assert!(lost.is_some_and(|(feature, reference)| feature == "Sheet" && reference.starts_with("side t0's edge ")), "{error}");
    assert_eq!(sheet(&s).map(|(_, k)| k), Some(kind), "the sheet keeps its attachment and cage as saved");
}

/// A body made after the sheet in the timeline is not in the model the sheet is built in: the
/// net's `attachable` leaves it out, and attaching side t1 (along y = 120) to its top edge along
/// y = 120, z = 20 is refused, picked by its point alone or named with `body`, naming the body,
/// the sheet, the feature that makes the body and the tip to move the sheet after it. The design
/// is unchanged: the timeline is never reordered for the user.
#[test]
fn a_body_made_after_the_sheet_is_refused_with_the_tip_to_move_the_sheet() {
    let mut s = Session::default();
    block_then_sheet(&mut s, 3);
    let lid = json!({"corner": [0, 120, 10], "length": 120, "width": 40, "height": 10, "operation": "new", "name": "Lid", "body_name": "Later"});
    run(&mut s, "solid.box", lid);
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert_eq!(n["attachable"], json!(["Block"]), "only the block is made before the sheet: {n}");
    let before = s.doc.clone();
    for body in [None, Some("Later")] {
        let mut p = json!({"feature": "Sheet", "side": "t1", "edges": [[60, 120, 20]], "order": "g0"});
        if let Some(b) = body {
            p["body"] = json!(b);
        }
        let error = match s.execute("surface.tspline.attach", &p) {
            Ok(r) => panic!("{p} attached: {r}"),
            Err(e) => e.to_string(),
        };
        for part in ["Later is made after Sheet in the timeline (by Lid)", "Tip: move Sheet after Lid in the timeline"] {
            assert!(error.contains(part), "{p}: {error}");
        }
        assert_eq!(s.doc, before, "{p} changed the design");
    }
}

/// A point an attachment locks is refused by a move, which changes nothing; a linear cage
/// attaches at G0 only, so G1 is refused and changes nothing.
#[test]
fn a_locked_point_does_not_move_and_a_linear_cage_takes_no_g1() {
    let mut s = Session::default();
    block_then_sheet(&mut s, 3);
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "edges": [[60, 0, 20]], "order": "g0"}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    let hidden: Vec<u64> = n["frame"].as_array().into_iter().flatten().filter_map(Value::as_u64).collect();
    let locked = n["locked"].as_array().cloned().unwrap_or_default();
    let k = (0..locked.len()).find(|&k| locked[k] == Value::Bool(true) && !hidden.contains(&(k as u64))).expect("a locked cage point");
    let at = n["points"][k].clone();
    let before = s.doc.clone();
    let refused = s.execute("surface.tspline.move_points", &json!({"feature": "Sheet", "points": [at], "by": [0, 0, 5]}));
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("detach the side to move it")), "{refused:?}");
    assert_eq!(s.doc, before, "a refused move changes nothing");

    let mut s = Session::default();
    block_then_sheet(&mut s, 1);
    let before = s.doc.clone();
    let refused = s.execute("surface.tspline.attach", &json!({"feature": "Sheet", "side": "t0", "edges": [[60, 0, 20]], "order": "g1"}));
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("G0 only")), "{refused:?}");
    assert_eq!(s.doc, before, "a refused attachment changes nothing");
}

/// Side t0 attached at G0 to a 3D control point spline drawn before the sheet (curve attach, T3).
/// A cubic control point spline starts on its first control point and ends on its last, and at G0
/// the side is the curve itself, one strip for one curve: so the sheet has an edge from
/// (0, −10, 10) to (120, −10, 10). The net says the side runs along curves and lists the sketch as
/// attachable. Tangent is refused with its reason, asked with the curves, as an order change or for
/// one curve alone (`surface.tspline.edge_order`), and so are edges and curves at once; each changes
/// nothing. The last control point moved up to z = 30,
/// the rebuilt side ends there. A sketch made after the sheet is refused with the tip to move the
/// sheet, and the net leaves it out; the curve deleted, the sheet fails asking for its curves again,
/// and so it does with the whole sketch deleted, which keeps the sheet and its cage. First, a planar
/// arc of a sketch on XY, from (0, 0) through (−20, 60) to (0, 120): side s0 (x = 0) attached to it
/// runs along it, an edge between its ends, then is detached. A curve projected onto a face is not
/// tried: projections come with exact pieces (onto a sphere, say), so the points-only refusal has no
/// command that reaches it reliably.
#[test]
fn a_side_attached_to_a_3d_spline_follows_it_at_touch_only() {
    let mut s = Session::default();
    run(&mut s, "sketch.create3d", json!({"name": "Rail"}));
    let made = run(&mut s, "sketch.spline3d.control_point", json!({"points": [[0, -10, 10], [40, -20, 20], [80, -20, 20], [120, -10, 10]]}));
    let w = made["curves"][0].as_str().unwrap_or_default().to_string();
    run(&mut s, "sketch.finish", json!({}));
    let rail = s.doc.features.last().map(|f| f.id).unwrap_or_default();
    run(&mut s, "sketch.create", json!({"plane": "XY"}));
    let arc = run(&mut s, "sketch.arc.three_point", json!({"start": [0, 0], "end": [0, 120], "through": [-20, 60]}));
    let a = arc["curves"][0].as_str().unwrap_or_default().to_string();
    run(&mut s, "sketch.finish", json!({}));
    let planar = s.doc.features.last().map(|f| f.id).unwrap_or_default();
    let r = run(&mut s, "surface.tspline", json!({"size": [120, 120], "spans": [4, 4], "centred": false, "name": "Sheet"}));
    let body = r["created_bodies"][0].as_str().unwrap_or_default().to_string();
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert!(n["attachable_sketches"].as_array().is_some_and(|a| a.contains(&json!(rail)) && a.contains(&json!(planar))), "{n}");
    // A planar arc is exact: the side runs along it, end to end.
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "s0", "curves": [{"sketch": planar, "curve": a}], "order": "g0"}));
    assert!(has_edge(&mut s, &body, [0.0, 0.0, 0.0], [0.0, 120.0, 0.0], 1e-6), "side s0 runs along the arc");
    run(&mut s, "surface.tspline.detach", json!({"feature": "Sheet", "side": "s0"}));

    let before = s.doc.clone();
    let curves = json!([{"sketch": "Rail", "curve": w}]);
    for (p, words) in [
        (json!({"feature": "Sheet", "side": "t0", "curves": curves, "order": "g1"}), "Tangent and Curvature need a body's edges"),
        (json!({"feature": "Sheet", "side": "t0", "curves": curves, "edges": [[60, 0, 0]], "order": "g0"}), "not both"),
        (json!({"feature": "Sheet", "side": "t0", "curves": [{"sketch": "Rail", "curve": "nothing"}], "order": "g0"}), "has no curve `nothing`"),
    ] {
        let refused = s.execute("surface.tspline.attach", &p);
        assert!(refused.as_ref().is_err_and(|e| e.to_string().contains(words)), "{p}: {refused:?}");
        assert_eq!(s.doc, before, "{p} changed the design");
    }
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "curves": [{"sketch": rail, "curve": w}], "order": "g0"}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert_eq!(n["attached"], json!([{"chart": 0, "side": "t0", "order": "g0", "to": "curves"}]), "{n}");
    assert!(has_edge(&mut s, &body, [0.0, -10.0, 10.0], [120.0, -10.0, 10.0], 1e-6), "the side runs along the spline, end to end");
    let before = s.doc.clone();
    let refused = s.execute("surface.tspline.attach", &json!({"feature": "Sheet", "side": "t0", "order": "g1"}));
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("Side t0 is attached to sketch curves")), "{refused:?}");
    // Nor does one of its curves take Tangent of its own (per-edge orders, step 3 design §5.3).
    let refused = s.execute("surface.tspline.edge_order", &json!({"feature": "Sheet", "side": "t0", "edge": [60, -20, 20], "order": "g1"}));
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("Tangent and Curvature need a body's edges")), "{refused:?}");
    assert_eq!(s.doc, before, "a refused order change changes nothing");

    // The sketch edited: the side follows its curve by name.
    run(&mut s, "sketch.edit", json!({"sketch": "Rail"}));
    run(&mut s, "sketch.move3d", json!({"wire": w, "index": 3, "to": [120, -10, 30]}));
    run(&mut s, "sketch.finish", json!({}));
    assert!(has_edge(&mut s, &body, [0.0, -10.0, 10.0], [120.0, -10.0, 30.0], 1e-6), "the side follows the moved control point");

    // A sketch made after the sheet is not in the model it is built in.
    run(&mut s, "sketch.create3d", json!({"name": "Later"}));
    let later = run(&mut s, "sketch.spline3d.control_point", json!({"points": [[0, 130, 10], [60, 140, 20], [120, 130, 10]]}));
    let lw = later["curves"][0].as_str().unwrap_or_default().to_string();
    run(&mut s, "sketch.finish", json!({}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert_eq!(n["attachable_sketches"], json!([rail, planar]), "only Rail and the arc's sketch are made before the sheet: {n}");
    let before = s.doc.clone();
    let p = json!({"feature": "Sheet", "side": "t1", "curves": [{"sketch": "Later", "curve": lw}], "order": "g0"});
    let error = s.execute("surface.tspline.attach", &p).map_or_else(|e| e.to_string(), |r| format!("attached: {r}"));
    for part in ["Later is after Sheet in the timeline", "Tip: move Sheet after Later in the timeline"] {
        assert!(error.contains(part), "{error}");
    }
    assert_eq!(s.doc, before, "a refused attachment changes nothing");

    // The curve deleted: the sheet asks for the side's curves again, keeping what it saved.
    let sheet = |s: &Session| s.doc.features.iter().find(|f| f.name == "Sheet").map(|f| (f.id, f.kind.clone()));
    let Some((id, kind)) = sheet(&s) else { panic!("no sheet") };
    run(&mut s, "sketch.edit", json!({"sketch": "Rail"}));
    run(&mut s, "sketch.delete", json!({"entities": [w]}));
    run(&mut s, "sketch.finish", json!({}));
    let error = s.model.result(id).and_then(|r| r.error.clone()).unwrap_or_default();
    let lost = solidcraft_doc::reselect_parts(&error);
    assert!(lost.is_some_and(|(feature, reference)| feature == "Sheet" && reference.starts_with("side t0's curve ")), "{error}");
    assert_eq!(sheet(&s).map(|(_, k)| k), Some(kind.clone()), "the sheet keeps its attachment and cage as saved");

    // The whole sketch deleted: the sheet stays, with its cage, and its side asks for its curves.
    run(&mut s, "timeline.delete", json!({"feature": "Rail"}));
    assert_eq!(sheet(&s).map(|(_, k)| k), Some(kind), "deleting the sketch keeps the sheet as saved");
    let error = s.model.result(id).and_then(|r| r.error.clone()).unwrap_or_default();
    let lost = solidcraft_doc::reselect_parts(&error);
    assert!(lost.is_some_and(|(feature, reference)| feature == "Sheet" && reference.starts_with("side t0's curve ")), "{error}");
}

/// Weight 4 on the middle point (number 24) of the flat 4 × 4 bicubic sheet, lifted 9 mm first
/// (editable weights, WT2). Its blending function is 4/9 at the sheet's middle and the others sum
/// to 5/9 there, all at z = 0, so the rational sheet's middle is at 4 · (4/9) · 9 / (1 + 3 · 4/9) =
/// 48/7 mm, up from 4: the weight pulls the sheet towards the point, and the middle stays the top
/// (z grows with the point's blending value). The point is three rows in from every edge, so no
/// hidden frame point takes a share: only its weight changes in the saved definition, and no point
/// moves. The range of its factor is the weights' own, 1/8 to 8. Undo gives weight 1 back. A
/// weight past 8 and a point an attached side locks are refused and change nothing.
#[test]
fn a_weight_pulls_the_sheet_towards_its_point_and_only_it_changes() {
    let mut s = Session::default();
    let name = grid(&mut s);
    run(&mut s, "surface.tspline.move_points", json!({"feature": name, "points": [[60, 60, 0]], "by": [0, 0, 9]}));
    let before = saved_definition(&s, &name);
    let range = run(&mut s, "surface.tspline.weight_range", json!({"feature": name, "points": [[60, 60, 9]]}));
    assert!((f(&range["min"]) - 0.125).abs() < 1e-9 && (f(&range["max"]) - 8.0).abs() < 1e-9, "{range}");
    run(&mut s, "surface.tspline.weight", json!({"feature": name, "points": [[60, 60, 9]], "by": 4}));
    let after = saved_definition(&s, &name);
    let (Some(before), Some(after)) = (before, after) else { panic!("no saved definition") };
    assert_eq!(after.points, before.points, "no point moves");
    let changed: Vec<usize> = (0..after.weights.len()).filter(|&k| after.weights.get(k) != before.weights.get(k)).collect();
    assert_eq!(changed, vec![24], "only the middle point's weight: {:?}", after.weights);
    assert_eq!(after.weights.get(24), Some(&4.0));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": name}));
    assert_eq!(n["weights"][24], json!(4.0), "{n}");
    let m = run(&mut s, "inspect.measure", json!({}));
    let top = f(&m["bodies"][0]["bbox"]["max"][2]);
    assert!((top - 48.0 / 7.0).abs() < 1e-3, "the sheet's top is {top}, not 48/7: {m}");
    run(&mut s, "edit.undo", json!({}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": name}));
    assert_eq!(n["weights"][24], json!(1.0), "undo puts weight 1 back: {n}");
    let design = s.doc.clone();
    let refused = s.execute("surface.tspline.weight", &json!({"feature": name, "points": [[60, 60, 9]], "by": 9}));
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("Weights go from 1/8 to 8; 9 is past that")), "{refused:?}");
    assert_eq!(s.doc, design, "a refused weight changes nothing");

    let mut s = Session::default();
    block_then_sheet(&mut s, 3);
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "edges": [[60, 0, 20]], "order": "g0"}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    let hidden: Vec<u64> = n["frame"].as_array().into_iter().flatten().filter_map(Value::as_u64).collect();
    let locked = n["locked"].as_array().cloned().unwrap_or_default();
    let k = (0..locked.len()).find(|&k| locked[k] == Value::Bool(true) && !hidden.contains(&(k as u64))).expect("a locked cage point");
    let at = n["points"][k].clone();
    let design = s.doc.clone();
    let refused = s.execute("surface.tspline.weight", &json!({"feature": "Sheet", "points": [at], "by": 2}));
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("follows side t0's edges, so its weight is fixed")), "{refused:?}");
    assert_eq!(s.doc, design, "a refused weight changes nothing");
}

/// A pentagon's bottom side attached at G1 to the top front edge of a box under it (step 2 design
/// §7, case S14). The pentagon of 2 × 2 kites is inscribed in the 20 mm circle round the origin, a
/// corner on +y, so its bottom side runs from (−10 sin 36°, −10 cos 36°) to (10 sin 36°, −10 cos 36°),
/// along x, and the box [−10 sin 36°, 10 sin 36°] × [−10 cos 36° − 10, −10 cos 36°] × [−10, 0] has that
/// side as its top front edge. The side is kite 1's `t1` and kite 2's `s1` joined at the middle:
/// picked as kite 2's `s1`, it is saved and replied as `(1, t1)`, the net lists both parts with
/// that run, the attachment, a flip on it, and locked points. The sheet's side runs along the edge,
/// in two edges that meet at its middle. Continue takes the other name too; and with the side saved
/// under the other name (by `timeline.edit`), attach, continue and detach by the run's name find
/// it, and the net lists it by the run.
#[test]
fn a_pentagons_side_attaches_by_either_of_its_kites() {
    let mut s = Session::default();
    let (half, y) = (10.0 * 36f64.to_radians().sin(), -10.0 * 36f64.to_radians().cos());
    run(&mut s, "solid.box", json!({"corner": [-half, y - 10.0, -10.0], "length": 2.0 * half, "width": 10, "height": 10, "body_name": "Block"}));
    let r = run(&mut s, "surface.tspline", json!({"size": [20, 20], "spans": [2, 2], "sides": 5, "name": "Pentagon"}));
    let body = r["created_bodies"][0].as_str().unwrap_or_default().to_string();

    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    let sides = n["sides"].as_array().cloned().unwrap_or_default();
    let run_of = |chart: u64, side: &str| sides.iter().find(|q| q["chart"] == json!(chart) && q["side"] == side).map(|q| q["run"].clone());
    assert_eq!(run_of(1, "t1"), Some(json!({"chart": 1, "side": "t1"})), "{n}");
    assert_eq!(run_of(2, "s1"), Some(json!({"chart": 1, "side": "t1"})), "the two kites' sides are one side of the sheet: {n}");
    let mut runs: Vec<String> = sides.iter().map(|q| q["run"].to_string()).collect();
    runs.sort();
    runs.dedup();
    assert_eq!(runs.len(), 5, "five sides of the sheet: {n}");

    let r = run(&mut s, "surface.tspline.attach", json!({"feature": "Pentagon", "side": "s1", "chart": 2, "edges": [[0.0, y, 0.0]], "order": "g1"}));
    assert_eq!(r["side"], json!({"chart": 1, "side": "t1"}), "saved by the run's lowest chart: {r}");
    let saved = match s.doc.features.iter().find(|f| f.name == "Pentagon").map(|f| &f.kind) {
        Some(solidcraft_doc::FeatureKind::SurfaceTspline { attached, .. }) => attached.clone(),
        _ => Vec::new(),
    };
    assert_eq!(saved.iter().map(|a| (a.chart, a.side.as_str())).collect::<Vec<_>>(), vec![(1, "t1")], "{saved:?}");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(n["attached"], json!([{"chart": 1, "side": "t1", "order": "g1", "to": "edges"}]), "{n}");
    assert!(n["locked"].as_array().is_some_and(|l| l.iter().any(|x| *x == Value::Bool(true))), "{n}");
    let flips = n["flips"].as_array().cloned().unwrap_or_default();
    assert_eq!(flips.len(), 1, "the box edge has two faces: {n}");
    assert_eq!((&flips[0]["chart"], &flips[0]["side"]), (&json!(1), &json!("t1")), "{n}");
    for (a, b) in [([-half, y, 0.0], [0.0, y, 0.0]), ([0.0, y, 0.0], [half, y, 0.0])] {
        assert!(has_edge(&mut s, &body, a, b, 1e-6), "the side runs along the box's edge, cut at its middle: {a:?} {b:?}");
    }

    // The flip pinned to the other face through kite 2's name, then the side detached through it.
    let other = flips[0]["faces"][1].clone();
    let r = run(&mut s, "surface.tspline.continue", json!({"feature": "Pentagon", "side": "s1", "chart": 2, "edge": flips[0]["at"], "face": other}));
    assert_eq!(r["side"], json!({"chart": 1, "side": "t1"}), "{r}");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(n["flips"][0]["pinned"], json!(true), "{n}");

    // The side saved under its other name, kite 2's `s1` (as `timeline.edit` or a file written by
    // hand can): it builds, and the commands and the net read it by its run, so either name finds
    // it. Each edit saves it under the run's name again.
    let saved = |s: &Session| match s.doc.features.iter().find(|f| f.name == "Pentagon").map(|f| &f.kind) {
        Some(solidcraft_doc::FeatureKind::SurfaceTspline { attached, .. }) => attached.clone(),
        _ => Vec::new(),
    };
    let rename = |s: &mut Session| {
        let mut attached = serde_json::to_value(saved(&*s)).unwrap_or_default();
        attached[0]["chart"] = json!(2);
        attached[0]["side"] = json!("s1");
        run(s, "timeline.edit", json!({"feature": "Pentagon", "set": {"attached": attached}}));
        let now = saved(&*s);
        assert_eq!(now.iter().map(|a| (a.chart, a.side.as_str())).collect::<Vec<_>>(), vec![(2, "s1")], "{now:?}");
    };
    rename(&mut s);
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(n["attached"], json!([{"chart": 1, "side": "t1", "order": "g1", "to": "edges"}]), "read by its run: {n}");
    assert_eq!((&n["flips"][0]["chart"], &n["flips"][0]["pinned"]), (&json!(1), &json!(true)), "{n}");
    // An order-only attach by the run's name finds it, keeping its pin: one attachment, not two.
    let r = run(&mut s, "surface.tspline.attach", json!({"feature": "Pentagon", "side": "t1", "chart": 1, "order": "g1"}));
    assert_eq!(r["side"], json!({"chart": 1, "side": "t1"}), "{r}");
    let now = saved(&s);
    assert_eq!(now.iter().map(|a| (a.chart, a.side.as_str(), a.pins.len())).collect::<Vec<_>>(), vec![(1, "t1", 1)], "{now:?}");
    // Continue by the other name clears the pin.
    rename(&mut s);
    run(&mut s, "surface.tspline.continue", json!({"feature": "Pentagon", "side": "t1", "chart": 1, "edge": flips[0]["at"], "face": null}));
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(n["flips"][0]["pinned"], json!(false), "{n}");
    // Detach by either name.
    rename(&mut s);
    let r = run(&mut s, "surface.tspline.detach", json!({"feature": "Pentagon", "side": "t1", "chart": 1}));
    assert_eq!(r["side"], json!({"chart": 1, "side": "t1"}), "{r}");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Pentagon"}));
    assert_eq!(n["attached"], json!([]), "{n}");

    // A joined side and a chart the cage lacks are refused and change nothing.
    let before = s.doc.clone();
    for p in [
        json!({"feature": "Pentagon", "side": "s0", "chart": 0, "edges": [[0.0, y, 0.0]], "order": "g1"}),
        json!({"feature": "Pentagon", "side": "s1", "chart": 5, "edges": [[0.0, y, 0.0]], "order": "g1"}),
    ] {
        assert!(s.execute("surface.tspline.attach", &p).is_err(), "{p} should be refused");
        assert_eq!(s.doc, before, "{p} changed the design");
    }
}

/// Per-edge orders (step 3 design §5.3), on the block [0, 10] × [−5, 0] × [−10, 0] of solidcore's
/// own case: side t0 of a flat 15 × 5 sheet attached at Touch to the top's short left edge, from
/// (0, −5, 0) to (0, 0, 0), and on to its front edge, to (10, 0, 0). The front edge set to Tangent
/// alone (continuing the top face, the one the sheet points away from, as solidcore's case pins the
/// front face only to fold the sheet), the net lists both edges of the chain at their middles,
/// only the front one with its own order, and the side is saved with that edge by name. The order
/// reaches the build: it locks a second row along the front edge only, so more points than at Touch
/// throughout and fewer than at Tangent throughout, and a point the whole side's Tangent rows
/// would lock moves. Set back to the side's Touch, the edge's own order goes, fewer points are
/// locked, and a side of one order has no ease. An edge off the chain is refused and changes
/// nothing.
#[test]
fn an_edge_of_a_chain_takes_its_own_order_and_the_side_eases_between() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, -5, -10], "length": 10, "width": 5, "height": 10, "body_name": "Block"}));
    run(&mut s, "surface.tspline", json!({"size": [15, 5], "spans": [4, 2], "centred": false, "name": "Sheet"}));
    run(&mut s, "surface.tspline.attach", json!({"feature": "Sheet", "side": "t0", "edges": [[0, -2.5, 0], [5, 0, 0]], "order": "g0"}));
    let r = run(&mut s, "surface.tspline.edge_order", json!({"feature": "Sheet", "side": "t0", "edge": [5, 0, 0], "order": "g1"}));
    assert_eq!(r["side"], json!({"chart": 0, "side": "t0"}), "{r}");

    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    let edges = n["chain_edges"].as_array().cloned().unwrap_or_default();
    assert_eq!(edges.len(), 2, "one per edge of the chain: {n}");
    let near = |e: &Value, p: [f64; 3]| (0..3).all(|i| (f(&e["at"][i]) - p[i]).abs() < 1e-6);
    let front = edges.iter().find(|e| near(e, [5.0, 0.0, 0.0])).cloned().unwrap_or_default();
    let left = edges.iter().find(|e| near(e, [0.0, -2.5, 0.0])).cloned().unwrap_or_default();
    assert_eq!((&front["order"], &front["own"], &front["side"]), (&json!("g1"), &json!(true), &json!("t0")), "{n}");
    assert_eq!((&left["order"], &left["own"]), (&json!("g0"), &json!(false)), "{n}");
    assert_eq!(n["attached"], json!([{"chart": 0, "side": "t0", "order": "g0", "to": "edges"}]), "the side keeps its own order: {n}");

    let sheet = |s: &Session| match s.doc.features.iter().find(|f| f.name == "Sheet").map(|f| (f.id, f.component, &f.kind)) {
        Some((id, component, solidcraft_doc::FeatureKind::SurfaceTspline { definition, attached })) => {
            Some((id, component, (**definition).clone(), attached.clone()))
        }
        _ => None,
    };
    let Some((_, _, definition, attached)) = sheet(&s) else { panic!("no sheet") };
    let own = &attached[0].edge_orders;
    assert!(own.len() == 1 && own[0].order == solidcraft_kernel::Continuity::G1 && !own[0].edge_name.is_empty(), "{own:?}");
    let locked = |n: &Value| n["locked"].as_array().map(|l| l.iter().map(|x| *x == Value::Bool(true)).collect::<Vec<bool>>()).unwrap_or_default();
    let count = |l: &Vec<bool>| l.iter().filter(|x| **x).count();
    let per_edge = locked(&n);
    // The whole side at Tangent locks its first two rows; the build locks the second only along
    // the front edge, so a point of the left edge's second row is free, and moves.
    let whole =
        solidcraft_doc::tspline_surface::Attachment { order: solidcraft_kernel::Continuity::G1, edge_orders: Vec::new(), ..attached[0].clone() };
    let side_wide = definition.locked(std::slice::from_ref(&whole)).unwrap_or_default();
    assert!(count(&per_edge) < count(&side_wide), "fewer than the whole side at Tangent: {per_edge:?} {side_wide:?}");
    let hidden: Vec<u64> = n["frame"].as_array().into_iter().flatten().filter_map(Value::as_u64).collect();
    let k = (0..per_edge.len())
        .find(|&k| side_wide.get(k) == Some(&true) && !per_edge[k] && !hidden.contains(&(k as u64)))
        .unwrap_or_else(|| panic!("a point the side's Tangent rows would lock, free beside the Touch edge: {n}"));
    run(&mut s, "surface.tspline.move_points", json!({"feature": "Sheet", "points": [n["points"][k].clone()], "by": [0, 0, 1]}));
    // How the side meets its chain, as the sheet is built.
    let seam = |s: &Session| {
        let Some((id, component, definition, attached)) = sheet(s) else { panic!("no sheet") };
        let st = s.model.state_before(id);
        match solidcraft_doc::tspline_surface::build_attached(&s.doc, &st, component, &definition, &attached) {
            Ok(made) => made.seams.first().cloned().unwrap_or_else(|| panic!("no seam")),
            Err(e) => panic!("the sheet builds: {e}"),
        }
    };
    let eased = seam(&s);
    assert!(eased.gap < 1e-6, "{eased:?}");

    let before = s.doc.clone();
    let off = s.execute("surface.tspline.edge_order", &json!({"feature": "Sheet", "side": "t0", "edge": [10, -2.5, 0], "order": "g1"}));
    assert!(off.as_ref().is_err_and(|e| e.to_string().contains("Tip: pick an edge of side t0's chain")), "{off:?}");
    assert_eq!(s.doc, before, "a refused order changes nothing");

    run(&mut s, "surface.tspline.edge_order", json!({"feature": "Sheet", "side": "t0", "edge": [5, 0, 0], "order": "g0"}));
    let Some((_, _, _, attached)) = sheet(&s) else { panic!("no sheet") };
    assert!(attached[0].edge_orders.is_empty(), "the side's own order takes the edge's away: {attached:?}");
    let n = run(&mut s, "surface.tspline.net", json!({"feature": "Sheet"}));
    assert!(n["chain_edges"].as_array().is_some_and(|e| e.len() == 2 && e.iter().all(|e| e["own"] == json!(false))), "{n}");
    let touch = locked(&n);
    assert!(count(&touch) < count(&per_edge), "Tangent along the front edge locked a second row there: {touch:?} {per_edge:?}");
    let one = seam(&s);
    assert_eq!((one.ease_angle, one.ease_curvature), (0.0, 0.0), "a side of one order has no ease: {one:?}");
}
