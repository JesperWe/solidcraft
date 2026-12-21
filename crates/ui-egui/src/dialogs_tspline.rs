//! T-spline Surface (#446): the form that makes one, a flat grid of control points on a plane. The
//! command (`surface.tspline`) checks the sizes; the form reads its fields and the picked plane,
//! which it needs before anything shows. Sides other than 4 make a polygon round a star point
//! (step 2 design §8.1): Width and Height are then its ellipse's, and each side's kite has the
//! squares along X both ways, so Squares along Y is hidden.
//! Editing one afterwards is `tspline_edit`.
//!
//! Start: Flat or Opening (step 3 design §9.2, D11: a choice in the tool's options, no new
//! button). Opening fills the opening the picked edges close round (`surface.tspline.fill`): the
//! rim is picked with the edge pick, Tangent Chain bringing in the edges that run on smoothly, until
//! it closes; Smoothness is how the fill meets the faces beside the rim (Tangent by default, D4),
//! Spans the cage squares along each side of a region, and Join sews it into the body. Enter
//! applies and Esc backs out, as in every tool; the kernel's refusal shows as the tool's message.
//! Face replaces a picked face (`surface.tspline.replace`, design §7, §9.2): Smoothness is as the
//! old face met its neighbours unless chosen, and once the preview has built, the panel says how
//! closely the new surface follows the old face, in the design's unit.
use crate::{
    SolveApp,
    dialogs::{Kind, tool_body::ToolBody},
    selection::{EDGES, FACES, PLANAR_FACES, PLANES, SelInput, SelectionExt as _, items, point_value as pt},
    tool_form::Field,
};
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::expr::Kind as ValueKind;
use solidcraft_engine::kernel::{Builds as _, Construction, Continuity};

/// The degrees the form offers, in its order: (degree, message id of its name).
const DEGREES: [(usize, &str); 2] = [(3, "ui.tspline.degree_cubic"), (1, "ui.tspline.degree_linear")];
/// The side counts the form offers, the document's own ([`solidcraft_engine::doc::tspline_surface::SIDES`]):
/// 4 is the rectangle, the others a polygon round a star point.
const SIDE_COUNTS: std::ops::RangeInclusive<usize> = solidcraft_engine::doc::tspline_surface::SIDES;
/// [`SIDE_COUNTS`] as the kit's count field takes it.
const SIDES: std::ops::RangeInclusive<i64> = (*SIDE_COUNTS.start() as i64)..=(*SIDE_COUNTS.end() as i64);
/// The starts the form offers, in its order: (message id of its name). Flat is a grid on a plane,
/// Opening a fill of the opening picked edges close round.
const STARTS: [&str; 3] = ["ui.tspline.start_flat", "ui.tspline.start_opening", "ui.tspline.start_face"];
/// [`STARTS`]' Opening.
const OPENING: usize = 1;
/// [`STARTS`]' Face: a face replaced (step 3 design §7).
const FACE: usize = 2;
/// How a replacement meets the face's neighbours, in the form's order: as the old face did (design
/// D7), then each order.
const REPLACE_ORDERS: [(Option<Continuity>, &str); 4] = [
    (None, "ui.tspline.replace_as_face"),
    (Some(Continuity::G0), "ui.continuity_position"),
    (Some(Continuity::G1), "ui.continuity_tangent"),
    (Some(Continuity::G2), "ui.continuity_curvature"),
];
/// The spans a fill takes, as the kit's count field takes them (the kernel's own range).
const FILL_SPANS: std::ops::RangeInclusive<i64> =
    (*solidcraft_engine::kernel::tspline::FILL_SPANS.start() as i64)..=(*solidcraft_engine::kernel::tspline::FILL_SPANS.end() as i64);

#[derive(Clone, Debug)]
pub struct Tspline {
    pub width: String,
    pub height: String,
    pub spans_x: String,
    pub spans_y: String,
    /// An index into `DEGREES`.
    pub degree: usize,
    pub centred: bool,
    /// The number of sides, 3 to 8: 4 is the rectangle.
    pub sides: String,
    /// An index into `STARTS`: Flat or Opening.
    pub start: usize,
    /// How an Opening's fill meets the faces beside its rim.
    pub order: Continuity,
    /// An Opening's spans along each side of a region.
    pub fill_spans: String,
    /// Sew an Opening's fill into its body.
    pub join: bool,
    /// An index into `REPLACE_ORDERS`: how a replacement meets the face's neighbours.
    pub replace_order: usize,
    /// A replacement's spans along each side of a region.
    pub replace_spans: String,
    /// An Opening's marks on the rim, each a point and whether it makes a corner (else it makes a
    /// corner straight): set by clicking the layout's markers ([`overlay`]).
    pub marks: Vec<(cad_values::Vec3, bool)>,
    /// Mark Corners: while on, a click on a picked rim edge marks a corner there instead of
    /// toggling the edge's pick.
    pub marking: bool,
}

impl Default for Tspline {
    fn default() -> Self {
        Self {
            width: "100 mm".into(),
            height: "100 mm".into(),
            spans_x: "4".into(),
            spans_y: "4".into(),
            degree: 0,
            centred: true,
            sides: "4".into(),
            start: 0,
            order: Continuity::G1,
            fill_spans: "2".into(),
            join: true,
            replace_order: 0,
            replace_spans: "4".into(),
            marks: Vec::new(),
            marking: false,
        }
    }
}

/// The pick inputs of start `start`: a plane for Flat, the rim's edges for Opening, with the Tangent
/// Chain switch (off at first: a solid's edges round a pocket are picked one by one until the rim
/// closes).
fn inputs(start: usize) -> Vec<SelInput> {
    if start == OPENING {
        vec![SelInput::new("ui.tspline.rim", EDGES, true).chains().open_loops().tip("ui.tspline.rim_tip")]
    } else if start == FACE {
        vec![SelInput::new("ui.tspline.face", FACES, false).tip("ui.tspline.face_tip")]
    } else {
        vec![SelInput::new("Plane", PLANES | PLANAR_FACES, false)]
    }
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    (id == "surface.tspline").then(|| (Kind::Tspline(Tspline::default()), inputs(0)))
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut Tspline, picks: &mut Vec<SelInput>) -> bool {
    let doc = &app.session.doc;
    let eval = |text: &str| doc.eval(text.trim(), ValueKind::Unitless).ok();
    let was = k.start;
    // By message id, which the kit shows in the user's language (and the scenarios name).
    host.show([Field::choice("tspline_start", "ui.tspline.start", &mut k.start, &STARTS)]);
    // Another start picks other things: a plane, or the rim's edges.
    if k.start != was {
        *picks = inputs(k.start);
    }
    if k.start == OPENING {
        // Mark Corners: the rim's picks hold still while clicks mark it.
        if let Some(rim) = picks.first_mut() {
            rim.accept = if k.marking { 0 } else { EDGES };
        }
        return opening_rows(app, host, k);
    }
    if k.start == FACE {
        return face_rows(app, host, k);
    }
    let mut enter = host.show([
        Field::positive("tspline_width", tr!(app, "ui.tspline.width"), &mut k.width, ""),
        Field::positive("tspline_height", tr!(app, "ui.tspline.height"), &mut k.height, ""),
    ]);
    enter |= host.show([Field::control(
        "tspline_sides",
        crate::tool_form::Control::Count { label: tr!(app, "ui.tspline.sides"), value: &mut k.sides, range: SIDES, evaluate: &eval },
    )]);
    enter |= host.show([Field::control(
        "tspline_spans_x",
        crate::tool_form::Control::Count { label: tr!(app, "ui.tspline.spans_x"), value: &mut k.spans_x, range: 1..=64, evaluate: &eval },
    )]);
    // A polygon's kites have as many squares each way: one count.
    if !polygon(eval(&k.sides)) {
        enter |= host.show([Field::control(
            "tspline_spans_y",
            crate::tool_form::Control::Count { label: tr!(app, "ui.tspline.spans_y"), value: &mut k.spans_y, range: 1..=64, evaluate: &eval },
        )]);
    }
    let names: Vec<&str> = DEGREES.iter().map(|(_, id)| app.tr_by_id(id)).collect();
    enter |= host.show([
        Field::choice("tspline_degree", tr!(app, "ui.tspline.degree"), &mut k.degree, &names),
        Field::toggle("tspline_centred", tr!(app, "ui.tspline.centred"), &mut k.centred),
    ]);
    enter
}

/// Whether the form's cage is linear (Degree 1).
fn linear(k: &Tspline) -> bool {
    DEGREES.get(k.degree).is_some_and(|d| d.0 == 1)
}

/// An Opening's rows: Degree, Smoothness, Spans and Join; true when Enter was pressed in a field.
fn opening_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut Tspline) -> bool {
    let doc = &app.session.doc;
    let eval = |text: &str| doc.eval(text.trim(), ValueKind::Unitless).ok();
    let names: Vec<&str> = DEGREES.iter().map(|(_, id)| app.tr_by_id(id)).collect();
    host.show([Field::choice("tspline_degree", tr!(app, "ui.tspline.degree"), &mut k.degree, &names)]);
    // A linear cage meets its rim at Touch only, shown so while it is linear; the user's own choice
    // (Tangent unless changed) is kept for when it is cubic again.
    if linear(k) {
        let mut touch = Continuity::G0;
        crate::dialogs_surface::continuity_row(host, "ui.tspline.fill_smoothness", "tspline_fill_order", &mut touch, &[Continuity::G0]);
    } else {
        let offered = Construction::TsplineAttach.offered();
        crate::dialogs_surface::continuity_row(host, "ui.tspline.fill_smoothness", "tspline_fill_order", &mut k.order, &offered);
    }
    let mut enter = host.show([Field::control(
        "tspline_fill_spans",
        crate::tool_form::Control::Count { label: tr!(app, "ui.tspline.fill_spans"), value: &mut k.fill_spans, range: FILL_SPANS, evaluate: &eval },
    )]);
    enter |= host.show([Field::toggle("tspline_fill_join", tr!(app, "ui.tspline.fill_join"), &mut k.join)]);
    // By message id, which the kit shows in the user's language (and the scenarios name).
    host.show([Field::toggle("tspline_fill_marking", "ui.tspline.mark_corners", &mut k.marking).with_help(tr!(app, "ui.tspline.mark_corners_tip"))]);
    enter
}

/// A Face's rows: Degree, Smoothness (as the old face by default), Spans, and once the preview has
/// built, how closely the new surface follows the old face, in the design's unit; true when Enter
/// was pressed in a field.
fn face_rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut Tspline) -> bool {
    let doc = &app.session.doc;
    let eval = |text: &str| doc.eval(text.trim(), ValueKind::Unitless).ok();
    let names: Vec<&str> = DEGREES.iter().map(|(_, id)| app.tr_by_id(id)).collect();
    host.show([Field::choice("tspline_degree", tr!(app, "ui.tspline.degree"), &mut k.degree, &names)]);
    // A linear cage meets the neighbours at Touch only, shown so; the user's choice is kept for
    // when it is cubic again.
    if linear(k) {
        let mut touch = 0;
        host.show([Field::choice("tspline_replace_order", "ui.tspline.fill_smoothness", &mut touch, &["ui.continuity_position"])]);
    } else {
        let orders: Vec<&str> = REPLACE_ORDERS.iter().map(|(_, id)| *id).collect();
        host.show([Field::choice("tspline_replace_order", "ui.tspline.fill_smoothness", &mut k.replace_order, &orders)]);
    }
    let enter = host.show([Field::control(
        "tspline_replace_spans",
        crate::tool_form::Control::Count {
            label: tr!(app, "ui.tspline.fill_spans"),
            value: &mut k.replace_spans,
            range: FILL_SPANS,
            evaluate: &eval,
        },
    )]);
    // The preview's reply: how closely the new surface follows the old face.
    if let Some(worst) = app.preview.report.as_ref().and_then(|r| r.get("fit")).and_then(|f| f.get("worst")).and_then(Value::as_f64) {
        let within = crate::length_input::shown(doc, worst);
        let line = tr!(app, "ui.tspline.fit_within", worst = &within).to_string();
        host.show([Field::status("tspline_fit", &line)]);
    }
    enter
}

/// A field's value in mm (or a plain number), as the document evaluates it.
fn value(app: &SolveApp, text: &str, kind: ValueKind, label: &str) -> Result<f64, String> {
    crate::length_input::eval(&app.session.doc, text, kind).map_err(|e| format!("{}: {e}", app.tr_by_id(label)))
}

/// Whether a Sides value (as the document evaluates it) makes a polygon: a side count other than 4.
/// A value not yet readable is the rectangle's, so the form keeps its fields.
fn polygon(sides: Option<f64>) -> bool {
    sides.map(f64::round).is_some_and(|n| n != 4.0 && (*SIDE_COUNTS.start() as f64..=*SIDE_COUNTS.end() as f64).contains(&n))
}

/// A whole number of sides from 3 to 8.
fn sides(app: &SolveApp, text: &str) -> Result<usize, String> {
    let label = "ui.tspline.sides";
    let n = value(app, text, ValueKind::Unitless, label)?.round();
    if (*SIDE_COUNTS.start() as f64..=*SIDE_COUNTS.end() as f64).contains(&n) { Ok(n as usize) } else { Err(format!("{}: {n}", app.tr_by_id(label))) }
}

/// A whole number of spans from 1 to 64.
fn spans(app: &SolveApp, text: &str, label: &str) -> Result<usize, String> {
    let n = value(app, text, ValueKind::Unitless, label)?.round();
    if (1.0..=64.0).contains(&n) { Ok(n as usize) } else { Err(format!("{}: {n}", app.tr_by_id(label))) }
}

/// An Opening's fill: the rim's edges as picked, with the form's choices.
fn fill_command(app: &SolveApp, k: &Tspline, picks: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let degree = DEGREES.get(k.degree).map_or(3, |d| d.0);
    let rim = items(picks, 0);
    let edges: Vec<Value> = rim.edge_points().into_iter().map(pt).collect();
    if edges.is_empty() {
        return Err(tr!(app, "ui.tspline.pick_rim").to_string());
    }
    let label = "ui.tspline.fill_spans";
    let n = value(app, &k.fill_spans, ValueKind::Unitless, label)?.round();
    if !(*FILL_SPANS.start() as f64..=*FILL_SPANS.end() as f64).contains(&n) {
        return Err(format!("{}: {n}", app.tr_by_id(label)));
    }
    let order = if linear(k) { Continuity::G0 } else { k.order };
    let mut params = json!({"edges": edges, "spans": n as usize, "degree": degree, "order": order.as_str(), "join": k.join});
    if !k.marks.is_empty() {
        let corners: Vec<Value> =
            k.marks.iter().map(|(at, corner)| json!({"at": [at.x, at.y, at.z], "as": if *corner { "corner" } else { "straight" }})).collect();
        params["corners"] = json!(corners);
    }
    // The body, when every edge picked is on it; picks on several bodies go without one, so the
    // command refuses them with its tip (stitch them first).
    let mut bodies = rim.iter().filter_map(|x| if let Sel::Edge { body, .. } = x { Some(body) } else { None });
    if let Some(first) = bodies.next()
        && bodies.all(|b| b == first)
    {
        params["body"] = json!(first);
    }
    Ok(vec![("surface.tspline.fill".into(), params)])
}

/// A Face's replacement: the face picked, with the form's choices.
fn replace_command(app: &SolveApp, k: &Tspline, picks: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    let degree = DEGREES.get(k.degree).map_or(3, |d| d.0);
    let Some((body, point)) =
        items(picks, 0).iter().find_map(|x| if let Sel::Face { body, point, .. } = x { Some((body.clone(), *point)) } else { None })
    else {
        return Err(tr!(app, "ui.tspline.pick_face").to_string());
    };
    let label = "ui.tspline.fill_spans";
    let n = value(app, &k.replace_spans, ValueKind::Unitless, label)?.round();
    if !(*FILL_SPANS.start() as f64..=*FILL_SPANS.end() as f64).contains(&n) {
        return Err(format!("{}: {n}", app.tr_by_id(label)));
    }
    let mut params = json!({"face": pt(point), "body": body, "spans": n as usize, "degree": degree});
    // As the old face by default (left out); a linear cage at Touch.
    let order = if linear(k) { Some(Continuity::G0) } else { REPLACE_ORDERS.get(k.replace_order).and_then(|(g, _)| *g) };
    if let Some(order) = order {
        params["order"] = json!(order.as_str());
    }
    Ok(vec![("surface.tspline.replace".into(), params)])
}

pub fn commands(app: &SolveApp, k: &Tspline, inputs: &[SelInput]) -> Result<Vec<(String, Value)>, String> {
    if k.start == OPENING {
        return fill_command(app, k, inputs);
    }
    if k.start == FACE {
        return replace_command(app, k, inputs);
    }
    let degree = DEGREES.get(k.degree).map_or(3, |d| d.0);
    let n = sides(app, &k.sides)?;
    let along_x = spans(app, &k.spans_x, "ui.tspline.spans_x")?;
    // A polygon's kites read the squares along X only; the hidden Y count is not asked for.
    let along_y = if n == 4 { spans(app, &k.spans_y, "ui.tspline.spans_y")? } else { along_x };
    let mut params = json!({
        "size": [value(app, &k.width, ValueKind::Length, "ui.tspline.width")?, value(app, &k.height, ValueKind::Length, "ui.tspline.height")?],
        "spans": [along_x, along_y],
        "degree": degree,
        "centred": k.centred,
    });
    // Four sides is the command's own default: left out, as before the option.
    if n != 4 {
        params["sides"] = json!(n);
    }
    // The picked plane or planar face: the grid has no place before it.
    let sel = inputs.first().and_then(|i| i.items.first()).ok_or_else(|| tr!(app, "ui.tspline.pick_plane").to_string())?;
    params["plane"] = crate::dialogs::plane_value(&app.session, Some(sel)).ok_or_else(|| tr!(app, "ui.tspline.pick_plane").to_string())?;
    Ok(vec![("surface.tspline".into(), params)])
}

/// Whether two marks are one place: within a hair, as a click on a marker gives the reply's point.
fn same_place(a: cad_values::Vec3, b: cad_values::Vec3) -> bool {
    let d = a - b;
    d.x.abs().max(d.y.abs()).max(d.z.abs()) <= 1e-6 * (1.0 + a.x.abs().max(a.y.abs()).max(a.z.abs()))
}

/// What a click in an Opening finds: one of the form's own marks (by its place in the list), or a
/// marker of the preview's layout (a corner's square, a split point's tick) at its point.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Marker {
    Mark(usize),
    Corner(cad_values::Vec3),
    Tick(cad_values::Vec3),
}

/// A point of the reply.
fn reply_point(v: &Value) -> Option<cad_values::Vec3> {
    Some(cad_values::Vec3::new(v.get(0)?.as_f64()?, v.get(1)?.as_f64()?, v.get(2)?.as_f64()?))
}

/// The marker of an Opening at screen point `p`: the form's own marks first, then the preview's
/// layout's corners and split points.
fn marker_at(app: &SolveApp, proj: &crate::viewport::Proj, d: &crate::dialogs::Dialog, p: egui::Pos2) -> Option<Marker> {
    let Kind::Tspline(k) = &d.kind else { return None };
    if k.start != OPENING {
        return None;
    }
    let near = |c: cad_values::Vec3| proj.to_screen(c).filter(|s| s.is_finite()).is_some_and(|s| (s - p).length() <= LAYOUT_MARK + 3.0);
    if let Some(i) = k.marks.iter().position(|(m, _)| near(*m)) {
        return Some(Marker::Mark(i));
    }
    if !app.preview.active || app.preview.rolled_back {
        return None;
    }
    let layout = app.preview.report.as_ref().and_then(|r| r.get("layout"))?;
    let list = |key: &str| layout.get(key).and_then(Value::as_array).cloned().unwrap_or_default();
    list("corners")
        .iter()
        .filter_map(reply_point)
        .find(|c| near(*c))
        .map(Marker::Corner)
        .or_else(|| list("split_points").iter().filter_map(reply_point).find(|c| near(*c)).map(Marker::Tick))
}

/// The point on a picked rim edge at screen point `p` (the view's own pick there), while Mark
/// Corners is on: where a click marks a corner.
fn rim_point_at(app: &SolveApp, proj: &crate::viewport::Proj, d: &crate::dialogs::Dialog, p: egui::Pos2) -> Option<cad_values::Vec3> {
    let Kind::Tspline(k) = &d.kind else { return None };
    if k.start != OPENING || !k.marking {
        return None;
    }
    let rim = items(&d.inputs, 0);
    crate::viewport::pick(app, proj, p).iter().filter_map(crate::viewport::hit_sel).find_map(|x| match x {
        Sel::Edge { body, index, point } if rim.iter().any(|r| matches!(r, Sel::Edge { body: b, index: i, .. } if *b == body && *i == index)) => {
            Some(point)
        }
        _ => None,
    })
}

/// Whether the pointer at `p` is on an Opening's layout marker: a click there marks the rim, so the
/// view's own pick leaves it alone ([`crate::canvas::owns_pointer`]).
pub(crate) fn owns_pointer(app: &SolveApp, proj: &crate::viewport::Proj, p: egui::Pos2) -> bool {
    app.dialog.as_ref().is_some_and(|d| marker_at(app, proj, d, p).is_some() || rim_point_at(app, proj, d, p).is_some())
}

/// The side of a layout marker's square, and the half-length of a split point's tick, in points.
const LAYOUT_MARK: f32 = 4.0;

/// An Opening's layout on the canvas (step 3 design §9.2), from the preview's fill reply (the
/// preview runs `surface.tspline.fill` off the window thread and keeps its reply,
/// `crate::preview::PreviewState::report`): each corner of the rim a small square, a split point that
/// lies on a rim vertex a tick, and a corner in the degenerate band (the fill only touches there)
/// tinted, saying so when hovered. Split points inside an edge are not drawn: the reply does not
/// place them. Nothing shows until a preview of the fill has built.
pub(crate) fn overlay(app: &SolveApp, ui: &egui::Ui, painter: &egui::Painter, proj: &crate::viewport::Proj, d: &mut crate::dialogs::Dialog) {
    // A click in an Opening marks the rim: on a mark it cycles it, corner to straight to none; on
    // a corner's square it makes the corner straight; on a split point's tick it makes a corner
    // there; with Mark Corners on, on a picked rim edge it marks a corner at the point clicked. The
    // preview lays the rim out again with the marks.
    let clicked = ui.input(|i| i.pointer.primary_clicked().then(|| i.pointer.interact_pos()).flatten());
    let marker = clicked.and_then(|p| marker_at(app, proj, d, p));
    let on_rim = clicked.filter(|_| marker.is_none()).and_then(|p| rim_point_at(app, proj, d, p));
    if let Kind::Tspline(k) = &mut d.kind
        && k.start == OPENING
    {
        match (marker, on_rim) {
            (Some(Marker::Mark(i)), _) => match k.marks.get(i).map(|(_, corner)| *corner) {
                Some(true) => {
                    if let Some(m) = k.marks.get_mut(i) {
                        m.1 = false;
                    }
                }
                Some(false) => {
                    k.marks.remove(i);
                }
                None => {}
            },
            (Some(Marker::Corner(at)), _) => k.marks.push((at, false)),
            (Some(Marker::Tick(at)), _) => k.marks.push((at, true)),
            (None, Some(at)) if !k.marks.iter().any(|(m, _)| same_place(*m, at)) => k.marks.push((at, true)),
            _ => {}
        }
    }
    let Kind::Tspline(k) = &d.kind else { return };
    if !(k.start == OPENING || k.start == FACE) || !app.preview.active || app.preview.rolled_back {
        return;
    }
    let Some(layout) = app.preview.report.as_ref().and_then(|r| r.get("layout")) else { return };
    let t = solidcraft_theme::Tokens::get();
    let point =
        |v: &Value| -> Option<cad_values::Vec3> { Some(cad_values::Vec3::new(v.get(0)?.as_f64()?, v.get(1)?.as_f64()?, v.get(2)?.as_f64()?)) };
    let screen = |p: cad_values::Vec3| proj.to_screen(p).filter(|s| s.is_finite());
    let list = |key: &str| layout.get(key).and_then(Value::as_array).cloned().unwrap_or_default();
    // The reply's own points: a degenerate corner is one of the corners, given again.
    let touching: Vec<cad_values::Vec3> = list("degenerate_corners").iter().filter_map(|c| point(c.get("at")?)).collect();
    let pointer = ui.input(|i| i.pointer.hover_pos());
    let mut tip = false;
    for (n, c) in list("corners").iter().filter_map(point).enumerate() {
        let Some(at) = screen(c) else { continue };
        let tinted = touching.contains(&c);
        let r = LAYOUT_MARK;
        let square = vec![at + egui::vec2(-r, -r), at + egui::vec2(r, -r), at + egui::vec2(r, r), at + egui::vec2(-r, r)];
        let fill = if tinted { t.warning } else { t.surface_accent };
        painter.add(egui::Shape::convex_polygon(square, fill, egui::Stroke::new(1.0, t.viewport_top)));
        crate::scenario::publish_handle(&format!("tspline_fill:corner:{n}"), at);
        if tinted && pointer.is_some_and(|p| (p - at).length() <= r + 3.0) {
            tip = true;
        }
    }
    for (n, c) in list("split_points").iter().filter_map(point).enumerate() {
        let Some(at) = screen(c) else { continue };
        let r = LAYOUT_MARK;
        painter.line_segment([at + egui::vec2(-r, r), at + egui::vec2(r, -r)], egui::Stroke::new(2.0, t.surface_accent));
        crate::scenario::publish_handle(&format!("tspline_fill:split:{n}"), at);
    }
    // The form's own marks: a corner filled, a straight one hollow, drawn over the layout's markers
    // (they show before the preview has laid the rim out with them).
    for (n, (m, corner)) in k.marks.iter().enumerate() {
        let Some(at) = screen(*m) else { continue };
        let stroke = egui::Stroke::new(1.5, t.sel_vertex);
        if *corner {
            painter.circle(at, LAYOUT_MARK, t.sel_vertex, egui::Stroke::new(1.0, t.viewport_top));
        } else {
            painter.circle_stroke(at, LAYOUT_MARK, stroke);
        }
        crate::scenario::publish_handle(&format!("tspline_fill:mark:{n}"), at);
    }
    // A marker says it marks the rim; a corner where the fill only touches says that too.
    let on_marker = k.start == OPENING && pointer.is_some_and(|p| marker_at(app, proj, d, p).is_some());
    if (tip || on_marker) && !ui.input(|i| i.pointer.any_down()) {
        let id = egui::Id::unique("tspline_fill_touch_tip");
        let shown = egui::Tooltip::always_open(ui.ctx().clone(), painter.layer_id(), id, egui::PopupAnchor::Pointer);
        let touch = tr!(app, "ui.tspline.fill_touch_corner").to_string();
        let mark = tr!(app, "ui.tspline.mark_tip").to_string();
        let words = match (tip, on_marker) {
            (true, true) => format!("{touch}\n{mark}"),
            (true, false) => touch,
            _ => mark,
        };
        if let Some(shown) = crate::ui_kit::Container::show_tooltip(id, shown, |ui| ui.label(words)) {
            crate::scenario::publish_rect("tspline_fill:touch_tip", shown.response.rect);
        }
    }
}
