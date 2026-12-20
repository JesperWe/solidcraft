//! T-spline Surface (#446): a sheet shaped by a grid of control points, where a square of the grid
//! can be split on its own. `surface.tspline` makes a flat grid on a plane;
//! `surface.tspline.move_points` moves control points, `surface.tspline.split` splits grid squares
//! in four (or with `cut`, in two, along or across the row they make) and `surface.tspline.merge`
//! makes squares that form a rectangle one. The edits change the saved T-spline through
//! `timeline.edit`, so they share its write, its refresh and its refusal of a result that does not
//! build. The T-spline maths is solidcore's; the saved form and its edits are
//! `solidcraft_doc::tspline_surface`.
//!
//! `surface.tspline.attach` ties a side of the cage to a chain of another body's edges at G0, G1
//! or G2, or to sketch curves (planar or 3D) at G0, `surface.tspline.detach` unties it, and
//! `surface.tspline.continue` pins which face an attached edge with two faces continues. A body or
//! a sketch made after the T-spline in the timeline is refused, naming it, with the tip to move the
//! T-spline after it; the timeline is never reordered for the user.
//!
//! `surface.tspline.edge_order` gives one edge of an attached side's chain of edges its own
//! continuity (per-edge orders, step 3 design §5.3): the side is then tangent along some edges and
//! only touching along others, eased from one order to the next over about one cage square. The
//! edge is kept by its persistent name, as the chain's are; the side's own order takes the edge's
//! away again. A side along sketch curves takes Touch only. The net lists every edge of the
//! attached chains with the order it is met at (`chain_edges`). Where an edge has its own order,
//! the points the side locks are the build's, per piece of the chain, not the side's rows.
//!
//! `surface.tspline.weight` changes control points' weights, by one factor or each to a value,
//! within 1/8 to 8; `surface.tspline.weight_range` gives the factors that keep the cage well
//! formed, which the editor's weight ring clamps its drag to. With a side attached, every edit starts from the cage
//! as the sheet shown fits it (a rebuild fits the locked rows to the chains as they are now and
//! saves nothing), saves the cage as fitted after it, and a move refuses the points the
//! attachment locks; the net shows that same fitted cage.
//!
//! A cage may have several charts (T-spline Surface step 2): its squares are named in their chart
//! (`{chart, at}`, as the net lists them), and a side is a chart's side. A side of such a sheet is
//! a run of chart sides between two corners of the sheet (a polygon's side is two kites' sides):
//! attach, detach and continue take any chart side of it (`chart` beside `side`) and name it as it
//! is saved, by the run's lowest chart (`Definition::sheet_run`), which their replies give back
//! (`side`) and the net lists with each sheet side (`run`).
//!
//! `surface.tspline` with `sides` (3 to 8, 4 being the rectangle) makes a polygon of one chart per
//! side round a star point. The net lists the star points and the sheet's sides; a split of a
//! square in a star point's rings splits the rings round it, and the reply names that star point
//! (`round_star`).

use serde_json::{Value, json};
use solidcraft_doc::forms::Placement;
use solidcraft_doc::tspline_surface::{
    self as ts, AttachTo, AttachedCurve, Attachment, DEGREES, Definition, Edited, MAX_CHAIN_PICKS, MAX_POINTS, MAX_SIZE, MAX_SPANS, SIDES, Side,
    WeightChange,
};
use solidcraft_doc::{BodyName, FeatureKind, PlaneRef, Position, SketchId};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::Construction;
use solidcraft_kernel::Continuity;
use solidcraft_kernel::api::{Vec2, Vec3};
use solidcraft_kernel::tspline::{TAddedLine, TAttached, TDir, TFlip, TRowCut};

use super::CommandSpec;
use super::features::{add_feature, plane_param};
use crate::params::bad;
use crate::schema::features::FeatureResult;
use crate::schema::surface_tspline::{
    AttachCurve, AttachParams, ContinueParams, DetachParams, EdgeOrderParams, MovePointsParams, NetParams, SplitCut, SplitParams, SquarePick,
    SquaresParams, TsplineAttached, TsplineChainEdge, TsplineClosedLine, TsplineEdited, TsplineFlip, TsplineNet, TsplineParams, TsplineSheetSide,
    TsplineSide, TsplineSquare, TsplineStar, TsplineWeightRange, WeightParams, WeightRangeParams,
};
use crate::schema::types::Point3;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CREATE: TypedContract<TsplineParams> = TypedContract::new();
const MOVE: TypedContract<MovePointsParams> = TypedContract::new();
const SPLIT: TypedContract<SplitParams> = TypedContract::new();
const SQUARES: TypedContract<SquaresParams> = TypedContract::new();
const NET: TypedContract<NetParams> = TypedContract::new();
const ATTACH: TypedContract<AttachParams> = TypedContract::new();
const DETACH: TypedContract<DetachParams> = TypedContract::new();
const CONTINUE: TypedContract<ContinueParams> = TypedContract::new();
const EDGE_ORDER: TypedContract<EdgeOrderParams> = TypedContract::new();
const WEIGHT: TypedContract<WeightParams> = TypedContract::new();
const WEIGHT_RANGE: TypedContract<WeightRangeParams> = TypedContract::new();

/// What a move of a locked point is told.
const LOCKED: &str = "a locked point follows its attachment: detach the side to move it";
/// What an attachment to edges and curves at once is told.
const MIXED: &str = "A side attaches to a body's edges or to sketch curves, not both. Tip: include the edges in a 3D sketch (Include 3D Geometry) and pick them there with the curves.";

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("surface.tspline", "T-spline Surface", crate::checked!("surface.tspline", create))
        .begins_edit()
        .at("SURFACE", "CREATE")
        .icon("surface_tspline")
        .contract(&CREATE)
        .output(output_schema_for::<FeatureResult>)
        .params(
            "size: [width, height] in mm along the plane's x and y; plane?: an origin plane, a construction plane, or {origin, x_dir, y_dir} / {origin, normal} (default XY); spans?: [along x, along y] grid squares, 1 to 64 each (default [4, 4]); degree?: 1|3 (default 3: smooth; 1: flat squares with creases between); centred?: bool (default true: the grid's middle on the plane's origin; false: its corner); sides?: 3 to 8 (default 4, the rectangle; another number makes a regular polygon inscribed in the size's ellipse, a corner along +y, of one chart per side round a star point at its middle, each a kite of spans[0] × spans[0] squares, spans[1] not read; a cubic polygon needs 2 spans or more). A flat sheet whose control points you then move (`surface.tspline.move_points`) and whose squares you split (`surface.tspline.split`) and merge (`surface.tspline.merge`). name?, body_name?",
        ),
    CommandSpec::new("surface.tspline.move_points", "Move T-spline Points", crate::checked!("surface.tspline.move_points", move_points))
        .icon("surface_tspline")
        .contract(&MOVE)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; points: [[x,y,z]] world points, each picking the control point nearest it; by?: [dx,dy,dz] mm, one move for every picked point; to?: [[x,y,z]] one world point per pick, where it goes (give `by` or `to`). The grid does not change.",
        ),
    CommandSpec::new("surface.tspline.split", "Split T-spline Squares", crate::checked!("surface.tspline.split", split))
        .icon("surface_tspline_split")
        .contract(&SPLIT)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; squares: [[s, t] | {chart, at: [s, t]}] parameter points, each inside a grid square to split in four ([s, t] is in chart 0, a cage's only chart unless it has several; grid line k of a new grid has knot value k, so square (i, j) holds [i + 0.5, j + 0.5]). A cross goes in each square and nowhere else: the new points sit on the cage, halfway along the square's sides and at its middle, and no other point moves. The surface changes near the split, its outline included. cut?: both|lengthwise|crosswise (default both, in four): lengthwise and crosswise cut each square in two instead, by one line through its middle along or across the row the squares make (the way picked neighbours lie, beside it or across a join; for a square with none, along its longer pair of sides as the cage measures them), its 2 points halfway along the square's sides, so a row of squares beside an edge cut lengthwise gains one row of points parallel to it and no line across; squares that make no one row (an L, a block two wide) are refused, naming a square. A square in a star point's rings (a net square with `star` set) splits every square within two rings of its cluster's star points instead (once per cluster with a cut), and the cage is closed to analysis-suitability after it; the reply's `round_star` names each such star point and `closed` the lines added.",
        ),
    CommandSpec::new("surface.tspline.merge", "Merge T-spline Squares", crate::checked!("surface.tspline.merge", merge))
        .icon("surface_tspline_merge")
        .contract(&SQUARES)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; squares: [[s, t] | {chart, at: [s, t]}] parameter points, one inside each of two or more grid squares of one chart that together make a rectangle. The grid lines inside it go, with their points; no other point moves, so merging a split square's four quarters gives back the grid before the split. One square in a star point's rings is enough: it merges the cluster's last ring split back, and is refused, naming the star point, when it cannot. With a side attached, a merge of part of a line that runs on through the side's band, which the side's rule would put straight back, is refused with a tip rather than kept as a change that changes nothing.",
        ),
    CommandSpec::new("surface.tspline.net", "Read T-spline Net", crate::checked!("surface.tspline.net", read_net))
        .icon("surface_tspline")
        .noundo()
        .read_only()
        .contract(&NET)
        .output(output_schema_for::<TsplineNet>)
        .params(
            "feature: id|name of a T-spline Surface. Returns its control points in world coordinates (with a side attached, as the sheet shown fits them to the chains), the net's lines between them, and each grid square a refinement can split, by the parameter point at its middle and the surface's point there, with its chart and the star point in whose rings it lies (null elsewhere); stars: [{point, valence}], the star points, none unless the cage has several charts; sides: [{chart, side, run, points}], the sheet's sides, each chart side not joined to another with the cage points along it and run: {chart, side}, the side of the sheet it lies on as attach names it (chart sides with the same run are one side of the sheet; null for a loop round a ring, which does not attach yet); locked: one flag per point, set where an attached side sets the point; weights: one per point; attached: [{chart, side, order, to: edges|curves}]; flips: [{chart, side, at, into, faces: [continued, other], pinned}], one per attached edge with two faces at g1 and g2 (the face it continues), in world coordinates; chain_edges: [{chart, side, at, order, own}], every edge of the attached chains of edges once, at its middle in world coordinates, with the order the side meets it at, own where surface.tspline.edge_order gave it one; attachable: [body names], the bodies a side may attach to, those in the model before the feature in the timeline; attachable_sketches: [sketch ids], the sketches whose curves a side may attach to, likewise.",
        ),
    CommandSpec::new("surface.tspline.attach", "Attach T-spline Side", crate::checked!("surface.tspline.attach", attach))
        .icon("surface_tspline")
        .contract(&ATTACH)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; side: s0|s1|t0|t1 (s0 the first grid line along s, s1 the last; t0, t1 the same along t); chart?: the chart whose side it is (default 0; on a cage of several charts, any chart side of a side of the sheet names the whole side, a run of chart sides between two corners of the sheet, saved and replied as `side: {chart, side}` by the run's lowest chart, as the net's `sides[].run`); edges?: [[x,y,z]] world points on an open chain of another body's edges, one or more per edge (left out, an attached side keeps its body, edges and pinned faces and only its order changes; a side not attached needs them); order: g0|g1|g2 (g0: the side runs along the chain; g1: also tangent to the faces beside it; g2: also matching their curvature; the orders the kernel builds, g0 only where the cage is linear across the side: s0 and s1 by its degree along s, t0 and t1 along t, and g0 only for sketch curves); body?: the body whose edges they are (default: the body with an edge at the first point); it must be in the model before the T-spline in the timeline (the net's `attachable`): a body made after it is refused, naming the feature that makes it, and the T-spline is never moved for you; curves?: [{sketch: id|name, curve: id}] sketch curves (planar or 3D) the side runs along at g0, in place of `edges` and `body` (not both), in any order and either way round, running end to end as one open chain, each sketch in the model before the T-spline (the net's `attachable_sketches`), each curve kept by its sketch and id so the side follows edits of the sketch. Sets or replaces that side's attachment. The cage is refined where the side needs it (the surface does not change), then the points along the side are fitted to the chain and saved as fitted; they follow the chain on every rebuild and are locked against moves. The chain's edges are kept by their persistent names, as a fillet keeps its edges, so the side follows any change that keeps them; an edge that is gone fails the sheet, asking for the side's edges to be picked again.",
        ),
    CommandSpec::new("surface.tspline.detach", "Detach T-spline Side", crate::checked!("surface.tspline.detach", detach))
        .icon("surface_tspline")
        .contract(&DETACH)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; side: s0|s1|t0|t1, an attached side; chart?: its chart (default 0; any chart side of the side of the sheet, as for attach). Unties it: its points stay where the sheet shown has them, fitted to the chain as it is now, and can be moved again.",
        ),
    CommandSpec::new("surface.tspline.continue", "Choose T-spline Continued Face", crate::checked!("surface.tspline.continue", continue_face))
        .icon("surface_tspline")
        .contract(&CONTINUE)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; side: s0|s1|t0|t1, a side attached at g1 or g2; chart?: its chart (default 0; any chart side of the side of the sheet, as for attach); edge: [x,y,z] world point near an edge of its chain with two faces beside it (the edge whose widget in surface.tspline.net's flips is nearest); face: [x,y,z] a world point near the face that edge should continue (the nearer of its two), or null to clear the pin and let the edge continue the face chosen automatically.",
        ),
    CommandSpec::new("surface.tspline.edge_order", "Set T-spline Edge Continuity", crate::checked!("surface.tspline.edge_order", edge_order))
        .icon("surface_tspline")
        .contract(&EDGE_ORDER)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; side: s0|s1|t0|t1, a side attached to a body's edges; chart?: its chart (default 0; any chart side of the side of the sheet, as for attach); edge: [x,y,z] world point on an edge of its chain (the net's chain_edges[].at); order: g0|g1|g2, how the side meets the faces beside that edge alone (the orders attach builds; g1 and g2 where the cage is cubic across the side). The side is eased from one edge's order to the next over about one cage square past the vertex between them, so it stays smooth there; every other edge keeps its order. The side's own order takes the edge's own order away. The edge is kept by its persistent name, as the chain's edges are, so it keeps its order through upstream changes that keep it, and an edge the chain no longer holds loses it. A side along sketch curves takes g0 only: a higher order is refused with the reason.",
        ),
    CommandSpec::new("surface.tspline.weight", "Weight T-spline Points", crate::checked!("surface.tspline.weight", weight))
        .icon("surface_tspline")
        .contract(&WEIGHT)
        .output(output_schema_for::<TsplineEdited>)
        .params(
            "feature: id|name of a T-spline Surface; points: [[x,y,z]] world points, each picking the control point nearest it (not one an attached side locks); by?: one factor for every picked point's weight, more than 0 (above 1 pulls the surface towards the points, below 1 loosens it); to?: [w] one new weight per pick (give `by` or `to`). Weights go from 1/8 to 8, the hidden frame points' included; surface.tspline.weight_range gives the factors that keep the cage well formed. Each point keeps its place; the hidden frame points beyond the edge take their share, so the sheet's edge follows its edge points. The grid does not change.",
        ),
    CommandSpec::new("surface.tspline.weight_range", "Read T-spline Weight Range", crate::checked!("surface.tspline.weight_range", read_weight_range))
        .icon("surface_tspline")
        .noundo()
        .read_only()
        .contract(&WEIGHT_RANGE)
        .output(output_schema_for::<TsplineWeightRange>)
        .params(
            "feature: id|name of a T-spline Surface; points: [[x,y,z]] world points, each picking the control point nearest it (not one an attached side locks). Returns {min, max}: the factors surface.tspline.weight's `by` may scale those points' weights by, every weight staying within 1/8 to 8 and the cage well formed (exact to rounding).",
        ),
];

/// `surface.tspline`: a flat grid on a plane.
fn create(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline";
    let q: TsplineParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    if q.size.iter().any(|w| !(w.is_finite() && *w > 0.0 && *w <= MAX_SIZE)) {
        return Err(bad(cmd, format!("`size` must be a width and a height, each more than 0 and at most {MAX_SIZE} mm")));
    }
    let spans = q.spans.unwrap_or([4, 4]);
    if spans.iter().any(|n| !(1..=MAX_SPANS).contains(n)) {
        return Err(bad(cmd, format!("`spans` must be two whole numbers from 1 to {MAX_SPANS}")));
    }
    let degree = q.degree.unwrap_or(3);
    if !DEGREES.contains(&degree) {
        return Err(bad(cmd, "`degree` must be 1 or 3"));
    }
    let sides = q.sides.unwrap_or(4);
    if !SIDES.contains(&sides) {
        return Err(bad(cmd, format!("`sides` must be a whole number from {} to {}", SIDES.start(), SIDES.end())));
    }
    let plane = match p.get("plane") {
        None | Some(Value::Null) => PlaneRef::Origin { name: "XY".into() },
        Some(v) => plane_param(s, Some(v), cmd)?,
    };
    let st = s.model.state();
    // An explicit plane (a picked face's) is in world coordinates already; an origin or
    // construction plane is the active component's, placed where that component is shown.
    let frame = if matches!(plane, PlaneRef::Custom { .. }) { 0 } else { s.active_component };
    let pl = solidcraft_doc::occurrence_mirror::world_plane(&s.doc, Some(&st), &plane, frame).map_err(|e| bad(cmd, e.to_string()))?;
    // The grid's corner on the plane: its origin, or half the size back along x and y.
    let corner = if q.centred.unwrap_or(true) { pl.to_world(Vec2::new(-q.size[0] / 2.0, -q.size[1] / 2.0)) } else { pl.origin };
    let placement = Placement { origin: corner, axes: [pl.x, pl.y, pl.normal()] };
    // A polygon is placed in the same box as a rectangle of its size (`Definition::polygon`).
    let definition =
        if sides == 4 { Definition::flat(placement, q.size, spans, degree) } else { Definition::polygon(placement, sides, q.size, spans[0], degree) }
            .map_err(|e| bad(cmd, e.to_string()))?;
    add_feature(s, p, FeatureKind::SurfaceTspline { definition: Box::new(definition), attached: Vec::new() })
}

/// A T-spline Surface feature as the edits read it.
struct Found {
    id: u64,
    name: String,
    /// The component that holds it.
    component: u64,
    definition: Definition,
    /// Its attached sides, each named by its run (`Definition::read_by_run`).
    attached: Vec<Attachment>,
    /// Where that component is placed in the world: from the feature's frame into the world.
    frame: solidcraft_doc::Mat,
    /// From the world into the feature's frame.
    to_frame: solidcraft_doc::Mat,
}

/// The T-spline Surface `p` names.
fn tspline_feature(s: &Session, p: &Value, cmd: &str) -> Result<Found> {
    let id = super::edit::feature_id(s, p.get("feature"), cmd)?;
    tspline_in_world(s, id, cmd)
}

/// Feature `id`'s T-spline and attachments, and where the component that holds it is placed in
/// the world.
fn tspline_in_world(s: &Session, id: u64, cmd: &str) -> Result<Found> {
    let f = s.doc.feature(id).ok_or_else(|| bad(cmd, "`feature`: no such feature"))?;
    let FeatureKind::SurfaceTspline { definition, attached } = &f.kind else {
        return Err(bad(cmd, format!("`feature`: {} is not a T-spline Surface", f.name)));
    };
    let frame = if f.component == s.active_component {
        s.active_component_frame()
    } else {
        s.occurrence_placement(&s.doc.first_path(f.component)).map_or(solidcraft_doc::IDENTITY, |o| o.world)
    };
    let to_frame = solidcraft_doc::mat_inverse(&frame).ok_or_else(|| bad(cmd, "the feature's component is placed by a transform with no inverse"))?;
    // Each side read by its run's name, as attach saves it, so one saved under another name of its
    // run (a file written by hand, `timeline.edit`) is found by either, and the net lists it so.
    let attached = definition.read_by_run(attached);
    Ok(Found { id, name: f.name.clone(), component: f.component, definition: (**definition).clone(), attached, frame, to_frame })
}

/// The side `v` names.
fn side_param(v: &str, cmd: &str) -> Result<Side> {
    Side::parse(v).ok_or_else(|| bad(cmd, "`side` must be s0, s1, t0 or t1"))
}

/// The side of the sheet that `side` of chart `chart` (default 0) lies on, named as an attachment
/// is saved: by its run's lowest chart and that chart's side (`Definition::sheet_run`). On a cage
/// of one chart, chart 0's side is its own, as before charts; any other chart, a joined side and a
/// loop round a ring are the kernel's to refuse.
fn chart_param(f: &Found, chart: Option<usize>, side: Side, cmd: &str) -> Result<(usize, Side)> {
    let chart = chart.unwrap_or(0);
    if chart == 0 && f.definition.charts.is_empty() && f.definition.joins.is_empty() {
        return Ok((0, side));
    }
    f.definition.sheet_run(chart, side).map_err(|e| bad(cmd, e.to_string()))
}

/// The lines the closure to analysis-suitability added, as the reply lists them.
fn closed_lines(lines: &[TAddedLine]) -> Vec<TsplineClosedLine> {
    lines
        .iter()
        .map(|l| TsplineClosedLine {
            chart: l.chart,
            along: match l.along {
                TDir::S => "s",
                TDir::T => "t",
            }
            .into(),
            at: l.at,
            range: l.range,
        })
        .collect()
}

/// The sheet of `f` with its sides tied by `attached`, built once in the model just before it.
fn build(s: &mut Session, cmd: &str, f: &Found, definition: &Definition, attached: &[Attachment]) -> Result<TAttached<solidcraft_kernel::Body>> {
    // The chains are read from the model as it is, with every edit before this one.
    s.flush_deferred_edits();
    let st = s.model.state_before(f.id);
    ts::build_attached(&s.doc, &st, f.component, definition, attached).map_err(|e| bad(cmd, e.to_string()))
}

/// `attached` with the names it lacks given (`ts::named`): the persistent names of the chains'
/// edges and of the pins' edges and faces, read from the model just before `f`, by which every
/// rebuild finds them again.
fn named(s: &mut Session, cmd: &str, f: &Found, attached: &[Attachment]) -> Result<Vec<Attachment>> {
    s.flush_deferred_edits();
    let st = s.model.state_before(f.id);
    ts::named(&s.doc, &st, f.component, attached).map_err(|e| bad(cmd, e.to_string()))
}

/// The cage of `f` as the sheet shown is built: with a side attached, fitted again to the chains as
/// they are now (a rebuild fits the locked rows and saves nothing, so the saved cage keeps only the
/// last edit's fit); else as saved.
fn current_cage(s: &mut Session, cmd: &str, f: &Found) -> Result<Definition> {
    current_cage_locks(s, cmd, f).map(|(cage, _)| cage)
}

/// Whether `attached` gives an edge its own order: the points it locks are then the build's, per
/// piece of the chain (an edge at Touch beside one at Tangent locks fewer rows), not the sides'
/// rows at their highest order, which would refuse points the net shows free.
fn per_edge(attached: &[Attachment]) -> bool {
    attached.iter().any(|a| !a.edge_orders.is_empty())
}

/// [`current_cage`], with the points that build locks where an edge has its own order ([`per_edge`]);
/// `None` otherwise, where `Definition::locked` says the same from the sides' rows.
fn current_cage_locks(s: &mut Session, cmd: &str, f: &Found) -> Result<(Definition, Option<Vec<bool>>)> {
    if f.attached.is_empty() {
        return Ok((f.definition.clone(), None));
    }
    let made = build(s, cmd, f, &f.definition, &f.attached)?;
    let locked = per_edge(&f.attached).then(|| made.locked.clone());
    let cage = f.definition.fitted(made.cage).map_err(|e| bad(cmd, e.to_string()))?;
    // A mask of another length would leave every point free: refused, as `shown` refuses it.
    if locked.as_ref().is_some_and(|l| l.len() != cage.points.len()) {
        return Err(bad(cmd, "the attached sheet's locked points do not match its cage"));
    }
    Ok((cage, locked))
}

/// Feature `id`'s control net in world coordinates (the T-spline Surface editor draws it).
pub fn net(s: &Session, id: u64) -> Result<TsplineNet> {
    let cmd = "surface.tspline.net";
    let f = tspline_in_world(s, id, cmd)?;
    let frame = f.frame;
    let world = |p: Vec3| -> [f64; 3] {
        let w = solidcraft_doc::apply_point(&frame, p);
        [w.x, w.y, w.z]
    };
    let towards = |v: Vec3| -> [f64; 3] {
        let w = solidcraft_doc::apply_vector(&frame, v);
        [w.x, w.y, w.z]
    };
    let before = s.model.state_before(id);
    let (definition, locked, flips) = shown(s, &f);
    let definition = &definition;
    // The lines, squares, frame points, star points and sides from one build of the cage.
    let net = definition.net().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(TsplineNet {
        feature: id,
        degree: definition.degree,
        points: definition.placed_points().into_iter().map(world).collect(),
        frame: net.frame.iter().enumerate().filter(|(_, h)| **h).map(|(k, _)| k).collect(),
        lines: net.lines,
        squares: net
            .squares
            .into_iter()
            .map(|q| TsplineSquare { at: q.at, point: world(q.point), outline: q.outline, chart: q.chart, star: q.star })
            .collect(),
        stars: net.stars.into_iter().map(|q| TsplineStar { point: q.point, valence: q.valence }).collect(),
        sides: net
            .sides
            .into_iter()
            .map(|q| TsplineSide {
                chart: q.chart,
                side: Side::from_kernel(q.side).as_str().into(),
                run: q.run.map(|(chart, side)| sheet_side(chart, Side::from_kernel(side))),
                points: q.points,
            })
            .collect(),
        locked,
        weights: definition.weights.clone(),
        attached: f
            .attached
            .iter()
            .map(|a| TsplineAttached {
                chart: a.chart,
                side: a.side.as_str().into(),
                order: a.order.as_str().into(),
                to: if a.body().is_some() { "edges" } else { "curves" }.into(),
            })
            .collect(),
        flips: flips
            .into_iter()
            .map(|q| {
                let [continued, other] = q.faces;
                TsplineFlip {
                    chart: q.chart,
                    side: Side::from_kernel(q.side).as_str().into(),
                    at: world(q.at),
                    into: towards(q.into),
                    faces: [world(continued), world(other)],
                    pinned: q.pinned,
                }
            })
            .collect(),
        chain_edges: ts::chain_edges(&s.doc, &before, f.component, &f.attached)
            .into_iter()
            .map(|e| TsplineChainEdge { chart: e.chart, side: e.side.as_str().into(), at: world(e.at), order: e.order.as_str().into(), own: e.own })
            .collect(),
        // The bodies and sketches the sheet is built among: a side attaches to these and no others.
        attachable: before.bodies.iter().filter(|b| !b.body.is_mesh()).map(|b| b.name.clone()).collect(),
        attachable_sketches: before.sketches.iter().map(|k| k.feature).collect(),
    })
}

/// The cage of `f` as the sheet shown is built, from the model just before it, with its locked
/// points and its flip widgets: with a side attached, fitted to the chains as they are now (a
/// rebuild fits the locked rows, and the saved cage keeps only the last edit's fit, so a chain that
/// moved since leaves it behind). A saved attachment the kernel refuses still gives the saved cage:
/// no point locked, no widget.
fn shown(s: &Session, f: &Found) -> (Definition, Vec<bool>, Vec<TFlip>) {
    let built = if f.attached.is_empty() {
        None
    } else {
        let before = s.model.state_before(f.id);
        ts::build_attached(&s.doc, &before, f.component, &f.definition, &f.attached).ok().and_then(|made| {
            let TAttached { cage, locked, flips, .. } = made;
            let fitted = f.definition.fitted(cage).ok()?;
            (locked.len() == fitted.points.len()).then_some((fitted, locked, flips))
        })
    };
    built.unwrap_or_else(|| (f.definition.clone(), vec![false; f.definition.points.len()], Vec::new()))
}

/// `surface.tspline.net`: the control net, as `net` gives it.
fn read_net(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.net";
    let id = super::edit::feature_id(s, p.get("feature"), cmd)?;
    serde_json::to_value(net(s, id)?).map_err(|e| bad(cmd, e.to_string()))
}

/// A side of the sheet as a reply names it: `{chart, side}`.
fn sheet_side(chart: usize, side: Side) -> TsplineSheetSide {
    TsplineSheetSide { chart, side: side.as_str().into() }
}

/// What an edit did besides what it was asked, for its reply: the lines added to close the cage
/// to analysis-suitability and the star points whose rings were split; and the side attach, detach
/// or continue named, as saved.
#[derive(Default)]
struct Besides {
    closed: Vec<TAddedLine>,
    round_star: Vec<usize>,
    side: Option<(usize, Side)>,
}

impl Besides {
    /// What `edits` did, in order: a split's own, then the attachment rule's after it.
    fn of(edits: &[&Edited]) -> Besides {
        Besides {
            closed: edits.iter().flat_map(|e| e.closed.iter().copied()).collect(),
            round_star: edits.iter().flat_map(|e| e.round_star.iter().copied()).collect(),
            side: None,
        }
    }

    /// These, with the side the edit named.
    fn on(self, chart: usize, side: Side) -> Besides {
        Besides { side: Some((chart, side)), ..self }
    }
}

/// Write `definition` into feature `f` through `timeline.edit`, with `attached` when the edit
/// changes the attachments, and say what it is now, with what the edit did besides (`besides`).
fn write(s: &mut Session, cmd: &str, f: &Found, definition: &Definition, attached: Option<&[Attachment]>, besides: &Besides) -> Result<Value> {
    let mut set = serde_json::Map::new();
    set.insert("definition".into(), serde_json::to_value(definition).map_err(|e| bad(cmd, e.to_string()))?);
    if let Some(attached) = attached {
        set.insert("attached".into(), serde_json::to_value(attached).map_err(|e| bad(cmd, e.to_string()))?);
    }
    let edit = super::find_command("timeline.edit").ok_or_else(|| bad(cmd, "timeline.edit"))?;
    (edit.run)(s, &json!({"feature": f.id, "set": Value::Object(set)}))?;
    reply(cmd, f, definition, besides)
}

/// What an edit of feature `f` to `definition` says it is now, with what it did besides.
fn reply(cmd: &str, f: &Found, definition: &Definition, besides: &Besides) -> Result<Value> {
    let reply = TsplineEdited {
        feature: f.id,
        edited: f.name.clone(),
        points: definition.points.len(),
        lines: [definition.s.len(), definition.t.len()],
        closed: closed_lines(&besides.closed),
        round_star: besides.round_star.clone(),
        side: besides.side.map(|(chart, side)| sheet_side(chart, side)),
    };
    serde_json::to_value(reply).map_err(|e| bad(cmd, e.to_string()))
}

/// Write `definition` and `attached` into feature `f`: with a side attached, the cage as the
/// kernel fits it to the chains (the saved cage keeps the last fit, design §1). `attached` is
/// written when `changed`; `besides` is what the edit did besides, for the reply.
fn write_fitted(
    s: &mut Session,
    cmd: &str,
    f: &Found,
    definition: Definition,
    attached: &[Attachment],
    changed: bool,
    besides: &Besides,
) -> Result<Value> {
    let definition = if attached.is_empty() {
        definition
    } else {
        let made = build(s, cmd, f, &definition, attached)?;
        definition.fitted(made.cage).map_err(|e| bad(cmd, e.to_string()))?
    };
    write(s, cmd, f, &definition, changed.then_some(attached), besides)
}

/// `surface.tspline.move_points`: move the picked control points by one vector, or each to a point.
fn move_points(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.move_points";
    let q: MovePointsParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    if q.points.is_empty() || q.points.len() > MAX_POINTS {
        return Err(bad(cmd, format!("`points` must pick 1 to {MAX_POINTS} control points")));
    }
    // The picks take the points the net shows: the cage as the sheet is built now.
    let (current, built_locks) = current_cage_locks(s, cmd, &f)?;
    let (definition, to_frame) = (&current, f.to_frame);
    let placed = definition.placed_points();
    let picked = picks(definition, &to_frame, &q.points, cmd)?;
    if !f.attached.is_empty() {
        let locked = match built_locks {
            Some(locked) => locked,
            None => definition.locked(&f.attached).map_err(|e| bad(cmd, e.to_string()))?,
        };
        if picked.iter().any(|&k| locked.get(k).copied().unwrap_or(false)) {
            return Err(bad(cmd, LOCKED));
        }
    }
    let moves: Vec<(usize, Vec3)> = match (&q.by, &q.to) {
        (Some(by), None) => {
            let v = solidcraft_doc::apply_vector(&to_frame, by.0);
            picked.iter().map(|&k| (k, v)).collect()
        }
        (None, Some(to)) => {
            if to.len() != picked.len() {
                return Err(bad(cmd, "`to` must give one point for each pick in `points`"));
            }
            let mut out = Vec::with_capacity(to.len());
            for (&k, target) in picked.iter().zip(to) {
                let from = placed.get(k).copied().ok_or_else(|| bad(cmd, "a picked control point is missing"))?;
                out.push((k, solidcraft_doc::apply_point(&to_frame, target.0) - from));
            }
            out
        }
        _ => return Err(bad(cmd, "give `by` (one move for every point) or `to` (a point for each), not both")),
    };
    let moved = definition.moved(&moves).map_err(|e| bad(cmd, e.to_string()))?;
    let attached = f.attached.clone();
    write_fitted(s, cmd, &f, moved, &attached, false, &Besides::default())
}

/// The control points of `definition` (the cage as the sheet shown is built) that the world
/// points `points` pick, each the nearest one that is not a frame point; two picks of one point are
/// refused.
fn picks(definition: &Definition, to_frame: &solidcraft_doc::Mat, points: &[Point3], cmd: &str) -> Result<Vec<usize>> {
    let mut picked: Vec<usize> = Vec::with_capacity(points.len());
    for at in points {
        let k =
            definition.nearest_point(solidcraft_doc::apply_point(to_frame, at.0)).ok_or_else(|| bad(cmd, "the T-spline has no control points"))?;
        if picked.contains(&k) {
            return Err(bad(cmd, format!("two picks reach the same control point (number {k}): pick each point once")));
        }
        picked.push(k);
    }
    Ok(picked)
}

/// What a weight change or range of a locked point is told.
const LOCKED_WEIGHT: &str = "This point follows the attached side, so its weight is fixed. Tip: detach the side to change it.";

/// `surface.tspline.weight`: change the picked control points' weights by one factor, or each to a
/// value; each keeps its place, and the hidden frame points take their share.
fn weight(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.weight";
    let q: WeightParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    if q.points.is_empty() || q.points.len() > MAX_POINTS {
        return Err(bad(cmd, format!("`points` must pick 1 to {MAX_POINTS} control points")));
    }
    let change = match (q.by, q.to.as_deref()) {
        (Some(by), None) => WeightChange::By(by),
        (None, Some(to)) => WeightChange::To(to),
        _ => return Err(bad(cmd, "give `by` (one factor for every point) or `to` (a weight for each), not both")),
    };
    // The picks take the points the net shows: the cage as the sheet is built now. The locked
    // points are refused by the definition, naming the side that locks them; where an edge has
    // its own order, only those the build locks, which the sides' rows would overstate.
    let (current, built_locks) = current_cage_locks(s, cmd, &f)?;
    let picked = picks(&current, &f.to_frame, &q.points, cmd)?;
    let weighted = current.weighted(&picked, change, &f.attached, built_locks.as_deref(), &f.frame).map_err(|e| bad(cmd, e.to_string()))?;
    let attached = f.attached.clone();
    write_fitted(s, cmd, &f, weighted, &attached, false, &Besides::default())
}

/// The factors the weights of `definition`'s control points `picked` may be scaled by, a point
/// `attached` locks refused: by `built_locks` where given (an edge with its own order,
/// [`per_edge`]), else by the sides' rows. Where an edge has its own order and no build was made
/// (the editor's read on the window thread), the locks are not checked here: the editor offers
/// only the points the net shows free, and `surface.tspline.weight` checks them again.
fn range_of(
    definition: &Definition,
    attached: &[Attachment],
    built_locks: Option<&[bool]>,
    picked: &[usize],
    cmd: &str,
) -> Result<TsplineWeightRange> {
    let locked = match built_locks {
        Some(locked) => locked.to_vec(),
        None if attached.is_empty() || per_edge(attached) => Vec::new(),
        None => definition.locked(attached).map_err(|e| bad(cmd, e.to_string()))?,
    };
    if picked.iter().any(|&k| locked.get(k).copied().unwrap_or(false)) {
        return Err(bad(cmd, LOCKED_WEIGHT));
    }
    let r = definition.weight_range(picked).map_err(|e| bad(cmd, e.to_string()))?;
    Ok(TsplineWeightRange { min: r.min, max: r.max })
}

/// `surface.tspline.weight_range`: the factors the picked control points' weights may be scaled by.
fn read_weight_range(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.weight_range";
    let q: WeightRangeParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    if q.points.is_empty() || q.points.len() > MAX_POINTS {
        return Err(bad(cmd, format!("`points` must pick 1 to {MAX_POINTS} control points")));
    }
    let (current, built_locks) = current_cage_locks(s, cmd, &f)?;
    let picked = picks(&current, &f.to_frame, &q.points, cmd)?;
    serde_json::to_value(range_of(&current, &f.attached, built_locks.as_deref(), &picked, cmd)?).map_err(|e| bad(cmd, e.to_string()))
}

/// The factors the weights of feature `id`'s control points `picked` (indices into the net's
/// `points`) may be scaled by: what the editor's weight ring clamps its drag to, read as the drag
/// starts on the window thread. It reads the saved cage, without building the sheet: a fit to the
/// chains moves only locked points, and the range depends on the grid, the weights and the frame
/// shares alone, which the fit keeps (and attach saves the rule's grid), so the answer is the
/// shown cage's, at the cost of the cage's own checks.
pub fn weight_range(s: &Session, id: u64, picked: &[usize]) -> Result<TsplineWeightRange> {
    let cmd = "surface.tspline.weight_range";
    let f = tspline_in_world(s, id, cmd)?;
    if picked.is_empty() || picked.len() > MAX_POINTS {
        return Err(bad(cmd, format!("pick 1 to {MAX_POINTS} control points")));
    }
    range_of(&f.definition, &f.attached, None, picked, cmd)
}

/// The squares `picks` names, each `(chart, [s, t])`, checked, and the feature `p` names. A chart
/// the cage does not have is the kernel's to refuse.
fn squares(s: &Session, p: &Value, picks: Vec<SquarePick>, cmd: &str) -> Result<(Found, Vec<(usize, [f64; 2])>)> {
    let f = tspline_feature(s, p, cmd)?;
    let picked: Vec<(usize, [f64; 2])> = picks.into_iter().map(|q| q.chart_and_at()).collect();
    if picked.iter().flat_map(|(_, at)| at).any(|x| !x.is_finite()) {
        return Err(bad(cmd, "`squares` must be parameter points [s, t] of finite numbers"));
    }
    Ok((f, picked))
}

/// `surface.tspline.split`: split the grid squares that hold the given parameter points in four,
/// or with `cut` in two, along or across the row they make. With a side attached, the cage is
/// refined again where the side needs it.
fn split(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.split";
    let q: SplitParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let (f, picked) = squares(s, p, q.squares, cmd)?;
    // The split's own ring splits and closure, then the attachment rule's on its result. At most
    // one of the two reports anything: a split that splits a ring closes the cage after it, so the
    // rule finds it suitable already, and one that does not leaves no report of its own. So the
    // indices given are the saved cage's.
    let cage = current_cage(s, cmd, &f)?;
    let split = match q.cut.unwrap_or_default() {
        SplitCut::Both => cage.split_report(&picked),
        SplitCut::Lengthwise => cage.split_in_two(&picked, TRowCut::Lengthwise),
        SplitCut::Crosswise => cage.split_in_two(&picked, TRowCut::Crosswise),
    }
    .map_err(|e| bad(cmd, e.to_string()))?;
    let ruled = split.definition.attach_rule_closed(&f.attached).map_err(|e| bad(cmd, e.to_string()))?;
    let besides = Besides::of(&[&split, &ruled]);
    let attached = f.attached.clone();
    write_fitted(s, cmd, &f, ruled.definition, &attached, false, &besides)
}

/// `surface.tspline.merge`: make the grid squares that hold the given parameter points one. With
/// a side attached, the cage is refined again where the side needs it, and a merge that refinement
/// would undo is refused with a tip (`Definition::merge_ruled`).
fn merge(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.merge";
    let q: SquaresParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let (f, picked) = squares(s, p, q.squares, cmd)?;
    let ruled = current_cage(s, cmd, &f)?.merge_ruled(&picked, &f.attached).map_err(|e| bad(cmd, e.to_string()))?;
    let besides = Besides::of(&[&ruled]);
    let attached = f.attached.clone();
    write_fitted(s, cmd, &f, ruled.definition, &attached, false, &besides)
}

/// `surface.tspline.attach`: tie a side of the cage to a chain of another body's edges, or at G0
/// to sketch curves.
fn attach(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.attach";
    let q: AttachParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    let (chart, side) = chart_param(&f, q.chart, side_param(&q.side, cmd)?, cmd)?;
    let order = crate::params::continuity(cmd, p.get("order"), "`order`", Construction::TsplineAttach)?;
    let saved = f.attached.iter().find(|a| a.side == side && a.chart == chart);
    let tie = match (&q.edges, &q.curves, saved) {
        (Some(_), Some(_), _) => return Err(bad(cmd, MIXED)),
        // A change of order: the side keeps its chain and pinned faces, kept in the feature's
        // frame as saved. A side along curves stays at G0.
        (None, None, Some(saved)) => {
            if q.body.is_some() {
                return Err(bad(cmd, "`body` goes with `edges`: give both to attach the side to other edges"));
            }
            if saved.body().is_none() && order > Continuity::G0 {
                return Err(bad(cmd, ts::curves_touch_only(chart, side)));
            }
            Attachment { order, ..saved.clone() }
        }
        (None, None, None) => {
            return Err(bad(cmd, format!("pick the edges or curves to attach the side to: {} is not attached", ts::side_name(chart, side))));
        }
        (None, Some(picked), _) => {
            if q.body.is_some() {
                return Err(bad(cmd, MIXED));
            }
            if order > Continuity::G0 {
                return Err(bad(cmd, ts::curves_touch_only(chart, side)));
            }
            let curves = curve_params(s, &f, picked, p, cmd)?;
            Attachment { side, chart, to: AttachTo::Curves { curves }, order, pins: Vec::new(), edge_orders: Vec::new() }
        }
        (Some(picks), None, _) => {
            if picks.is_empty() || picks.len() > MAX_CHAIN_PICKS {
                return Err(bad(cmd, format!("`edges` must list 1 to {MAX_CHAIN_PICKS} points on the chain's edges")));
            }
            // The picks are kept in the feature's frame, where the sheet is built.
            let edges: Vec<Vec3> = picks.iter().map(|e| solidcraft_doc::apply_point(&f.to_frame, e.0)).collect();
            if edges.iter().any(|e| !e.is_finite()) {
                return Err(bad(cmd, "`edges` must be finite points"));
            }
            let body = match q.body.as_deref().map(str::trim).filter(|b| !b.is_empty()) {
                Some(b) => b.to_string(),
                None => edge_body(s, &f, &edges, cmd)?,
            };
            before_feature(s, &f, &body, cmd)?;
            let body = BodyName::from(body);
            // A side attached again to the same body keeps its pinned faces; the kernel skips a
            // pin whose edge is not on the new chain. Another body's edges are not the pins' edges.
            // Its edges' own orders are kept likewise, for the edges the new chain still holds
            // (`ts::named` drops the others).
            let (pins, edge_orders) = saved.filter(|a| a.body() == Some(&body)).map(|a| (a.pins.clone(), a.edge_orders.clone())).unwrap_or_default();
            // The edges' names are read below, from the model the picks were made on.
            let to = AttachTo::Edges { body, edges: edges.into_iter().map(Position).collect(), edge_names: Vec::new() };
            Attachment { side, chart, to, order, pins, edge_orders }
        }
    };
    let mut attached: Vec<Attachment> = f.attached.iter().filter(|a| !(a.side == side && a.chart == chart)).cloned().collect();
    attached.push(tie);
    attached.sort_by_key(|a| (a.chart, a.side));
    // The new chain is kept by its edges' names, as a fillet keeps its edges, or by its curves'
    // sketches and ids; an order-only change keeps the names it has.
    let attached = named(s, cmd, &f, &attached)?;
    let ruled = f.definition.attach_rule_closed(&attached).map_err(|e| bad(cmd, e.to_string()))?;
    let besides = Besides::of(&[&ruled]).on(chart, side);
    write_fitted(s, cmd, &f, ruled.definition, &attached, true, &besides)
}

/// The body whose edges the chain's first point picks, as `f`'s component sees the model before
/// it: the one body with an edge there.
fn edge_body(s: &mut Session, f: &Found, edges: &[Vec3], cmd: &str) -> Result<String> {
    let first = edges.first().copied().ok_or_else(|| bad(cmd, "`edges` must list points on the chain's edges"))?;
    s.flush_deferred_edits();
    let st = s.model.state_before(f.id);
    let shown = solidcraft_doc::state_in_frame(&s.doc, &st, f.component)?;
    let owner = super::sketch_project::edge_owner(&shown, first)
        .map_err(|_| bad(cmd, "the first point of `edges` lies on edges of more than one body: name the one to attach to with `body`"))?;
    if owner.is_empty() {
        // On an edge of a body made after the T-spline (not the sheet itself): say so, with the tip.
        let mut later = (*s.model.state()).clone();
        later.bodies.retain(|b| st.body(&b.name).is_none() && b.feature != f.id);
        let later_shown = solidcraft_doc::state_in_frame(&s.doc, &later, f.component)?;
        if let Ok(body) = super::sketch_project::edge_owner(&later_shown, first)
            && !body.is_empty()
        {
            return Err(bad(cmd, not_before_message(s, f, &body)));
        }
        return Err(bad(cmd, "no body before the T-spline has an edge at the first point of `edges`"));
    }
    Ok(owner)
}

/// Refuse `body` unless it is in the model just before `f`, the model the sheet is built in: a
/// body made after the T-spline is refused naming the feature that makes it, with the tip to move
/// the T-spline after that feature (the timeline is never reordered for the user); a body the
/// model does not have at all, plainly.
fn before_feature(s: &mut Session, f: &Found, body: &str, cmd: &str) -> Result<()> {
    s.flush_deferred_edits();
    if s.model.state_before(f.id).body(body).is_some() {
        return Ok(());
    }
    if s.model.state().body(body).is_none() {
        return Err(bad(cmd, format!("no body named `{body}`")));
    }
    Err(bad(cmd, not_before_message(s, f, body)))
}

/// The sketch curves `picked` names (the raw `curves` of `p`, whose sketches may be ids or
/// names), each checked against the model just before `f`: its sketch there (one made after the
/// T-spline is refused naming it, with the tip to move the T-spline after it; the timeline is never
/// reordered for the user), and its curve one of that sketch's. Whether the curves run end to end,
/// and are exact, is the definition's and the kernel's to say.
fn curve_params(s: &mut Session, f: &Found, picked: &[AttachCurve], p: &Value, cmd: &str) -> Result<Vec<AttachedCurve>> {
    if picked.is_empty() || picked.len() > MAX_CHAIN_PICKS {
        return Err(bad(cmd, format!("`curves` must list 1 to {MAX_CHAIN_PICKS} sketch curves")));
    }
    s.flush_deferred_edits();
    let st = s.model.state_before(f.id);
    let mut out = Vec::with_capacity(picked.len());
    for (k, c) in picked.iter().enumerate() {
        let raw = p.get("curves").and_then(|v| v.get(k)).and_then(|v| v.get("sketch"));
        let id = super::edit::feature_id(s, raw, cmd)?;
        let name = s.doc.feature(id).map(|g| g.name.clone()).unwrap_or_default();
        if !s.doc.feature(id).is_some_and(|g| matches!(g.kind, FeatureKind::Sketch { .. })) {
            return Err(bad(cmd, format!("`curves`: {name} is not a sketch")));
        }
        let Some(solved) = st.sketch(id) else {
            return Err(bad(cmd, sketch_not_before_message(s, f, id)));
        };
        let curve = c.curve.trim();
        if !solved.sketch.wires.iter().any(|w| w.id == curve) && solved.sketch.curve_index(curve).is_none() {
            return Err(bad(cmd, format!("`curves`: {name} has no curve `{curve}`")));
        }
        out.push(AttachedCurve { sketch: SketchId(id), curve: curve.to_string() });
    }
    Ok(out)
}

/// What an attachment to curves of sketch `sketch`, in the design but not in the model before `f`,
/// is told.
fn sketch_not_before_message(s: &Session, f: &Found, sketch: u64) -> String {
    let t = &f.name;
    let name = s.doc.feature(sketch).map(|g| g.name.clone()).unwrap_or_default();
    match feature_after(s, f.id, sketch) {
        Some(_) => format!(
            "{name} is after {t} in the timeline, so its curves can't be attached. Tip: move {t} after {name} in the timeline, then attach to its curves."
        ),
        None => format!(
            "{name} isn't in the model before {t} in the timeline, so its curves can't be attached. Tip: move {t} after {name}, then attach to its curves."
        ),
    }
}

/// What an attachment to `body`, in the model but not before `f`, is told.
fn not_before_message(s: &Session, f: &Found, body: &str) -> String {
    let t = &f.name;
    match made_after(s, f.id, body) {
        Some(maker) => format!(
            "{body} is made after {t} in the timeline (by {maker}), so its edges can't be attached. Tip: move {t} after {maker} in the timeline, then attach to its edges."
        ),
        None => format!(
            "{body} is not in the model before {t} in the timeline, so its edges can't be attached. Tip: move {t} after the feature that makes {body}, then attach to its edges."
        ),
    }
}

/// The name of the feature that makes `body` in the model, when it comes after feature `feature`
/// in the timeline: what to move `feature` after so it can use the body. None when the body is
/// not in the model or its feature is not after `feature`.
pub fn made_after(s: &Session, feature: u64, body: &str) -> Option<String> {
    let maker = s.model.state().body(body)?.feature;
    feature_after(s, feature, maker)
}

/// The name of feature `other` when it comes after feature `feature` in the timeline: what to move
/// `feature` after so it can use what `other` makes (a body, or a sketch's curves). None when
/// either is not in the timeline or `other` is not after `feature`.
pub fn feature_after(s: &Session, feature: u64, other: u64) -> Option<String> {
    let at = |id: u64| s.doc.features.iter().position(|g| g.id == id);
    if at(other)? <= at(feature)? {
        return None;
    }
    s.doc.feature(other).map(|g| g.name.clone())
}

/// `surface.tspline.detach`: untie an attached side. The cage keeps its points as the sheet shown
/// fits them, to the chains as they are now.
fn detach(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.detach";
    let q: DetachParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    let (chart, side) = chart_param(&f, q.chart, side_param(&q.side, cmd)?, cmd)?;
    if !f.attached.iter().any(|a| a.side == side && a.chart == chart) {
        return Err(bad(cmd, format!("{} is not attached", ts::side_name(chart, side))));
    }
    // Fitted with every side still attached: the saved cage keeps only the last edit's fit, and a
    // chain may have moved since. A sheet that does not build keeps the saved cage, so a broken
    // attachment can still be detached.
    let definition = current_cage(s, cmd, &f).unwrap_or_else(|_| f.definition.clone());
    let attached: Vec<Attachment> = f.attached.iter().filter(|a| !(a.side == side && a.chart == chart)).cloned().collect();
    write_fitted(s, cmd, &f, definition, &attached, true, &Besides::default().on(chart, side))
}

/// `surface.tspline.continue`: pin (or unpin) the face an attached edge with two faces continues.
fn continue_face(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.continue";
    let q: ContinueParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    let (chart, side) = chart_param(&f, q.chart, side_param(&q.side, cmd)?, cmd)?;
    if !f.attached.iter().any(|a| a.side == side && a.chart == chart) {
        return Err(bad(cmd, format!("{} is not attached", ts::side_name(chart, side))));
    }
    let edge = solidcraft_doc::apply_point(&f.to_frame, q.edge.0);
    let face = q.face.map(|at| solidcraft_doc::apply_point(&f.to_frame, at.0));
    let made = build(s, cmd, &f, &f.definition, &f.attached)?;
    // The saved pins as their names find them now, matched to the widgets of this build; the new
    // pin is then named by its edge and face.
    s.flush_deferred_edits();
    let st = s.model.state_before(f.id);
    let now = ts::found(&s.doc, &st, f.component, &f.attached).map_err(|e| bad(cmd, e.to_string()))?;
    let attached = ts::with_pin(&now, &made.flips, chart, side, edge, face).map_err(|e| bad(cmd, e.to_string()))?;
    let attached = named(s, cmd, &f, &attached)?;
    let definition = f.definition.clone();
    write_fitted(s, cmd, &f, definition, &attached, true, &Besides::default().on(chart, side))
}

/// `surface.tspline.edge_order`: give one edge of an attached side's chain of edges its own order,
/// or, at the side's own order, take it away. The cage is refined for the side's highest order,
/// and the side fitted again; a change that changes nothing (Touch on a side along sketch curves,
/// the side's order on an edge that has none of its own) writes nothing.
fn edge_order(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "surface.tspline.edge_order";
    let q: EdgeOrderParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let f = tspline_feature(s, p, cmd)?;
    let (chart, side) = chart_param(&f, q.chart, side_param(&q.side, cmd)?, cmd)?;
    let order = crate::params::continuity(cmd, p.get("order"), "`order`", Construction::TsplineAttach)?;
    let edge = solidcraft_doc::apply_point(&f.to_frame, q.edge.0);
    s.flush_deferred_edits();
    let st = s.model.state_before(f.id);
    let attached = ts::with_edge_order(&s.doc, &st, f.component, &f.attached, chart, side, edge, order).map_err(|e| bad(cmd, e.to_string()))?;
    // Each side's edges with their own orders, by name: what this command changes.
    let own = |a: &[Attachment]| {
        a.iter().map(|a| (a.chart, a.side, a.edge_orders.iter().map(|e| (e.edge_name.clone(), e.order)).collect::<Vec<_>>())).collect::<Vec<_>>()
    };
    if own(&attached) == own(&f.attached) {
        return reply(cmd, &f, &f.definition, &Besides::default().on(chart, side));
    }
    let ruled = f.definition.attach_rule_closed(&attached).map_err(|e| bad(cmd, e.to_string()))?;
    let besides = Besides::of(&[&ruled]).on(chart, side);
    write_fitted(s, cmd, &f, ruled.definition, &attached, true, &besides)
}

#[cfg(test)]
#[path = "surface_tspline_tests.rs"]
mod tests;
