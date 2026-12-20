//! Fill's layout and start (T-spline Surface, step 3 design §2–§4; milestone F1a): a picked rim,
//! one closed loop of edges round an opening with no hole, made into a T-spline atlas laid out for
//! it, its starting shape, and the ties that attach its sides to the rim.
//!
//! Sequencing only: every point, direction and length comes from a kernel call
//! (docs/layers.md §4); the parameter bookkeeping left is affine maps of intervals.
//!
//! **The sequence** ([`fill_start`], [`filled_sheet`]):
//! 1. **The loop** (§2.1): the chain's edges from the body's record, each its curve as an exact
//!    homogeneous spline on its interval (a circle or ellipse with no NURBS form converted
//!    exactly, `chain::conic_nurbs`), the chain closed (each edge's end the next one's start). Loop
//!    vertex `k` is the start of link `k`.
//! 2. **Each vertex's turn** (§2.3): the kernel's `rim_turn` from the two edges' tangents there
//!    and the loop's vector area (`rim_turn::loop_area`), against Fill's corner band (135°, D14).
//!    A cusp or a slit is refused naming the vertex (D2). A fold is refused naming the vertex unless
//!    its class is given ([`FillRim::classes`]): its unfolded material angle is not measured yet.
//!    A class given for any other vertex is taken as given.
//! 3. **The layout** (§3): `solidcore_nurbs::layout::quad_layout` on the classes, turns and the
//!    kernel's arc lengths (`chain::ARC_TOL`, as the attachment's split points measure them), its
//!    largest fan 8; a split point it asks about is a cut on the record edge at the affine image of
//!    its place, answered by `trim::edge_cut_lands` (rule F25).
//! 4. **The atlas** (§3.4): `atlas_layout::fill_plan` at the spans and degree asked (raised to the
//!    ring rule's least where the layout needs it, the O-grid's and the lens's 3 for a cubic; sizes
//!    refused by name before anything is built), the loop's points evaluated where the plan puts
//!    them, and the cage made there.
//! 5. **The ties**: per run of the loop, its chain (the loop's edges from the run's start vertex,
//!    in loop order; the attachment pairs the side's way round itself), its stops by chain vertex
//!    (`TieLayout::stops`), its kinks on chain vertices with the kernel's `kink_bisector`
//!    (`TieLayout::bisect`), its order the highest of its edges' and an order per edge where they
//!    differ (`EdgeOrders`), and the pins on its edges.
//! 6. **Pass 1 of the start** (§4.2): the attach rule at G0 must leave the cage as the plan made it
//!    (uniform charts: it does; refused by name otherwise); each run's edge row fitted at G0 to the
//!    rim at the run's stations (`fit_sides_on`), the rim read where the attachment reads it: the
//!    chain's vertices placed on the run by arc length between stops (`chain::split_points_pinned`),
//!    each edge's map affine; then `start_roles` (the frames following the inner row, each kink's
//!    inner point at `e + λ b`, `b` the kernel's bisector, at a split point inside an edge the
//!    in-plane normal of the edge's tangent there) and `start_solve`.
//! 7. **Pass 2 and the sheet** ([`filled_sheet`]): where some edge asks G1 or G2, the attachment at
//!    the asked orders (`attached_sheet_ordered`) locks and fits its rows from pass 1's free rows,
//!    the start is solved again with those held (`locked_roles`), and the attachment made on it;
//!    at G0 everywhere the attachment is made on pass 1's start. The body is not changed.
//! 8. **The result** ([`fill`], milestone F1b; design §6): the sheet's faces made one record
//!    ([`sheet_record`]); with Join off that record is the result, a body of its own. With Join
//!    on, the target's rim edges are split at the sheet's boundary vertices (`trim::split_edges`),
//!    the split target and the sheet put side by side in one record and sewn (`stitch::stitch`,
//!    which glues a lid on a solid's pocket rim and fills the pocket, `close_onto_shared_edges`)
//!    under `history::recorded_into`, every rim piece checked glued to a sheet edge (R9), and the
//!    history composed with the split's. The `join` module notes say how.
//!
//! The picked edges are made one loop first by [`rim_loop`], which refuses an open chain, a
//! branch and several openings (R10); [`rim_on_one_body`] refuses a rim over several bodies (D13).
//!
//! Every step polls the current cancel token ([`crate::cancel`]).
//!
//! Not upstream. Deviations: the record's edge is read as a spline here as the attachment reads
//! it (`tspline_attach`'s `record_curve`, private while that file is under review: one of the two
//! goes when F1b shares it); a fold vertex needs its class given (above). A loop with one corner
//! (the corner ring, design F14) is refused when it is laid out, with the owner's tip (add a split
//! point, or make a second corner): step 2's atlas does not build rings that turn round their
//! hole yet, and the run that meets itself is not wired in the attachment.

use solidcore::nurbs::crv_basic::Curve as NurbsCurve;
use solidcore::nurbs::crv_geom::ToleranceKind;
use solidcore::nurbs::knots::Side as Span;
use solidcore::nurbs::math::CPoint;
use solidcore::nurbs::srf_attach::chain;
use solidcore::nurbs::srf_attach::loops::kink_bisector;
use solidcore::query::rim_turn::{loop_area, rim_turn, RimTurn, CORNER_BAND_DEG};
use solidcore::Vec3;
use solidcore_nurbs::layout::{quad_layout, Class, Family, Lands, Layout, LoopPos, LoopVertex};
use solidcore_nurbs::tspline::atlas_layout::{fill_plan, runs_with_loop, FillPlan};
use solidcore_nurbs::tspline::attach::Side;
use solidcore_nurbs::tspline::start::{KinkColumn, Role};
use solidcore_nurbs::tspline::{SplineError, TSpline};
use solidcore_record::brep::{Brep, Curve, Edge, Frame as RecordFrame};
use solidcore_record::Vec3 as PlainVec3;

use crate::body::Body;
use crate::error::status;
use crate::eval_curve::ExactCurve;
use crate::trim::{edge_cut_lands, Lands as CutLands};
use crate::tspline_attach::{
    attached_sheet_ordered, AttachedSheet, EdgeOrders, Tie, TieLayout, Tied,
};
use crate::{Error, Result};

mod join;

pub use join::{fill, rim_loop, rim_on_one_body, sheet_record, FillBody, Glued};

/// The kind Fill's refusals are declined with.
const KIND: &str = "tspline_fill";
/// Fill's largest fan (design §3.1, R16): 8 corners round one star point, more cut in two.
const LARGEST_FAN: usize = 8;

/// A rim to fill (module notes).
#[derive(Clone, Debug)]
pub struct FillRim<'a> {
    /// The body the rim's edges are on.
    pub body: &'a Body,
    /// The loop: record edge indices in order round the opening, each with whether the loop runs
    /// along the edge's own direction; closed.
    pub chain: Vec<(usize, bool)>,
    /// The order of every edge not in `orders`: 0 (G0), 1 (G1) or 2 (G2).
    pub order: usize,
    /// An order per link of `chain` (by its place there), where it differs from `order`.
    pub orders: Vec<(usize, usize)>,
    /// Pinned neighbour faces, as [`Tie::pins`].
    pub pins: Vec<(usize, usize)>,
    /// Classes the user gives loop vertices (vertex `k`, the start of link `k`): taken as given.
    pub classes: Vec<(usize, Class)>,
    /// The spans per region side: 2 to 16 (1 to 16 for a linear cage).
    pub spans: usize,
    /// The cage's degree: 3, or 1.
    pub degree: usize,
}

/// One side of the filled sheet: a run of the loop and its tie.
#[derive(Clone, Debug, PartialEq)]
pub struct FillSide {
    /// The run's name on the cage: its lowest chart.
    pub chart: usize,
    /// That chart's side.
    pub side: Side,
    /// The loop vertex the run starts at (a corner, or a closed run's anchor).
    pub from: usize,
    /// Its chain: record edges from the run's start vertex, in loop order.
    pub chain: Vec<(usize, bool)>,
    /// The tie's order: the highest of its edges'.
    pub order: usize,
    /// Its edges' orders where they differ (none where one order holds).
    pub orders: EdgeOrders,
    /// Its stops and kinks.
    pub layout: TieLayout,
    /// The pins on its edges.
    pub pins: Vec<(usize, usize)>,
}

/// A fill's layout, cage and start before the attachment (module notes, steps 1–6).
#[derive(Clone, Debug)]
pub struct FillStart {
    /// The body's record, which the ties name.
    pub record: Brep,
    /// The atlas plan, its layout with it.
    pub plan: FillPlan,
    /// The cage at pass 1's start.
    pub cage: TSpline,
    /// Pass 1's roles of the cage's points.
    pub roles: Vec<Role>,
    /// The sheet's sides, one per run.
    pub sides: Vec<FillSide>,
}

impl FillStart {
    /// The layout.
    #[must_use]
    pub fn layout(&self) -> &Layout {
        &self.plan.layout
    }

    /// The ties for `attached_sheet_ordered`, one per side, each named by its chart.
    #[must_use]
    pub fn ties(&self) -> Vec<(usize, Tied<'_>)> {
        self.sides
            .iter()
            .map(|s| {
                (
                    s.chart,
                    Tied::Edges(Tie {
                        side: s.side,
                        order: s.order,
                        target: &self.record,
                        chain: s.chain.clone(),
                        pins: s.pins.clone(),
                    }),
                )
            })
            .collect()
    }

    /// The ties' layouts, one per side.
    #[must_use]
    pub fn tie_layouts(&self) -> Vec<TieLayout> {
        self.sides.iter().map(|s| s.layout.clone()).collect()
    }

    /// The ties' edge orders, one per side.
    #[must_use]
    pub fn edge_orders(&self) -> Vec<EdgeOrders> {
        self.sides.iter().map(|s| s.orders.clone()).collect()
    }
}

/// A filled sheet (module notes, step 7): the start, the cage the attachment was made on and the
/// attached sheet.
#[derive(Clone, Debug)]
pub struct Filled {
    /// The layout, pass 1's start and the ties.
    pub start: FillStart,
    /// The cage at the final start (pass 2's where an edge asks G1 or G2).
    pub cage: TSpline,
    /// The attached sheet.
    pub sheet: AttachedSheet,
}

fn declined(words: String) -> Error {
    Error::Declined { kind: KIND, words }
}

fn cage_err(e: &SplineError) -> Error {
    declined(e.to_string())
}

fn cancelled() -> Result<()> {
    if crate::cancel::is_cancelled() {
        Err(Error::Cancelled)
    } else {
        Ok(())
    }
}

/// `(a + b) mod n` for `a, b < n`.
fn wrap(a: usize, b: usize, n: usize) -> usize {
    (a + b).checked_rem(n).unwrap_or(0)
}

/// A record edge's curve on its interval as an exact homogeneous spline in its own direction (as
/// the attachment reads it, module notes).
fn edge_spline(edge: &Edge) -> Result<NurbsCurve> {
    let [a, b] = edge.interval;
    let spline = |knots: &[f64], pts: Vec<CPoint>| -> Result<NurbsCurve> {
        let p = knots
            .len()
            .checked_sub(pts.len() + 1)
            .ok_or(Error::Argument)?;
        NurbsCurve::new(pts, p, knots.to_vec()).map_err(status)
    };
    let conic = |frame: &RecordFrame, radii: [f64; 2]| -> Result<NurbsCurve> {
        chain::conic_nurbs(
            Vec3::from(frame.origin),
            Vec3::from(frame.x_axis),
            Vec3::from(frame.y_axis),
            radii,
            [a, b],
        )
        .map_err(status)
    };
    let whole = match edge.parameters() {
        Curve::Spline { knots, points } => spline(
            knots.as_slice(),
            points
                .iter()
                .map(|&[x, y, z]| CPoint::new(x, y, z, 1.0))
                .collect(),
        )?,
        Curve::RationalSpline { knots, homogeneous } => spline(
            knots.as_slice(),
            homogeneous
                .iter()
                .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
                .collect(),
        )?,
        Curve::Polyline { points } => {
            let mut knots = vec![0.0];
            for i in 0..points.len() {
                knots.push(i as f64);
            }
            knots.push(points.len().saturating_sub(1) as f64);
            spline(
                knots.as_slice(),
                points
                    .iter()
                    .map(|&[x, y, z]| CPoint::new(x, y, z, 1.0))
                    .collect(),
            )?
        }
        line @ Curve::Line { .. } => {
            let exact = ExactCurve::new(line)?;
            let (p, _) = exact.at([a, b], 0.0).ok_or(Error::Degenerate)?;
            let (q, _) = exact.at([a, b], 1.0).ok_or(Error::Degenerate)?;
            return NurbsCurve::new(
                vec![
                    CPoint::new(p.x, p.y, p.z, 1.0),
                    CPoint::new(q.x, q.y, q.z, 1.0),
                ],
                1,
                vec![a, a, b, b],
            )
            .map_err(status);
        }
        Curve::Circle { frame, radius } => return conic(frame, [*radius, *radius]),
        Curve::Ellipse { frame, radii } => return conic(frame, *radii),
        Curve::SurfaceIntersection { .. } => {
            return Err(declined(
                "a rim edge lies on a traced intersection curve, which has no exact spline form (design D10): pick edges with an exact curve".into(),
            ))
        }
    };
    if whole.param_bounds() == (a, b) {
        Ok(whole)
    } else {
        whole.extract_seg(a, b).map_err(status)
    }
}

/// One link of the loop: its record edge, its direction, its spline and its interval.
struct Link {
    edge: usize,
    along: bool,
    start: u32,
    curve: NurbsCurve,
    range: [f64; 2],
}

impl Link {
    /// The curve's parameter at the fraction `f` of the link, measured along the loop
    /// (`along_loop`) or against it: an affine map of its interval.
    fn param(&self, f: f64, along_loop: bool) -> f64 {
        let [a, b] = self.range;
        if self.along == along_loop {
            params::lerp(a, b, f)
        } else {
            params::lerp_back(a, b, f)
        }
    }

    /// The side of the knots to read the curve at `t` from: from below at its end.
    fn span_at(&self, t: f64) -> Span {
        let [_, b] = self.range;
        if t >= b {
            Span::Left
        } else {
            Span::Right
        }
    }

    /// The point at the curve's parameter `t`.
    fn point(&self, t: f64) -> Result<Vec3> {
        let d = self.curve.derivs(t, self.span_at(t), 0).map_err(status)?;
        d.first().copied().ok_or(Error::Degenerate)
    }

    /// The derivative along the loop at the fraction `f` of the link along it.
    fn tangent(&self, f: f64) -> Result<Vec3> {
        let t = self.param(f, true);
        let d = self.curve.derivs(t, self.span_at(t), 1).map_err(status)?;
        let v = d.get(1).copied().ok_or(Error::Degenerate)?;
        Ok(if self.along { v } else { -v })
    }
}

/// The loop as links (module notes, step 1).
fn read_loop(record: &Brep, chain: &[(usize, bool)]) -> Result<Vec<Link>> {
    if chain.is_empty() {
        return Err(Error::Argument);
    }
    let mut links = Vec::new();
    let mut ends = Vec::new();
    for &(e, along) in chain {
        let edge = record.edges.get(e).ok_or(Error::Argument)?;
        let [v0, v1] = edge.vertices;
        let (start, end) = if along { (v0, v1) } else { (v1, v0) };
        ends.push((start, end));
        links.push(Link {
            edge: e,
            along,
            start,
            curve: edge_spline(edge)?,
            range: edge.interval,
        });
    }
    let k = ends.len();
    for i in 0..k {
        let next = wrap(i, 1, k);
        if ends.get(i).map(|x| x.1) != ends.get(next).map(|x| x.0) {
            return Err(declined(format!(
                "the picked edges do not close one loop: edge {i} of the loop does not end where edge {next} starts"
            )));
        }
    }
    Ok(links)
}

/// The record vertex a link starts at, for refusals.
fn vertex_point(record: &Brep, link: &Link) -> [f64; 3] {
    usize::try_from(link.start)
        .ok()
        .and_then(|v| record.vertices.get(v))
        .map_or([f64::NAN; 3], |v| v.point)
}

/// The layout, atlas, start and ties of a rim (module notes, steps 1–6).
///
/// # Errors
/// [`Error::Argument`] for no edge, an index past its list, an order above G2; declined, naming
/// it: edges that do not close one loop, a traced intersection edge (D10), a cusp, a slit or a fold
/// whose class is not given (naming the vertex), a size past the cage's limits (naming it), a cage
/// the attach rule would change at G0; the kernel's and the cage's errors.
#[allow(clippy::too_many_lines)]
pub fn fill_start(rim: &FillRim<'_>) -> Result<FillStart> {
    cancelled()?;
    if rim.order > 2
        || rim
            .orders
            .iter()
            .any(|&(i, o)| o > 2 || i >= rim.chain.len())
    {
        return Err(Error::Argument);
    }
    let mut order_of = vec![rim.order; rim.chain.len()];
    for &(i, o) in &rim.orders {
        if let Some(slot) = order_of.get_mut(i) {
            *slot = o;
        }
    }
    let (record, rorder) = rim.body.to_record()?;
    let links = read_loop(&record, &rim.chain)?;
    let n = links.len();
    // 2. lengths, tangents, the vector area and each vertex's turn
    let mut lengths = Vec::new();
    let mut t_start = Vec::new();
    let mut t_end = Vec::new();
    for l in &links {
        let [a, b] = l.range;
        lengths.push(
            l.curve
                .arc_length(a, b, chain::ARC_TOL, ToleranceKind::Relative)
                .map_err(status)?,
        );
        t_start.push(l.tangent(0.0)?);
        t_end.push(l.tangent(1.0)?);
    }
    let pairs: Vec<(&NurbsCurve, bool)> = links.iter().map(|l| (&l.curve, l.along)).collect();
    let area = loop_area(&pairs).map_err(status)?;
    let tangents = |k: usize| -> Option<(Vec3, Vec3)> {
        let before = wrap(k, n - 1, n);
        Some((*t_end.get(before)?, *t_start.get(k)?))
    };
    let mut vertices = Vec::new();
    for (k, l) in links.iter().enumerate() {
        cancelled()?;
        let (t_in, t_out) = tangents(k).ok_or(Error::Argument)?;
        let turn = rim_turn(t_in, t_out, area, CORNER_BAND_DEG).map_err(status)?;
        let given = rim.classes.iter().find(|c| c.0 == k).map(|c| c.1);
        let at = vertex_point(&record, l);
        let (class, theta) = match (turn, given) {
            (RimTurn::Pinched { reflex, .. }, _) => {
                return Err(declined(format!(
                    "the rim turns straight back at {at:?}: its two edges meet within 0.5° of parallel ({}), which no surface fills: open the {} there (design D2)",
                    if reflex { "a slit" } else { "a cusp" },
                    if reflex { "slit" } else { "point" }
                )))
            }
            (RimTurn::Slit { theta }, _) => {
                return Err(declined(format!(
                    "the rim turns back at {at:?} by {theta:.2}°, so the two regions there would meet flat: a slit, which no surface fills: open the notch wider (design D2)"
                )))
            }
            (RimTurn::Fold { .. }, None) => {
                return Err(declined(format!(
                    "the rim folds over an edge of the body at {at:?}, where its turn is the unfolded material angle, which Fill does not measure yet: make that vertex a corner or a straight point"
                )))
            }
            (RimTurn::Fold { .. }, Some(Class::Corner)) => (Class::Corner, 90.0),
            (RimTurn::Fold { .. }, Some(Class::Straight)) => (Class::Straight, 180.0),
            (RimTurn::Corner { theta }, g) => (g.unwrap_or(Class::Corner), theta),
            (RimTurn::Straight { theta }, g) => (g.unwrap_or(Class::Straight), theta),
        };
        vertices.push(LoopVertex {
            class,
            turn: theta,
            length: lengths.get(k).copied().unwrap_or(0.0),
        });
    }
    // 3. the layout, asking where a cut falls
    let body = rim.body;
    let mut lands = |pos: LoopPos| -> std::result::Result<Lands, SplineError> {
        let l = links
            .get(pos.edge)
            .ok_or_else(|| SplineError::Invalid("a place on no edge of the loop".into()))?;
        let landed = edge_cut_lands(body, &rorder, l.edge, l.param(pos.at, true))
            .map_err(|e| SplineError::Invalid(format!("where a cut falls on the rim: {e}")))?;
        Ok(match (landed, l.along) {
            (CutLands::Inside, _) => Lands::Inside,
            (CutLands::AtStart(_), true) | (CutLands::AtEnd(_), false) => Lands::AtStart,
            (CutLands::AtEnd(_), true) | (CutLands::AtStart(_), false) => Lands::AtEnd,
        })
    };
    let layout = quad_layout(&vertices, LARGEST_FAN, &mut lands).map_err(|e| cage_err(&e))?;
    if layout.family == Family::CornerRing {
        let at = layout
            .corners
            .first()
            .and_then(|&k| links.get(k))
            .map_or([f64::NAN; 3], |l| vertex_point(&record, l));
        return Err(declined(format!(
            "the rim has one corner, at {at:?}: such a rim fills as a ring of regions that turn round its middle, which is not yet built: add a split point on the rim, or make a second corner"
        )));
    }
    cancelled()?;
    // 4. the atlas
    let plan = fill_plan(layout, rim.spans, rim.degree).map_err(|e| cage_err(&e))?;
    let mut places: Vec<PlainVec3> = Vec::new();
    for &pos in &plan.boundary_at {
        let l = links.get(pos.edge).ok_or(Error::Argument)?;
        places.push(l.point(l.param(pos.at, true))?.into());
    }
    let cage = plan.cage(&places).map_err(|e| cage_err(&e))?;
    // 5. the ties
    let bisector_at = |pos: LoopPos| -> Result<Vec3> {
        let (t_in, t_out) = if pos.at == 0.0 {
            tangents(pos.edge).ok_or(Error::Argument)?
        } else {
            let t = links
                .get(pos.edge)
                .ok_or(Error::Argument)?
                .tangent(pos.at)?;
            (t, t)
        };
        kink_bisector(t_in, t_out, area).map_err(status)
    };
    let mut sides = Vec::new();
    for (ri, run) in plan.runs.iter().enumerate() {
        let count = if run.from == run.to {
            n
        } else {
            wrap(run.to, n - run.from, n)
        };
        let link_at = |i: usize| wrap(run.from, i, n);
        let index_of = |v: usize| wrap(v, n - run.from, n);
        let chain_list: Vec<(usize, bool)> = (0..count)
            .filter_map(|i| links.get(link_at(i)).map(|l| (l.edge, l.along)))
            .collect();
        let stops = run.stops.iter().map(|&(v, s)| (index_of(v), s)).collect();
        let mut bisect = Vec::new();
        for k in plan.kinks.iter().filter(|k| k.run == ri) {
            if let Some(v) = k.vertex {
                let b = bisector_at(LoopPos { edge: v, at: 0.0 })?;
                bisect.push((index_of(v), [b.x, b.y, b.z]));
            }
        }
        let orders: Vec<usize> = (0..count)
            .map(|i| order_of.get(link_at(i)).copied().unwrap_or(rim.order))
            .collect();
        let top = orders.iter().copied().max().unwrap_or(rim.order);
        let edge_orders: EdgeOrders = if orders.iter().all(|&o| o == top) {
            Vec::new()
        } else {
            orders.iter().copied().enumerate().collect()
        };
        let pins = rim
            .pins
            .iter()
            .copied()
            .filter(|(e, _)| chain_list.iter().any(|(c, _)| c == e))
            .collect();
        let named = cage
            .sheet_run(run.chart, run.side)
            .map_err(|e| cage_err(&e))?;
        sides.push(FillSide {
            chart: named.chart,
            side: named.side,
            from: run.from,
            chain: chain_list,
            order: top,
            orders: edge_orders,
            layout: TieLayout { stops, bisect },
            pins,
        });
    }
    // 6. pass 1: the edge rows at G0 on the rim, then the start
    cancelled()?;
    let g0: Vec<(usize, Side, usize)> = sides.iter().map(|s| (s.chart, s.side, 0)).collect();
    let (ruled, _) = cage.attach_rule_report(&g0).map_err(|e| cage_err(&e))?;
    if ruled != cage {
        return Err(declined(
            "the fill's cage needs refining before its sides attach, which its start does not take yet: use more spans".into(),
        ));
    }
    let mut jets_per_side = Vec::new();
    for s in &sides {
        cancelled()?;
        jets_per_side.push(rim_jets(&cage, s, &links)?);
    }
    let fits: Vec<(usize, Side, usize, &[[[f64; 3]; 3]])> = sides
        .iter()
        .zip(&jets_per_side)
        .map(|(s, j)| (s.chart, s.side, 0, j.as_slice()))
        .collect();
    let fitted = cage.fit_sides_on(&fits).map_err(|e| cage_err(&e))?;
    let mut kinks = Vec::new();
    for k in &plan.kinks {
        kinks.push(KinkColumn {
            chart: k.chart,
            side: k.side,
            along: k.along,
            lambda: k.lambda,
            bisector: bisector_at(k.at)?.into(),
        });
    }
    let runs: Vec<(usize, Side)> = sides.iter().map(|s| (s.chart, s.side)).collect();
    let roles = fitted
        .start_roles(&runs, &kinks)
        .map_err(|e| cage_err(&e))?;
    cancelled()?;
    let start = fitted.start_solve(&roles).map_err(|e| cage_err(&e))?;
    Ok(FillStart {
        record,
        plan,
        cage: start,
        roles,
        sides,
    })
}

/// The rim's points at a side's stations (module notes, step 6), as G0 jets: the chain's vertices
/// placed on the run by arc length between its stops, each edge's map affine.
fn rim_jets(cage: &TSpline, side: &FillSide, links: &[Link]) -> Result<Vec<[[f64; 3]; 3]>> {
    let n = links.len();
    let run = cage
        .sheet_run(side.chart, side.side)
        .map_err(|e| cage_err(&e))?;
    let with_loop = runs_with_loop(run.side);
    let count = side.chain.len();
    // the run's links in its own order
    let order: Vec<usize> = (0..count)
        .map(|i| {
            let i = if with_loop { i } else { count - 1 - i };
            wrap(side.from, i, n)
        })
        .collect();
    let curves: Vec<&NurbsCurve> = order
        .iter()
        .filter_map(|&k| links.get(k).map(|l| &l.curve))
        .collect();
    let [lo, hi] = run.range();
    let mut pins = Vec::new();
    for &(i, stop) in &side.layout.stops {
        if run.closed && i == 0 {
            continue;
        }
        let u = cage
            .run_stops(&run, &[stop])
            .map_err(|e| cage_err(&e))?
            .first()
            .copied()
            .ok_or(Error::Argument)?;
        let k = if with_loop { i } else { count - i };
        if k == 0 || k == count {
            continue;
        }
        pins.push((k, u));
    }
    pins.sort_by(|a, b| a.0.cmp(&b.0));
    let placed = chain::split_points_pinned(&curves, [lo, hi], &pins).map_err(status)?;
    let stations = cage
        .side_stations_on(side.chart, side.side)
        .map_err(|e| cage_err(&e))?;
    let mut jets = Vec::new();
    for u in stations {
        let k = placed
            .windows(2)
            .position(|w| matches!(w, [a, b] if *a <= u && u <= *b))
            .ok_or(Error::Argument)?;
        let (Some(&u0), Some(&u1), Some(&li)) = (placed.get(k), placed.get(k + 1), order.get(k))
        else {
            return Err(Error::Argument);
        };
        let l = links.get(li).ok_or(Error::Argument)?;
        let f = if u1 > u0 {
            params::fraction(u, u0, u1)
        } else {
            0.0
        };
        let p = l.point(l.param(f, with_loop))?;
        jets.push([[p.x, p.y, p.z], [0.0; 3], [0.0; 3]]);
    }
    Ok(jets)
}

/// A rim filled (module notes): the start, then the attachment at the asked orders, with pass 2
/// where an edge asks G1 or G2.
///
/// # Errors
/// [`fill_start`]'s, and `attached_sheet_ordered`'s (among them a run meeting itself, refused by
/// name until its corner is wired there).
pub fn filled_sheet(rim: &FillRim<'_>) -> Result<Filled> {
    let start = fill_start(rim)?;
    let layouts = start.tie_layouts();
    let orders = start.edge_orders();
    let above_g0 = start.sides.iter().any(|s| s.order > 0);
    let ties = start.ties();
    let (cage, sheet) = if above_g0 {
        let first = attached_sheet_ordered(&start.cage, &ties, &layouts, &orders)?;
        cancelled()?;
        let roles = first
            .cage
            .locked_roles(&first.locked)
            .map_err(|e| cage_err(&e))?;
        let cage = first.cage.start_solve(&roles).map_err(|e| cage_err(&e))?;
        cancelled()?;
        let sheet = attached_sheet_ordered(&cage, &ties, &layouts, &orders)?;
        (cage, sheet)
    } else {
        let sheet = attached_sheet_ordered(&start.cage, &ties, &layouts, &orders)?;
        (start.cage.clone(), sheet)
    };
    drop(ties);
    Ok(Filled { start, cage, sheet })
}

/// The parameter bookkeeping left in ops (module notes): affine maps of an edge's interval.
mod params {
    #![allow(
        clippy::float_arithmetic,
        reason = "affine maps of parameters along an edge or a run, not geometric quantities (docs/layers.md)"
    )]

    /// `a` at `f = 0`, `b` at `f = 1`, exactly, and the affine value between.
    pub(super) fn lerp(a: f64, b: f64, f: f64) -> f64 {
        if f == 0.0 {
            a
        } else if f == 1.0 {
            b
        } else {
            a + f * (b - a)
        }
    }

    /// `[a, b]` walked from `b`: `b` at `f = 0`, `a` at `f = 1`, exactly, and the affine value
    /// between.
    pub(super) fn lerp_back(a: f64, b: f64, f: f64) -> f64 {
        if f == 0.0 {
            b
        } else if f == 1.0 {
            a
        } else {
            b - f * (b - a)
        }
    }

    /// `u`'s fraction of `[a, b]` (`a < b`).
    pub(super) fn fraction(u: f64, a: f64, b: f64) -> f64 {
        (u - a) / (b - a)
    }
}

#[cfg(test)]
mod tests;
