//! A layout's atlas (T-spline Surface, step 3 design §3.4): the charts, joins and runs a
//! [`Layout`] becomes, with every run's stops and kinks, so the sheet is an atlas [`TSpline`] (step
//! 2 design §2) the start and the attachments work on.
//!
//! # Input and output
//!
//! A [`Layout`], the spans `n` and the degree (1 or 3). Out ([`fill_plan`]): a [`FillPlan`]: the
//! charts as [`TSpline::from_charts`] takes them, chart `k` the layout's region `k`, each `n × n`
//! unit squares (knot values `0 … n`, one spacing `d = 1`), its frame lines (`(p − 1)/2`, at `−1`
//! and `n + 1`) on the sides that lie on the loop; a join for every interior region side; and for
//! each run of the loop:
//! - a part of it (a chart and its side), from which [`TSpline::sheet_run`] reads the whole run;
//! - its **stops** (design §5.4): each split point on a loop vertex as the corner of the chart
//!   whose part starts there (`StopPin::Corner`), each passed reflex vertex pinned to the nearest
//!   chart line across its part (`StopPin::Line`), and a closed run's anchor, its first point;
//! - its **kinks**: every split point, a closed run's anchor and every passed reflex vertex, each
//!   with its chart side's column (chart, side, value along) and `λ` (below).
//!
//! **Region to chart.** Region `(q₀, q₁, q₂, q₃)` (anticlockwise) is the chart whose corner `c` is
//! `q_c`: its sides `T0 = q₀q₁`, `S1 = q₁q₂`, `T1 = q₂q₃` and `S0 = q₃q₀` as walked round it. So a
//! fan's region `k`, `(C, M_k, V_k+1, M_k+1)`, is `TSpline::polygon_cage`'s kite `k` with its joins
//! (`k`'s `S0` to `k + 1`'s `T0`), and the O-grid's ring charts have the loop as `T0` and the
//! centre as chart 4. A run of the loop goes along its chart's own parameter where its side is `T0`
//! or `S1` ([`runs_with_loop`]), against it on `T1` and `S0`.
//!
//! **Passed reflex vertices** (design §3.1, rev 3 C, F33) are pinned to the chart line nearest
//! them along their region side, by arc length: knot `k = round(f n)` for the fraction `f`, which
//! must be inside the side (`1 ≤ k ≤ n − 1`) and no other passed vertex's on that side. Where one is
//! not, `n` is raised by one for the whole layout and the knots taken again, before anything is
//! built: at most up to [`MAX_SPANS`] (16), the most the Spans field takes.
//!
//! **λ at a kink** (design §4.2, rev 4.1). `λ_v = ½ (ℓ₋ + ℓ₊) / d`, `ℓ∓` the arc length of the run
//! over the span before and after `v`. The run's arc length is proportional between its stops
//! (design §5.4), so each `ℓ` is a stop-to-stop arc length divided by that stretch's span count:
//! positive, since every arc length is validated finite and positive by the layout. A split point
//! that is not a stop lies at the place that map gives it, which the plan records
//! ([`FillPlan::boundary_at`]): the attachment's join is there.
//!
//! **Spans for the ring rule** (step 2 §2.2: no blending function may read one line of the sheet
//! twice along its knots, so every closed line round a region needs at least `p + 2` squares
//! across it). In the O-grid a line one square in from the centre's side, in the ring charts, goes
//! round the centre and is one line on both sides of it: a function anchored in the centre reads it
//! `n + 2` lines apart (the centre's `n` squares and one each side). In the lens the line one square
//! from a corner chart's spoke goes up through the corner chart, along the middle chart across from
//! it and back down the other corner chart: in the corner chart's extended chart its two copies are
//! `3n − 2k` lines apart for the `k`-th line, `n + 2` at the nearest (`k = n − 1`). A function's
//! knots span `p + 1` intervals, so the two copies are both among one function's knots exactly when
//! `n + 2 ≤ p + 1`: the rule asks `n ≥ p`. So the O-grid's and the lens's spans are raised to `p`
//! (3 for a cubic, which the default of 2 would break), and the corner ring's and a cut's too,
//! there conservatively: neither is derived here (the corner ring's charts turn round its centre,
//! which step 2 does not build yet; a cut's pieces meet along seams). Fans and one chart keep the
//! spans asked: their lines all end on the loop. The spans used are [`FillPlan::spans`].
//!
//! # Certificates
//!
//! [`TSpline::from_charts`]' own checks (step 2 §2.2: conforming joins, fans, the ring rule, (Z)),
//! run when the cage is made ([`FillPlan::cage`]). Every value is an integer in units of `d`,
//! exact, so the joins' carried values agree bit for bit.
//!
//! # Refusals
//!
//! Sizes past [`MAX_CHARTS`], [`MAX_POINTS`] (the cage's), the start solve's
//! `ordered_solve::MAX_COORDINATES` points and `MAX_SHARED_UNKNOWNS` shared points, each naming the
//! count, the limit and what to change, before any chart is built; passed reflex vertices that
//! need more than [`MAX_SPANS`] spans. `Invalid`: a degree other than 1 or 3, spans outside 2 to
//! 16 for a cubic (rule (Z): a star point stands 2 squares from the loop) or 1 to 16 for a linear
//! cage, and positions for a cage other than one per loop point.
//!
//! # Work
//!
//! Linear in the charts and points; the passed vertices' knots taken at most [`MAX_SPANS`] times.
//!
//! Not upstream. Deviations: the cage is built from the plan in a second call ([`FillPlan::cage`]),
//! after the caller has measured the loop's points the plan names (the kernel's), so the plan is
//! made before anything is evaluated; a run is named here by its first part along the loop, and
//! the cage's own [`TSpline::sheet_run`] normalises it to its lowest chart.

use std::collections::{BTreeMap, BTreeSet};

use super::attach::{Stop, StopPin};
use super::{
    ChartDef, Join, Segment, Side, SplineError, SplineResult, TSpline, MAX_CHARTS, MAX_POINTS,
};
use crate::layout::{Family, Layout, LoopPos, Point};
use crate::ordered_solve::{MAX_COORDINATES, MAX_SHARED_UNKNOWNS};
use cad_geom::bezier::HPoint;
use cad_values::Vec3;

/// The most spans per region side.
pub const MAX_SPANS: usize = 16;

/// A region side's chart side, by its place in the region (`q_e q_e+1`).
const SIDE_OF: [Side; 4] = [Side::T0, Side::S1, Side::T1, Side::S0];

/// Whether a run named by `side` (its own part) goes along the loop: `T0` and `S1` run from the
/// region's corner `e` to `e + 1`, which is the loop's way (module notes).
#[must_use]
pub fn runs_with_loop(side: Side) -> bool {
    matches!(side, Side::T0 | Side::S1)
}

/// The parameter at the fraction `f` of an edge's interval `[a, b]`, walked from `a`
/// (`from_start`) or from `b`: the affine map each loop edge's places take ([`LoopPos::at`],
/// [`FillPlan::boundary_at`]), its ends exact (`a` and `b` themselves at `f` = 0 and 1).
#[must_use]
pub fn interval_at([a, b]: [f64; 2], f: f64, from_start: bool) -> f64 {
    let to_end = if from_start { f } else { 1.0 - f };
    if to_end == 0.0 {
        a
    } else if to_end == 1.0 {
        b
    } else if from_start {
        a + f * (b - a)
    } else {
        b - f * (b - a)
    }
}

/// `u`'s fraction of `[a, b]` (`a < b`): the inverse of [`interval_at`] from `a`, exactly 0 at `a`
/// and 1 at `b`. Places a station of a run between two of its chain's vertices.
#[must_use]
pub fn fraction_in(u: f64, [a, b]: [f64; 2]) -> f64 {
    if u == a {
        0.0
    } else if u == b {
        1.0
    } else {
        (u - a) / (b - a)
    }
}

/// A run of the loop on the plan's cage (module notes).
#[derive(Clone, Debug, PartialEq)]
pub struct FillRun {
    /// The chart of its first part along the loop.
    pub chart: usize,
    /// That part's side.
    pub side: Side,
    /// The loop vertex it starts at: a corner, or a closed run's anchor.
    pub from: usize,
    /// The loop vertex it ends at: a corner, or `from` again on a closed run or a run meeting
    /// itself.
    pub to: usize,
    /// Whether it is closed (the O-grid's).
    pub closed: bool,
    /// Its stops in loop order from `from`: the loop vertex each pins and the cage place it is
    /// pinned to. A closed run's anchor first.
    pub stops: Vec<(usize, Stop)>,
}

/// A kink of a run (module notes): a split point, a closed run's anchor or a passed reflex vertex.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Kink {
    /// The run, by its place in [`FillPlan::runs`].
    pub run: usize,
    /// Its place on the loop.
    pub at: LoopPos,
    /// The loop vertex it is on, where it is on one.
    pub vertex: Option<usize>,
    /// The chart of its column.
    pub chart: usize,
    /// The chart's side on the loop the column crosses.
    pub side: Side,
    /// The column's value along that side, in the chart's own parameter.
    pub along: f64,
    /// `λ` (module notes): the cross speed asked at the kink, model units per knot unit.
    pub lambda: f64,
}

/// A layout's atlas, before its points (module notes).
#[derive(Clone, Debug, PartialEq)]
pub struct FillPlan {
    /// The layout.
    pub layout: Layout,
    /// The spans per region side, raised past the one asked where the ring rule or passed reflex vertices need it (module notes).
    pub spans: usize,
    /// The degree both ways.
    pub degree: usize,
    /// The charts, one per region.
    pub charts: Vec<ChartDef>,
    /// The joins.
    pub joins: Vec<Join>,
    /// The cage's points.
    pub points: usize,
    /// The points on joins and star points: the start solve's shared unknowns.
    pub shared: usize,
    /// The runs of the loop, in the layout's order.
    pub runs: Vec<FillRun>,
    /// The kinks, run by run in loop order.
    pub kinks: Vec<Kink>,
    /// Where each loop point lies ([`Layout::boundary`]'s order), split points that are not stops
    /// where the attachment's map puts them.
    pub boundary_at: Vec<LoopPos>,
}

fn invalid<T>(msg: impl Into<String>) -> SplineResult<T> {
    Err(SplineError::Invalid(msg.into()))
}

fn too_large<T>(msg: String) -> SplineResult<T> {
    Err(SplineError::TooLarge(msg))
}

fn small(x: usize) -> f64 {
    f64::from(u32::try_from(x).unwrap_or(u32::MAX))
}

/// The chart's values along a side at the corner `e` of its region (`e` the side's first corner
/// walked round the region): `0` or `n`.
fn value_at_corner(e: usize, n: usize) -> f64 {
    match e {
        0 | 1 => 0.0,
        _ => small(n),
    }
}

/// The chart's value along region side `e`, `k` spans from the side's first corner along the loop.
fn value_along(e: usize, k: usize, n: usize) -> f64 {
    match e {
        0 | 1 => small(k),
        _ => small(n.saturating_sub(k)),
    }
}

/// The line `k` spans from region side `e`'s first corner along the loop, counted from the chart's
/// first domain line along that side.
fn index_along(e: usize, k: usize, n: usize) -> usize {
    match e {
        0 | 1 => k,
        _ => n.saturating_sub(k),
    }
}

/// The frame counts (S0, S1, T0, T1) of a region whose sides `loop_side` lie on the loop.
fn frames_of(loop_side: [bool; 4], h: usize) -> [usize; 4] {
    let f = |e: usize| {
        if loop_side.get(e).copied().unwrap_or(false) {
            h
        } else {
            0
        }
    };
    // S0 is region side 3, S1 side 1, T0 side 0, T1 side 2
    [f(3), f(1), f(0), f(2)]
}

/// A chart of `n × n` unit squares with `frames` (S0, S1, T0, T1), every line complete.
fn chart(n: usize, frames: [usize; 4]) -> ChartDef {
    let [fs0, fs1, ft0, ft1] = frames;
    let line = |lo: usize, hi: usize| -> Vec<Option<f64>> {
        (0..=(lo + n + hi))
            .map(|i| Some(small(i) - small(lo)))
            .collect()
    };
    let s = line(fs0, fs1);
    let t = line(ft0, ft1);
    let (ns, nt) = (s.len(), t.len());
    let mut segments: Vec<Segment> = (0..ns)
        .map(|i| Segment::Column {
            i,
            j0: 0,
            j1: nt - 1,
        })
        .collect();
    segments.extend((0..nt).map(|j| Segment::Row {
        j,
        i0: 0,
        i1: ns - 1,
    }));
    ChartDef { s, t, segments }
}

/// The passed reflex vertices' knots (module notes) at `n` spans, or `None` where one has none.
fn passed_knots(layout: &Layout, n: usize) -> Option<Vec<usize>> {
    let mut out = Vec::new();
    let mut taken = BTreeSet::new();
    for p in &layout.passed {
        let k = (p.fraction * small(n)).round();
        if !(k >= 1.0 && k <= small(n) - 1.0) {
            return None;
        }
        // `k` is a whole number from 1 to n − 1
        let k = (1..n).find(|&x| small(x) == k)?;
        if !taken.insert((p.run, p.side, k)) {
            return None;
        }
        out.push(k);
    }
    Some(out)
}

/// The atlas plan of `layout` at `spans` spans and degree `degree` (module notes).
///
/// # Errors
/// The module notes' refusals.
pub fn fill_plan(layout: Layout, spans: usize, degree: usize) -> SplineResult<FillPlan> {
    if degree != 1 && degree != 3 {
        return Err(SplineError::Unsupported(format!(
            "a fill's cage is cubic or linear, not of degree {degree}"
        )));
    }
    let least = if degree == 3 { 2 } else { 1 };
    if !(least..=MAX_SPANS).contains(&spans) {
        return invalid(format!(
            "a fill of degree {degree} takes {least} to {MAX_SPANS} spans, not {spans}: rule (Z) keeps a star point 2 squares from the loop"
        ));
    }
    let h = (degree - 1) / 2;
    let count = layout.regions.len();
    if count > MAX_CHARTS {
        return too_large(format!(
            "the opening needs {count} charts; the most is {MAX_CHARTS}: make fewer of its points corners"
        ));
    }
    // the passed reflex vertices' knots, `n` raised until each has its own
    // the ring rule's spans (module notes, Spans for the ring rule)
    let mut n = match layout.family {
        Family::OGrid | Family::Lens | Family::CornerRing | Family::Cut(_) => spans.max(degree),
        Family::Fan(_) | Family::OneChart => spans,
    };
    let knots = loop {
        if let Some(k) = passed_knots(&layout, n) {
            break k;
        }
        if n >= MAX_SPANS {
            return too_large(format!(
                "the opening's passed reflex vertices need more than {MAX_SPANS} spans per side, each on its own line"
            ));
        }
        n += 1;
    };
    // the loop's sides, and each region side's owner
    let nb = layout.boundary.len();
    let mut loop_sides = BTreeSet::new();
    for i in 0..nb {
        let next = if i + 1 == nb { 0 } else { i + 1 };
        if let (Some(&a), Some(&b)) = (layout.boundary.get(i), layout.boundary.get(next)) {
            loop_sides.insert((a, b));
        }
    }
    let mut owner: BTreeMap<(Point, Point), (usize, usize)> = BTreeMap::new();
    for (r, q) in layout.regions.iter().enumerate() {
        for e in 0..4 {
            if let (Some(&a), Some(&b)) = (q.get(e), q.get((e + 1) & 3)) {
                owner.insert((a, b), (r, e));
            }
        }
    }
    let side_of = |e: usize| SIDE_OF.get(e).copied().unwrap_or(Side::T0);
    // joins, and each chart's frames
    let mut joins = Vec::new();
    let mut charts = Vec::new();
    let mut interior = 0usize;
    for (r, q) in layout.regions.iter().enumerate() {
        let mut on_loop = [false; 4];
        for e in 0..4 {
            let (Some(&a), Some(&b)) = (q.get(e), q.get((e + 1) & 3)) else {
                continue;
            };
            if loop_sides.contains(&(a, b)) {
                if let Some(x) = on_loop.get_mut(e) {
                    *x = true;
                }
                continue;
            }
            let Some(&(r2, e2)) = owner.get(&(b, a)) else {
                return invalid("a region side with no region across it: a defect of the layout");
            };
            if (r2, e2) > (r, e) {
                interior += 1;
                joins.push(Join {
                    a: (r, side_of(e)),
                    b: (r2, side_of(e2)),
                });
            }
        }
        charts.push(chart(n, frames_of(on_loop, h)));
    }
    // sizes, before anything is built
    let shared =
        interior * n.saturating_sub(1) + layout.inner.len() + layout.splits.len() * (1 + h);
    if shared > MAX_SHARED_UNKNOWNS {
        return too_large(format!(
            "the opening needs {shared} shared points; the most is {MAX_SHARED_UNKNOWNS}: use fewer spans"
        ));
    }
    let points = TSpline::point_count([degree; 2], &charts, &joins)?;
    let most = MAX_POINTS.min(MAX_COORDINATES);
    if points > most {
        return too_large(format!(
            "the opening needs {points} cage points; the most is {most}: use fewer spans"
        ));
    }
    // runs, stops and kinks
    let (pos, total) = layout.arcs();
    let mut runs = Vec::new();
    let mut kinks = Vec::new();
    let mut at_of: BTreeMap<Point, LoopPos> = BTreeMap::new();
    for (ri, run) in layout.runs.iter().enumerate() {
        let m = run.points.len().saturating_sub(1);
        let vertex_of = |p: Point| -> Option<usize> {
            match p {
                Point::Corner(v) => Some(v),
                Point::Split(k) => layout.splits.get(k).and_then(|s| s.vertex),
                Point::Inner(_) => None,
            }
        };
        let (Some(&first), Some(&last)) = (run.points.first(), run.points.last()) else {
            return invalid("a run with no points: a defect of the layout");
        };
        let (Some(from), Some(to)) = (vertex_of(first), vertex_of(last)) else {
            return invalid("a run whose ends are on no vertex: a defect of the layout");
        };
        let start = pos.get(from).copied().unwrap_or(0.0);
        let rel = |abs: f64| -> f64 {
            let r = abs - start;
            if r < 0.0 {
                r + total
            } else {
                r
            }
        };
        let length = if from == to {
            total
        } else {
            rel(pos.get(to).copied().unwrap_or(0.0))
        };
        // each part: its chart, its region side
        let mut parts = Vec::new();
        for w in run.points.windows(2) {
            let [a, b] = w else {
                continue;
            };
            let Some(&(r, e)) = owner.get(&(*a, *b)) else {
                return invalid("a run side in no region: a defect of the layout");
            };
            parts.push((r, e));
        }
        let Some(&(c0, e0)) = parts.first() else {
            return invalid("a run of no side: a defect of the layout");
        };
        // the stops: (loop u, run-relative arc, loop vertex, stop)
        let mut stops: Vec<(usize, f64, usize, Stop)> = Vec::new();
        if run.closed {
            stops.push((
                0,
                0.0,
                from,
                Stop {
                    chart: c0,
                    pin: StopPin::Corner(e0),
                },
            ));
        }
        for (i, p) in run.points.iter().enumerate().take(m).skip(1) {
            let Point::Split(k) = p else {
                continue;
            };
            let Some(v) = layout.splits.get(*k).and_then(|s| s.vertex) else {
                continue;
            };
            let Some(&(r, e)) = parts.get(i) else {
                continue;
            };
            stops.push((
                i * n,
                rel(pos.get(v).copied().unwrap_or(0.0)),
                v,
                Stop {
                    chart: r,
                    pin: StopPin::Corner(e),
                },
            ));
        }
        let mut passed_here = Vec::new();
        for (p, &k) in layout.passed.iter().zip(&knots) {
            if p.run != ri {
                continue;
            }
            let Some(&(r, e)) = parts.get(p.side) else {
                return invalid("a passed reflex vertex on no part: a defect of the layout");
            };
            // the frame lines before the chart's first domain line, along s and along t
            let Some(frames) = charts.get(r).map(|c| {
                let before = |line: &[Option<f64>]| {
                    line.iter()
                        .take_while(|x| matches!(x, Some(v) if *v < 0.0))
                        .count()
                };
                (before(&c.s), before(&c.t))
            }) else {
                continue;
            };
            let value = value_along(e, k, n);
            // T sides cross the s lines, S sides the t lines
            let index = match side_of(e) {
                Side::T0 | Side::T1 => frames.0,
                Side::S0 | Side::S1 => frames.1,
            } + index_along(e, k, n);
            let u = p.side * n + k;
            let arc = rel(pos.get(p.vertex).copied().unwrap_or(0.0));
            let stop = Stop {
                chart: r,
                pin: StopPin::Line(side_of(e), index),
            };
            stops.push((u, arc, p.vertex, stop));
            passed_here.push((u, p.vertex, r, e, value));
        }
        stops.sort_by_key(|s| s.0);
        // stretches between stops, with the run's ends
        let mut marks: Vec<(usize, f64)> = vec![(0, 0.0)];
        marks.extend(stops.iter().filter(|s| s.0 > 0).map(|s| (s.0, s.1)));
        marks.push((m * n, length));
        let per_span = |a: (usize, f64), b: (usize, f64)| -> f64 {
            (b.1 - a.1) / small(b.0.saturating_sub(a.0).max(1))
        };
        let stretch = |u: usize, after: bool| -> f64 {
            // the stretch holding the span after `u` (or before it)
            for w in marks.windows(2) {
                if let [a, b] = w {
                    let inside = if after {
                        a.0 <= u && u < b.0
                    } else {
                        a.0 < u && u <= b.0
                    };
                    if inside {
                        return per_span(*a, *b);
                    }
                }
            }
            0.0
        };
        let arc_at = |u: usize| -> f64 {
            for w in marks.windows(2) {
                if let [a, b] = w {
                    if a.0 <= u && u <= b.0 {
                        if u == a.0 {
                            return a.1;
                        }
                        if u == b.0 {
                            return b.1;
                        }
                        return a.1 + small(u - a.0) * per_span(*a, *b);
                    }
                }
            }
            0.0
        };
        let abs_of = |r: f64| -> f64 {
            let x = start + r;
            if x >= total {
                x - total
            } else {
                x
            }
        };
        // the run's split points and its anchor: their places and kinks
        for (i, p) in run.points.iter().enumerate() {
            let Point::Split(k) = p else {
                continue;
            };
            let interior_point = i > 0 && i < m;
            if !(interior_point || (run.closed && i == 0)) {
                continue;
            }
            let u = i * n;
            let vertex = layout.splits.get(*k).and_then(|s| s.vertex);
            let at = match vertex {
                Some(v) => LoopPos { edge: v, at: 0.0 },
                None => layout.place(abs_of(arc_at(u))),
            };
            at_of.insert(*p, at);
            let (before, after) = if run.closed && i == 0 {
                (stretch(m * n, false), stretch(0, true))
            } else {
                (stretch(u, false), stretch(u, true))
            };
            let Some(&(r, e)) = parts.get(i) else {
                continue;
            };
            kinks.push(Kink {
                run: ri,
                at,
                vertex,
                chart: r,
                side: side_of(e),
                along: value_at_corner(e, n),
                lambda: 0.5 * (before + after),
            });
        }
        for (u, v, r, e, value) in passed_here {
            kinks.push(Kink {
                run: ri,
                at: LoopPos { edge: v, at: 0.0 },
                vertex: Some(v),
                chart: r,
                side: side_of(e),
                along: value,
                lambda: 0.5 * (stretch(u, false) + stretch(u, true)),
            });
        }
        runs.push(FillRun {
            chart: c0,
            side: side_of(e0),
            from,
            to,
            closed: run.closed,
            stops: stops.into_iter().map(|(_, _, v, s)| (v, s)).collect(),
        });
    }
    if kinks
        .iter()
        .any(|k| !(k.lambda.is_finite() && k.lambda > 0.0))
    {
        return invalid("a kink's cross speed is not positive: a defect of the plan");
    }
    let boundary_at = layout
        .boundary
        .iter()
        .map(|&p| match p {
            Point::Corner(v) => LoopPos { edge: v, at: 0.0 },
            q => at_of
                .get(&q)
                .copied()
                .unwrap_or(LoopPos { edge: 0, at: 0.0 }),
        })
        .collect();
    Ok(FillPlan {
        layout,
        spans: n,
        degree,
        charts,
        joins,
        points,
        shared,
        runs,
        kinks,
        boundary_at,
    })
}

impl FillPlan {
    /// The plan's cage with its points placed for a start (module notes): `at` the loop's points
    /// in [`Layout::boundary`]'s order, at [`FillPlan::boundary_at`]. Each inner point goes halfway
    /// from the loop points' centroid to the mean of the loop points of its regions, and every cage
    /// point at its chart's bilinear map of its region's corners at its parameters (frames
    /// extrapolated), weight 1: a plane loop gives a plane cage. Its points only have to be near
    /// the loop for the attachment to pair its sides with their chains; the start sets them.
    ///
    /// # Errors
    /// `Invalid` for a count of `at` other than the loop points'; [`TSpline::from_charts`]'.
    pub fn cage(&self, at: &[Vec3]) -> SplineResult<TSpline> {
        let layout = &self.layout;
        if at.len() != layout.boundary.len() || at.iter().any(|p| !p.is_finite()) {
            return invalid(format!(
                "{} places for a loop of {} points",
                at.len(),
                layout.boundary.len()
            ));
        }
        let mut place: BTreeMap<Point, Vec3> = layout
            .boundary
            .iter()
            .copied()
            .zip(at.iter().copied())
            .collect();
        let centroid = at.iter().fold(Vec3::ZERO, |s, &p| s + p) * (1.0 / small(at.len().max(1)));
        for k in 0..layout.inner.len() {
            let mut sum = Vec3::ZERO;
            let mut count = 0usize;
            let mut seen = BTreeSet::new();
            for q in layout
                .regions
                .iter()
                .filter(|q| q.contains(&Point::Inner(k)))
            {
                for p in q {
                    if let (false, Some(&x)) = (matches!(p, Point::Inner(_)), place.get(p)) {
                        if seen.insert(*p) {
                            sum += x;
                            count += 1;
                        }
                    }
                }
            }
            let mean = if count == 0 {
                centroid
            } else {
                sum * (1.0 / small(count))
            };
            place.insert(Point::Inner(k), centroid + (mean - centroid) * 0.5);
        }
        let degree = [self.degree; 2];
        let first = TSpline::from_charts(
            degree,
            &self.charts,
            &self.joins,
            vec![HPoint::weighted(Vec3::ZERO, 1.0); self.points],
        )?;
        let mut home: Vec<Option<(usize, usize)>> = vec![None; self.points];
        for c in 0..self.charts.len() {
            for (v, g) in first
                .chart_points(c)
                .unwrap_or_default()
                .into_iter()
                .enumerate()
            {
                if let Some(slot) = home.get_mut(g) {
                    slot.get_or_insert((c, v));
                }
            }
        }
        let n = small(self.spans);
        let mut ctrl = Vec::new();
        for slot in &home {
            let Some((c, v)) = *slot else {
                return invalid("a cage point in no chart: a defect of the plan");
            };
            let (Some(q), Some((s, t))) = (
                layout.regions.get(c),
                first.chart_mesh(c).and_then(|m| m.vertex_param(v)),
            ) else {
                return invalid("a chart with no region: a defect of the plan");
            };
            let corner = |i: usize| {
                q.get(i)
                    .and_then(|p| place.get(p))
                    .copied()
                    .unwrap_or(centroid)
            };
            let (u, w) = (s / n, t / n);
            let p = corner(0) * ((1.0 - u) * (1.0 - w))
                + corner(1) * (u * (1.0 - w))
                + corner(2) * (u * w)
                + corner(3) * ((1.0 - u) * w);
            ctrl.push(HPoint::weighted(p, 1.0));
        }
        TSpline::from_charts(degree, &self.charts, &self.joins, ctrl)
    }
}
