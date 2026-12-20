//! Quad layouts of an opening (T-spline Surface, step 3 design §3): which regions a loop is cut
//! into, where their corners and split points are, and which inner points they meet at. Shared by
//! Fill (`tspline::atlas_layout`) and Patch (`fill_iso`, F4), so it computes nothing from
//! coordinates: its inputs are numbers the kernel measured.
//!
//! # Input
//!
//! One loop as a cyclic list of vertices ([`LoopVertex`]), each with its class ([`Class`]), its
//! turn θ in degrees, and the arc length of the loop from it to the next (the kernel's edge
//! lengths). A loop may visit a vertex twice (design §2.1): it is then two entries. The caller's
//! policy: which vertices are corners is already in the classes (Fill: θ < 135° per §3.1, a class
//! the user forces included; Patch: turn > `corner_turn`), and the largest fan (Fill 8, Patch 16).
//! And a question the layout asks of the caller: where a cut at a place of the loop would fall
//! ([`Lands`], the kernel's `edge_cut_lands` for Fill), so a split point that would fall on a
//! vertex is that vertex (rule F25).
//!
//! # Output
//!
//! A [`Layout`]: its regions, each a quad of four points named by kind ([`Point`]: loop corner,
//! split point, inner point) listed anticlockwise about the loop's vector area; the inner points
//! with their valences; the split points in loop order, each with its place; the loop's points in
//! loop order; the passed reflex vertices; and the loop's runs (between corners, a run meeting
//! itself, or closed), each its loop points in order.
//!
//! # The layouts (design §3.3)
//!
//! With `c` corners: 0 the O-grid (four ring regions `(S_k, S_k+1, C_k+1, C_k)` and the centre
//! `(C_0 … C_3)`, the four `C` of valence 3), 1 the corner ring (`Q_A = (A, S_1, X, S_5)`,
//! `Q_k = (S_k, S_k+1, ·, ·)` and the centre `(X, Y, Z, W)`: X of valence 4, Y, Z, W of 3), 2 the lens
//! (`(A, F_1a, C_1, F_2b)`, `(F_1a, F_1b, C_2, C_1)`, `(F_1b, B, F_2a, C_2)`, `(F_2a, F_2b, C_1, C_2)`),
//! 3 and 5 to the largest fan the fan (region `k` the kite `(C, M_k, V_k+1, M_k+1)`, as
//! `TSpline::polygon_cage` numbers its charts), 4 one region, and above the largest fan a cut:
//! a seam between the split points of two sides `⌊c/2⌋` apart, both pieces laid out again, the
//! seam's middle an inner point of valence 4. A piece is cut at two sides of the loop, never at a
//! seam, so a seam's middle is the only point on it. One hole and more holes (§3.3's rings and
//! pieces) are milestone F2's and not taken here: the input is one loop.
//!
//! # Split points (design §3.1)
//!
//! A side's split point, where it is the one split point of its interval (a fan's side, the
//! O-grid's halves and quarters, a cut's seam ends and their halves), goes at the reflex vertex
//! (θ > 180°) of largest θ inside the interval (the first along the run on a tie), else at the
//! interval's arc-length middle. The lens's and the corner ring's split points go at thirds and
//! sixths of their run. The O-grid's first split point is the loop's vertex 0, the anchor of its
//! closed run (design §5.1: a closed chain of several edges needs its anchor on a vertex).
//!
//! **Positions are the attachment's.** A split point on a vertex is a stop of its run: the
//! attachment pins it there (design §5.4). Every other split point lies where the attachment's
//! own map puts the join between two charts: the run's arc length is proportional between stops,
//! so a split point that is not a stop is placed by chart sides counted between the stops round
//! it. A split point at the middle of its interval is that place whenever its interval's halves
//! hold as many chart sides, which every layout here keeps. Each split point that is not a stop is
//! then asked where a cut there falls ([`Lands`]); one that falls on a vertex is that vertex, a
//! stop, and the places of the others are taken again. The passes repeat while one moves (at most
//! one per split point).
//!
//! # Certificates
//!
//! Each layout is checked before it is returned, exactly, on integers:
//! - **the index sum** (Bommes et al. 2013): Σ over loop points of (2 − r) plus Σ over inner points
//!   of (4 − valence) equals 4, with r = 1 at corners and 2 at split points (design §3.2);
//! - **the chart-corner count**: Σ over points of the regions meeting there equals 4 × regions;
//! - **pairing**: every interior side lies in exactly two regions, traversed opposite ways, and
//!   every loop side in exactly one, along the loop. With the count above this excludes T-points:
//!   a point inside another region's side would leave that side unpaired;
//! - **(Z) room**: no inner point is a loop point, so with `n ≥ 2` spans per region side every
//!   star point stands at least two squares from the loop (design §3.4).
//!
//! A failed check is a defect, never a refusal: every family is derived to pass.
//!
//! # Refusals
//!
//! None for valid input. Malformed input: no vertex or more than [`MAX_LOOP_VERTICES`], a turn
//! not finite or outside (0°, 360°), an arc length not finite and positive, a largest fan outside
//! 5 to 16 (a cut piece has at least `⌊9/2⌋ + 2 = 6` corners, and a fan of 4 would not end the
//! cuts). One case the caller's tolerance makes: a split point a cut would put on its side's own
//! end corner, or on another split point's vertex, which only an edge shorter than its tolerance
//! gives: refused naming the side (`Unsupported`, with a tip).
//!
//! # Work
//!
//! Linear in the vertices per placing pass, at most one pass per split point; at most
//! [`MAX_PIECES`] pieces. No recursion: pieces wait on a work list. No floating-point decision but
//! the placing: arc lengths are compared only to place split points, ties by run order.
//!
//! Not upstream. Deviations: the classes are `Corner` and `Straight` only (a forced class is the
//! caller's: it is already in the class given); the (Z) room certificate checks that no star point
//! is a loop point (the fan's centre is one region side from its side's split point, so "two region
//! sides" would refuse the fan); the lens's and the corner ring's split points stay at thirds and
//! sixths, a reflex vertex on them passed; the snap is asked at the layout's places, before
//! passed reflex vertices are pinned to knots (`atlas_layout`).

use std::collections::{BTreeMap, BTreeSet};

use crate::tspline::{SplineError, SplineResult};

/// Most vertices of one loop.
pub const MAX_LOOP_VERTICES: usize = 4096;
/// Most pieces a cut layout makes.
pub const MAX_PIECES: usize = 64;
/// The largest fans a caller may ask for: 5 (a cut piece has at least 6 corners) to 16
/// (`tspline::MAX_VALENCE`).
pub const FANS: std::ops::RangeInclusive<usize> = 5..=16;

/// A loop vertex's class (design §3.1): the caller's corner rule's answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// A corner of one region, a sheet corner (r = 1).
    Corner,
    /// A split point or passed (r = 2 or none).
    Straight,
}

/// One vertex of the loop, with the loop from it to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopVertex {
    /// Its class.
    pub class: Class,
    /// Its turn θ, degrees, in (0, 360): above 180 it is reflex.
    pub turn: f64,
    /// The arc length of the loop from it to the next vertex.
    pub length: f64,
}

/// A place on the loop: on edge `edge` (from vertex `edge` to the next), at the fraction `at` of
/// it, `0 ≤ at < 1`; `at = 0` is vertex `edge`. The fraction is of the edge's arc length, which the
/// attachment's map makes the fraction of the edge's parameter too (design §5.4: arc length
/// proportional between stops, each edge's map affine).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopPos {
    /// The edge.
    pub edge: usize,
    /// The fraction along it.
    pub at: f64,
}

/// Where a cut at a place of the loop falls (the caller's answer, the kernel's `edge_cut_lands`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lands {
    /// Inside the edge.
    Inside,
    /// On the edge's start vertex.
    AtStart,
    /// On the edge's end vertex.
    AtEnd,
}

/// A point of a layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Point {
    /// A loop corner, by its loop vertex.
    Corner(usize),
    /// A split point, by its place in [`Layout::splits`].
    Split(usize),
    /// An inner point, by its place in [`Layout::inner`].
    Inner(usize),
}

/// The layout's family (design §3.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// No corner.
    OGrid,
    /// One corner.
    CornerRing,
    /// Two corners.
    Lens,
    /// A fan of so many corners.
    Fan(usize),
    /// Four corners: one region.
    OneChart,
    /// Cut into so many pieces, each a fan.
    Cut(usize),
}

/// A split point of a layout.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Split {
    /// Its place on the loop.
    pub at: LoopPos,
    /// The loop vertex it is on, where it is on one (then a stop of its run).
    pub vertex: Option<usize>,
    /// Its arc length along the loop from vertex 0.
    pub arc: f64,
}

/// A passed reflex vertex (design §3.1): inside one region's side.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Passed {
    /// The loop vertex.
    pub vertex: usize,
    /// The run it is on, by its place in [`Layout::runs`].
    pub run: usize,
    /// The region side of the run it is inside: between the run's points `side` and `side + 1`.
    pub side: usize,
    /// How far along that region side, by arc length, in (0, 1).
    pub fraction: f64,
}

/// A run of the loop: the loop's points from a corner to the next (or the anchor round to itself
/// on a closed run, the one corner round to itself on a run meeting itself), in loop order.
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    /// Its points, its two ends included.
    pub points: Vec<Point>,
    /// Whether it goes round the loop with no corner (the O-grid's).
    pub closed: bool,
}

/// A quad layout of one loop (module notes).
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    /// Its family.
    pub family: Family,
    /// The loop's vertices as given.
    pub vertices: Vec<LoopVertex>,
    /// The corners, loop vertices in loop order.
    pub corners: Vec<usize>,
    /// The split points, in loop order from vertex 0.
    pub splits: Vec<Split>,
    /// The inner points' valences.
    pub inner: Vec<usize>,
    /// The regions, each anticlockwise.
    pub regions: Vec<[Point; 4]>,
    /// The loop's points (corners and split points) in loop order from vertex 0.
    pub boundary: Vec<Point>,
    /// The runs.
    pub runs: Vec<Run>,
    /// The passed reflex vertices, in loop order.
    pub passed: Vec<Passed>,
}

fn invalid<T>(msg: impl Into<String>) -> SplineResult<T> {
    Err(SplineError::Invalid(msg.into()))
}

fn defect(what: &str) -> SplineError {
    SplineError::Invalid(format!(
        "a fill layout fails its own check ({what}): a defect"
    ))
}

/// How a split point is placed (module notes, Split points).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Rule {
    /// At the largest reflex θ inside its interval, else its middle.
    Middle,
    /// By count between the stops round it, no reflex search (lens, corner ring).
    Equal,
}

/// A split point made, before placing: its interval's ends and its rule.
#[derive(Clone, Copy, Debug)]
struct Made {
    left: Point,
    right: Point,
    rule: Rule,
}

/// A side of a piece being laid out: along the loop from one point to the next, or a seam through
/// its middle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PieceSide {
    Loop(Point, Point),
    Seam(Point, Point, Point),
}

impl PieceSide {
    fn from(self) -> Point {
        match self {
            PieceSide::Loop(a, _) | PieceSide::Seam(a, _, _) => a,
        }
    }
    fn to(self) -> Point {
        match self {
            PieceSide::Loop(_, b) | PieceSide::Seam(_, _, b) => b,
        }
    }
}

/// The layout under construction.
struct Build {
    made: Vec<Made>,
    anchors: BTreeMap<usize, usize>,
    inner: usize,
    regions: Vec<[Point; 4]>,
    runs: Vec<Run>,
}

impl Build {
    fn inner_point(&mut self) -> Point {
        self.inner += 1;
        Point::Inner(self.inner - 1)
    }

    /// A new split point between the adjacent run points `left` and `right`, inserted there.
    fn split(&mut self, left: Point, right: Point, rule: Rule) -> SplineResult<Point> {
        let id = Point::Split(self.made.len());
        for run in &mut self.runs {
            let at = run
                .points
                .windows(2)
                .position(|w| matches!(w, [a, b] if *a == left && *b == right));
            if let Some(i) = at {
                let mut points: Vec<Point> = run.points.iter().take(i + 1).copied().collect();
                points.push(id);
                points.extend(run.points.iter().skip(i + 1).copied());
                run.points = points;
                self.made.push(Made { left, right, rule });
                return Ok(id);
            }
        }
        Err(defect("a split between points not adjacent on a run"))
    }

    /// A fan on `sides` (module notes): one split point on each loop side, the seam's middle on a
    /// seam, the regions `(C, M_k, V_k+1, M_k+1)`.
    fn fan(&mut self, sides: &[PieceSide]) -> SplineResult<()> {
        let mut mids = Vec::new();
        for s in sides {
            mids.push(match *s {
                PieceSide::Loop(a, b) => self.split(a, b, Rule::Middle)?,
                PieceSide::Seam(_, m, _) => m,
            });
        }
        let centre = self.inner_point();
        let k = sides.len();
        for (i, s) in sides.iter().enumerate() {
            let next = if i + 1 == k { 0 } else { i + 1 };
            let (Some(&m), Some(&m_next)) = (mids.get(i), mids.get(next)) else {
                return Err(defect("a fan side without its middle"));
            };
            self.regions.push([centre, m, s.to(), m_next]);
        }
        Ok(())
    }

    /// A piece of more sides than the largest fan cut in two (module notes): at two loop sides
    /// `⌊k/2⌋` apart, the first such pair from side 0.
    fn cut(&mut self, sides: &[PieceSide]) -> SplineResult<[Vec<PieceSide>; 2]> {
        let k = sides.len();
        let half = k / 2;
        let pick = (0..k).find(|&i| {
            let j = (i + half).checked_rem(k).unwrap_or(0);
            matches!(sides.get(i), Some(PieceSide::Loop(..)))
                && matches!(sides.get(j), Some(PieceSide::Loop(..)))
        });
        let Some(i) = pick else {
            return Err(defect("a piece to cut with no two loop sides apart"));
        };
        let j = (i + half).checked_rem(k).unwrap_or(0);
        let (Some(&si), Some(&sj)) = (sides.get(i), sides.get(j)) else {
            return Err(defect("a cut side out of range"));
        };
        let a = self.split(si.from(), si.to(), Rule::Middle)?;
        let b = self.split(sj.from(), sj.to(), Rule::Middle)?;
        let q = self.inner_point();
        let at = |x: usize| sides.get(x.checked_rem(k).unwrap_or(0)).copied();
        let mut one = vec![PieceSide::Loop(a, si.to())];
        for x in i + 1..i + half {
            one.extend(at(x));
        }
        one.push(PieceSide::Loop(sj.from(), b));
        one.push(PieceSide::Seam(b, q, a));
        let mut two = vec![PieceSide::Loop(b, sj.to())];
        for x in i + half + 1..i + k {
            two.extend(at(x));
        }
        two.push(PieceSide::Loop(si.from(), a));
        two.push(PieceSide::Seam(a, q, b));
        Ok([one, two])
    }
}

/// The loop's arc length at each vertex from vertex 0, and the whole length.
fn arcs(vertices: &[LoopVertex]) -> (Vec<f64>, f64) {
    let mut pos = Vec::new();
    let mut run = 0.0;
    for v in vertices {
        pos.push(run);
        run += v.length;
    }
    (pos, run)
}

/// The place on the loop at the arc length `abs` from vertex 0 (`0 ≤ abs < total`).
fn place(vertices: &[LoopVertex], pos: &[f64], abs: f64) -> LoopPos {
    let k = pos.iter().rposition(|&p| p <= abs).unwrap_or(0);
    let start = pos.get(k).copied().unwrap_or(0.0);
    let len = vertices.get(k).map_or(1.0, |v| v.length);
    let at = (abs - start) / len;
    if at >= 1.0 {
        let next = if k + 1 >= vertices.len() { 0 } else { k + 1 };
        return LoopPos {
            edge: next,
            at: 0.0,
        };
    }
    LoopPos {
        edge: k,
        at: at.max(0.0),
    }
}

/// Where a run lies on the loop: its start vertex and arc, its length, and the run-relative arc of
/// each loop vertex strictly inside it.
struct Span {
    start: f64,
    length: f64,
    inside: Vec<(usize, f64)>,
}

fn span_of(vertices: &[LoopVertex], pos: &[f64], total: f64, from: usize, to: usize) -> Span {
    let n = vertices.len();
    let start = pos.get(from).copied().unwrap_or(0.0);
    let mut inside = Vec::new();
    let mut r = vertices.get(from).map_or(0.0, |v| v.length);
    let mut v = if from + 1 >= n { 0 } else { from + 1 };
    for _ in 0..n {
        if v == to {
            break;
        }
        inside.push((v, r));
        r += vertices.get(v).map_or(0.0, |x| x.length);
        v = if v + 1 >= n { 0 } else { v + 1 };
    }
    let length = if from == to { total } else { r };
    Span {
        start,
        length,
        inside,
    }
}

/// A run's split points placed (module notes, Split points): each run point's run-relative arc,
/// and its vertex where it is on one.
#[allow(clippy::too_many_arguments)]
fn place_run(
    vertices: &[LoopVertex],
    pos: &[f64],
    total: f64,
    run: &Run,
    from: usize,
    made: &[Made],
    anchors: &BTreeMap<usize, usize>,
    lands: &mut dyn FnMut(LoopPos) -> SplineResult<Lands>,
) -> SplineResult<Vec<(f64, Option<usize>)>> {
    let to = match run.points.last() {
        Some(Point::Corner(v)) => *v,
        _ => from,
    };
    let span = span_of(vertices, pos, total, from, to);
    let m = run.points.len().saturating_sub(1);
    let mut fixed: Vec<Option<(f64, Option<usize>)>> = vec![None; m + 1];
    if let Some(f) = fixed.first_mut() {
        *f = Some((0.0, Some(from)));
    }
    if let Some(f) = fixed.last_mut() {
        *f = Some((span.length, Some(to)));
    }
    for (i, p) in run.points.iter().enumerate() {
        if let Point::Split(id) = p {
            if let (Some(&v), Some(slot)) = (anchors.get(id), fixed.get_mut(i)) {
                if v == from && i == 0 {
                    *slot = Some((0.0, Some(v)));
                }
            }
        }
    }
    let nominal = |fixed: &[Option<(f64, Option<usize>)>], i: usize| -> f64 {
        if let Some(Some((r, _))) = fixed.get(i) {
            return *r;
        }
        let a = (0..i)
            .rev()
            .find(|&j| matches!(fixed.get(j), Some(Some(_))));
        let b = (i + 1..fixed.len()).find(|&j| matches!(fixed.get(j), Some(Some(_))));
        match (a, b) {
            (Some(a), Some(b)) => {
                let ra = fixed.get(a).copied().flatten().map_or(0.0, |x| x.0);
                let rb = fixed.get(b).copied().flatten().map_or(0.0, |x| x.0);
                ra + (rb - ra) * ((i - a) as f64) / ((b - a) as f64)
            }
            _ => 0.0,
        }
    };
    let index_of = |p: Point, last: bool| -> Option<usize> {
        if last {
            run.points.iter().rposition(|&q| q == p)
        } else {
            run.points.iter().position(|&q| q == p)
        }
    };
    let used = |fixed: &[Option<(f64, Option<usize>)>], v: usize| {
        fixed.iter().flatten().any(|&(_, w)| w == Some(v))
    };
    // reflex vertices, in the order the split points were made
    let mut order: Vec<(usize, usize)> = run
        .points
        .iter()
        .enumerate()
        .filter_map(|(i, p)| match p {
            Point::Split(id) => Some((*id, i)),
            _ => None,
        })
        .collect();
    order.sort_unstable();
    for &(id, i) in &order {
        let Some(mk) = made.get(id) else {
            continue;
        };
        if mk.rule != Rule::Middle || matches!(fixed.get(i), Some(Some(_))) {
            continue;
        }
        let (Some(l), Some(r)) = (index_of(mk.left, false), index_of(mk.right, true)) else {
            continue;
        };
        let (lo, hi) = (nominal(&fixed, l), nominal(&fixed, r));
        let mut best: Option<(usize, f64, f64)> = None;
        for &(v, rv) in &span.inside {
            let Some(x) = vertices.get(v) else {
                continue;
            };
            if x.class != Class::Straight || !(x.turn > 180.0) || !(lo < rv && rv < hi) {
                continue;
            }
            if used(&fixed, v) {
                continue;
            }
            if best.is_none_or(|(_, t, _)| x.turn > t) {
                best = Some((v, x.turn, rv));
            }
        }
        if let (Some((v, _, rv)), Some(slot)) = (best, fixed.get_mut(i)) {
            *slot = Some((rv, Some(v)));
        }
    }
    // the snap (rule F25), pass after pass while a split point moves
    let n = vertices.len();
    for _ in 0..=m {
        let mut moved = false;
        for i in 1..m {
            if matches!(fixed.get(i), Some(Some(_))) {
                continue;
            }
            let r = nominal(&fixed, i);
            let mut abs = span.start + r;
            if abs >= total {
                abs -= total;
            }
            let at = place(vertices, pos, abs);
            let on = if at.at == 0.0 {
                Some(at.edge)
            } else {
                match lands(at)? {
                    Lands::Inside => None,
                    Lands::AtStart => Some(at.edge),
                    Lands::AtEnd => Some(if at.edge + 1 >= n { 0 } else { at.edge + 1 }),
                }
            };
            let Some(v) = on else {
                continue;
            };
            let rv = span.inside.iter().find(|&&(w, _)| w == v).map(|&(_, x)| x);
            let before = (0..i)
                .rev()
                .find_map(|j| fixed.get(j).copied().flatten())
                .map_or(0.0, |x| x.0);
            let after = (i + 1..=m)
                .find_map(|j| fixed.get(j).copied().flatten())
                .map_or(span.length, |x| x.0);
            match rv {
                Some(rv) if before < rv && rv < after && !used(&fixed, v) => {
                    if let Some(slot) = fixed.get_mut(i) {
                        *slot = Some((rv, Some(v)));
                    }
                    moved = true;
                }
                _ => {
                    return Err(SplineError::Unsupported(format!(
                        "the rim's stretch from vertex {from} is too short for its regions: a split point on it falls on vertex {v}, which another point of the layout holds: use fewer spans, or make the short edge there longer or merge it with its neighbour"
                    )))
                }
            }
        }
        if !moved {
            break;
        }
    }
    let mut out = Vec::new();
    for i in 0..=m {
        let r = nominal(&fixed, i);
        let v = fixed.get(i).copied().flatten().and_then(|x| x.1);
        out.push((r, v));
    }
    Ok(out)
}

/// The quad layout of one loop (module notes): its family by the corner count, its split points
/// placed, its certificates checked.
///
/// # Errors
/// `Invalid` for malformed input; `Unsupported` for a split point a cut would put on another
/// point's vertex (module notes, Refusals), with a tip; `Invalid` naming a defect for a failed
/// certificate; the caller's `lands` errors.
pub fn quad_layout(
    vertices: &[LoopVertex],
    largest_fan: usize,
    lands: &mut dyn FnMut(LoopPos) -> SplineResult<Lands>,
) -> SplineResult<Layout> {
    let n = vertices.len();
    if n == 0 || n > MAX_LOOP_VERTICES {
        return invalid(format!("a loop of {n} vertices (1 to {MAX_LOOP_VERTICES})"));
    }
    if !FANS.contains(&largest_fan) {
        return invalid(format!("a largest fan of {largest_fan} (5 to 16)"));
    }
    for (k, v) in vertices.iter().enumerate() {
        if !(v.turn.is_finite() && v.turn > 0.0 && v.turn < 360.0) {
            return invalid(format!("vertex {k}'s turn {} is not in (0°, 360°)", v.turn));
        }
        if !(v.length.is_finite() && v.length > 0.0) {
            return invalid(format!(
                "the loop's arc length from vertex {k} is not finite and positive"
            ));
        }
    }
    let (pos, total) = arcs(vertices);
    if !(total.is_finite() && total > 0.0) {
        return invalid("the loop's length is not finite");
    }
    let corners: Vec<usize> = (0..n)
        .filter(|&k| vertices.get(k).is_some_and(|v| v.class == Class::Corner))
        .collect();
    let c = corners.len();
    let corner = |k: usize| {
        Point::Corner(
            corners
                .get(k.checked_rem(c).unwrap_or(0))
                .copied()
                .unwrap_or(0),
        )
    };
    let mut b = Build {
        made: Vec::new(),
        anchors: BTreeMap::new(),
        inner: 0,
        regions: Vec::new(),
        runs: Vec::new(),
    };
    let family = match c {
        0 => {
            let s0 = Point::Split(0);
            b.made.push(Made {
                left: s0,
                right: s0,
                rule: Rule::Middle,
            });
            b.anchors.insert(0, 0);
            b.runs.push(Run {
                points: vec![s0, s0],
                closed: true,
            });
            let s2 = b.split(s0, s0, Rule::Middle)?;
            let s1 = b.split(s0, s2, Rule::Middle)?;
            let s3 = b.split(s2, s0, Rule::Middle)?;
            let s = [s0, s1, s2, s3];
            let cs = [
                b.inner_point(),
                b.inner_point(),
                b.inner_point(),
                b.inner_point(),
            ];
            for k in 0..4 {
                let next = (k + 1) & 3;
                if let (Some(&a), Some(&bb), Some(&cn), Some(&ck)) =
                    (s.get(k), s.get(next), cs.get(next), cs.get(k))
                {
                    b.regions.push([a, bb, cn, ck]);
                }
            }
            b.regions.push(cs);
            Family::OGrid
        }
        1 => {
            let a = corner(0);
            b.runs.push(Run {
                points: vec![a, a],
                closed: false,
            });
            let mut s = Vec::new();
            let mut left = a;
            for _ in 0..5 {
                let x = b.split(left, a, Rule::Equal)?;
                s.push(x);
                left = x;
            }
            let [x, y, z, w] = [
                b.inner_point(),
                b.inner_point(),
                b.inner_point(),
                b.inner_point(),
            ];
            let at = |k: usize| s.get(k).copied().unwrap_or(a);
            let (s1, s2, s3, s4, s5) = (at(0), at(1), at(2), at(3), at(4));
            b.regions.push([a, s1, x, s5]);
            b.regions.push([s1, s2, y, x]);
            b.regions.push([s2, s3, z, y]);
            b.regions.push([s3, s4, w, z]);
            b.regions.push([s4, s5, x, w]);
            b.regions.push([x, y, z, w]);
            Family::CornerRing
        }
        2 => {
            let (a, bb) = (corner(0), corner(1));
            b.runs.push(Run {
                points: vec![a, bb],
                closed: false,
            });
            b.runs.push(Run {
                points: vec![bb, a],
                closed: false,
            });
            let f1a = b.split(a, bb, Rule::Equal)?;
            let f1b = b.split(f1a, bb, Rule::Equal)?;
            let f2a = b.split(bb, a, Rule::Equal)?;
            let f2b = b.split(f2a, a, Rule::Equal)?;
            let (c1, c2) = (b.inner_point(), b.inner_point());
            b.regions.push([a, f1a, c1, f2b]);
            b.regions.push([f1a, f1b, c2, c1]);
            b.regions.push([f1b, bb, f2a, c2]);
            b.regions.push([f2a, f2b, c1, c2]);
            Family::Lens
        }
        _ => {
            for k in 0..c {
                b.runs.push(Run {
                    points: vec![corner(k), corner(k + 1)],
                    closed: false,
                });
            }
            let whole: Vec<PieceSide> = (0..c)
                .map(|k| PieceSide::Loop(corner(k), corner(k + 1)))
                .collect();
            if c == 4 {
                b.regions.push([corner(0), corner(1), corner(2), corner(3)]);
                Family::OneChart
            } else if c <= largest_fan {
                b.fan(&whole)?;
                Family::Fan(c)
            } else {
                let mut work = vec![whole];
                let mut pieces = 0usize;
                while let Some(piece) = work.pop() {
                    if piece.len() <= largest_fan {
                        b.fan(&piece)?;
                        pieces += 1;
                        continue;
                    }
                    if pieces + work.len() + 2 > MAX_PIECES {
                        return Err(SplineError::TooLarge(format!(
                            "a loop of {c} corners needs more than {MAX_PIECES} pieces"
                        )));
                    }
                    let [one, two] = b.cut(&piece)?;
                    work.push(two);
                    work.push(one);
                }
                Family::Cut(pieces)
            }
        }
    };
    // place each run's split points
    let mut arc_of: BTreeMap<usize, (f64, Option<usize>)> = BTreeMap::new();
    let mut run_arcs: Vec<Vec<f64>> = Vec::new();
    for run in &b.runs {
        let from = match run.points.first() {
            Some(Point::Corner(v)) => *v,
            _ => 0,
        };
        let placed = place_run(vertices, &pos, total, run, from, &b.made, &b.anchors, lands)?;
        let start = pos.get(from).copied().unwrap_or(0.0);
        let mut ra = Vec::new();
        for (p, &(r, v)) in run.points.iter().zip(&placed) {
            ra.push(r);
            if let Point::Split(id) = p {
                let mut abs = start + r;
                if abs >= total {
                    abs -= total;
                }
                let abs = v.and_then(|v| pos.get(v).copied()).unwrap_or(abs);
                arc_of.entry(*id).or_insert((abs, v));
            }
        }
        run_arcs.push(ra);
    }
    // renumber the split points in loop order
    let mut ids: Vec<(f64, usize)> = arc_of.iter().map(|(&id, &(a, _))| (a, id)).collect();
    ids.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
    let mut renumber: BTreeMap<usize, usize> = BTreeMap::new();
    let mut splits = Vec::new();
    for (k, &(a, id)) in ids.iter().enumerate() {
        renumber.insert(id, k);
        let vertex = arc_of.get(&id).and_then(|x| x.1);
        let at = match vertex {
            Some(v) => LoopPos { edge: v, at: 0.0 },
            None => place(vertices, &pos, a),
        };
        splits.push(Split { at, vertex, arc: a });
    }
    if renumber.len() != b.made.len() {
        return Err(defect("a split point on no run"));
    }
    let map = |p: Point| -> Point {
        match p {
            Point::Split(id) => Point::Split(renumber.get(&id).copied().unwrap_or(id)),
            q => q,
        }
    };
    let regions: Vec<[Point; 4]> = b.regions.iter().map(|q| q.map(map)).collect();
    let runs: Vec<Run> = b
        .runs
        .iter()
        .map(|r| Run {
            points: r.points.iter().map(|&p| map(p)).collect(),
            closed: r.closed,
        })
        .collect();
    // the loop's points in loop order
    let mut boundary: Vec<(f64, Point)> = corners
        .iter()
        .map(|&v| (pos.get(v).copied().unwrap_or(0.0), Point::Corner(v)))
        .collect();
    boundary.extend(
        splits
            .iter()
            .enumerate()
            .map(|(k, s)| (s.arc, Point::Split(k))),
    );
    boundary.sort_by(|x, y| x.0.total_cmp(&y.0));
    let boundary: Vec<Point> = boundary.into_iter().map(|(_, p)| p).collect();
    // passed reflex vertices
    let on_split: BTreeSet<usize> = splits.iter().filter_map(|s| s.vertex).collect();
    let mut passed = Vec::new();
    for (ri, (run, ra)) in runs.iter().zip(&run_arcs).enumerate() {
        let from = match run.points.first() {
            Some(Point::Corner(v)) => *v,
            _ => 0,
        };
        let to = match run.points.last() {
            Some(Point::Corner(v)) => *v,
            _ => from,
        };
        for (v, rv) in span_of(vertices, &pos, total, from, to).inside {
            let Some(x) = vertices.get(v) else {
                continue;
            };
            if x.class != Class::Straight || !(x.turn > 180.0) || on_split.contains(&v) {
                continue;
            }
            let side = ra
                .windows(2)
                .position(|w| matches!(w, [a, b] if *a < rv && rv < *b));
            let Some(side) = side else {
                return Err(defect("a passed reflex vertex on no region side"));
            };
            let (a, bb) = (
                ra.get(side).copied().unwrap_or(0.0),
                ra.get(side + 1).copied().unwrap_or(1.0),
            );
            passed.push(Passed {
                vertex: v,
                run: ri,
                side,
                fraction: (rv - a) / (bb - a),
            });
        }
    }
    passed.sort_by_key(|p| p.vertex);
    let inner = valences(&regions, b.inner);
    let layout = Layout {
        family,
        vertices: vertices.to_vec(),
        corners,
        splits,
        inner,
        regions,
        boundary,
        runs,
        passed,
    };
    certify(&layout)?;
    Ok(layout)
}

impl Layout {
    /// The loop's arc length at each vertex from vertex 0, and the loop's whole length.
    #[must_use]
    pub fn arcs(&self) -> (Vec<f64>, f64) {
        arcs(&self.vertices)
    }

    /// The place on the loop at the arc length `abs` from vertex 0, `0 ≤ abs <` the loop's length.
    #[must_use]
    pub fn place(&self, abs: f64) -> LoopPos {
        let (pos, _) = arcs(&self.vertices);
        place(&self.vertices, &pos, abs)
    }
}

/// Each inner point's valence: the regions meeting there.
fn valences(regions: &[[Point; 4]], count: usize) -> Vec<usize> {
    let mut out = vec![0usize; count];
    for q in regions {
        for p in q {
            if let Point::Inner(k) = p {
                if let Some(x) = out.get_mut(*k) {
                    *x += 1;
                }
            }
        }
    }
    out
}

/// The layout's certificates (module notes), on integers.
fn certify(l: &Layout) -> SplineResult<()> {
    let mut meet: BTreeMap<Point, i64> = BTreeMap::new();
    for q in &l.regions {
        for &p in q {
            *meet.entry(p).or_insert(0) += 1;
        }
    }
    // the chart-corner count
    let total: i64 = meet.values().sum();
    if usize::try_from(total).ok() != l.regions.len().checked_mul(4) {
        return Err(defect("the chart-corner count"));
    }
    // r at the loop points, and the index sum
    let mut sum = 0i64;
    for &p in &l.boundary {
        let r = meet.get(&p).copied().unwrap_or(0);
        let want = match p {
            Point::Corner(_) => 1,
            _ => 2,
        };
        if r != want {
            return Err(defect("a loop point's region count"));
        }
        sum += 2 - r;
    }
    for (k, &v) in l.inner.iter().enumerate() {
        let r = meet.get(&Point::Inner(k)).copied().unwrap_or(0);
        if usize::try_from(r).ok() != Some(v) || v < 3 {
            return Err(defect("an inner point's valence"));
        }
        sum += 4 - r;
    }
    if sum != 4 {
        return Err(defect("the index sum"));
    }
    // (Z) room: no inner point on the loop, and every point of a region is the loop's or inner
    for q in &l.regions {
        for &p in q {
            let ok = match p {
                Point::Inner(k) => k < l.inner.len(),
                _ => l.boundary.contains(&p),
            };
            if !ok {
                return Err(defect("a region's point is neither the loop's nor inner"));
            }
        }
    }
    // pairing: loop sides once along the loop, interior sides twice, opposite ways
    let mut sides: BTreeMap<(Point, Point), usize> = BTreeMap::new();
    for q in &l.regions {
        for e in 0..4 {
            let (Some(&a), Some(&b)) = (q.get(e), q.get((e + 1) & 3)) else {
                return Err(defect("a region side"));
            };
            if a == b {
                return Err(defect("a region side of one point"));
            }
            *sides.entry((a, b)).or_insert(0) += 1;
        }
    }
    let k = l.boundary.len();
    let mut loop_sides = BTreeSet::new();
    for i in 0..k {
        let (Some(&a), Some(&b)) = (
            l.boundary.get(i),
            l.boundary.get(if i + 1 == k { 0 } else { i + 1 }),
        ) else {
            return Err(defect("a loop side"));
        };
        loop_sides.insert((a, b));
    }
    for (&(a, b), &count) in &sides {
        let back = sides.get(&(b, a)).copied().unwrap_or(0);
        let fine = if loop_sides.contains(&(a, b)) {
            count == 1 && back == 0
        } else {
            count == 1 && back == 1
        };
        if !fine {
            return Err(defect("a region side not paired"));
        }
    }
    if loop_sides.iter().any(|e| !sides.contains_key(e)) {
        return Err(defect("a loop side in no region"));
    }
    Ok(())
}
