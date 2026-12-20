//! Fill's result (T-spline Surface, step 3 design §6; milestone F1b): the filled sheet made a
//! body, beside the target (Join off) or sewn into it (Join on), with its history.
//!
//! **The sheet's record** ([`sheet_record`]). The attached sheet's faces, their sides keyed
//! sheet-wide (`solidcore_nurbs::tspline::sheet`), made one record the way the kernel adapter
//! assembles every T-spline sheet (its `keyed_faces`): vertices by point key, edges by their two
//! point keys and their line, each edge's curve cut from the first face that meets it as that face
//! says, its pcurve on each face a straight line in that face's parameters, each edge's tolerance
//! its rounding floor raised to the body's, each vertex's the largest of its edges'. One open
//! shell in the infinite region, every face along its natural normal; the stitch turns them to
//! agree with the target.
//!
//! **Join off** (design §6.1): that record is the result, a body of its own, every face and edge
//! made by the fill. The target is not touched, nor split.
//!
//! **Join on** (design §6.2–§6.5):
//! 1. **Split.** Every vertex of the sheet's boundary (an edge of one face) is a cut on the rim
//!    edge nearest it (the kernel's closest point, `Body::edge_closest_point`), made by
//!    `trim::split_edges` as a point cut, in vertex order: a point within the larger of the edge's
//!    and the body's tolerance of a vertex already there (a rim vertex, or an earlier cut's) is
//!    that vertex (`OnVertex`, no edit), which is the snapping rule F0a documents and the merge of
//!    close split points §6.2 asks for. So every sheet vertex on the rim is a vertex of the split
//!    target, and every boundary edge of the sheet lies on one rim piece.
//! 2. **Side by side.** The split target's record and the sheet's are put in one record (each
//!    region and shell kept, the sheet's open shell in the infinite region) in canonical order,
//!    and made a body.
//! 3. **Sew** with `stitch::stitch` at the target's tolerance under `history::recorded_into`:
//!    every face and edge of the joined body is tagged by its record index, and the kernel's
//!    gluing carries the tags, so each glued edge lists the rim piece and the sheet edge it was
//!    made from. On a sheet target the lamina pass glues the rim; on a solid's edges
//!    `close_onto_shared_edges` glues the sheet onto them and, where that closes a space, makes it
//!    material and removes the faces left inside (a lid fills a pocket, design R9).
//! 4. **Every rim piece glued (R9).** Each rim piece of the split target must be carried by a
//!    result edge that also carries a sheet edge. The first that is not, in loop order, refuses
//!    the fill, naming the edge, with the tip to set Join off: the stitch declines to glue where
//!    the sheet bounds nothing with the solid's faces, and returning the sheet loose under the
//!    body's name would be a wrong body reported as success. A refusal of the stitch itself
//!    (gluing would open the solid, or leave an edge of more than two faces) is told with the
//!    same tip.
//! 5. **History**, composed: a result face from target faces takes their origins through the
//!    split's history (every face kept by the split), one from the sheet alone is generated; a
//!    result edge takes the target edges its rim pieces and other target edges came from through
//!    the split (each piece from its edge), and an edge of the sheet alone is new.
//! 6. **Finish**: a proved solid where the target is a manifold solid or the sewing closed one,
//!    else faces.
//!
//! The history is always read: `recorded_into` fails rather than leave it out, so a missing one
//! is an error, never "glued" or "not glued" (design §6.5's `stitch_recorded`, here in ops).
//!
//! Not upstream. Deviations from the design: the cuts are points (the sheet's boundary vertices)
//! rather than parameters from the runs' affine maps, because the sheet's boundary breaks include
//! the corner faces' ends, which the plan does not name; each lands on the target curve at the
//! kernel's closest point, the sheet's vertex within rounding of it, which the stitch's tolerance
//! covers. The sheet's boundary edges are glued onto the target's records by the stitch rather than
//! assembled from them (design §6.3, R8): the result's edge is the stitch's survivor, its tolerance
//! the stitch's. A conic edge without a NURBS form is glued as it is (D15 B), never given one
//! (D15 A is not built). The sheet's tolerance is the target's (the adapter's plain sheets carry
//! its working tolerance, 10⁻⁵).

use std::collections::{BTreeMap, BTreeSet};

use solidcore::topology::brep::p2::is_manifold_solid;
use solidcore_nurbs::spline::{HPoint, NurbsSurface};
use solidcore_record::brep::part::Part;
use solidcore_record::brep::{
    Brep, Curve, Curve2, Edge, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface,
    Vertex, VERSION,
};

use super::{cancelled, declined, filled_sheet, FillRim, Filled};
use crate::body::{finish_proved, Body, Expect};
use crate::history::{self, Change, FaceHistory, FaceOrigin, History, Made};
use crate::session::{read_body, run_taking};
use crate::stitch::stitch;
use crate::trim::{split_edges, CutAt, EdgeCut};
use crate::tspline_attach::SheetFace;
use crate::{Error, Result};

/// What [`fill`] made.
#[derive(Debug)]
pub struct FillBody {
    /// The layout, the start, the cage and the attached sheet with its seams.
    pub filled: Filled,
    /// Whether the fill was sewn into the target.
    pub join: bool,
    /// Join on: the target with the fill sewn in, in place of the target. Join off: the fill
    /// alone, a new body.
    pub body: Body,
    /// The body's history in its record order, over the target: Join on, a target face's origins
    /// its target faces, a fill face generated with none, each edge the target edges it came from
    /// (a rim piece its rim edge; none for an edge of the fill alone). Join off: every face
    /// generated, every edge new.
    pub history: History,
    /// Whether the body is a closed solid.
    pub closed: bool,
    /// Join on: each rim edge the split cut (its target record index, ascending), with its pieces'
    /// result record edges in increasing parameter: the order the doc numbers `~k` by.
    pub pieces: Vec<(usize, Vec<usize>)>,
    /// Join on: every glued rim piece, in loop order.
    pub glued: Vec<Glued>,
}

/// A rim piece and the fill's edge glued into one result edge (design §6.5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Glued {
    /// The result edge (record index).
    pub edge: usize,
    /// The target's rim edge it lies on (record index).
    pub target: usize,
    /// The sheet's edge glued to it (record index in [`sheet_record`]'s record).
    pub sheet: usize,
}

/// A defect of the sheet's own faces: a cause that names no user choice.
fn defect(what: &str) -> Error {
    Error::Internal(format!("tspline_fill: the fill's faces: {what}"))
}

fn index(i: usize) -> Result<u32> {
    u32::try_from(i).map_err(|_| Error::Argument)
}

fn shifted(i: u32, by: u32) -> Result<u32> {
    i.checked_add(by).ok_or(Error::Argument)
}

/// A NURBS surface as a record surface (a plain B-spline where every weight is 1).
fn spline_surface(n: &NurbsSurface) -> Surface {
    let [nu, nv] = n.count();
    let [ku, kv] = n.knots().clone();
    if n.homogeneous().iter().all(|h| h.w == 1.0) {
        let points = (0..nu)
            .map(|i| {
                (0..nv)
                    .map(|j| {
                        let h = n.point(i, j);
                        [h.x, h.y, h.z]
                    })
                    .collect()
            })
            .collect();
        return Surface::Spline {
            u_knots: ku,
            v_knots: kv,
            points,
        };
    }
    let homogeneous = (0..nu)
        .map(|i| {
            (0..nv)
                .map(|j| {
                    let h = n.point(i, j);
                    [h.x, h.y, h.z, h.w]
                })
                .collect()
        })
        .collect();
    Surface::RationalSpline {
        u_knots: ku,
        v_knots: kv,
        homogeneous,
    }
}

/// The NURBS curve of homogeneous control points `ctrl` on `knots` as a record curve, and its
/// interval.
fn spline_curve(ctrl: &[HPoint], knots: Vec<f64>) -> Result<(Curve, [f64; 2])> {
    let degree = knots
        .len()
        .checked_sub(ctrl.len() + 1)
        .filter(|d| *d >= 1)
        .ok_or_else(|| defect("a side's knots"))?;
    let interval = [
        *knots.get(degree).ok_or_else(|| defect("a side's knots"))?,
        *knots.get(ctrl.len()).ok_or_else(|| defect("a side's knots"))?,
    ];
    let curve = if ctrl.iter().all(|h| h.w == 1.0) {
        Curve::Spline {
            knots,
            points: ctrl.iter().map(|h| [h.x, h.y, h.z]).collect(),
        }
    } else {
        Curve::RationalSpline {
            knots,
            homogeneous: ctrl.iter().map(|h| [h.x, h.y, h.z, h.w]).collect(),
        }
    };
    Ok((curve, interval))
}

/// The pcurve of an edge along a straight line of its face's parameters, from `a` at the
/// interval's start to `z` at its end.
fn uv_line(a: [f64; 2], z: [f64; 2], [t0, t1]: [f64; 2]) -> Curve2 {
    Curve2::Spline {
        knots: vec![t0, t0, t1, t1],
        points: vec![a, z],
    }
}

/// The record vertex of point key `key`, made at first sight at `h`'s position.
fn corner(
    verts: &mut BTreeMap<u32, u32>,
    corners: &mut Vec<[f64; 3]>,
    key: u32,
    h: HPoint,
) -> Result<u32> {
    if let Some(v) = verts.get(&key) {
        return Ok(*v);
    }
    let q = h
        .project()
        .ok_or_else(|| defect("a corner has no position"))?;
    let v = index(corners.len())?;
    corners.push([q.x, q.y, q.z]);
    verts.insert(key, v);
    Ok(v)
}

/// A filled sheet's keyed faces as one record in canonical order (module notes): one open shell,
/// its edges shared where the faces' keys meet, the body's tolerance `tolerance` (finite,
/// positive).
///
/// # Errors
/// [`Error::Argument`] for no face or a tolerance that is not finite and positive;
/// [`Error::Internal`] for faces that make no record (a rectangle outside its surface's domain,
/// an empty side, knots that do not fit their points): a defect of the sheet;
/// [`Error::Record`] for a record the canonical order refuses.
pub fn sheet_record(faces: &[SheetFace], tolerance: f64) -> Result<Brep> {
    if faces.is_empty() || !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(Error::Argument);
    }
    for f in faces {
        let inside = f
            .rect
            .into_iter()
            .zip(f.surface.domain())
            .all(|([a, z], [lo, hi])| {
                a.is_finite() && z.is_finite() && lo <= a && a < z && z <= hi
            });
        if !inside {
            return Err(defect(
                "a face's rectangle is not inside its surface's domain",
            ));
        }
    }
    let mut verts: BTreeMap<u32, u32> = BTreeMap::new();
    // each edge by its ends' keys and its line, in the direction it was made
    let mut made: BTreeMap<(u32, u32, u32), u32> = BTreeMap::new();
    let mut edges: Vec<Edge> = Vec::new();
    let mut floors: Vec<Option<f64>> = Vec::new();
    let mut corners: Vec<[f64; 3]> = Vec::new();
    let mut records: Vec<Face> = Vec::new();
    for f in faces {
        let mut uses: Vec<OrientedEdge> = Vec::new();
        // side 0: v = v0, 1: u = u1, 2: v = v1, 3: u = u0, each with its parameter rising;
        // sides 2 and 3 are walked backwards
        for (side, (on, &line)) in f.sides.iter().zip(&f.lines).enumerate() {
            let mut pieces = Vec::new();
            for (piece, w) in on.windows(2).enumerate() {
                let [a, z] = w else { continue };
                let (ka, kb) = (a.key, z.key);
                let (edge, forward) = match (made.get(&(ka, kb, line)), made.get(&(kb, ka, line)))
                {
                    (Some(e), _) => (*e, true),
                    (None, Some(e)) => (*e, false),
                    (None, None) => {
                        let (knots, seg) = f
                            .piece_curve(side, piece)
                            .map_err(|e| defect(&e.to_string()))?;
                        let (Some(&first), Some(&last)) = (seg.first(), seg.last()) else {
                            return Err(defect("an empty side"));
                        };
                        let vertices = [
                            corner(&mut verts, &mut corners, ka, first)?,
                            corner(&mut verts, &mut corners, kb, last)?,
                        ];
                        let (curve, interval) = spline_curve(&seg, knots)?;
                        let e = index(edges.len())?;
                        edges.push(Edge {
                            nurbs: None,
                            curve,
                            interval,
                            vertices,
                            tolerance: 0.0,
                            uses: Vec::new(),
                        });
                        floors.push(
                            f.tolerance
                                .get(side)
                                .and_then(|t| t.get(piece))
                                .copied()
                                .flatten(),
                        );
                        made.insert((ka, kb, line), e);
                        (e, true)
                    }
                };
                let interval = edges
                    .get(edge as usize)
                    .map(|e| e.interval)
                    .ok_or_else(|| defect("an edge reference"))?;
                let (from, to) = if forward { (a.at, z.at) } else { (z.at, a.at) };
                pieces.push(OrientedEdge {
                    edge,
                    forward,
                    pcurve: uv_line(f.uv(side, from), f.uv(side, to), interval),
                });
            }
            if side >= 2 {
                pieces.reverse();
                pieces.iter_mut().for_each(|u| u.forward = !u.forward);
            }
            uses.extend(pieces);
        }
        records.push(Face {
            nurbs: None,
            surface: spline_surface(&f.surface),
            domain: f.rect,
            loops: vec![Loop::Edges { edges: uses }],
        });
    }
    // each edge its floor raised to the body's tolerance, each vertex the largest of its edges'
    let mut at_vertex = vec![tolerance; corners.len()];
    for (e, floor) in edges.iter_mut().zip(&floors) {
        e.tolerance = floor.map_or(tolerance, |x| x.max(tolerance));
        for v in e.vertices {
            if let Some(t) = at_vertex.get_mut(v as usize) {
                *t = t.max(e.tolerance);
            }
        }
    }
    let shell = (0..records.len())
        .map(|f| {
            Ok(OrientedFace {
                face: index(f)?,
                forward: true,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let loose = Brep {
        version: VERSION,
        tolerance,
        regions: vec![Region {
            shells: vec![0],
            void: false,
        }],
        shells: vec![Shell::Faces {
            faces: shell,
            wires: Vec::new(),
        }],
        faces: records,
        edges,
        vertices: corners
            .into_iter()
            .zip(at_vertex)
            .map(|(point, tolerance)| Vertex { point, tolerance })
            .collect(),
    };
    loose
        .canonical()
        .map(|p| p.brep)
        .map_err(|e| Error::Record(format!("the fill's faces into a record: {}", e.0)))
}

/// Two records in one, side by side (each region and shell kept, the first's items first), in
/// canonical order: the part's `faces` and `edges` number the two one after the other.
fn side_by_side(records: [&Brep; 2]) -> Result<Part> {
    let mut all = Brep {
        version: VERSION,
        tolerance: records.iter().map(|r| r.tolerance).fold(0.0, f64::max),
        regions: vec![Region {
            shells: Vec::new(),
            void: false,
        }],
        shells: Vec::new(),
        faces: Vec::new(),
        edges: Vec::new(),
        vertices: Vec::new(),
    };
    for r in records {
        let (s0, f0, e0, v0) = (
            index(all.shells.len())?,
            index(all.faces.len())?,
            index(all.edges.len())?,
            index(all.vertices.len())?,
        );
        let (infinite, bounded) = r
            .regions
            .split_first()
            .ok_or_else(|| Error::Record("a record with no region".into()))?;
        let open = infinite
            .shells
            .iter()
            .map(|&s| shifted(s, s0))
            .collect::<Result<Vec<_>>>()?;
        if let Some(region) = all.regions.first_mut() {
            region.shells.extend(open);
        }
        for region in bounded {
            all.regions.push(Region {
                shells: region
                    .shells
                    .iter()
                    .map(|&s| shifted(s, s0))
                    .collect::<Result<_>>()?,
                void: region.void,
            });
        }
        for shell in &r.shells {
            all.shells.push(match shell {
                Shell::Faces { faces, wires } => Shell::Faces {
                    faces: faces
                        .iter()
                        .map(|f| {
                            Ok(OrientedFace {
                                face: shifted(f.face, f0)?,
                                forward: f.forward,
                            })
                        })
                        .collect::<Result<_>>()?,
                    wires: wires
                        .iter()
                        .map(|&e| shifted(e, e0))
                        .collect::<Result<_>>()?,
                },
                Shell::Wire { edges } => Shell::Wire {
                    edges: edges
                        .iter()
                        .map(|&e| shifted(e, e0))
                        .collect::<Result<_>>()?,
                },
                Shell::Vertex { vertex } => Shell::Vertex {
                    vertex: shifted(*vertex, v0)?,
                },
            });
        }
        for f in &r.faces {
            let mut f = f.clone();
            for l in &mut f.loops {
                match l {
                    Loop::Edges { edges } => {
                        for u in edges.iter_mut() {
                            u.edge = shifted(u.edge, e0)?;
                        }
                    }
                    Loop::Vertex { vertex } => *vertex = shifted(*vertex, v0)?,
                }
            }
            all.faces.push(f);
        }
        for e in &r.edges {
            let mut e = e.clone();
            e.vertices = [shifted(e.vertices[0], v0)?, shifted(e.vertices[1], v0)?];
            for u in &mut e.uses {
                u.face = shifted(u.face, f0)?;
            }
            all.edges.push(e);
        }
        all.vertices.extend(r.vertices.iter().cloned());
    }
    all.canonical()
        .map_err(|e| Error::Record(format!("the target and the fill side by side: {}", e.0)))
}

/// The identity history of `record`: every face kept, every edge from itself.
fn unchanged(record: &Brep) -> History {
    History {
        faces: (0..record.faces.len())
            .map(|i| FaceHistory {
                change: Change::Kept,
                origins: vec![FaceOrigin::Face(i)],
            })
            .collect(),
        edges: (0..record.edges.len()).map(|i| vec![i]).collect(),
    }
}

/// A record vertex's point, for refusals.
fn point_of(record: &Brep, v: u32) -> [f64; 3] {
    record
        .vertices
        .get(v as usize)
        .map_or([f64::NAN; 3], |x| x.point)
}

/// The picked edges `edges` (indices into `record.edges`, in any order and either way round; a
/// repeat taken once) as one closed loop round one opening: each with whether the loop runs along
/// it, from the lowest edge along its own direction (as [`super::FillRim::chain`] takes it).
///
/// # Errors
/// [`Error::Argument`] for no edge or an index past the edges; declined, naming the point: a
/// chain that does not close (a vertex where an odd number of picked edges end), a vertex where
/// more than two picked edges meet (a branch, or a loop touching itself, not filled yet); declined,
/// naming a point of each: picked edges that make several loops (several openings, design R10:
/// fill each on its own).
pub fn rim_loop(record: &Brep, edges: &[usize]) -> Result<Vec<(usize, bool)>> {
    let mut picked = edges.to_vec();
    picked.sort_unstable();
    picked.dedup();
    if picked.is_empty() {
        return Err(Error::Argument);
    }
    // each vertex's edge ends: (edge, 0 at its start, 1 at its end)
    let mut ends: BTreeMap<u32, Vec<(usize, usize)>> = BTreeMap::new();
    for &e in &picked {
        let edge = record.edges.get(e).ok_or(Error::Argument)?;
        for (end, &v) in edge.vertices.iter().enumerate() {
            ends.entry(v).or_default().push((e, end));
        }
    }
    for (&v, at) in &ends {
        if at.len() % 2 == 1 {
            return Err(declined(format!(
                "the picked edges do not close round an opening: they end at {:?}: pick every edge round the opening",
                point_of(record, v)
            )));
        }
        if at.len() > 2 {
            return Err(declined(format!(
                "{} picked edges meet at {:?}, so they are not one loop round one opening (a branch, or a rim touching itself, which Fill does not take yet): pick the edges round one opening, each once",
                at.len(),
                point_of(record, v)
            )));
        }
    }
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut loops: Vec<Vec<(usize, bool)>> = Vec::new();
    for &first in &picked {
        if used.contains(&first) {
            continue;
        }
        let mut chain = Vec::new();
        // the edge entered and the end it is entered at
        let (mut e, mut entered) = (first, 0usize);
        loop {
            if !used.insert(e) || chain.len() >= picked.len() {
                return Err(Error::Internal(
                    "tspline_fill: the picked edges' loop walked an edge twice".into(),
                ));
            }
            chain.push((e, entered == 0));
            let out = if entered == 0 { 1 } else { 0 };
            let v = record
                .edges
                .get(e)
                .and_then(|x| x.vertices.get(out))
                .copied()
                .ok_or(Error::Argument)?;
            let next = ends
                .get(&v)
                .and_then(|at| at.iter().copied().find(|&x| x != (e, out)))
                .ok_or(Error::Argument)?;
            if next == (first, 0) {
                break;
            }
            (e, entered) = next;
        }
        loops.push(chain);
    }
    if loops.len() > 1 {
        let starts: Vec<String> = loops
            .iter()
            .filter_map(|l| l.first())
            .filter_map(|&(e, along)| {
                let edge = record.edges.get(e)?;
                let v = if along { edge.vertices[0] } else { edge.vertices[1] };
                Some(format!("{:?}", point_of(record, v)))
            })
            .collect();
        return Err(declined(format!(
            "the picked edges make {} separate openings (one through each of {}): Fill fills one opening at a time: fill each on its own",
            loops.len(),
            starts.join(", ")
        )));
    }
    loops.pop().ok_or(Error::Argument)
}

/// The one body every picked edge is on (`bodies`: each picked edge's body, as the caller numbers
/// them): design D13.
///
/// # Errors
/// [`Error::Argument`] for no edge; declined when the edges lie on more than one body.
pub fn rim_on_one_body(bodies: &[usize]) -> Result<usize> {
    let first = *bodies.first().ok_or(Error::Argument)?;
    let distinct: BTreeSet<usize> = bodies.iter().copied().collect();
    if distinct.len() > 1 {
        return Err(declined(format!(
            "the picked edges lie on {} bodies, and Fill fills an opening of one body: stitch the bodies into one first, or pick the edges of one body",
            distinct.len()
        )));
    }
    Ok(first)
}

/// A refusal of the stitch, told as Fill's with the way out (module notes, step 4).
fn not_joined(e: Error) -> Error {
    match e {
        Error::Unsupported(m) => declined(format!(
            "the fill could not be joined to the body: {m}: set Join off to keep the fill as a separate sheet"
        )),
        other => other,
    }
}

/// A rim filled (module notes): [`super::filled_sheet`], then the result with Join on or off.
/// Runs within the current cancel token ([`crate::cancel`]).
///
/// # Errors
/// Those of [`super::filled_sheet`], [`sheet_record`] and the kernel's; with Join on, those of
/// `trim::split_edges` and `stitch::stitch` (its refusals declined with the tip to set Join off),
/// and declined naming the first rim edge the fill could not be glued along (design R9, D3), with
/// the same tip; [`Error::NotSolidBecause`] for a solid target whose result is not a proved solid.
pub fn fill(rim: &FillRim<'_>, join: bool) -> Result<FillBody> {
    let tolerance = rim.body.tolerance()?;
    let filled = filled_sheet(rim)?;
    cancelled()?;
    let sheet = sheet_record(&filled.sheet.faces, tolerance)?;
    if !join {
        let (body, _) = Body::from_record(&sheet, true)?;
        let (made, _) = body.to_record()?;
        let history = History {
            faces: made
                .faces
                .iter()
                .map(|_| FaceHistory {
                    change: Change::Generated,
                    origins: Vec::new(),
                })
                .collect(),
            edges: vec![Vec::new(); made.edges.len()],
        };
        return Ok(FillBody {
            filled,
            join,
            body,
            history,
            closed: false,
            pieces: Vec::new(),
            glued: Vec::new(),
        });
    }
    joined(rim, filled, &sheet, tolerance)
}

/// [`fill`] with Join on (module notes, steps 1–6).
fn joined(rim: &FillRim<'_>, filled: Filled, sheet: &Brep, tolerance: f64) -> Result<FillBody> {
    let (target, order) = rim.body.to_record()?;
    let solid = read_body("tspline_fill", rim.body, |_, b| is_manifold_solid(b))?;
    // 1. split the rim at the sheet's boundary vertices
    let mut rim_edges: Vec<usize> = Vec::new();
    for &(e, _) in &rim.chain {
        if !rim_edges.contains(&e) {
            rim_edges.push(e);
        }
    }
    let mut boundary: BTreeSet<u32> = BTreeSet::new();
    for e in &sheet.edges {
        if e.uses.len() == 1 {
            boundary.extend(e.vertices);
        }
    }
    let mut cuts = Vec::new();
    for v in boundary {
        cancelled()?;
        let p = point_of(sheet, v);
        let mut best: Option<(f64, usize)> = None;
        for &e in &rim_edges {
            if let Some(q) = rim.body.edge_closest_point(&order, e, p)? {
                if !best.is_some_and(|(d, _)| d <= q.distance) {
                    best = Some((q.distance, e));
                }
            }
        }
        if let Some((_, edge)) = best {
            cuts.push(EdgeCut {
                edge,
                at: CutAt::Point(p),
            });
        }
    }
    let split = if cuts.is_empty() {
        None
    } else {
        Some(split_edges(rim.body, &order, &cuts)?)
    };
    let (cut_pieces, split) = match split {
        Some(s) => (s.pieces, s.split),
        None => (Vec::new(), None),
    };
    let (srec, by_split) = match split {
        Some((body, h)) => (body.to_record()?.0, h),
        None => {
            let h = unchanged(&target);
            (target.clone(), h)
        }
    };
    if by_split.faces.len() != srec.faces.len() || by_split.edges.len() != srec.edges.len() {
        return Err(Error::Internal(
            "tspline_fill: the split's history does not number its result".into(),
        ));
    }
    cancelled()?;
    // 2. side by side, 3. sewn with its history
    let part = side_by_side([&srec, sheet])?;
    let (nf, ne) = (srec.faces.len(), srec.edges.len());
    let (both, both_order) = Body::from_record(&part.brep, true)?;
    let mut closed = false;
    let (sewn, sewing) = history::recorded_into(&both, &both_order, Made::Plain, || {
        let (b, c) = stitch(both.copy()?, tolerance).map_err(not_joined)?;
        closed = c;
        Ok(b)
    })?;
    cancelled()?;
    let face_source = |t: usize| part.faces.get(t).map(|&c| c as usize);
    let edge_source = |t: usize| part.edges.get(t).map(|&c| c as usize);
    // 4. every rim piece glued, in loop order
    let mut joined_of: BTreeMap<usize, usize> = BTreeMap::new();
    for (t, &c) in part.edges.iter().enumerate() {
        joined_of.insert(c as usize, t);
    }
    let mut glued = Vec::new();
    for &e in &rim_edges {
        let rim_pieces = by_split
            .edges
            .iter()
            .enumerate()
            .filter(|(_, from)| from.as_slice() == [e])
            .map(|(j, _)| j);
        for j in rim_pieces {
            let found = joined_of.get(&j).and_then(|&tj| {
                sewing.edges.iter().enumerate().find_map(|(r, tags)| {
                    if !tags.contains(&tj) {
                        return None;
                    }
                    tags.iter()
                        .filter_map(|&t| edge_source(t))
                        .find(|&c| c >= ne)
                        .map(|c| (r, c - ne))
                })
            });
            let Some((edge, sheet_edge)) = found else {
                let [a, b] = srec
                    .edges
                    .get(j)
                    .map_or([u32::MAX; 2], |x| x.vertices)
                    .map(|v| point_of(&srec, v));
                return Err(declined(format!(
                    "the fill could not be joined to the body along edge {e} (from {a:?} to {b:?}): set Join off to keep the fill as a separate sheet"
                )));
            };
            glued.push(Glued {
                edge,
                target: e,
                sheet: sheet_edge,
            });
        }
    }
    // 5. the history, composed with the split's
    let mut faces = Vec::with_capacity(sewing.faces.len());
    for fh in &sewing.faces {
        let from: Vec<usize> = fh
            .origins
            .iter()
            .filter_map(|o| match o {
                FaceOrigin::Face(t) => face_source(*t),
                _ => None,
            })
            .filter(|&c| c < nf)
            .collect();
        if from.is_empty() {
            faces.push(FaceHistory {
                change: Change::Generated,
                origins: Vec::new(),
            });
            continue;
        }
        let mut origins: BTreeSet<FaceOrigin> = BTreeSet::new();
        for &c in &from {
            let before = by_split.faces.get(c).ok_or_else(|| {
                Error::Internal("tspline_fill: a face the split did not make".into())
            })?;
            origins.extend(before.origins.iter().copied());
        }
        let change = match (fh.change, from.as_slice()) {
            (Change::Kept, [c]) => by_split.faces.get(*c).map_or(Change::Kept, |h| h.change),
            (other, _) => other,
        };
        faces.push(FaceHistory {
            change,
            origins: origins.into_iter().collect(),
        });
    }
    let mut edges = Vec::with_capacity(sewing.edges.len());
    let mut result_of: BTreeMap<usize, usize> = BTreeMap::new();
    for (r, tags) in sewing.edges.iter().enumerate() {
        let mut from: BTreeSet<usize> = BTreeSet::new();
        for c in tags.iter().filter_map(|&t| edge_source(t)).filter(|&c| c < ne) {
            result_of.insert(c, r);
            if let Some(o) = by_split.edges.get(c) {
                from.extend(o.iter().copied());
            }
        }
        edges.push(from.into_iter().collect());
    }
    let mut pieces = Vec::with_capacity(cut_pieces.len());
    for (e, list) in cut_pieces {
        let made = list
            .iter()
            .map(|p| result_of.get(&p.edge).copied())
            .collect::<Option<Vec<usize>>>()
            .ok_or_else(|| Error::Internal("tspline_fill: a rim piece left the result".into()))?;
        pieces.push((e, made));
    }
    // 6. the result contract
    let expect = if solid || closed {
        Expect::SOLID
    } else {
        Expect::FACES
    };
    let (brep, proof) = run_taking("finish_tspline_fill", &[("brep", &sewn)], |k| {
        finish_proved(k, sewn.take_held().0, expect)
    })??;
    Ok(FillBody {
        filled,
        join: true,
        body: Body::held(brep, proof),
        history: History { faces, edges },
        closed,
        pieces,
        glued,
    })
}
