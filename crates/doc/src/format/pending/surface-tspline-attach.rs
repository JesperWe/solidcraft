//! A `SurfaceTspline` feature (T-spline Surface) may save `attached`, beside its `definition`: a
//! list of sides of the cage tied to a chain of another body's edges, each
//! `{"side": "s0"|"s1"|"t0"|"t1", "body": name, "edges": [[x, y, z], ...], "edge_names": [name, ...],
//! "order": "g0"|"g1"|"g2"}` with optional
//! `"pins": [{"edge": [x, y, z], "edge_name": name, "face": [x, y, z], "face_name": name}]` (an
//! edge with two faces whose continued face is chosen by hand; `face_name` is left out where the
//! face had no name). The edges are found on every rebuild by their persistent names, one per pick
//! in `edges`, as a fillet finds its edges; the points, in the feature's frame, are only where each
//! name is looked for first (they tell apart edges numbered between the same two faces), never a
//! stand-in for a lost name: a name that finds no edge fails the feature, asking for the side's
//! edges to be picked again. The kernel makes each side meet its chain at its order and fits the
//! cage again on every rebuild; the definition keeps the last fitted cage. Written only when a side
//! is attached, so a sheet without one saves exactly as before, and older designs, which have none,
//! are not rewritten. The last release does not know T-spline Surface at all: it warns about the
//! newer format number, cannot build the feature (it reports the unknown feature type) and keeps
//! it, `attached` included, when saving.
