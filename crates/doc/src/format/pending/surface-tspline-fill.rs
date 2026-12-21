//! A `SurfaceTspline` (T-spline Surface) may save `sewn` (`{"body": name}`): the sheet is sewn into
//! that body along its rim, and the sewn body takes the body's place under its name. It may save
//! `start` (`{"kind": "fill", "rim": {"body": name, "edges": [[x, y, z], ...], "edge_names": [name,
//! ...], "order": "g0"|"g1"|"g2", "edge_orders": [{"edge": [x, y, z], "edge_name": name, "order":
//! ...}]}, "spans": n, "offsets": [[dx, dy, dz], ...]}`): the cage started as a fill of the opening
//! the rim's edges close round, laid out with `spans` spans per region side. `points` stay the
//! absolute cage as before, and each free point is rebuilt as the start the feature computes from
//! its rim plus its offset (one per free point, in point order, in the definition's frame). The
//! rim's edges are found on every rebuild by their persistent names, as an attached side's chain
//! is; `edge_orders` is written only where an edge has its own order. A fill saves no `attached`
//! sides: its sides follow the rim. Written only when used, so other designs save exactly as before
//! and are not rewritten. The last release does not know these fields: it warns about the newer
//! format number, cannot build the feature and keeps it when saving.
//!
//! A `SurfaceTspline` may instead save `start` with `"kind": "replace"` (a face replaced by the
//! sheet): no `rim`; `order` (`"g0"|"g1"|"g2"`, left out for as the old face met its neighbours)
//! and `edge_orders` (as an attachment's) where given, `spans` and `offsets` as a fill's, each free
//! point rebuilt as the start the feature fits to the face plus its offset. Its `sewn` then saves
//! `face` (`{"name": name, "at": [x, y, z]}`): the face replaced, found by its persistent name and
//! looked for first at the point, removed and the sheet sewn into `body` in its place. Written
//! only for a replacement; the last release keeps it as above.
//!
//! A fill's `rim` may save `corners` (`[{"edge_name": name, "at": [x, y, z], "as": "corner" |
//! "straight"}, ...]`): marks on the opening's edges, each found on every rebuild by its edge's
//! persistent name, the point where it is looked for first and where the mark goes, made a vertex
//! of the layout (a corner, or where the rim runs on smoothly a turn of the grid; or a corner made
//! straight). Written only when there is a mark.
