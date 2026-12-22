//! An attached side of a `SurfaceTspline` (T-spline Surface) tied to a body's edges may save
//! `band`, after its `order`: a number, a thin continuity band's fraction of the first cell (0.1 to
//! 0.5), or `"spread"`, the cage's own reach. Left out, the side is Spread, at every order. A thin
//! band's lines are derived on every rebuild and never saved in the cage: the change of tangent (and
//! curvature) stays within the band, and outside it the sheet keeps the saved cage's shape. Where the
//! grid has no room for it beside a star point, the side is built Spread and keeps its `band`. Written
//! only for a side given a band, so every other design saves exactly as before. The last release does
//! not know T-spline Surface: it warns about the newer format number, cannot build the feature and
//! keeps it, `band` included, when saving.
