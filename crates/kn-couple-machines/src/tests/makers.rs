//! The maker cases (`docs/design/validation.md` §4): whole projects somebody builds in a shed, from shop-bought ratings,
//! each checked against what its builder can read off a meter, a gauge or a stopwatch. The solar shed (MKR-01) stands with
//! the panels.

mod air;
mod splitter;
mod trailer;
mod workshop;

/// Whether `got` is within `tolerance` (a share) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}
