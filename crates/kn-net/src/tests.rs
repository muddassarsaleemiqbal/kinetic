//! The solver's few tests, each against a hand calculation or a published reference within a stated tolerance.

mod ac;
mod dc;
mod hydraulic;
mod invariants;

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}
