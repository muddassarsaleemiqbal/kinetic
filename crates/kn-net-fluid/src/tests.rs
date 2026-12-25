//! The fluid elements' tests, each against a hand calculation or a published reference within a stated tolerance,
//! and the solver's invariants on a hydraulic circuit.

mod actuate;
mod bellows;
mod brake;
mod counterbalance;
mod elements;
mod gas;
mod group;
mod hydraulic;
mod hydrostat;
mod invariants;
mod latency;
mod linear;
mod master;
mod motor;
mod oil;
mod pistons;
mod pump;
mod sectional;
mod sensing;
mod shares;
mod tools;
mod treatment;
mod truck_air;

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}
