//! The detection gate's full runs (`kn_stress::gate::detection`, decisions §37): each scene stepped with the
//! scheduled contact search and with every search full, side by side, compared at every step.
//! `cargo run --release -p kn-stress --example detect -- [steps of G]`.

fn main() {
    let g: u64 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(12_960);
    for (kind, steps) in [(kn_stress::Kind::Collapse, g), (kn_stress::Kind::Machine, 600), (kn_stress::Kind::Pile, 600)]
    {
        let (differ, scheduled) = kn_stress::gate::detection(kind, 1, steps);
        println!("{} {steps} steps: first difference {differ:?}, {scheduled} searches on the schedule", kind.name());
    }
}
