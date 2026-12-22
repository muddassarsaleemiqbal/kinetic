use super::{GridTown, Tiers, TownSize};
use crate::save::go_on;

/// A small town: one station and ten feeders, 500 buses.
const SMALL: TownSize = TownSize { stations: 1, feeders: 10 };

/// LOD-08 at a town's size (`lod-networks.md` §8): the town with its streets reduced and its cars at 60 and 10 Hz beside
/// its twin with every street whole and every car on every tick, fifteen seconds and seven strikes long. The breakers
/// trip on the same steps, every strike wakes a reduced street, and every bus, reduced or not, stands where its twin's
/// does: to a microvolt while no car charges, and within 50 mV of 230 V with the cars' currents held between their
/// steps. The cars take the same charge, and what their posts give is what goes into their packs and their chargers'
/// losses. The genset joins the grid in both on the same step.
#[test]
fn a_town_reduced_trips_and_stands_as_its_whole_twin() {
    let mut town = GridTown::sized(SMALL, 3, Tiers::Reduced).unwrap();
    let mut twin = GridTown::sized(SMALL, 3, Tiers::Whole).unwrap();
    let (nodes, eliminated) = town.size();
    assert!(10 * eliminated > 9 * nodes, "{eliminated} of {nodes} nodes reduced");
    let (mut resting, mut charging) = (0.0_f64, 0.0_f64);
    for step in 0..3600 {
        town.step();
        twin.step();
        let (a, b) = (town.reading(), twin.reading());
        assert_eq!((a.trips, a.strikes, a.joined), (b.trips, b.strikes, b.joined), "step {step}");
        if step % 60 == 0 {
            let far = if a.charging + b.charging == 0 && step < 480 { &mut resting } else { &mut charging };
            for (x, y) in town.potentials().into_iter().zip(twin.potentials()) {
                *far = far.max((x - y).abs());
            }
        }
    }
    let r = town.reading();
    println!("{resting:e} {charging:e} {r:?} {:?} {:?} {:?}", town.charged(), twin.charged(), town.faults());
    assert!(resting < 1e-6 && charging < 0.05, "{resting:e} V, {charging:e} V");
    assert!(r.woken == r.strikes && r.trips > 0 && r.joined == 1, "{r:?}");
    let ((given, taken, charge), (_, _, same)) = (town.charged(), twin.charged());
    assert!((charge / same - 1.0).abs() < 1e-3, "{charge} C against {same}");
    assert!((given * 0.94 / taken - 1.0).abs() < 2e-3, "{given} J given, {taken} J taken");
    assert_eq!((town.faults().0, town.faults().1), (0, 0));
}

/// Saved with an arc burning, and read back into a town never stepped, it goes on bit for bit.
#[test]
fn a_town_goes_on_bit_for_bit_from_a_save() {
    let build = || GridTown::sized(SMALL, 3, Tiers::Reduced).unwrap();
    let r = go_on(build(), build(), 61, 60).unwrap();
    assert_eq!(r.after[0], r.after[1]);
}
