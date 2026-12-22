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

/// The lab's view and hands: a street is whole while the player stands on it and its equivalent stands in for it once
/// they have left; a line brought down there burns, trips its breaker and goes dead, and is seen to.
#[test]
fn a_street_wakes_for_the_player_and_goes_dead_when_its_line_comes_down() {
    let mut town = GridTown::sized(TownSize { stations: 1, feeders: 4 }, 1, Tiers::Reduced).unwrap();
    let streets = town.streets();
    assert_eq!((streets.len(), town.breakers().len(), town.posts().len()), (8, 8, 4));
    let [west, east] = streets[1].ends;
    let middle = (0.5 * (west.0 + east.0), west.1);
    town.stand(Some(middle));
    town.step();
    assert!(!town.streets()[1].reduced && town.player_now() == middle);
    town.stand(Some((middle.0, 5_000.0)));
    for _ in 0..300 {
        town.step();
    }
    // Another may stand whole: the storm's lightning wakes the one it strikes.
    assert!(town.streets()[1].reduced && town.streets()[1].live, "{:?}", town.streets());
    // At its feeder's head, where the current is enough for the breaker to cut at once and both its streets go dead. (A
    // kilometre of line down it is not, and the arc burns itself out.)
    let head = streets[0].ends[0];
    town.flash_over(head, true);
    town.step();
    assert!(!town.streets()[0].reduced);
    // It burns where the line can flash over nearest the head, on the same street.
    let on = |a: &super::Arc| (a.0.1 - head.1).abs() < 1.0 && (a.0.0 - head.0).abs() < 0.25 * (east.0 - west.0).abs();
    assert!(town.arcs().iter().any(on), "{:?} from {head:?}", town.arcs());
    let dead = (0..60).find(|_| {
        town.step();
        !town.streets()[0].live && !town.streets()[1].live
    });
    assert!(dead.is_some() && town.breakers().iter().any(|b| !b.closed), "{:?}", town.reading());
}
