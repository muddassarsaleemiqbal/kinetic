//! What a flash does to wood, against the laboratory's own boards and what the field shows.

use super::*;
use kn_units::Amps;

/// A stroke of a given peak, lowering negative charge.
fn stroke(ka: f64) -> Stroke {
    Stroke { peak: Amps::new(ka * 1e3), positive: false }
}

/// Li & Li drove 20 kA of 10/350 µs into boards 20 mm thick and sprayed them to different water contents. At about a third
/// of the dry wood's weight in water they got a pit 3 mm deep; at about half, a crack 20 mm deep and 120 mm long, and
/// splitting along the whole length. So the steam has to stay under green wood's 1.5 MPa across the grain at the one and go
/// over it at the other, with the same current in the same board.
#[test]
fn the_laboratory_board_pits_when_it_is_drier_and_splits_when_it_is_wetter() {
    let (board, path) = (SquareMeters::new(4.0e-4), Meters::new(0.1));
    let wide = Meters::new(0.1);
    let one = stroke(20.15);
    println!("specific energy {:.3} kJ/ohm", one.specific_energy().value() * 1e-3);
    let dry = Timber { water: 0.32 / 1.32, ..Timber::SPRUCE };
    let wet = Timber { water: 0.527 / 1.527, ..Timber::SPRUCE };
    let [pit, split] = [dry, wet].map(|wood| wood.struck(&one, path, board, 1.0, wide));
    println!(
        "drier: {:.1} kJ, {:.1} g boiled, {:.2} MPa, split {:.3} m; wetter: {:.1} kJ, {:.1} g, {:.2} MPa, split {:.3} m",
        pit.energy.value() * 1e-3,
        pit.boiled.value() * 1e3,
        pit.pressure.value() * 1e-6,
        pit.split.value(),
        split.energy.value() * 1e-3,
        split.boiled.value() * 1e3,
        split.pressure.value() * 1e-6,
        split.split.value()
    );
    assert!(pit.split.value() == 0.0 && split.split.value() > 0.0);
    assert!(pit.pressure.value() < 1.5e6 && split.pressure.value() > 1.5e6);
    // Both boil out every drop the channel held, which is why the laboratory's wood lost water where it was struck.
    assert!(pit.boiled.value() > 0.9 * dry.density.value() * dry.water * 4.0e-4 * 0.1);
}

/// A spruce 20 m tall with 20 mm of sapwood, struck at its top by the median negative flash of 31 kA. Dry-barked it splits
/// the whole way down and loses its bark; wet with rain it keeps most of the current outside and is only scarred.
#[test]
fn a_dry_spruce_splits_down_its_whole_trunk_and_a_wet_one_is_only_scarred() {
    let (up, ring, wide) = (Meters::new(20.0), Meters::new(0.02), Meters::new(1.26));
    let one = stroke(31.1);
    let [dry, wet] = [false, true].map(|rain| Timber::SPRUCE.tree(&one, up, ring, wide, rain));
    println!(
        "dry: {:.0} kJ, {:.2} kg boiled, {:.2} MPa, split {:.1} m, bark {:.1} m²; wet: {:.0} kJ, {:.3} kg, {:.3} MPa, split {:.1} m",
        dry.energy.value() * 1e-3,
        dry.boiled.value(),
        dry.pressure.value() * 1e-6,
        dry.split.value(),
        dry.bark.value(),
        wet.energy.value() * 1e-3,
        wet.boiled.value(),
        wet.pressure.value() * 1e-6,
        wet.split.value()
    );
    assert!((dry.split.value() - 20.0).abs() < 1e-9 && dry.bark.value() > 20.0);
    assert!(wet.split.value() == 0.0 && wet.bark.value() == 0.0);
    // The split costs almost nothing beside the steam's work: 0.4 m of trunk over 20 m takes 3.3 kJ to open.
    assert!((Timber::SPRUCE.work(SquareMeters::new(0.4 * 20.0)).value() - 3_280.0).abs() < 1.0);
}

/// A flash of 20 kA leaves a dry trunk scarred, and an oak stands where a spruce splits under the median 31 kA, because
/// oak holds twice as hard across the grain.
#[test]
fn a_weak_flash_only_scars_and_oak_holds_where_spruce_splits() {
    let (up, ring, wide) = (Meters::new(20.0), Meters::new(0.02), Meters::new(1.26));
    let weak = Timber::SPRUCE.tree(&stroke(20.0), up, ring, wide, false);
    let [spruce, oak] = [Timber::SPRUCE, Timber::OAK].map(|wood| wood.tree(&stroke(31.1), up, ring, wide, false));
    println!(
        "20 kA: {:.2} MPa split {:.1}; spruce at 31 kA: {:.2} MPa split {:.1}; oak: {:.2} MPa split {:.1}",
        weak.pressure.value() * 1e-6,
        weak.split.value(),
        spruce.pressure.value() * 1e-6,
        spruce.split.value(),
        oak.pressure.value() * 1e-6,
        oak.split.value()
    );
    assert!(weak.split.value() == 0.0);
    assert!(spruce.split.value() > 0.0 && oak.split.value() == 0.0);
}

/// Wood that the channel dried is left burning when the flash's charge is as much as the laboratory's arcs needed: 20 C,
/// inside the 4 to 100 C that lit wood at 100 to 220 A over 40 to 480 ms. A positive flash, whose median charge is 80 C,
/// lights it; the median negative one, 7.5 C, does not.
#[test]
fn a_flash_that_goes_on_flowing_leaves_the_dried_wood_burning() {
    let (up, ring, wide) = (Meters::new(20.0), Meters::new(0.02), Meters::new(1.26));
    let negative = Timber::SPRUCE.tree(&stroke(31.1), up, ring, wide, false);
    let positive = Timber::SPRUCE.tree(&Stroke { peak: Amps::new(31.1e3), positive: true }, up, ring, wide, false);
    println!(
        "negative {:.1} C burning {}; positive {:.1} C burning {}",
        stroke(31.1).flash_charge(0.0).value(),
        negative.burning,
        Stroke { peak: Amps::new(31.1e3), positive: true }.flash_charge(0.0).value(),
        positive.burning
    );
    assert!(!negative.burning && positive.burning);
    assert!(Timber::lights(Coulombs::new(20.0)) && !Timber::lights(Coulombs::new(19.0)));
}
