//! Sparks against the drop tests they are fitted to, and hand sums for the flight.

use super::*;

const DT: Seconds = Seconds::new(1e-4);
const AIR: Kelvin = Kelvin::STANDARD_AMBIENT;

/// The boundary is Urban's: 2 mm at 1,100 °C does not light cellulose with 7 % water in it, and 11 mm at 600 °C does, where nothing tried lit at 575.
#[test]
fn the_boundary_runs_between_urbans_two_ends() {
    let at = |mm: f64| lights_at(Meters::new(mm * 1e-3), 0.07).to_celsius();
    println!("{:.0} °C at 2 mm, {:.0} at 6, {:.0} at 11", at(2.0), at(6.0), at(11.0));
    assert!((at(2.0) - 1_100.0).abs() < 10.0 && (at(11.0) - 600.0).abs() < 10.0);
    // Wetter fuel takes more: cheatgrass at 40 % water takes about a third more.
    let wet = lights_at(Meters::new(6e-3), 0.40).to_celsius();
    println!("{wet:.0} °C at 6 mm in fuel 40 % full of water");
    assert!(wet > 2.0 * at(6.0) && wet < 2.2 * at(6.0));
}

/// A grinder's fleck of mild steel, 0.2 mm, thrown at 60 m/s half a metre over the grass and a little downward: it burns as it goes, lands a few metres on still burning, and lights the grass, dry or
/// damp, but not soaked. The same fleck of stainless lands cooler and lights nothing, hot as it still is: a fleck that small has far too little heat in it. It burns for a quarter of a second, so one thrown level from a metre up has burned out by the time it
/// comes down.
#[test]
fn a_burning_steel_spark_lights_dry_grass_and_a_stainless_one_does_not() {
    let fleck = |metal| {
        Spark::thrown(
            metal,
            Meters::new(2e-4),
            (MetersPerSecond::new(60.0), -0.3),
            Meters::new(0.5),
            Kelvin::new(1_700.0).unwrap(),
        )
    };
    let (mut steel, mut dead) = (fleck(Metal::Steel), fleck(Metal::Dead));
    let (far, hot) = steel.flight(AIR, DT);
    let (gone, cold) = dead.flight(AIR, DT);
    println!("steel {far:.2?} at {:.0} °C; stainless {gone:.2?} at {:.0} °C", hot.to_celsius(), cold.to_celsius());
    assert!(far.value() > 1.0 && hot.to_celsius() > 1_500.0 && steel.burns());
    assert!(gone.value() > 1.0 && cold.to_celsius() < 1_000.0 && !dead.burns());
    assert!(steel.lights(0.05) && steel.lights(0.4) && !steel.lights(0.8));
    assert!(!dead.lights(0.05));
    let mut level = Spark::thrown(
        Metal::Steel,
        Meters::new(2e-4),
        (MetersPerSecond::new(60.0), 0.0),
        Meters::new(1.0),
        Kelvin::new(1_700.0).unwrap(),
    );
    let (_, cooled) = level.flight(AIR, DT);
    println!("thrown level from a metre it lands {:.2} m on at {:.0} °C", level.at[0], cooled.to_celsius());
    assert!(!level.burns() && !level.lights(0.05));
}

/// A chain's fleck is large and cool: 8 mm of stainless at 1,100 °C lights dry grass where it lands, and the same fleck lights nothing in grass 40 % full of water.
#[test]
fn a_large_cool_fleck_lights_dry_grass_only() {
    let mut fleck = Spark::thrown(
        Metal::Dead,
        Meters::new(8e-3),
        (MetersPerSecond::new(10.0), 0.3),
        Meters::new(0.3),
        Kelvin::new(1_373.15).unwrap(),
    );
    let (far, hot) = fleck.flight(AIR, DT);
    println!(
        "{far:.2?} at {:.0} °C; it takes {:.0} dry and {:.0} wet",
        hot.to_celsius(),
        lights_at(fleck.across, 0.05).to_celsius(),
        lights_at(fleck.across, 0.40).to_celsius()
    );
    assert!(far.value() > 1.0 && hot.to_celsius() > 800.0);
    assert!(fleck.lights(0.05) && !fleck.lights(0.40));
}

/// Its flight is the hand sum's: a 1 mm steel fleck at 50 m/s slows by drag `3 C ρ v² / (4 ρ_s d)`, 4.3 m/s² at the start, and a cooling one loses heat at `6 h / (ρ c d)` with Ranz and Marshall's `h`.
#[test]
fn it_slows_and_cools_as_the_hand_sums_say() {
    let mut fleck = Spark::thrown(
        Metal::Dead,
        Meters::new(1e-3),
        (MetersPerSecond::new(50.0), 0.0),
        Meters::new(1.0),
        Kelvin::new(1_273.15).unwrap(),
    );
    let by_hand = 0.75 * 0.47 * 0.95 * 50.0 * 50.0 / (7_900.0 * 1e-3);
    let carries = fleck.carries();
    let cools = 6.0 * carries / (7_900.0 * 550.0 * 1e-3);
    let (was, gap) = (fleck.speed().value(), fleck.hot.value() - AIR.value());
    assert!(fleck.step((AIR, 0.0), DT));
    let slowed = (was - fleck.speed().value()) / DT.value();
    let fell = (fleck.hot.value() - AIR.value()) / gap;
    println!(
        "{by_hand:.1} m/s² by hand, {slowed:.1} measured; h {carries:.0} W/(m²K), {:.4} of its heat left, {:.4} by hand",
        fell,
        det::exp(-cools * DT.value())
    );
    assert!((slowed / by_hand - 1.0).abs() < 0.02 && (fell / det::exp(-cools * DT.value()) - 1.0).abs() < 1e-6);
    assert!(carries > 500.0 && carries < 5_000.0);
}
