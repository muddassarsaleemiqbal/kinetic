use kn_dust::cloud::sight;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, PatchKey, Strata};

use super::*;

const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.2);
const DRY: MetersPerSecond = MetersPerSecond::new(0.0);
const DT: Seconds = Seconds::new(1.0 / 60.0);

fn field(kind: SoilKind, moisture: u8) -> World {
    let mut world = World::new(MacroMap::flat(0, Strata::new(&[(kind, 125_000)])).with_moisture(moisture));
    for x in -4..4 {
        (-4..4).for_each(|z| world.make(PatchKey::at(x, z)));
    }
    world
}

/// Loose, dry, a third silt, as Yuma Proving Ground's lanes.
fn lane() -> World {
    let mut world = field(SoilKind::Silt, 0);
    for x in -128..128 {
        (-128..128).for_each(|z| world.deposit_wide(CellPos::new(x, z), SoilKind::Silt, 1_000));
    }
    world
}

/// The dust 1.4 m up a rotor's radius beside the way of a helicopter of `mass`, kg, and `radius`, m, that hover-taxies by with its
/// hub `high`, at `speed`, m/s: the mean while it stands within two radii of the sampler, g/m³.
fn passes(world: &World, (mass, radius): (f64, f64), high: f64, speed: f64) -> f64 {
    let induced =
        MetersPerSecond::new(libm::sqrt(mass * 9.81 / (2.0 * AIR.value() * core::f64::consts::PI * radius * radius)));
    let mut dust = Dust::default();
    let (mut sum, mut n) = (0.0, 0.0);
    let from = -4.0 * radius;
    for k in 0..6_000 {
        let x = from + speed * f64::from(k) * DT.value();
        if x > 2.0 * radius {
            break;
        }
        let hub = DVec3::new(x, high, 0.0);
        let rotors = [DownwashEmitter { hub, wake: DVec3::NEG_Y, radius: Meters::new(radius), induced }];
        dust.step(world, &Blows { wind: DVec3::ZERO, density: AIR, rain: DRY, rotors: &rotors }, &[], DT);
        if x.abs() < 2.0 * radius {
            sum += dust.at(world, DVec3::new(0.0, 1.4, radius)).value() * 1e3;
            n += 1.0;
        }
    }
    sum / n
}

/// Dust measured 1.4 m up at the rotors' tips over loose ground a third silt (Cowherd, *Sandblaster 2 Support of See-Through
/// Technologies for Particulate Brownout*, MRI, 2007, tables 4 and 11): a UH-1 at 7 ft and 10 kt 0.31 g/m³, an HH-60 at 15 ft and
/// 20 kt 1.16, a CH-53 the same way 1.96. Within a factor of two of each.
#[test]
fn helicopters_raise_the_dust_measured_under_them() {
    let world = lane();
    for (name, craft, high, knots, measured) in [
        ("UH-1", (4_000.0, 7.3), 2.1 + 3.8, 10.0, 0.31),
        ("HH-60", (9_000.0, 8.2), 4.6 + 3.7, 20.0, 1.16),
        ("CH-53", (20_000.0, 11.0), 4.6 + 5.2, 20.0, 1.96),
    ] {
        let got = passes(&world, craft, high, knots * 0.5144);
        println!("{name}: {got:.2} g/m³ for {measured}");
        assert!(got / measured > 0.5 && got / measured < 2.0, "{name}: {got} for {measured}");
    }
}

/// Hovering half a rotor over it the same HH-60 shuts its pilot in: within ten seconds nobody sees 60 m through the ring of
/// dust round it, and more than half of the light from the ground 27 m off is gone. Off soaked silt, off peat and off rock nothing goes up.
#[test]
fn a_helicopter_lands_in_its_own_dust() {
    let hub = DVec3::new(0.0, 6.0, 0.0);
    let (radius, induced) = (Meters::new(8.2), MetersPerSecond::new(13.2));
    let rotors = [DownwashEmitter { hub, wake: DVec3::NEG_Y, radius, induced }];
    let blows = Blows { wind: DVec3::ZERO, density: AIR, rain: DRY, rotors: &rotors };
    let after = |world: &World| {
        let mut dust = Dust::default();
        (0..600).for_each(|_| dust.step(world, &blows, &[], DT));
        dust
    };
    let world = lane();
    let dust = after(&world);
    let through = dust.lets_through(DVec3::new(3.0, 2.0, 0.0), DVec3::new(30.0, 0.5, 0.0));
    let ring = dust.at(&world, DVec3::new(14.0, 1.5, 0.0));
    let (hangs, puffs) = (dust.cloud().hangs().value(), dust.cloud().puffs().len());
    println!("{hangs:.2} kg up in {puffs} puffs, {:.2} g/m³ 14 m out; {through:.3} through", ring.value() * 1e3);
    println!("seen through for {:.0} m", sight(ring).value());
    assert!(through < 0.5 && sight(ring).value() < 60.0, "{through} {ring:?}");
    for (kind, wet) in [(SoilKind::Silt, 255), (SoilKind::Peat, 0)] {
        assert_eq!(after(&field(kind, wet)).cloud().hangs().value(), 0.0, "{kind:?}");
    }
    assert_eq!(after(&World::new(MacroMap::flat(0, Strata::new(&[])))).cloud().hangs().value(), 0.0);
}

/// A 20 t truck crosses 60 m of dry loam at 10 m/s in a 4 m/s side wind. By hand (AP-42) it lifts `4.9 (20/12)^0.7 (22/3)^0.45`
/// = 17.2 lb a mile, 0.291 kg, and the cloud and what has come down of it add up to that. It stands downwind of the road.
#[test]
fn a_trucks_plume_drifts_off_its_road() {
    let world = field(SoilKind::Loam, 0);
    let mut dust = Dust::default();
    let blows = Blows { wind: DVec3::Z * 4.0, density: AIR, rain: DRY, rotors: &[] };
    let ten = MetersPerSecond::new(10.0);
    for k in 0..360 {
        let x = -30.0 + 10.0 * f64::from(k) * DT.value();
        let wheel = |back: f64, share: f64| Wheel {
            at: DVec3::new(x - back, 0.0, 0.0),
            speed: ten,
            vehicle: (Kilograms::new(20e3), share),
            width: Meters::new(0.3),
        };
        dust.step(&world, &blows, &[wheel(0.0, 0.3), wheel(4.0, 0.7)], DT);
    }
    let all = dust.cloud().hangs().value() + dust.cloud().fallen().value();
    println!("{all:.3} kg in {} puffs", dust.cloud().puffs().len());
    assert!((all / 0.291 - 1.0).abs() < 0.01, "{all}");
    let (lee, wind) = (DVec3::new(0.0, 1.5, 8.0), DVec3::new(0.0, 1.5, -8.0));
    assert!(dust.at(&world, lee).value() > 100.0 * dust.at(&world, wind).value());
    assert!(dust.at(&world, lee).value() > 1e-6, "{:?}", dust.at(&world, lee));
}

/// A gale of 20 m/s has the field smoking, a breeze of 6 m/s does not.
#[test]
fn a_gale_blows_a_dry_field_away() {
    let world = field(SoilKind::Silt, 0);
    let after = |speed: f64| {
        let mut dust = Dust::default();
        let blows = Blows { wind: DVec3::X * speed, density: AIR, rain: DRY, rotors: &[] };
        (0..180).for_each(|_| dust.step(&world, &blows, &[], DT));
        dust.cloud().hangs().value() + dust.cloud().fallen().value()
    };
    assert_eq!(after(6.0), 0.0);
    println!("{} kg in 3 s", after(20.0));
    assert!(after(20.0) > 0.01, "{}", after(20.0));
}
