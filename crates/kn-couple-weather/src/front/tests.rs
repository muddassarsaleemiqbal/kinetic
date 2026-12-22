use kn_net::dc::Battery;
use kn_units::{Coulombs, KilogramsPerSquareMeterSecond};

use super::*;
use crate::testing::{sample, still};

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// A pickup driving through `kind` at `mm` an hour and `celsius` for `seconds` on its own battery, started with the front `front`:
/// the front, whether its wipers' fuse blew, and the least it saw over the last half.
fn drive(mut front: Front, (kind, mm): (PrecipKind, f64), celsius: f64, seconds: u32) -> (Front, bool, f64) {
    let mut net = Network::<f64>::default();
    let bus = net.node(Domain::Electric);
    net.add(Battery::lead_acid(bus, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(80.0)));
    let wired = Wired::lay(&mut net, bus, &front);
    let sample = sample(celsius, kind, mm);
    let around = Surroundings {
        rain: if kind == PrecipKind::Rain { sample.rate } else { KilogramsPerSquareMeterSecond::new(0.0) },
        ..still(celsius, 0.0).around
    };
    let drives = Drives {
        speed: MetersPerSecond::new(20.0),
        draws: CubicMetersPerSecond::new(0.06),
        cab: (Kelvin::from_celsius(20.0).unwrap(), true),
    };
    let mut least = 1.0_f64;
    for n in 0..240 * seconds {
        if n % 240 == 0 {
            let lit = wired.draws(&net);
            let _ = front.stand((&sample, &around), None, (&drives, lit), Seconds::new(1.0));
        }
        wired.press(&mut net, &front, true);
        net.step(DT).unwrap();
        wired.turn(&mut net, &mut front, DT);
        if n > 120 * seconds {
            least = least.min(front.sees());
        }
    }
    let blown = wired.blown(&net);
    (front, blown, least)
}

fn new(celsius: f64, light: Light) -> Front {
    Front::pickup(light, Kelvin::from_celsius(celsius).unwrap())
}

/// Through 10 mm/h at 20 m/s the driver's wipers keep the view; in dry air they are never put on.
#[test]
fn a_driver_in_rain_puts_the_wipers_on_and_sees() {
    let (front, blown, least) = drive(new(10.0, Light::Filament), (PrecipKind::Rain, 10.0), 10.0, 30);
    println!("{} a minute, least seen {least}", front.wiper.a_minute());
    assert!(!blown && front.wiper.a_minute() > 30.0 && least > 0.7, "{least}");
    let (dry, _, least) = drive(new(10.0, Light::Filament), (PrecipKind::None, 0.0), 10.0, 5);
    assert!(dry.wiper.motor().value() <= 0.0 && least > 0.99, "{least}");
}

/// Set off in with the glass under ice, the wipers stall and blow their fuse, and the driver sees a third of the road.
#[test]
fn setting_off_with_ice_on_the_glass_blows_the_wipers_fuse() {
    let mut iced = new(-8.0, Light::Diode);
    let glaze = Meets {
        falls: (PrecipKind::FreezingRain, KilogramsPerSquareMeterSecond::new(4.0 / 3_600.0)),
        ..still(-8.0, 0.0)
    };
    (0..900).for_each(|_| iced.glass.step(&glaze, Seconds::new(1.0)));
    let (front, blown, least) = drive(iced, (PrecipKind::None, 0.0), -8.0, 30);
    assert!(blown && front.wiper.held() && least < 0.35, "{blown} {least}");
}

/// A quarter of an hour in 1 mm/h of snow at −5 °C and 20 m/s: 55 W filaments on the battery keep their lenses clear, and diodes
/// lose more than half of their beam.
#[test]
fn snow_dims_a_diode_lamp_and_not_a_filament() {
    let throws = |light: Light| {
        let (front, _, _) = drive(new(-5.0, light), (PrecipKind::DrySnow, 1.0), -5.0, 900);
        front.lamps[0].throws()
    };
    let (filament, diode) = (throws(Light::Filament), throws(Light::Diode));
    println!("{filament} {diode}");
    assert!(filament > 0.7 && diode < 0.5, "{filament} {diode}");
}
