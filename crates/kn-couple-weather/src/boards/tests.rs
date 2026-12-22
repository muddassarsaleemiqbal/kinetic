use kn_math::Complex;
use kn_net::ac::{Leak, Line, ResidualCurrentDevice, Source};
use kn_net::protection::{Enclosure, Live, Proof, RIVER, Residual};
use kn_net::{Domain, Network, Node};
use kn_terrain::Weather;
use kn_units::{Amps, Henries, Meters, MetersPerSecond, Ohms, Radians, RadiansPerSecond, Seconds, SquareMeters, Volts};
use kn_weather_synoptic::PrecipKind;

use super::{Board, fall_speed, slant};
use crate::testing::sample;

/// In 36 mm/h the median drop is `3.67 / 4.1 · 36^0.21` = 1.90 mm and falls at 6.35 m/s, so 10 m/s of wind drives it 57.6°
/// from upright at a wall that faces it, and away from one in the lee.
#[test]
fn rain_slants_by_the_wind_over_the_drops_fall_speed() {
    let rate = MetersPerSecond::new(1e-5);
    assert!((fall_speed(rate).value() - 6.35).abs() < 0.01, "{}", fall_speed(rate));
    // The wind blows toward the south-east by south; a wall facing back up it looks to 323.1°.
    let storm = sample(12.0, PrecipKind::Rain, 36.0);
    let bearing = f64::to_radians(180.0 + 143.130);
    let at = |turn: f64| slant(rate, &storm.wind, Radians::new(bearing + turn)).value().to_degrees();
    assert!((at(0.0) - 57.58).abs() < 0.05 && (at(core::f64::consts::PI) + 57.58).abs() < 0.05, "{}", at(0.0));
}

/// A site's board on a 30 mA residual-current device in a storm that drives 36 mm/h at it: shut, an IPx4 board keeps it out;
/// with its door off its 48 paths' film passes 60 mA of the 230 V and the supply is cut; and one whose doorway is in the lee
/// stays on.
#[test]
fn a_board_with_its_door_off_trips_its_supply_in_a_storm() {
    let storm = sample(12.0, PrecipKind::Rain, 36.0);
    let weather = Weather { rain: MetersPerSecond::new(1e-5), ..Weather::default() };
    let windward = f64::to_radians(323.130);
    let run = |open: bool, faces: f64| {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(100.0 * core::f64::consts::PI));
        let p: [Node; 3] = core::array::from_fn(|_| net.node(Domain::Electric));
        let (volts, ohms) = (Volts::new(230.0), Ohms::new(1e-4));
        net.add(Source::balanced([p[0], p[1], p[2], Node::REFERENCE], volts, 0.0, ohms, Henries::new(0.0)));
        let after = [net.node(Domain::Electric), net.node(Domain::Electric)];
        let law = Residual::general(Amps::new(0.030));
        let rcd = net.add(ResidualCurrentDevice::new(&[p[0], Node::REFERENCE], &after, law));
        // The lamp it feeds.
        net.add(Line::new(&[after[0]], &[after[1]], Ohms::new(529.0), Henries::new(0.0)));
        let leak = net.add(Leak::new(after[0], Node::REFERENCE));
        let live = Live { height: Meters::new(0.1), area: SquareMeters::new(2e-3), paths: 48.0 };
        let size = (SquareMeters::new(0.02), Meters::new(0.3));
        let sideways = Radians::new(core::f64::consts::FRAC_PI_2);
        let mut enclosure = Enclosure::new(Proof::numeral(4), size, SquareMeters::new(1e-4), sideways, live);
        enclosure.open = open;
        let mut board = Board { enclosure, leak, faces: Radians::new(faces), conductivity: RIVER };
        let mut most = 0.0f64;
        for _ in 0..60 {
            let _ = board.stand((&storm, &weather), Meters::ZERO, Seconds::new(0.1), &mut net);
            net.step(Seconds::new(1.0 / 60.0)).unwrap();
            most = most.max(net.get(leak).unwrap().current().value());
        }
        (most, net.get(rcd).unwrap().tripped())
    };
    assert_eq!(run(false, windward), (0.0, false));
    assert_eq!(run(true, windward - core::f64::consts::PI), (0.0, false));
    let (most, tripped) = run(true, windward);
    // Its film is the cube root of 1.574 times upright 36 mm/h's 97.2 µm: 113 µm.
    assert!((most - 0.0624).abs() < 0.0005 && tripped, "{most} A");
}
