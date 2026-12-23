//! A pickup's wipers on their own fuse, on wet, drying and frozen glass.

use super::*;
use kn_net::dc::{Battery, DcMotor, Fuse};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{Amps, Coulombs, Henries, KilogramsPerSquareMeterSecond, Ohms, Radians, VoltSecondsPerRadian};
use kn_weather_synoptic::PrecipKind;

use crate::screen::{Meets, Screen};
use crate::testing::still;

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// A 12 V battery, a 20 A blade fuse and a wiper motor: 0.028 V·s/rad and 0.35 Ω.
struct Rig {
    net: Network<f64>,
    motor: Handle<DcMotor>,
    fuse: Handle<Fuse>,
    wiper: Wiper,
    glass: Screen,
}

impl Rig {
    fn new(celsius: f64) -> Self {
        let mut net = Network::<f64>::default();
        let (pos, fed) = (net.node(Domain::Electric), net.node(Domain::Electric));
        net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
        let fuse = net.add(Fuse::blade(pos, fed, Amps::new(20.0)));
        let k = VoltSecondsPerRadian::new(0.028);
        let motor = net.add(DcMotor::new(fed, Node::REFERENCE, k, Ohms::new(0.35), Henries::new(2e-4)));
        let glass = Screen::new(Radians::new(0.96), Kelvin::from_celsius(celsius).unwrap());
        Self { net, motor, fuse, wiper: Wiper::pickup(), glass }
    }

    /// Runs `seconds` in the weather `meets`: the motor's mean current and the strokes a minute, both
    /// over the last half.
    fn run(&mut self, meets: &Meets, seconds: u32) -> (f64, f64) {
        let (mut sum, mut strokes) = (0.0, 0.0);
        for n in 0..240 * seconds {
            self.glass.step(meets, DT);
            let turning = PortMotion::Turning { angle: Radians::new(0.0), rate: self.wiper.motor() };
            self.net.set_motion(self.motor, turning);
            self.net.solve(DT).unwrap();
            let Some(PortDrive::Torque { torque, damping }) = self.net.drive(self.motor) else { panic!("a motor") };
            self.wiper.turn((torque, damping.value()), &mut self.glass, DT);
            self.net.set_motion(self.motor, PortMotion::Turning { angle: Radians::new(0.0), rate: self.wiper.motor() });
            self.net.commit();
            if n >= 120 * seconds {
                strokes += self.wiper.a_minute();
                sum += self.net.get(self.motor).unwrap().current().value();
            }
        }
        let steps = f64::from(120 * seconds);
        (sum / steps, strokes / steps)
    }

    fn blown(&self) -> bool {
        self.net.get(self.fuse).unwrap().blown()
    }
}

/// In heavy rain at 25 m/s the wipers go at 45 strokes a minute or more (FMVSS 104 S4.1.1's upper speed) and keep the
/// view clear; on glass drying out they draw more current and go slower; on dry glass between the two.
#[test]
fn blades_drag_most_as_the_glass_dries() {
    let rain = |mm: f64| Meets {
        falls: (PrecipKind::Rain, KilogramsPerSquareMeterSecond::new(mm / 3600.0)),
        ..still(10.0, 25.0)
    };
    let of = |meets: Meets| {
        let mut rig = Rig::new(10.0);
        let (amps, strokes) = rig.run(&meets, 20);
        assert!(!rig.blown());
        (amps, strokes, rig.glass.clear())
    };
    let (wet, drying, dry) = (of(rain(40.0)), of(rain(0.8)), of(still(10.0, 25.0)));
    println!("wet {wet:?}\ndrying {drying:?}\ndry {dry:?}");
    assert!(wet.1 > 45.0 && wet.2 > 0.8, "{wet:?}");
    assert!(drying.0 > dry.0 && dry.0 > wet.0 && drying.1 < wet.1, "{wet:?} {drying:?} {dry:?}");
}

/// Blades frozen in under half a millimetre of ice hold the motor still until it blows its fuse; scraped, they go.
#[test]
fn frozen_blades_blow_the_fuse() {
    let mut iced = Rig::new(-8.0);
    let freezing = Meets {
        falls: (PrecipKind::FreezingRain, KilogramsPerSquareMeterSecond::new(4.0 / 3600.0)),
        ..still(-8.0, 0.0)
    };
    (0..900).for_each(|_| iced.glass.step(&freezing, Seconds::new(1.0)));
    let mut scraped = Rig { glass: iced.glass.clone(), ..Rig::new(-8.0) };
    scraped.glass.scrape();
    let cold = still(-8.0, 0.0);
    let ((stalled, _), (_, strokes)) = (iced.run(&cold, 30), scraped.run(&cold, 10));
    assert!(iced.wiper.held() && iced.blown(), "{stalled} A, {:?}", iced.glass.bears());
    assert!(!scraped.wiper.held() && strokes > 45.0, "{strokes}");
}

/// Plain water freezes in its tank at −8 °C and sprays nothing; a winter mix sprays, and runs out.
#[test]
fn a_washer_freezes_unless_its_fluid_is_mixed_for_it() {
    let air = Kelvin::from_celsius(-8.0).unwrap();
    let tank = |freezes: f64| Wash { litres: 0.05, freezes: Kelvin::from_celsius(freezes).unwrap(), at: air };
    let (mut plain, mut mixed) = (tank(0.0), tank(-20.0));
    let press = |wash: &mut Wash| wash.press(Seconds::new(2.0), 1.0).value();
    assert!(press(&mut plain) == 0.0 && (press(&mut mixed) - 2.0 / 60.0).abs() < 1e-12);
    assert!((press(&mut mixed) - (0.05 - 2.0 / 60.0)).abs() < 1e-12 && press(&mut mixed) == 0.0);
}

/// A blade lasts half a million strokes on wet glass and a tenth of that on dry, and leaves more water as it goes: 3 g/m² new and 40 worn out.
#[test]
fn a_blade_wears_out_on_dry_glass() {
    let strokes = |wet: bool, count: u32| {
        let mut rig = Rig::new(15.0);
        for _ in 0..count {
            if wet {
                rig.glass.spray(KilogramsPerSquareMeter::new(0.05));
            }
            rig.wiper.sweep(&mut rig.glass);
        }
        rig.wiper.worn
    };
    assert!((strokes(true, 5_000) - 0.01).abs() < 1e-9);
    assert!((strokes(false, 5_000) - 0.1).abs() < 1e-9);
}
