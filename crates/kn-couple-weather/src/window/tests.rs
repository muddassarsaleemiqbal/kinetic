//! A pickup's window on a 12 V battery: shutting, stalling, frozen, on an arm, and with its cable frayed through.

use super::*;
use kn_net::dc::Battery;
use kn_units::{Coulombs, KilogramsPerSquareMeterSecond};
use kn_weather_synoptic::PrecipKind;

use crate::screen::Meets;
use crate::testing::still;

const DT: Seconds = Seconds::new(1.0 / 240.0);

struct Rig {
    net: Network<f64>,
    lifts: Lifts,
    window: Window,
    glass: Screen,
    air: Kelvin,
}

/// What a run came to: how long until the window was where it was asked to be, the mean current until then, the greatest squeeze.
#[derive(Debug)]
struct Ran {
    after: Option<f64>,
    amps: f64,
    squeezed: f64,
}

impl Rig {
    fn new(celsius: f64) -> Self {
        let mut net = Network::<f64>::default();
        let pos = net.node(Domain::Electric);
        net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
        let lifts = Lifts::lay(&mut net, pos);
        let air = Kelvin::from_celsius(celsius).unwrap();
        Self { net, lifts, window: Window::pickup(), glass: Screen::new(Radians::new(1.3), air), air }
    }

    fn step(&mut self, asks: Asks, between: Option<Between>) -> f64 {
        let way = self.window.relay(asks);
        self.lifts.switch(&mut self.net, way);
        self.net.solve(DT).unwrap();
        let squeezed = self.lifts.wind(&mut self.net, &mut self.window, (&self.glass, self.air), between, DT);
        self.net.commit();
        squeezed.value()
    }

    fn run(&mut self, asks: Asks, seconds: u32, between: Option<Between>) -> Ran {
        let (mut after, mut charge, mut squeezed) = (None, 0.0, 0.0_f64);
        for n in 0..240 * seconds {
            squeezed = squeezed.max(self.step(asks, between));
            let open = self.window.open().value();
            let there = if asks == Asks::Up { open <= 1e-6 } else { open >= self.window.travel.value() - 1e-6 };
            if after.is_none() {
                charge += self.lifts.draws(&self.net).value() * DT.value();
                if there {
                    after = Some(f64::from(n + 1) * DT.value());
                }
            }
        }
        Ran { amps: charge / after.unwrap_or(f64::from(seconds)), after, squeezed }
    }
}

/// It opens and shuts in three to five seconds on some eight amps (a lift motor's data give 3 to 5 s and 5 to 10 A), up harder than
/// down for the glass's weight; held at its stop it stalls at the 27 A its winding lets through, and let go of, stays shut with its cable taut.
#[test]
fn it_shuts_stalls_and_stays() {
    let mut rig = Rig::new(20.0);
    let down = rig.run(Asks::Down, 6, None);
    rig.run(Asks::Rest, 1, None);
    let up = rig.run(Asks::Up, 6, None);
    println!("{down:?}\n{up:?}");
    assert!((2.5..5.0).contains(&down.after.unwrap()) && (2.5..5.0).contains(&up.after.unwrap()));
    assert!((4.0..12.0).contains(&up.amps) && down.amps < up.amps);
    let stalled = rig.lifts.draws(&rig.net).value();
    assert!((24.0..28.5).contains(&stalled), "{stalled}");
    rig.run(Asks::Rest, 2, None);
    assert!(rig.lifts.draws(&rig.net).value() < 0.1 && rig.window.open().value() <= 1e-6);
    assert!(rig.window.pull().value() > 200.0, "{}", rig.window.pull().value());
}

/// A rod of 10 N/mm, 50 mm and 150 mm short of shut, is not squeezed with 100 N, and the glass goes back down by 125 mm and more (ECE R21 §5.8.3,
/// FMVSS 118 S5.1). With plain relays the motor leans on it with all it has.
#[test]
fn an_arm_in_it_sends_it_back() {
    for gap in [0.05, 0.15] {
        let rod = Some(Between { gap: Meters::new(gap), stiffness: 1e4 });
        let mut rig = Rig::new(20.0);
        rig.run(Asks::Down, 6, None);
        rig.run(Asks::Rest, 1, None);
        let ran = rig.run(Asks::Up, 6, rod);
        let open = rig.window.open().value();
        println!("{gap}: {ran:?}, {open} m open");
        assert!(ran.squeezed > 20.0 && ran.squeezed < 100.0 && open > gap + 0.125, "{ran:?} {open}");
        let mut plain = Rig::new(20.0);
        plain.window.limit = None;
        plain.run(Asks::Down, 6, None);
        let ran = plain.run(Asks::Up, 6, rod);
        assert!(ran.squeezed > 250.0, "{ran:?}");
    }
}

/// In hard frost the channels drag twice as hard: a plain window shuts slower on more current, and one with a controller takes its
/// own channels for an arm and will not shut.
#[test]
fn a_hard_frost_fools_the_controller() {
    let (mut mild, mut plain, mut fooled) = (Rig::new(20.0), Rig::new(-25.0), Rig::new(-25.0));
    plain.window.limit = None;
    let [mild, cold, never] = [&mut mild, &mut plain, &mut fooled].map(|rig| {
        rig.run(Asks::Down, 5, None);
        rig.run(Asks::Rest, 1, None);
        rig.run(Asks::Up, 8, None)
    });
    println!("{mild:?}\n{cold:?}\n{never:?}");
    assert!(cold.after.unwrap() > 1.1 * mild.after.unwrap() && cold.amps > 1.3 * mild.amps);
    assert!(never.after.is_none());
}

/// Under half a millimetre of freezing rain it does not move: the motor stalls, its cut-out opens after some seconds and closes again half a
/// minute on, and the harness's fuse holds. Scraped, it opens.
#[test]
fn ice_holds_it_until_it_cuts_out() {
    let mut iced = Rig::new(-8.0);
    let freezing = Meets {
        falls: (PrecipKind::FreezingRain, KilogramsPerSquareMeterSecond::new(12.0 / 3600.0)),
        ..still(-8.0, 0.0)
    };
    (0..900).for_each(|_| iced.glass.step(&freezing, Seconds::new(1.0)));
    let first = iced.run(Asks::Down, 3, None);
    println!("{first:?} {:?} {}", iced.glass.bears(), iced.window.pull().value());
    assert!(iced.window.held() && iced.window.open().value() == 0.0 && first.amps > 20.0);
    let mut seconds = [3, 0];
    while !iced.window.cut() && seconds[0] < 60 {
        iced.run(Asks::Down, 1, None);
        seconds[0] += 1;
    }
    while iced.window.cut() && seconds[1] < 120 {
        iced.run(Asks::Down, 1, None);
        seconds[1] += 1;
    }
    println!("{seconds:?}");
    assert!((5..15).contains(&seconds[0]) && (10..60).contains(&seconds[1]), "{seconds:?}");
    assert!(!iced.lifts.blown(&iced.net));
    let mut scraped = Rig::new(-8.0);
    scraped.glass = iced.glass.clone();
    scraped.glass.scrape();
    assert!(scraped.run(Asks::Down, 8, None).after.is_some());
}

/// A cable with a sixth of its strands left parts when the glass comes hard on its stop; the motor runs free, and worn channels let the glass
/// down where good ones keep it.
#[test]
fn a_frayed_cable_parts_at_the_stop() {
    for (drags, stays) in [(60.0, true), (20.0, false)] {
        let mut rig = Rig::new(20.0);
        (rig.window.drags, rig.window.strands) = (Newtons::new(drags), 0.16);
        rig.window.limit = None;
        rig.run(Asks::Down, 4, None);
        assert!(!rig.window.parted() || rig.window.open().value() > 0.4);
        rig.window.strands = 0.16;
        let up = rig.run(Asks::Up, 6, None);
        assert!(up.after.is_some() && rig.window.parted(), "{up:?} {}", rig.window.pull().value());
        rig.run(Asks::Up, 1, None);
        assert!(rig.lifts.draws(&rig.net).value() < 5.0);
        assert_eq!(rig.window.open().value() < 0.01, stays);
    }
}
