//! A weigher on a ten-tonne loader's arms: a steady lift reads the load, a weighing each way cancels what the pins
//! take, and arms that creep or are snatched about give it nothing to go on.

use super::{Weigher, WeigherSpec};
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, Seconds};

/// What this machine's pins, seals and hoses really take over the band, N.
const PINS: f64 = 3e3;

/// A ten-tonne loader: two 90/50 lift cylinders, arms and bucket that take 55 kN from the rods over the band, pins and
/// seals that take 3 kN either way, weighing between 0.05 and 0.15 m/s over the middle of the travel, and 12 N on the
/// rods for every kilogram in the bucket (estimates in the shape of a machine of that size).
fn loader() -> WeigherSpec {
    WeigherSpec {
        bore: Meters::new(0.090),
        rod: Meters::new(0.050),
        rams: 2.0,
        empty: Newtons::new(55e3),
        friction: Newtons::new(3e3),
        rub: 0.0,
        band: (MetersPerSecond::new(0.05), MetersPerSecond::new(0.15)),
        over: (Meters::new(0.20), Meters::new(0.45)),
        lever: 12.0,
    }
}

/// Runs the arms past the band at `speed`, m/s (negative to lower them), carrying `load` kg, with the pump's ripple on
/// the pressure. The rod end is on the return line, so it stands at nothing.
fn lift(weigher: &mut Weigher, load: f64, speed: f64) {
    let spec = weigher.spec();
    let cap = core::f64::consts::PI * 0.25 * spec.bore.value() * spec.bore.value();
    // What the machine's own pins and seals take, whatever the weigher was told about them.
    let pins = if speed > 0.0 { PINS } else { -PINS };
    let force = spec.empty.value() + spec.lever * load + pins;
    let dt = 1.0 / 240.0;
    let (mut at, mut t) = (if speed > 0.0 { 0.15 } else { 0.50 }, 0.0);
    while at > 0.10 && at < 0.55 {
        let ripple = 1.0 + 0.04 * (2.0 * core::f64::consts::PI * 11.0 * t).sin();
        let p = Pascals::new(ripple * force / (spec.rams * cap));
        weigher.watch([p, Pascals::new(0.0)], Meters::new(at), MetersPerSecond::new(speed), Seconds::new(dt));
        at += speed * dt;
        t += dt;
    }
}

#[test]
fn a_steady_lift_weighs_the_load_in_the_bucket() {
    let mut weigher = Weigher::new(loader());
    lift(&mut weigher, 1_500.0, 0.10);
    let Some(weighing) = weigher.weighed() else { panic!("it weighed nothing") };
    assert!(weighing.rising, "the arms were rising");
    let read = weighing.load.value();
    assert!((read - 1_500.0).abs() < 30.0, "it read {read:.0} kg of 1500");
}

#[test]
fn a_weighing_each_way_cancels_what_the_pins_take() {
    // A weigher set up with no allowance for the pins reads high lifting and low lowering.
    let mut blind = loader();
    blind.friction = Newtons::new(0.0);
    let mut rough = Weigher::new(blind);
    lift(&mut rough, 1_500.0, 0.10);
    let Some(up) = rough.weighed() else { panic!("it weighed nothing going up") };
    lift(&mut rough, 1_500.0, -0.10);
    let Some(down) = rough.weighed() else { panic!("it weighed nothing coming down") };
    assert!(up.load.value() > 1_700.0, "going up it read {:.0} kg", up.load.value());
    assert!(down.load.value() < 1_300.0, "coming down it read {:.0} kg", down.load.value());
    let Some(both) = rough.both() else { panic!("it had no pair to average") };
    assert!((both.value() - 1_500.0).abs() < 15.0, "the pair averaged {:.0} kg", both.value());
    // The same load, weighed by a weigher that knows what its pins take, comes right the first time.
    let mut weigher = Weigher::new(loader());
    lift(&mut weigher, 1_500.0, 0.10);
    let Some(once) = weigher.weighed() else { panic!("it weighed nothing") };
    assert!((once.load.value() - 1_500.0).abs() < 30.0, "it read {:.0} kg", once.load.value());
}

#[test]
fn arms_that_creep_or_are_snatched_about_give_it_nothing_to_go_on() {
    let mut weigher = Weigher::new(loader());
    lift(&mut weigher, 1_500.0, 0.01);
    assert!(weigher.weighed().is_none(), "it weighed a creeping lift");
    lift(&mut weigher, 1_500.0, 0.40);
    assert!(weigher.weighed().is_none(), "it weighed a snatched lift");
    // Half a pass, the lever let go in the middle of the band, is not enough of the band either.
    let spec = loader();
    let cap = core::f64::consts::PI * 0.25 * spec.bore.value() * spec.bore.value();
    let force = spec.empty.value() + spec.lever * 1_500.0 + spec.friction.value();
    let p = Pascals::new(force / (spec.rams * cap));
    let mut at = 0.20;
    while at < 0.30 {
        weigher.watch([p, Pascals::new(0.0)], Meters::new(at), MetersPerSecond::new(0.10), Seconds::new(1.0 / 240.0));
        at += 0.10 / 240.0;
    }
    weigher.watch([p, Pascals::new(0.0)], Meters::new(0.30), MetersPerSecond::new(0.0), Seconds::new(1.0 / 240.0));
    assert!(weigher.weighed().is_none(), "it weighed half a pass");
}

/// A machine that rocks as it lifts: all that hangs on its rods is a fifth heavier on the lower half of the band and a tenth lighter on the upper,
/// and its pins rub by a fortieth of what they bear. Without the accelerometer it reads the rocking as load.
#[test]
fn a_machine_that_rocks_weighs_by_how_heavy_things_are() {
    let mut spec = loader();
    spec.rub = 0.025;
    let cap = core::f64::consts::PI * 0.25 * spec.bore.value() * spec.bore.value();
    let reads = |felt: bool| {
        let mut weigher = Weigher::new(spec);
        let mut at = 0.15;
        while at < 0.55 {
            let heavy = if at < 0.325 { 1.2 } else { 0.9 };
            let force = (heavy * (spec.empty.value() + spec.lever * 1_500.0) + PINS) / (1.0 - spec.rub);
            let p = [Pascals::new(force / (spec.rams * cap)), Pascals::new(0.0)];
            let heft = if felt { heavy } else { 1.0 };
            weigher.watch_felt(p, Meters::new(at), MetersPerSecond::new(0.10), heft, Seconds::new(1.0 / 240.0));
            at += 0.10 / 240.0;
        }
        weigher.raised().unwrap().value()
    };
    assert!((reads(true) - 1_500.0).abs() < 1.0, "{} kg", reads(true));
    assert!(reads(false) > 1_800.0, "{} kg", reads(false));
}
