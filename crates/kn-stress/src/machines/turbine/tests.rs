//! The stand's own checks: what the engine does alone is `kn_engine::turboshaft`'s.

use super::*;

fn say(s: &TestStand) {
    let r = s.reading();
    println!(
        "{:.1} s {:?}: N1 {:.3} N2 {:.3} brake {:.0} kW {:.0} N·m, gas {:.0} {:.0} °C, {:.2} bar, fuel {:.0} kg/h, {:.1} V {:.0} A {:.2}, surges {}, blades {:.0} °C {:.3}",
        r.time,
        s.stage(),
        r.shares[0],
        r.shares[1],
        r.brake.0,
        r.brake.1,
        r.gas[0],
        r.gas[1],
        r.air.0,
        r.fuel,
        r.volts.0,
        r.volts.1,
        r.volts.2,
        r.surges,
        r.blades.0,
        r.blades.1
    );
    assert!(r.settled);
}

/// Started on `charge`, and how long until it idles, s; 45 s at the most.
fn started(charge: f64) -> (TestStand, f64) {
    let mut s = TestStand::new(charge, 0);
    assert!(s.press());
    while s.stage() == Stage::Cranking && s.reading().time < 45.0 {
        s.run(0.25);
    }
    say(&s);
    let t = s.reading().time;
    (s, t)
}

/// At speed under a brake of 0.8.
fn loaded() -> TestStand {
    let (mut s, _) = started(1.0);
    s.load(0.6);
    s.run(20.0);
    say(&s);
    s
}

/// Its starter draws hundreds of amperes and has it idling in some seven seconds. On a battery with a twentieth left in it it takes more than twice as long, and one flatter still never turns it
/// fast enough for its fuel to be opened.
#[test]
fn a_flat_battery_starts_it_slowly_or_never() {
    let (good, quick) = started(1.0);
    assert!(good.stage() == Stage::Running && (4.0..12.0).contains(&quick), "{quick}");
    let (flat, slow) = started(0.05);
    assert!(flat.stage() == Stage::Running && slow > 2.2 * quick, "{slow}");
    let (dead, _) = started(0.02);
    assert!(dead.stage() == Stage::Cranking && !dead.engine().lit());
}

/// Its output keeps its speed to 6 % from a fifth of the brake to four fifths, with its gas generator, which nothing joins to it, going from 0.84 of its speed to 0.98 to make the power. Asked for a fifth
/// more than it has, it gives its rated power and its output slows.
#[test]
fn it_holds_its_output_whatever_the_brake_takes() {
    let (mut s, _) = started(1.0);
    s.run(15.0);
    say(&s);
    let light = *s.reading();
    s.load(0.6);
    s.run(8.0);
    say(&s);
    let heavy = *s.reading();
    assert!((light.shares[1] - heavy.shares[1]).abs() < 0.06 && heavy.shares[1] > 0.93);
    assert!(heavy.brake.0 > 3.5 * light.brake.0 && heavy.shares[0] > light.shares[0] + 0.1);
    s.load(0.4);
    s.run(10.0);
    say(&s);
    let most = *s.reading();
    assert!((most.brake.0 / 236.0 - 1.0).abs() < 0.04 && most.shares[1] < heavy.shares[1]);
}

/// Told that its output stands still, its control gives all it has. The trip shuts its fuel before the wheels are in danger, and it runs down; without the trip, they burst.
#[test]
fn only_its_trip_saves_a_deaf_engine() {
    let deaf = |guarded: bool| {
        let mut s = loaded();
        if !guarded {
            assert!(s.untrip());
        }
        assert!(s.deafen());
        s.load(-1.0);
        let mut most = 0.0_f64;
        for _ in 0..40 {
            s.run(0.25);
            most = most.max(s.reading().shares[1]);
        }
        say(&s);
        (s, most)
    };
    let (safe, most) = deaf(true);
    assert!(safe.stage() == Stage::Tripped && (TRIP..1.3).contains(&most) && safe.reading().shares[0] < 0.3, "{most}");
    let (gone, _) = deaf(false);
    assert!(gone.stage() == Stage::Burst && !gone.engine().lit());
}

/// A bird leaves it surging and with a third of its power. A mountain's hot air leaves it two thirds, and a cold day gives it more than its rating.
#[test]
fn a_bird_and_the_weather_take_its_power() {
    let mut hurt = loaded();
    hurt.bird();
    hurt.run(8.0);
    say(&hurt);
    assert!(hurt.reading().surges > 20 && hurt.reading().brake.0 < 80.0);
    let on = |day: usize| {
        let mut s = loaded();
        s.load(0.4);
        s.day = day;
        s.run(12.0);
        say(&s);
        s.reading().brake.0
    };
    let [mild, cold, high] = [0, 1, 3].map(on);
    assert!(cold > 1.02 * mild && (0.55..0.75).contains(&(high / mild)), "{mild} {cold} {high}");
}

/// Its lever pulled back at once leaves it idling. With its control's lower stop set too low, that puts it out.
#[test]
fn a_chop_puts_it_out_where_its_stop_is_low() {
    let chop = |low: bool| {
        let mut s = loaded();
        s.load(0.4);
        s.run(6.0);
        if low {
            assert!(s.starve());
        }
        assert!(s.chop());
        s.run(6.0);
        say(&s);
        s
    };
    assert_eq!(chop(false).stage(), Stage::Running);
    let mut out = chop(true);
    assert_eq!(out.stage(), Stage::Out);
    // Pressed again it is lit in the air it still turns, or cranked up again.
    assert!(!out.starve() && out.press());
    out.run(12.0);
    say(&out);
    assert_eq!(out.stage(), Stage::Running);
}
