//! A light helicopter's engine on a dynamometer.

use super::*;

const DT: f64 = 1.0 / 240.0;
const DAY: (f64, f64) = (101_325.0, 288.15);

fn feeds(e: &Turboshaft, fuel: f64) -> Feeds {
    Feeds { intake: DAY, behind: DAY.0, fuel, starter: 0.0, igniter: false, output: e.rating().speeds[1] }
}

/// How many steps `seconds` are.
fn steps(seconds: f64) -> usize {
    (0..).take_while(|k| f64::from(*k) * DT < seconds).count()
}

fn say(e: &Turboshaft) -> String {
    let d = e.does();
    format!(
        "N1 {:.3} lit {} T {:.0} N·m air {:.3} p {:.2} bar gas {:.0} {:.0} surges {} blades {:.0} {:.3}",
        e.spins(),
        e.lit(),
        d.torque,
        d.air,
        1e-5 * d.pressure,
        d.gas[0],
        d.gas[1],
        e.surges(),
        e.blades().0,
        e.blades().1
    )
}

/// A start by a starter of `torque` with the fuel opened at `opens` of full speed: the engine once it idles or after `most` s, and how long it took.
fn started(control: &mut FuelControl, torque: f64, opens: f64, most: f64) -> (Turboshaft, f64) {
    let (mut e, mut t) = (Turboshaft::new(Rating::LIGHT), 0.0);
    while t < most && e.spins() < 0.6 {
        let fuel = control.meter(&e, e.spins() < opens && !e.lit(), 1.0, DT);
        let starter = if e.spins() < 0.5 { torque * (1.0 - e.spins() / 0.6) } else { 0.0 };
        e.step(&Feeds { starter, igniter: true, output: 0.0, ..feeds(&e, fuel) }, DT);
        t += DT;
    }
    println!("{t:.1} s: {}", say(&e));
    (e, t)
}

/// `seconds` under `control`, its output at `output` of its set speed.
fn governed(e: &mut Turboshaft, control: &mut FuelControl, output: f64, seconds: f64) {
    for _ in 0..steps(seconds) {
        let fuel = control.meter(e, false, output, DT);
        e.step(&feeds(e, fuel), DT);
    }
}

/// `seconds` on `fuel` in `day` with the output at `output` of full speed: its power, W.
fn burning(e: &mut Turboshaft, fuel: f64, day: (f64, f64), output: f64, seconds: f64) -> f64 {
    let speed = output * e.rating().speeds[1];
    for _ in 0..steps(seconds) {
        e.step(&Feeds { intake: day, behind: day.0, output: speed, ..feeds(e, fuel) }, DT);
    }
    println!("{:.1} kW, {}", 1e-3 * e.does().torque * speed, say(e));
    e.does().torque * speed
}

/// At full power.
fn full() -> Turboshaft {
    let mut c = FuelControl::new();
    let (mut e, _) = started(&mut c, 5.0, 0.12, 40.0);
    governed(&mut e, &mut c, 0.9, 6.0);
    burning(&mut e, Rating::LIGHT.fuel, DAY, 1.0, 12.0);
    e
}

/// Given its maker's flow, pressure ratio, fuel and speeds, it makes the 236 kW they rate it at to 4 %, at full speed, with the gas between its turbines at the 750 °C they print to
/// 3 %. Neither goes into it. Less fuel makes worse use of it: 0.6 of it gives under half the power.
#[test]
fn it_gives_what_it_is_rated_at() {
    let mut e = full();
    let power = burning(&mut e, Rating::LIGHT.fuel, DAY, 1.0, 1.0);
    assert!((power / 236.0e3 - 1.0).abs() < 0.04 && (e.spins() - 1.0).abs() < 0.01, "{power}");
    assert!((e.does().gas[1] / 1_023.0 - 1.0).abs() < 0.03 && e.surges() == 0 && e.blades().1 <= 0.0);
    let less = burning(&mut e, 0.6 * Rating::LIGHT.fuel, DAY, 1.0, 15.0);
    assert!((0.25..0.5).contains(&(less / power)), "{less}");
}

/// Its power turbine is on a shaft of its own: held still it pulls twice as hard as at full speed.
#[test]
fn its_free_turbine_pulls_hardest_held() {
    let (mut held, mut runs) = (full(), full());
    burning(&mut held, Rating::LIGHT.fuel, DAY, 0.0, 4.0);
    burning(&mut runs, Rating::LIGHT.fuel, DAY, 1.0, 4.0);
    let ratio = held.does().torque / runs.does().torque;
    assert!((1.7..2.6).contains(&ratio) && (held.spins() - runs.spins()).abs() < 0.03, "{ratio}");
}

/// At 2,000 m on a hot day, 313 K, as hot inside as at full power at sea level, it has six tenths of its power left.
#[test]
fn hot_and_high_it_has_little_left() {
    let mut e = full();
    let hot = e.does().gas[0];
    let mut fuel = 0.7 * Rating::LIGHT.fuel;
    let mut power = 0.0;
    for _ in 0..6 {
        power = burning(&mut e, fuel, (79_500.0, 313.15), 1.0, 6.0);
        fuel *= 1.0 + 1.2 * (hot - e.does().gas[0]) / hot;
    }
    assert!((e.does().gas[0] / hot - 1.0).abs() < 0.01 && (0.5..0.68).contains(&(power / 236.0e3)), "{power}");
}

/// From idle to full its control takes some seconds, for its fuel follows the pressure. One set to give more than its compressor stands surges it again and again and
/// it hangs, burning its blades away; so does a sound one on a compressor that has swallowed a bird.
#[test]
fn fuel_ahead_of_its_speed_surges_it() {
    let slam = |most: f64, bent: f64| {
        let mut c = FuelControl::new();
        let (mut e, _) = started(&mut c, 5.0, 0.12, 40.0);
        assert!(e.surges() == 0);
        governed(&mut e, &mut c, 1.02, 6.0);
        c.most = most;
        e.swallow(bent);
        let mut t = 0.0;
        while t < 10.0 && e.spins() < 0.95 {
            governed(&mut e, &mut c, 0.9, 0.1);
            t += 0.1;
        }
        println!("{most} {bent}: {t:.1} s, {}", say(&e));
        (e, t)
    };
    let (sound, t) = slam(1.25, 0.0);
    assert!(sound.surges() == 0 && (1.0..5.0).contains(&t) && sound.blades().1 <= 0.0);
    let (rich, _) = slam(2.0, 0.0);
    assert!(rich.surges() > 20 && rich.spins() < 0.7 && rich.blades().1 > 0.1);
    let (struck, _) = slam(1.25, 0.5);
    assert!(struck.surges() > 20 && struck.spins() < 0.9);
}

/// A lever pulled back too fast on a control that lets the fuel fall to nothing puts the flame out, and it runs down; one that keeps a third for the pressure keeps it lit at idle. Out, it lights
/// again by its igniter while it still turns fast enough.
#[test]
fn too_little_fuel_puts_it_out() {
    let chop = |least: f64| {
        let (mut e, mut c) = (full(), FuelControl::new());
        c.least = least;
        governed(&mut e, &mut c, 1.05, 2.0);
        println!("{least}: {}", say(&e));
        (e, c)
    };
    assert!(chop(0.35).0.lit());
    let (mut out, mut c) = chop(0.05);
    assert!(!out.lit() && out.spins() < 0.6);
    for _ in 0..240 * 15 {
        let fuel = c.meter(&out, false, 1.02, DT);
        out.step(&Feeds { igniter: true, ..feeds(&out, fuel) }, DT);
    }
    println!("{}", say(&out));
    assert!(out.lit() && out.spins() > 0.6);
}

/// It starts in some ten seconds, and in thirty on a flat battery. On a battery flatter still it does not reach the speed its fuel is opened at; opened early all the same, with too much of it, it surges, hangs and
/// burns its first blades away.
#[test]
fn a_weak_start_burns_it() {
    let (good, quick) = started(&mut FuelControl::new(), 5.0, 0.12, 60.0);
    assert!(good.lit() && (5.0..15.0).contains(&quick) && good.blades().1 <= 0.0);
    let (_, slow) = started(&mut FuelControl::new(), 2.5, 0.12, 60.0);
    assert!((1.8..4.0).contains(&(slow / quick)), "{slow}");
    let (dead, _) = started(&mut FuelControl::new(), 1.5, 0.12, 40.0);
    assert!(!dead.lit());
    // Too much fuel on a flat battery: it burns and turns no faster.
    let mut rich = FuelControl::new();
    rich.most = 2.2;
    let (hung, _) = started(&mut rich, 1.8, 0.05, 30.0);
    assert!(hung.lit() && hung.spins() < 0.4 && hung.blades().1 > 0.5, "{:?}", hung.blades());
}
