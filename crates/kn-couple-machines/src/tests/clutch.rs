//! DT-01 and the chatter case (`machines-drivetrain.md` §2.1, §6.2): clutches engaging at 240 Hz lock up exactly,
//! slip at exactly their cap, and never chatter.

use kn_drivetrain::clutch::{Clutch, ClutchSpec, Stribeck, WetClutch, WetSpec};
use kn_drivetrain::shaft::{Torsion, TorsionSpec};
use kn_drivetrain::{Handle, Shaft};
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, PascalSeconds, SquareMeters};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Newtons, Pascals, Radians};

use super::rig::Rig;

/// A single dry disc: two faces, 240 and 150 mm diameter facings, a flat `μ` (DT-01 states one capacity).
fn disc(friction: Stribeck, runaway: f64) -> ClutchSpec {
    ClutchSpec {
        faces: 2.0,
        outer: Meters::new(0.12),
        inner: Meters::new(0.075),
        friction,
        runaway: KilogramMetersSquared::new(runaway),
    }
}

/// DT-01's two inertias, the flywheel at 1,000 rpm.
const J1: f64 = 0.25;
const J2: f64 = 0.50;
const W0: f64 = 1000.0 * core::f64::consts::TAU / 60.0;
const CAP: f64 = 300.0;

/// Runs DT-01 with a clutch already made on `rig` (its row's slip `ω₁ − ω₂`): the final speed, the slip energy, the
/// lock-up time and the largest slip after lock-up.
fn engage(rig: &mut Rig, (a, b): (Shaft, Shaft), heat: impl Fn(&Rig) -> f64) -> (f64, f64, f64, f64) {
    let h = rig.h();
    let mut lock = None;
    let mut after = 0.0_f64;
    for k in 1..=240 {
        rig.step();
        let slip = rig.rate(a) - rig.rate(b);
        if lock.is_some() {
            after = after.max(slip.abs());
        } else if slip.abs() <= 1e-9 {
            lock = Some(f64::from(k) * h);
        }
    }
    (rig.rate(b), heat(rig), lock.unwrap_or(f64::NAN), after)
}

/// DT-01 (dry): a 0.25 kg·m² flywheel at 1,000 rpm engaging a 0.50 kg·m² load at rest through 300 N·m ends at
/// `J₁ ω₀ / (J₁ + J₂)` = 34.9066 rad/s, turns `½ J_eq ω₀²` = 913.85 J to heat, locks at `ω₀ / (T (1/J₁ + 1/J₂))` =
/// 58.18 ms (within a step) and never slips again: `|Δω|` under 1e-12 after lock-up (Shigley §16.5; momentum and
/// energy). Gate 0.1 %.
#[test]
fn dt_01_a_dry_clutch_locks_up_exactly() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(J1, W0), rig.shaft(J2, 0.0));
    let mut c = Clutch::new(&mut rig.line, a, Some(b), disc(Stribeck::flat(0.35), 0.0));
    c.set_clamp(c.clamp_for(NewtonMeters::new(CAP)));
    let c: Handle<Clutch> = rig.line.add(c);
    let (end, heat, lock, after) = engage(&mut rig, (a, b), |r| r.line.get(c).map_or(0.0, |c| c.slip_energy().value()));
    eprintln!("dry: final {end}, heat {heat}, lock {lock}, after {after:e}");
    check(end, heat, lock, after, rig.h());
    assert_eq!(rig.line.get(c).unwrap().flips(), 1, "stuck once and stayed stuck");
}

/// DT-01 (wet): the same through a wet pack, its piston's pressure for 300 N·m; the oil's drag acts only while it is
/// open, so the result is the dry one's.
#[test]
fn dt_01_a_wet_clutch_locks_up_exactly() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(J1, W0), rig.shaft(J2, 0.0));
    let spec = WetSpec {
        plates: ClutchSpec { faces: 8.0, ..disc(Stribeck::flat(0.12), 0.0) },
        piston: SquareMeters::new(0.01),
        spring: Newtons::new(800.0),
        oil: PascalSeconds::new(0.03),
        gap: Meters::new(1e-4),
    };
    let mut c = WetClutch::new(&mut rig.line, a, Some(b), spec);
    let p = c.pressure_for(NewtonMeters::new(CAP));
    c.set_pressure(p);
    let c = rig.line.add(c);
    let (end, heat, lock, after) = engage(&mut rig, (a, b), |r| r.line.get(c).map_or(0.0, |c| c.heat_made().value()));
    check(end, heat, lock, after, rig.h());
    assert!(p.value() > Pascals::from_bar(1.0).value(), "a pack's pressure: {} Pa", p.value());
}

/// DT-01's gates.
fn check(end: f64, heat: f64, lock: f64, after: f64, h: f64) {
    let want = J1 * W0 / (J1 + J2);
    let energy = 0.5 * (J1 * J2 / (J1 + J2)) * W0 * W0;
    let t_lock = W0 / (CAP * (1.0 / J1 + 1.0 / J2));
    assert!((end / want - 1.0).abs() < 1e-3, "final {end} against {want}");
    assert!((heat / energy - 1.0).abs() < 1e-3, "slip energy {heat} against {energy}");
    assert!(lock >= t_lock && lock < t_lock + h, "locked at {lock} s against {t_lock}");
    assert!(after < 1e-12, "slipped {after} rad/s after lock-up");
}

/// A falling Stribeck curve (organic, 0.45 stuck, 0.35 sliding, `ω_s` 2 rad/s) on DT-01's pair: momentum still ends
/// exact, the slip energy is still the pair's lost kinetic energy (to 1e-9), and it locks once and stays locked.
#[test]
fn a_clutch_on_a_falling_curve_locks_once_and_keeps_the_books() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(J1, W0), rig.shaft(J2, 0.0));
    let mut c = Clutch::new(&mut rig.line, a, Some(b), disc(Stribeck::organic(0.45, 0.35), J1));
    c.set_clamp(c.clamp_for(NewtonMeters::new(CAP)));
    let c = rig.line.add(c);
    let (end, heat, _, after) = engage(&mut rig, (a, b), |r| r.line.get(c).map_or(0.0, |c| c.slip_energy().value()));
    let want = J1 * W0 / (J1 + J2);
    let lost = 0.5 * J1 * W0 * W0 - 0.5 * (J1 + J2) * end * end;
    assert!((end / want - 1.0).abs() < 1e-9, "final {end} against {want}");
    assert!((heat / lost - 1.0).abs() < 1e-9, "slip energy {heat} against {lost}");
    assert!(after < 1e-12, "slipped {after} after lock-up");
    assert_eq!(rig.line.get(c).unwrap().flips(), 1);
}

/// A pickup's launch (the chatter case): an engine of 0.25 kg·m² on a droop governor's line, a dry clutch on a
/// falling curve released over 1 s to 500 N·m, first gear and the axle (14.8:1), a 10 kN·m/rad half-shaft with
/// 0.01 rad of lash, and the vehicle's 318 kg·m² at the wheel.
struct Launch {
    rig: Rig,
    engine: Shaft,
    input: Shaft,
    wheel: Shaft,
    clutch: Option<Handle<Clutch>>,
}

/// Builds the launch; `rowed` puts the clutch as a bounded row, otherwise it is left for an explicit torque.
fn launch(rowed: bool) -> Launch {
    // A droop governor's line, 400 N·m at 120 rad/s falling to none at 200 rad/s (1,900 rpm).
    launch_at(1.0 / 240.0, (1000.0, 5.0), rowed)
}

/// [`launch`] stepping `step` seconds, its engine giving `torque` less `droop` of its speed.
fn launch_at(step: f64, (torque, droop): (f64, f64), rowed: bool) -> Launch {
    let mut rig = Rig::at(step);
    let engine = rig.shaft(0.25, 120.0);
    let input = rig.shaft(0.03, 0.0);
    let axle = rig.shaft(0.1, 0.0);
    let wheel = rig.shaft(318.0, 0.0);
    rig.line.apply(engine, torque, droop);
    rig.line.apply(wheel, 0.0, 5.0);
    rig.line.couple(&[(input, 1.0), (axle, -14.8)]);
    let half_shaft = TorsionSpec {
        stiffness: Some(NewtonMetersPerRadian::new(10_000.0)),
        damping: NewtonMeterSecondsPerRadian::new(20.0),
        lash: Radians::new(0.01),
    };
    let shaft = Torsion::new(&mut rig.line, (axle, 1.0), (wheel, -1.0), half_shaft);
    rig.line.add(shaft);
    let clutch = rowed.then(|| {
        let c = Clutch::new(&mut rig.line, engine, Some(input), disc(Stribeck::organic(0.45, 0.35), 0.03));
        rig.line.add(c)
    });
    Launch { rig, engine, input, wheel, clutch }
}

/// The pedal's capacity at time `t`: released over 1 s to 500 N·m.
fn pedal(t: f64) -> f64 {
    500.0 * t.clamp(0.0, 1.0)
}

/// No chatter at 240 Hz: through the launch, once the clutch first locks it never slips again (one stick/slip flip
/// in 3 s), its slip stays at the block solve's rounding (1e-9 of the shafts' speeds), no shaft splits the world's step, and the wheel is moving.
#[test]
fn no_clutch_chatter_at_240_hz() {
    let mut l = launch(true);
    let h = l.rig.h();
    let c = l.clutch.unwrap();
    let (mut locked, mut after, mut split) = (None, 0.0_f64, 0);
    for k in 1..=720 {
        let t = f64::from(k) * h;
        let clutch = l.rig.line.get_mut(c).unwrap();
        let clamp = clutch.clamp_for(NewtonMeters::new(pedal(t)));
        clutch.set_clamp(clamp);
        l.rig.step();
        split = split.max(l.rig.substeps());
        let slip = l.rig.rate(l.engine) - l.rig.rate(l.input);
        match locked {
            Some(_) => after = after.max(slip.abs()),
            None if l.rig.line.get(c).unwrap().sticking() => locked = Some(t),
            None => {}
        }
    }
    let clutch = l.rig.line.get(c).unwrap();
    let locked = locked.expect("the clutch should lock up");
    eprintln!("locked at {locked:.3} s, wheel {:.3} rad/s, slip after {after:e}", l.rig.rate(l.wheel));
    assert_eq!(clutch.flips(), 1, "stick/slip flips after lock-up");
    // The block solve's rounding at these speeds (`kn-drivetrain`, `clutch/plate.rs`, `stuck`).
    assert!(after < 1e-9 * (1.0 + 2.0 * l.rig.rate(l.engine)), "slip after lock-up {after} rad/s");
    assert!(locked > 0.2 && locked < 2.0, "locked at {locked} s");
    assert_eq!(split, 1, "a driveline shaft split the step");
    assert!(l.rig.rate(l.wheel) > 1.0, "the wheel turns: {}", l.rig.rate(l.wheel));
}

/// The bench sees chatter: the same launch with the clutch as an explicit torque `−τ_cap sign(Δω)` (what the rows
/// replace) flips its slip's sign over and over after the speeds meet.
#[test]
fn an_explicit_clutch_chatters_on_the_same_launch() {
    let mut l = launch(false);
    let h = l.rig.h();
    let mut flips = 0;
    let mut last = 0.0_f64;
    for k in 1..=720 {
        let slip = l.rig.rate(l.engine) - l.rig.rate(l.input);
        let t = pedal(f64::from(k) * h) * 0.45 * slip.signum();
        l.rig.line.apply(l.engine, 1000.0 - t, 5.0);
        l.rig.line.apply(l.input, t, 0.0);
        l.rig.step();
        let now = l.rig.rate(l.engine) - l.rig.rate(l.input);
        if now * last < 0.0 {
            flips += 1;
        }
        last = now;
    }
    assert!(flips > 50, "explicit friction flipped its slip only {flips} times");
}

/// Runs the pedal launch at `rate` steps a second: when the clutch locks, its stick/slip flips, and when the half-shaft's
/// two ends pass each other's speed after that, s.
fn shuffled(rate: u32) -> (f64, u64, Vec<f64>) {
    let h = 1.0 / f64::from(rate);
    let mut l = launch_at(h, (250.0, 0.2), true);
    let c = l.clutch.unwrap();
    let (mut locked, mut met, mut last) = (None, Vec::new(), 0.0_f64);
    for k in 1..=3 * rate {
        let t = f64::from(k) * h;
        let clutch = l.rig.line.get_mut(c).unwrap();
        let clamp = clutch.clamp_for(NewtonMeters::new(pedal(t)));
        clutch.set_clamp(clamp);
        l.rig.step();
        let winding = l.rig.rate(l.input) / 14.8 - l.rig.rate(l.wheel);
        if locked.is_none() && l.rig.line.get(c).unwrap().sticking() {
            locked = Some(t);
        } else if locked.is_some_and(|at| t > at + 2.0 * h) && winding * last < 0.0 {
            met.push(t - h * winding / (winding - last));
        }
        last = winding;
    }
    (locked.unwrap(), l.rig.line.get(c).unwrap().flips(), met)
}

/// DT-11: the 1 s pedal launch in first gear on an engine at a steady throttle, its half-shaft compliant and lashed. At 240 Hz the clutch locks within
/// 5 ms of the same model at 2.4 kHz, neither flips again after, and the vehicle then shuffles on its half-shaft at the
/// same frequency, from the half-swings between the shaft's ends passing each other's speed, within 5 %.
#[test]
fn dt_11_a_launch_shuffles_as_its_fine_reference() {
    let (coarse, fine) = (shuffled(240), shuffled(2_400));
    let frequency = |met: &[f64]| {
        let n = met.len().min(4);
        f64::from(u32::try_from(n - 1).unwrap()) / (2.0 * (met[n - 1] - met[0]))
    };
    let (a, b) = (frequency(&coarse.2), frequency(&fine.2));
    println!("locked at {:.4} s, reference {:.4}; shuffles at {a:.3} Hz, reference {b:.3}", coarse.0, fine.0);
    println!("{:.3?} against {:.3?}", coarse.2, fine.2);
    assert_eq!((coarse.1, fine.1), (1, 1), "flips after lock-up");
    assert!((coarse.0 - fine.0).abs() < 5e-3, "locked at {} s against {}", coarse.0, fine.0);
    assert!((a / b - 1.0).abs() < 0.05, "{a} Hz against {b}");
}

/// A clutch creeping a vehicle up a grade at `rate` steps a second: an engine held near 1.5 rad/s of slip over the input
/// its half-shaft (4 kN·m/rad) and first gear (14.8:1) hold still, the plates clamped to carry the grade on a falling
/// friction curve. The half-shaft's twist, rad, each step of its last 4 s of 6.
fn creeping(rate: u32) -> Vec<f64> {
    let h = 1.0 / f64::from(rate);
    let mut rig = Rig::at(h);
    let (engine, input) = (rig.shaft(1e4, 1.5), rig.shaft(0.03, 0.0));
    let (axle, wheel) = (rig.shaft(0.1, 0.0), rig.shaft(1e6, 0.0));
    rig.line.couple(&[(input, 1.0), (axle, -14.8)]);
    let spec = TorsionSpec {
        stiffness: Some(NewtonMetersPerRadian::new(4_000.0)),
        damping: NewtonMeterSecondsPerRadian::new(4.0),
        lash: Radians::new(0.0),
    };
    let shaft = Torsion::new(&mut rig.line, (axle, 1.0), (wheel, -1.0), spec);
    let shaft = rig.line.add(shaft);
    let mut c = Clutch::new(&mut rig.line, engine, Some(input), disc(Stribeck::organic(0.45, 0.35), 0.03));
    c.set_clamp(c.clamp_for(NewtonMeters::new(120.0)));
    rig.line.add(c);
    let mut twist = Vec::new();
    for k in 0..6 * rate {
        rig.step();
        if k >= 2 * rate {
            twist.push(rig.line.get(shaft).unwrap().twist().value());
        }
    }
    twist
}

/// DT-10: that creeping clutch judders, its friction falling as it slips faster. Its stick-slip frequency, from the
/// twist's crossings of its mean, is that of the same model at 24 kHz within 10 %; the amplitude at 240 Hz is reported.
#[test]
fn dt_10_a_creeping_clutch_judders_at_its_fine_references_frequency() {
    let judder = |rate: u32| {
        let twist = creeping(rate);
        let mean = twist.iter().sum::<f64>() / f64::from(u32::try_from(twist.len()).unwrap());
        let (low, high) = twist.iter().fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(*x), h.max(*x)));
        let up: Vec<_> = (1..twist.len()).filter(|&k| twist[k - 1] < mean && twist[k] >= mean).collect();
        let turns = f64::from(u32::try_from(up.len() - 1).unwrap());
        let span = f64::from(u32::try_from(up[up.len() - 1] - up[0]).unwrap()) / f64::from(rate);
        (turns / span, 1e3 * (high - low))
    };
    let (coarse, fine) = (judder(240), judder(24_000));
    println!("judders at {:.3} Hz, {:.1} mrad; reference {:.3} Hz, {:.1} mrad", coarse.0, coarse.1, fine.0, fine.1);
    assert!((coarse.0 / fine.0 - 1.0).abs() < 0.10, "{} Hz against {}", coarse.0, fine.0);
}

/// DT-08: a driveline's shafts at a pickup's 130 km/h in top gear (2,700 rpm at the engine, its propeller shaft and
/// half-shafts with it) and a genset's crank at 1,500 rpm, each stepped with the world's own substeps: no shaft splits
/// the step.
#[test]
fn dt_08_no_shaft_splits_the_step() {
    let mut rig = Rig::new();
    let engine = 2_700.0 * core::f64::consts::PI / 30.0;
    let wheel = 130.0 / 3.6 / 0.37;
    let shafts = [(0.25, engine), (0.03, engine), (0.05, 3.73 * wheel), (1.5, wheel), (1.5, wheel), (12.0, 157.08)];
    for (inertia, rate) in shafts {
        rig.shaft(inertia, rate);
    }
    let mut still = Rig::new();
    still.shaft(1.0, 0.0);
    for _ in 0..24 {
        rig.step();
        still.step();
        assert_eq!(rig.substeps(), still.substeps(), "a shaft split the step");
    }
}
