//! DT-04 (`machines-drivetrain.md` §4.3, §4.4, §6.2): a heavy truck's compound 16-speed with its neutral interlock and
//! low-air lockout, and a tractor's 18F/6R full powershift stepping a group under load while it keeps at least 70 % of
//! its drawbar pull and the engine never stalls. The boxes' ratios, inertias and the tractor's load are **estimates**
//! of their classes (`docs/decisions.md` §211); the design gives their structure, not a make's numbers.

use kn_drivetrain::Shaft;
use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::gearbox::{CompoundBox, CompoundSpec, Powershift, PowershiftSpec};
use kn_units::{
    KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals, RadiansPerSecond, Seconds,
    SquareMeters,
};

use super::rig::Rig;

/// The lockout, 5.5 bar.
const LOCKOUT: f64 = 5.5e5;

fn compound() -> CompoundSpec {
    CompoundSpec {
        split: [1.2, 1.0],
        main: vec![3.38, 2.25, 1.5, 1.0],
        range: [1.0, 4.0],
        dog: RadiansPerSecond::new(3.0),
        lockout: Pascals::new(LOCKOUT),
    }
}

/// A truck's input (0.3 kg·m²) at `input` rad/s and its output (50 kg·m², the truck at the box) at 10 rad/s, with
/// a compound box between them and full air.
fn truck(input: f64) -> (Rig, Shaft, Shaft, kn_drivetrain::Handle<CompoundBox>) {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(0.3, input), rig.shaft(50.0, 10.0));
    let mut bx = CompoundBox::new(&mut rig.line, a, b, compound());
    bx.set_air(Pascals::new(8e5));
    let bx = rig.line.add(bx);
    (rig, a, b, bx)
}

/// Sixteen speeds, each the product of its three sections' ratios, all different; a dog synchronised within its
/// window goes in and the box then holds its ratio exactly; one 20 rad/s off clashes and stays out.
#[test]
fn dt_04_a_compound_box_has_sixteen_speeds_and_its_dogs_need_synchronising() {
    let spec = compound();
    let mut ratios = Vec::new();
    for s in 0..2 {
        for m in 0..4 {
            for r in 0..2 {
                ratios.push(spec.ratio(s, m, r).unwrap());
            }
        }
    }
    ratios.sort_by(f64::total_cmp);
    ratios.dedup_by(|a, b| (*a / *b - 1.0).abs() < 1e-9);
    assert_eq!((ratios.len(), spec.speeds()), (16, 16));
    // Second main gear, splitter 0, range 0: 2.7:1, the input within 2 rad/s of 27 rad/s.
    let (mut rig, a, b, bx) = truck(29.0);
    rig.line.get_mut(bx).unwrap().select(Some(1));
    rig.line.apply(a, 300.0, 0.0);
    for _ in 0..240 {
        rig.step();
    }
    let ratio = rig.rate(a) / rig.rate(b);
    eprintln!("in gear at {ratio} (2.7), clashes {}", rig.line.get(bx).unwrap().clashes());
    assert!((ratio / 2.7 - 1.0).abs() < 1e-9 && rig.line.get(bx).unwrap().main() == Some(1));
    let (mut rig, _, _, bx) = truck(47.0);
    rig.line.get_mut(bx).unwrap().select(Some(1));
    for _ in 0..24 {
        rig.step();
    }
    let x = rig.line.get(bx).unwrap();
    assert!(x.main().is_none() && x.clashes() == 24, "a dog 20 rad/s off stays out");
}

/// The range preselected while a main gear is in stays put (the neutral interlock) and goes over in neutral; with the
/// air at 5.0 bar, below the 5.5 bar lockout, neither the splitter nor the range moves even in neutral, and both go
/// over when the air comes back.
#[test]
fn dt_04_the_range_waits_for_neutral_and_low_air_locks_the_sections() {
    let (mut rig, _, _, bx) = truck(27.0);
    rig.line.get_mut(bx).unwrap().select(Some(1));
    rig.step();
    rig.line.get_mut(bx).unwrap().preselect_range(1);
    for _ in 0..10 {
        rig.step();
    }
    assert_eq!(rig.line.get(bx).unwrap().sections(), [0, 0], "the range moved with a gear in");
    rig.line.get_mut(bx).unwrap().select(None);
    rig.step();
    assert_eq!(rig.line.get(bx).unwrap().sections(), [0, 1], "the range goes over in neutral");
    let x = rig.line.get_mut(bx).unwrap();
    x.set_air(Pascals::new(5.0e5));
    x.preselect_split(1);
    x.preselect_range(0);
    for _ in 0..10 {
        rig.step();
    }
    assert_eq!(rig.line.get(bx).unwrap().sections(), [0, 1], "low air locks both sections");
    rig.line.get_mut(bx).unwrap().set_air(Pascals::new(6.0e5));
    rig.step();
    assert_eq!(rig.line.get(bx).unwrap().sections(), [1, 0], "both go over with the air back");
}

/// The engine's rated speed and full-load torque, and its no-load speed on the droop line (as DT-07's).
const RATED: f64 = 2000.0 * core::f64::consts::PI / 30.0;
const NO_LOAD: f64 = 1.08 * RATED;
const TMAX: f64 = 600.0;

fn powershift(release: f64) -> PowershiftSpec {
    PowershiftSpec {
        shuttle: [1.0, -1.1],
        group: vec![2.0, 1.74, 1.51, 1.31, 1.14, 1.0],
        range: vec![4.0, 2.4, 1.44],
        pack: WetSpec {
            plates: ClutchSpec {
                faces: 10.0,
                outer: Meters::new(0.1),
                inner: Meters::new(0.075),
                friction: Stribeck::flat(0.12),
                runaway: KilogramMetersSquared::new(0.0),
            },
            piston: SquareMeters::new(0.012),
            spring: Newtons::new(600.0),
            oil: PascalSeconds::new(0.01),
            gap: Meters::new(5e-4),
        },
        capacity: NewtonMeters::new(1500.0),
        torque_phase: Seconds::new(0.15),
        inertia_phase: Seconds::new(0.15),
        margin: 1.3,
        release,
        // Its hand sums are of the packs alone.
        mesh: 1.0,
        engage: Seconds::new(0.0),
    }
}

/// What a step under load showed.
struct Pull {
    /// The output torque over the 0.1 s before the shift, mean.
    before: f64,
    /// Its least from the shift's start to 0.2 s after the lock.
    least: f64,
    /// The engine's least speed.
    engine: f64,
    /// The steps the shift took.
    steps: u32,
    /// The ratio after.
    ratio: f64,
}

/// A tractor ploughing in group 3, range 2 (3.62:1): 13 kg·m² at the box's output under a drawbar load of 1,740 N·m
/// there, the engine at about 480 N·m on its droop line; at 1 s the box steps up to group 4 under load.
fn plough(release: f64) -> Pull {
    let mut rig = Rig::new();
    let spec = powershift(release);
    let ratio = spec.group[2] * spec.range[1];
    let load = 480.0 * ratio;
    let d = TMAX / (NO_LOAD - RATED);
    let we = NO_LOAD - 480.0 / d;
    let engine = rig.shaft(3.0, we);
    let input = rig.shaft(0.1, we);
    let middle = rig.shaft(0.1, we / spec.group[2]);
    let output = rig.shaft(13.0, we / ratio);
    let mut bx = Powershift::new(&mut rig.line, [engine, input, middle, output], spec);
    bx.shift_group(2);
    bx.set_range(1);
    let bx = rig.line.add(bx);
    rig.line.apply(output, -load, 0.0);
    let mut out = Pull { before: 0.0, least: f64::INFINITY, engine: f64::INFINITY, steps: 0, ratio: 0.0 };
    let (start, mut after) = (240_u32, None);
    for n in 0..960_u32 {
        let w = rig.rate(engine);
        let te = if w >= RATED { d * (NO_LOAD - w) } else { TMAX };
        if w >= RATED {
            rig.line.apply(engine, d * NO_LOAD, d);
        } else {
            rig.line.apply(engine, TMAX, 0.0);
        }
        let x = rig.line.get_mut(bx).unwrap();
        x.set_input_torque(NewtonMeters::new(te));
        if n == start {
            x.shift_group(3);
        }
        rig.step();
        let x = rig.line.get(bx).unwrap();
        let pull = x.output_torque().value();
        if (start - 24..start).contains(&n) {
            out.before += pull / 24.0;
        }
        if n >= start {
            out.engine = out.engine.min(rig.rate(engine));
            if after.is_none_or(|a| n < a + 48) {
                out.least = out.least.min(pull);
            }
            if after.is_none() && !x.shifting() {
                after = Some(n);
                out.steps = n - start;
            }
        }
    }
    out.ratio = rig.rate(engine) / rig.rate(output);
    out
}

/// Stepping group 3 to 4 under load, the drawbar pull never falls below 70 % of what it was (Renius ch. 6) and the
/// engine, pulled down to the new ratio's speed (13 % lower at the same ground speed), stays above 80 % of rated: no
/// stall; the box ends in group 4 at its ratio. Let go too early (at half the
/// input torque), the same step opens a torque hole below 70 %.
#[test]
fn dt_04_an_18f_6r_powershift_steps_under_load_keeping_its_pull() {
    let spec = powershift(1.0);
    let mut forward = Vec::new();
    for g in &spec.group {
        for r in &spec.range {
            forward.push(g * r);
        }
    }
    forward.sort_by(f64::total_cmp);
    forward.dedup_by(|a, b| (*a / *b - 1.0).abs() < 1e-9);
    assert_eq!(forward.len(), 18, "18 forward speeds");
    let right = plough(1.0);
    let early = plough(0.5);
    eprintln!(
        "right: pull before {:.1}, least {:.1} ({:.3}); engine least {:.2} ({:.3} of rated); {} steps; ratio {:.6}",
        right.before,
        right.least,
        right.least / right.before,
        right.engine,
        right.engine / RATED,
        right.steps,
        right.ratio
    );
    eprintln!("early: least {:.1} ({:.3})", early.least, early.least / early.before);
    assert!(right.least >= 0.7 * right.before, "the pull fell to {}", right.least / right.before);
    assert!(right.engine > 0.8 * RATED, "the engine sagged to {}", right.engine);
    assert!((right.ratio / (1.31 * 2.4) - 1.0).abs() < 1e-6, "group 4, range 2: {}", right.ratio);
    assert!(early.least < 0.7 * early.before, "letting go early should open a torque hole");
}

/// Reverse runs in the first range only: six reverse speeds.
#[test]
fn dt_04_reverse_holds_the_first_range() {
    let mut rig = Rig::new();
    let s: Vec<_> = (0..4).map(|_| rig.shaft(0.1, 0.0)).collect();
    let mut bx = Powershift::new(&mut rig.line, [s[0], s[1], s[2], s[3]], powershift(1.0));
    bx.set_reverse(true);
    let mut reverse = Vec::new();
    for g in 0..6 {
        bx.shift_group(g);
        for r in 0..3 {
            bx.set_range(r);
            reverse.push(bx.ratio());
        }
    }
    reverse.sort_by(f64::total_cmp);
    reverse.dedup_by(|a, b| (*a / *b - 1.0).abs() < 1e-9);
    assert_eq!(reverse.len(), 6);
    assert!(reverse.iter().all(|&r| r < 0.0));
}
