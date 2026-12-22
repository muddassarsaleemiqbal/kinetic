//! A synchromesh box and a dual-clutch transmission (`machines-drivetrain.md` §4.1; issue #115).

use kn_drivetrain::Handle;
use kn_drivetrain::clutch::{ClutchSpec, Stribeck};
use kn_drivetrain::gearbox::{BoxStrength, Dct, DctSpec, GearTeeth, Synchro, SynchroBox, SynchroSpec, Tooth};
use kn_units::{
    Joules, KilogramMetersSquared, Meters, NewtonMetersPerRadian, Newtons, Radians, RadiansPerSecond, Seconds,
};

use super::rig::Rig;

fn synchro(gears: Vec<f64>) -> SynchroSpec {
    SynchroSpec {
        gears,
        mu: 0.1,
        radius: Meters::new(0.035),
        angle: Radians::new(6.5_f64.to_radians()),
        index: RadiansPerSecond::new(2.0),
    }
}

/// A downshift into a 2:1 gear: the input (disc and shaft, 0.05 kg·m²) at 50 rad/s against an output (the vehicle,
/// 50 kg·m²) at 50 rad/s, so 50 rad/s to gain. With 1 kN on the fork the cone gives `F μ r / sin α` = 30.9 N·m; the
/// slip closes at `τ (1/J_in + i²/J_out)` = 621 rad/s², reaching the 2 rad/s index after 77 ms, when the dog goes
/// home: the box sees it at the next step's start, so within two steps after. The cone's heat is `τ (Δ₀² − Δ_i²) / (2 rate)`, the energy the two shafts lost, within 1 %.
#[test]
fn a_synchroniser_brings_the_input_up_to_its_gear_before_the_dog_goes_in() {
    let mut rig = Rig::new();
    let input = rig.shaft(0.05, 50.0);
    let output = rig.shaft(50.0, 50.0);
    let spec = synchro(vec![3.5, 2.0, 1.3, 1.0]);
    let cap = spec.capacity(Newtons::new(1000.0)).value();
    assert!((cap - 30.92).abs() < 0.01, "cone capacity {cap}");
    let sb = SynchroBox::new(&mut rig.line, input, output, spec);
    let b: Handle<SynchroBox> = rig.line.add(sb);
    rig.line.get_mut(b).unwrap().select(Some(1), Newtons::new(1000.0));
    let energy = |rig: &Rig| 0.5 * 0.05 * rig.rate(input).powi(2) + 0.5 * 50.0 * rig.rate(output).powi(2);
    let before = energy(&rig);
    let mut steps = 0_u32;
    while rig.line.get(b).unwrap().state() != Synchro::Engaged(1) {
        assert_eq!(rig.line.get(b).unwrap().state(), Synchro::Syncing(1), "balked");
        rig.step();
        steps += 1;
        assert!(steps < 240, "never synchronised");
    }
    let rate = cap * (1.0 / 0.05 + 4.0 / 50.0);
    let want = (50.0 - 2.0) / rate;
    let took = f64::from(steps) * rig.h();
    assert!(took >= want && took - want <= 2.0 * rig.h(), "synchronised in {took} s against {want} s");
    let heat = rig.line.get(b).unwrap().heat_made().value();
    let lost = before - energy(&rig);
    assert!((heat - lost).abs() < 0.01 * lost, "heat {heat} J against {lost} J lost");
    for _ in 0..24 {
        rig.step();
    }
    let (i, o) = (rig.rate(input), rig.rate(output));
    assert!((i - 2.0 * o).abs() < 1e-6 * i, "engaged: {i} against 2 × {o}");
}

fn dct(rig: &mut Rig) -> ([kn_drivetrain::Shaft; 4], Handle<Dct>) {
    let engine = rig.shaft(0.2, 300.0);
    let odd = rig.shaft(0.02, 0.0);
    let even = rig.shaft(0.02, 0.0);
    let output = rig.shaft(40.0, 0.0);
    let clutch = ClutchSpec {
        faces: 8.0,
        outer: Meters::new(0.1),
        inner: Meters::new(0.07),
        friction: Stribeck::flat(0.12),
        runaway: KilogramMetersSquared::new(0.0),
    };
    let spec = DctSpec {
        clutch,
        clamp: Newtons::new(6000.0),
        gears: vec![3.5, 2.1, 1.4, 1.0],
        synchro: synchro(Vec::new()),
        fork: Newtons::new(1500.0),
        ramp: Seconds::new(0.2),
    };
    let d = Dct::new(&mut rig.line, engine, [odd, even], output, spec);
    (([engine, odd, even, output]), rig.line.add(d))
}

/// A DCT launches in first, preselects second on the even shaft while first drives, and shifts over its 0.2 s ramp:
/// the engine's 300 N·m reaches the output all the way through (the output never stops gaining speed), and after the
/// shift the engine turns at second's ratio to the output.
#[test]
fn a_dct_shifts_with_no_gap_in_the_drive() {
    let mut rig = Rig::new();
    let ([engine, _, even, output], d) = dct(&mut rig);
    rig.line.apply(engine, 300.0, 0.0);
    rig.line.get_mut(d).unwrap().drive(true);
    for _ in 0..240 {
        rig.step();
    }
    let first = rig.rate(output);
    assert!((rig.rate(engine) - 3.5 * first).abs() < 1e-6 * rig.rate(engine), "first locked up");
    rig.line.get_mut(d).unwrap().preselect(1);
    for _ in 0..48 {
        rig.step();
    }
    let dct = rig.line.get(d).unwrap();
    assert_eq!(dct.boxes()[1].state(), Synchro::Engaged(0), "second preselected");
    assert!((rig.rate(even) - 2.1 * rig.rate(output)).abs() < 1e-6 * rig.rate(even), "even shaft at second's speed");
    rig.line.get_mut(d).unwrap().shift();
    let mut last = rig.rate(output);
    let mut steps = 0_u32;
    while rig.line.get(d).unwrap().shifting() || steps < 240 {
        rig.step();
        steps += 1;
        let now = rig.rate(output);
        assert!(now > last, "the drive dropped out at step {steps}: {now} after {last}");
        last = now;
    }
    let (e, o) = (rig.rate(engine), rig.rate(output));
    assert_eq!(rig.line.get(d).unwrap().gear(), 1);
    assert!((e - 2.1 * o).abs() < 1e-6 * e, "second: engine {e} against 2.1 × {o}");
    assert!(rig.line.get(d).unwrap().heat_made().value() > 0.0, "the shift's slip made no heat");
}

/// A launch between 80 and 250 rad/s: the clutch carries `0.12 · 6 kN · 8 · 85 mm` = 491 N·m clamped home, so the engine's 300
/// N·m settle where `((ω − 80) / 170)²` of it is 300, at 213 rad/s, and stay there until first's 3.5:1 catches it up; it
/// then drives locked. With the engine's torque taken away it falls to idle and is not dragged below.
#[test]
fn a_dct_moves_off_at_its_launch_speed() {
    let mut rig = Rig::new();
    let ([engine, _, _, output], d) = dct(&mut rig);
    rig.line.apply(engine, 300.0, 0.0);
    rig.line.get_mut(d).unwrap().move_off(RadiansPerSecond::new(80.0), RadiansPerSecond::new(250.0));
    for _ in 0..240 {
        rig.step();
    }
    let slipping = rig.rate(engine);
    assert!((slipping - 212.9).abs() < 2.0, "{slipping} rad/s");
    assert!(rig.line.get(d).unwrap().launching() && 3.5 * rig.rate(output) < 0.6 * slipping);
    for _ in 0..480 {
        rig.step();
    }
    assert!(!rig.line.get(d).unwrap().launching());
    assert!((rig.rate(engine) - 3.5 * rig.rate(output)).abs() < 1e-6 * rig.rate(engine), "locked up");

    let mut rig = Rig::new();
    let ([engine, ..], d) = dct(&mut rig);
    rig.line.get_mut(d).unwrap().move_off(RadiansPerSecond::new(80.0), RadiansPerSecond::new(250.0));
    for _ in 0..960 {
        rig.step();
    }
    let idle = rig.rate(engine);
    assert!((80.0..90.0).contains(&idle), "{idle} rad/s");
}

/// A truck box's teeth: a 14-tooth first-gear pinion behind a 1.8:1 constant-mesh pair, snapping at 1,972 N·m, so at
/// 1,096 N·m on the input; the direct fourth has none.
fn strength() -> BoxStrength {
    let tooth = |z: f64| Tooth::carburised(z, Meters::new(3.5e-3), Meters::new(0.030));
    let gear = |z| Some(GearTeeth { tooth: tooth(z), step: 1.8 });
    BoxStrength {
        gears: vec![gear(14.0), gear(20.0), gear(26.0), None],
        input: NewtonMetersPerRadian::new(6.0e4),
        output: NewtonMetersPerRadian::new(2.0e4),
        inertia: KilogramMetersSquared::new(0.06),
        ring: Joules::new(2e4),
    }
}

/// A lever forced into first with the output still at 60 rad/s, the input spinning down at 150 in the open clutch: the
/// sleeve meets its gear 252 rad/s apart and winds the line up to `Δω √(k J)`, `1/k = 1/6×10⁴ + 6.7²/2×10⁴`, 1,287 N·m, which
/// is over its teeth's strength, and first drives nothing after. The same shove with the output at a walk only spends a
/// share of them, and the ring, left to work, lets the sleeve through with no clash at all.
#[test]
fn a_gear_forced_in_at_speed_loses_its_teeth() {
    let shove = |out: f64, forced: bool| {
        let mut rig = Rig::new();
        let (input, output) = (rig.shaft(0.06, 150.0), rig.shaft(70.0, out));
        let made = SynchroBox::new(&mut rig.line, input, output, synchro(vec![6.7, 3.8, 2.3, 1.0]));
        let b = rig.line.add(made.with_strength(strength()));
        let sb = rig.line.get_mut(b).unwrap();
        if forced {
            sb.force(0)
        } else {
            sb.select(Some(0), Newtons::new(1000.0))
        }
        for _ in 0..240 {
            rig.step();
        }
        let sb = rig.line.get(b).unwrap();
        assert_eq!(sb.state(), Synchro::Engaged(0));
        let gap = rig.rate(input) - 6.7 * rig.rate(output);
        (sb.broken(0), sb.spent(0), sb.clash().value(), gap.abs())
    };
    let (broken, _, clash, gap) = shove(60.0, true);
    let k = 1.0 / (1.0 / 6.0e4 + 6.7 * 6.7 / 2.0e4);
    let want = (6.7 * 60.0 - 150.0) * f64::sqrt(k * 0.06);
    assert!((clash - want).abs() < 1e-6 * want, "{clash} N·m against {want} N·m");
    assert!(broken && gap > 200.0, "first's teeth are off, and the shafts turn on their own: {gap} rad/s apart");
    let (broken, spent, clash, gap) = shove(5.0, true);
    assert!(!broken && spent > 0.0 && spent < 0.01 && gap < 1e-6, "{spent} spent by {clash} N·m, {gap} rad/s apart");
    let (broken, spent, clash, gap) = shove(60.0, false);
    assert!(!broken && spent <= 0.0 && clash <= 0.0 && gap < 1e-6, "the ring worked: {spent}, {clash}, {gap}");
}

/// Its teeth hold 1,096 N·m on the input and no more: 1,000 N·m turns the held-back output, 1,200 N·m shears them. A
/// torque over their endurance spends them a turn at a time. A ring rubbed past its lining lets the sleeve clash.
#[test]
fn teeth_shear_under_too_much_torque_and_a_worn_ring_lets_the_sleeve_clash() {
    let pull = |torque: f64| {
        let mut rig = Rig::new();
        let (input, output) = (rig.shaft(0.06, 0.0), rig.shaft(1e6, 0.0));
        let made = SynchroBox::new(&mut rig.line, input, output, synchro(vec![6.7, 3.8, 2.3, 1.0]));
        let b = rig.line.add(made.with_strength(strength()));
        rig.line.get_mut(b).unwrap().select(Some(0), Newtons::new(1000.0));
        for _ in 0..60 {
            rig.line.apply(input, torque, 0.0);
            rig.step();
        }
        rig.line.get(b).unwrap().broken(0)
    };
    assert!(!pull(1000.0) && pull(1200.0));
    let mut rig = Rig::new();
    let (input, output) = (rig.shaft(0.06, 0.0), rig.shaft(70.0, 0.0));
    let made = SynchroBox::new(&mut rig.line, input, output, synchro(vec![6.7, 3.8, 2.3, 1.0]));
    let b = rig.line.add(made.with_strength(strength()));
    let mut clashed = None;
    for k in 0..400 {
        // Between first and second at a steady output: each change rubs the ring over the same slip.
        let gear = k % 2;
        rig.line.get_mut(b).unwrap().select(Some(gear), Newtons::new(1000.0));
        for _ in 0..60 {
            rig.line.apply(output, 7000.0 * 60.0, 7000.0);
            rig.step();
        }
        if rig.line.get(b).unwrap().clash().value() > 0.0 {
            clashed = Some(k);
            break;
        }
    }
    let k = clashed.expect("the ring never wore out");
    eprintln!("clashes at change {k}: {:.0} N·m", rig.line.get(b).unwrap().clash().value());
    assert!((20..80).contains(&k));
}
