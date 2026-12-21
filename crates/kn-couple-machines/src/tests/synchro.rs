//! A synchromesh box and a dual-clutch transmission (`machines-drivetrain.md` §4.1; issue #115).

use kn_drivetrain::Handle;
use kn_drivetrain::clutch::{ClutchSpec, Stribeck};
use kn_drivetrain::gearbox::{Dct, DctSpec, Synchro, SynchroBox, SynchroSpec};
use kn_units::{KilogramMetersSquared, Meters, Newtons, Radians, RadiansPerSecond, Seconds};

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
