//! A clutch disc's hub damper (`machines-drivetrain.md` §2.2): its two stages, and what it keeps from a gearbox.

use kn_drivetrain::Shaft;
use kn_drivetrain::shaft::{HubDamper, HubStage};
use kn_units::{NewtonMeters, NewtonMetersPerRadian, Radians};

use super::rig::Rig;

/// 30 N·m/rad to 0.2 rad, then 1,500 N·m/rad to its stop at 0.8 rad.
fn stages(friction: [f64; 2]) -> [HubStage; 2] {
    let stage = |k: f64, until: f64, friction: f64| HubStage {
        stiffness: NewtonMetersPerRadian::new(k),
        until: Radians::new(until),
        friction: NewtonMeters::new(friction),
    };
    let [idle, main] = friction;
    [stage(30.0, 0.2, idle), stage(1500.0, 0.8, main)]
}

/// Its hub held, a torque laid on its disc twists it by the two lines of its curve: 3 N·m to 0.1 rad; 306 N·m, past the
/// 6 N·m where the idle stage ends, to 0.2 + 0.2 rad; and 2,000 N·m on its pins at 0.8 rad. With washers of 1 N·m in its
/// idle stage, 0.9 N·m does not move it.
#[test]
fn a_hub_damper_twists_by_its_two_stages_to_its_stop() {
    let twist = |torque: f64, friction: [f64; 2]| {
        let mut rig = Rig::new();
        let (disc, hub) = (rig.shaft(0.04, 0.0), rig.shaft(1e7, 0.0));
        let made = HubDamper::new(&mut rig.line, (disc, hub), stages(friction));
        let d = rig.line.add(made);
        for _ in 0..(20 * 240) {
            rig.line.apply(disc, torque, 1.0);
            rig.step();
        }
        rig.line.get(d).unwrap().twist().value()
    };
    let none = [0.0; 2];
    for (torque, want) in [(3.0, 0.1), (-3.0, -0.1), (306.0, 0.4), (2_000.0, 0.8)] {
        let got = twist(torque, none);
        assert!((got - want).abs() < 2e-3, "{torque} N·m: {got} rad, not {want}");
    }
    assert!(twist(0.9, [1.0, 5.0]).abs() < 1e-9);
}

/// A four idling at 750 rpm shakes at 25 Hz. In neutral, a gearbox's 0.02 kg·m² on the idle stage's 30 N·m/rad rings at
/// 6.2 Hz, so it turns by `1 / ((25/6.2)² − 1)` = 6.5 % of the disc's shaking; on a solid hub, by all of it.
#[test]
fn a_hub_damper_keeps_an_idling_engines_shaking_from_the_gearbox() {
    let shaken = |damped: bool| {
        let mut rig = Rig::new();
        let (crank, input) = (rig.shaft(3.0, 0.0), rig.shaft(0.02, 0.0));
        if damped {
            let made = HubDamper::new(&mut rig.line, (crank, input), stages([0.0; 2]));
            rig.line.add(made);
        } else {
            kn_drivetrain::Driveline::row(&mut rig.line, (crank, 1.0), Some((input, -1.0)), solid());
        }
        let half = |rig: &Rig, s: Shaft, span: &mut (f64, f64)| {
            let w = rig.rate(s);
            *span = (span.0.min(w), span.1.max(w));
        };
        let (mut a, mut b) = ((f64::MAX, f64::MIN), (f64::MAX, f64::MIN));
        for k in 0..(8 * 240) {
            // From the top of its swing, so it has no mean speed to drift by.
            let t = f64::from(k) / 240.0;
            let torque = 200.0 * (core::f64::consts::TAU * 25.0 * t).cos();
            // A little drag on the gearbox for its own ringing to die by.
            rig.line.apply(crank, torque, 0.0);
            rig.line.apply(input, 0.0, 0.05);
            rig.step();
            if t > 6.0 {
                half(&rig, crank, &mut a);
                half(&rig, input, &mut b);
            }
        }
        (b.1 - b.0) / (a.1 - a.0)
    };
    let (solid, damped) = (shaken(false), shaken(true));
    println!("solid {solid:.3}, damped {damped:.4}");
    assert!((solid - 1.0).abs() < 1e-3 && (damped / 0.065 - 1.0).abs() < 0.2, "{solid} {damped}");
}

fn solid() -> kn_drivetrain::RowKind {
    kn_drivetrain::RowKind::friction(1e9)
}
