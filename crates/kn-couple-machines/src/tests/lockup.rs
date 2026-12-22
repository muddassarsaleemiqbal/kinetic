//! A converter's lock-up clutch (`machines-drivetrain.md` §3.1).

use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::converter::{Converter, ConverterLaw, LockUp, LockUpSpec};
use kn_units::{
    KilogramMetersSquared, Meters, Newtons, PascalSeconds, Pascals, RadiansPerSecond, Seconds, SquareMeters,
};

use super::rig::Rig;

/// 600 N·m or so at 10 bar.
fn spec() -> LockUpSpec {
    let plates = ClutchSpec {
        faces: 2.0,
        outer: Meters::new(0.14),
        inner: Meters::new(0.11),
        friction: Stribeck::flat(0.12),
        runaway: KilogramMetersSquared::new(0.0),
    };
    LockUpSpec {
        clutch: WetSpec {
            plates,
            piston: SquareMeters::new(0.02),
            spring: Newtons::new(400.0),
            oil: PascalSeconds::new(0.01),
            gap: Meters::new(5e-4),
        },
        ratio: 0.85,
        shuts: RadiansPerSecond::new(125.0),
        opens: RadiansPerSecond::new(105.0),
        pressure: Pascals::from_bar(10.0),
        fill: Seconds::new(0.3),
    }
}

/// DT-09's free run, its road load asking about 290 N·m of the turbine at speed, with and without the clutch. Without
/// it the turbine trails the pump for good and the oil takes the slip's power; with it the clutch shuts past the
/// coupling point and holds, the two turn as one to 1e-6, the converter makes no more heat than 1 W and the wheel turns
/// faster. The road then too steep for the engine, the clutch lets go before the engine is pulled under 100 rad/s, and
/// the converter takes it through; and with no supply it never carries anything.
#[test]
fn a_lock_up_clutch_takes_the_slip_away_and_lets_go_of_a_stalling_engine() {
    let run = |fitted: bool, supply: f64| {
        let mut rig = Rig::new();
        let (pump, turbine, wheel) = (rig.shaft(0.8, 100.0), rig.shaft(0.06, 0.0), rig.shaft(100.0, 0.0));
        rig.line.apply(pump, 1000.0, 4.0);
        rig.line.couple(&[(turbine, 1.0), (wheel, -10.0)]);
        let c = Converter::new(&mut rig.line, pump, turbine, ConverterLaw::new(0.3, 860.0, 0.0044, 2.2, 0.85).unwrap());
        let c = rig.line.add(c);
        let lock = fitted.then(|| {
            let mut l = LockUp::new(&mut rig.line, pump, turbine, spec());
            l.set_supply(Pascals::from_bar(supply));
            rig.line.add(l)
        });
        let pull = |rig: &mut Rig, wheel_load: f64, seconds: u32| {
            let mut least = f64::INFINITY;
            for _ in 0..240 * seconds {
                rig.line.apply(pump, 1000.0, 4.0);
                rig.line.apply(wheel, -wheel_load, 2.0);
                rig.step();
                least = least.min(rig.rate(pump));
            }
            least
        };
        pull(&mut rig, 1500.0, 20);
        let heat = rig.line.get(c).unwrap().heat_rate().value();
        let holds = lock.is_some_and(|l| rig.line.get(l).unwrap().holding());
        let (p, t) = (rig.rate(pump), rig.rate(turbine));
        let least = pull(&mut rig, 9000.0, 20);
        let shut = lock.is_some_and(|l| rig.line.get(l).unwrap().shut());
        println!(
            "fitted {fitted}, {supply} bar: pump {p:.2}, turbine {t:.2}, {heat:.0} W; steep: least {least:.1}, shut {shut}"
        );
        (p, t, heat, holds, least, shut)
    };
    let (p0, t0, heat0, ..) = run(false, 0.0);
    assert!(t0 < 0.95 * p0 && heat0 > 500.0, "without it the converter slips: {t0} of {p0}, {heat0} W");
    let (p1, t1, heat1, holds, least, shut) = run(true, 10.0);
    assert!(holds && (p1 - t1).abs() < 1e-6 * p1, "locked: {t1} of {p1}");
    assert!(heat1.abs() < 1.0 && t1 > t0, "{heat1} W, {t1} against {t0}");
    assert!(!shut && least > 100.0, "it lets the engine go: least {least}");
    let (_, t2, heat2, holds, ..) = run(true, 0.0);
    assert!(!holds && (t2 - t0).abs() < 0.01 * t0 && heat2 > 500.0, "no supply, no lock-up: {t2}, {heat2} W");
}
