//! DT-02 and DT-09 (`machines-drivetrain.md` §3.1, §6.2): a converter's stall and coupling points, its `D⁵` scaling
//! and its books, held at fixed speeds and running free against a 2.4 kHz run of itself.

use kn_drivetrain::converter::{Converter, ConverterLaw};
use kn_drivetrain::{Handle, RIGID, RowKind, Shaft};

use super::rig::Rig;

/// A 300 mm converter in 860 kg/m³ oil, stall ratio 2.2, coupling point 0.85, about 400 N·m at stall at 2,000 rpm.
fn law(d: f64) -> ConverterLaw {
    ConverterLaw::new(d, 860.0, 0.0044, 2.2, 0.85).unwrap()
}

/// Holds the pump at 200 rad/s and the turbine at `sr` of it (two speed-holding rows, the bench's motors) and reads,
/// after the speeds are reached: the converter's pump and turbine torques, the motors' torques, and the heat rate.
fn held(d: f64, sr: f64) -> ([f64; 2], [f64; 2], f64, [f64; 3]) {
    let mut rig = Rig::new();
    let (pump, turbine) = (rig.shaft(0.8, 200.0), rig.shaft(0.06, 200.0 * sr));
    let hold = |rig: &mut Rig, s: Shaft, rate: f64| {
        rig.line.row((s, 1.0), None, RowKind::Bounded { cap: RIGID, slope: 0.0, rate })
    };
    let (hp, ht) = (hold(&mut rig, pump, 200.0), hold(&mut rig, turbine, 200.0 * sr));
    let c = Converter::new(&mut rig.line, pump, turbine, law(d));
    let c: Handle<Converter> = rig.line.add(c);
    for _ in 0..10 {
        rig.step();
    }
    let c = rig.line.get(c).unwrap();
    let rows = rig.line.rows();
    let motors = [rows[hp.index()].force, rows[ht.index()].force];
    let power = 200.0 * motors[0] + 200.0 * sr * motors[1];
    (
        [c.pump_torque().value(), c.turbine_torque().value()],
        motors,
        c.heat_rate().value(),
        [c.stator_torque().value(), power, c.law().torques(200.0, 200.0 * sr).0],
    )
}

/// DT-02: at stall the turbine gets 2.2 times the pump's torque, at the coupling point (SR 0.85) 1.0 (Kotwicki 1982;
/// Naunheimer ch. 4), the pump takes `ρ λ₀ D⁵ ω²` = 367.8 N·m at stall, doubling the diameter multiplies every torque
/// by 32 (`D⁵`), all within 0.5 %; the motors hold what the converter takes and gives (to the block solve's 1e-9);
/// at stall the heat is all the pump's power, and it is the motors' net power, both to the solve's 1e-9.
#[test]
fn dt_02_a_converter_at_stall_and_coupling_scales_with_d5_and_keeps_its_books() {
    let ([p0, t0], [mp, mt], heat, [stator, power, law_p]) = held(0.3, 0.0);
    let want = 860.0 * 0.0044 * 0.3_f64.powi(5) * 200.0 * 200.0;
    eprintln!("stall: pump {p0}, turbine {t0}, ratio {}", -t0 / p0);
    assert!((-p0 / want - 1.0).abs() < 5e-3, "pump {p0} against {want}");
    assert!((-t0 / p0 / 2.2 - 1.0).abs() < 5e-3, "stall ratio {}", -t0 / p0);
    assert!((p0 / law_p - 1.0).abs() < 1e-9, "the applied torque is the law's at the held speeds");
    assert!((mp + p0).abs() < 1e-6 * want && (mt + t0).abs() < 1e-6 * want, "motors {mp}, {mt}");
    assert!((p0 + t0 + stator).abs() < 1e-12 * want);
    assert!((heat + p0 * 200.0).abs() < 1e-9 * heat.abs(), "heat {heat}: at stall all the pump's power");
    assert!((heat - power).abs() < 1e-9 * power.abs(), "heat {heat} against the motors' {power}");
    let ([p1, t1], ..) = held(0.3, 0.85);
    assert!((-t1 / p1 - 1.0).abs() < 5e-3, "coupling ratio {}", -t1 / p1);
    let ([p2, t2], ..) = held(0.6, 0.0);
    assert!((p2 / p0 / 32.0 - 1.0).abs() < 5e-3 && (t2 / t0 / 32.0 - 1.0).abs() < 5e-3, "{} {}", p2 / p0, t2 / t0);
}

/// A converter run free: a 0.8 kg·m² pump on a governor's line (400 N·m at 150 rad/s, none at 250) drives a 0.06 kg·m²
/// turbine through 10:1 to 300 kg·m² under a road load, from rest to past the coupling point in 4 s. DT-09: every step
/// `τ_p + τ_t + τ_st = 0` to 1e-9 and the heat never negative; the turbine's speed through the run within 0.5 % of the
/// same run at 2.4 kHz.
#[test]
fn dt_09_a_running_converter_balances_every_step_and_matches_a_fine_run() {
    let run = |steps: u32| {
        let h = 4.0 / f64::from(steps);
        let mut rig = Rig::at(h);
        let (pump, turbine, wheel) = (rig.shaft(0.8, 100.0), rig.shaft(0.06, 0.0), rig.shaft(300.0, 0.0));
        rig.line.apply(pump, 1000.0, 4.0);
        rig.line.apply(wheel, -20.0, 2.0);
        rig.line.couple(&[(turbine, 1.0), (wheel, -10.0)]);
        let c = Converter::new(&mut rig.line, pump, turbine, law(0.3));
        let c = rig.line.add(c);
        let mut speeds = Vec::new();
        let mut worst = 0.0_f64;
        for n in 1..=steps {
            rig.step();
            let k = rig.line.get(c).unwrap();
            let (p, t, s) = (k.pump_torque().value(), k.turbine_torque().value(), k.stator_torque().value());
            worst = worst.max((p + t + s).abs() / (p.abs() + t.abs()).max(1.0));
            assert!(k.heat_rate().value() >= -1e-9 * (p * rig.rate(pump)).abs(), "heat {}", k.heat_rate().value());
            if n % (steps / 8) == 0 {
                speeds.push((rig.rate(pump), rig.rate(turbine)));
            }
        }
        (speeds, worst)
    };
    let (coarse, worst) = run(960);
    let (fine, _) = run(9600);
    assert!(worst < 1e-9, "imbalance {worst}");
    for (k, (c, f)) in coarse.iter().zip(&fine).enumerate() {
        eprintln!("{k}: pump {:.3}/{:.3}, turbine {:.3}/{:.3}", c.0, f.0, c.1, f.1);
        assert!((c.1 - f.1).abs() < 5e-3 * f.1.abs().max(1.0), "turbine {} against {}", c.1, f.1);
    }
    let (p, t) = coarse[coarse.len() - 1];
    assert!(t / p > 0.85, "past the coupling point: {}", t / p);
}
