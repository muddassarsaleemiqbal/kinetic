//! Retarders (`machines-drivetrain.md` §3.2; issue #115): a hydrodynamic retarder slows a free flywheel by its square
//! law, and an eddy-current retarder holds a driven shaft where its peaked curve meets the drive.

use kn_drivetrain::retarder::{Retarder, RetarderLaw};
use kn_drivetrain::{Handle, RowKind};
use kn_units::{NewtonMeters, RadiansPerSecond};

use super::rig::Rig;

/// A 2 kg·m² flywheel at 200 rad/s on a hydrodynamic retarder full (`τ = −k ω²`, rated 2 kN·m at 200 rad/s, so
/// `k` = 0.05 N·m·s²): it slows as `ω = ω₀ / (1 + k ω₀ t / J)`, 66.7 rad/s after 0.4 s (Newton, by quadrature), and
/// every joule it loses is the retarder's heat. Half filled it brakes with half the torque. The torque's tangent at
/// the step's start is the curve's, so the error is first order in the step: within 1 % at 240 Hz (0.7 %) and 0.25 %
/// at 960 Hz; the books within 0.5 %.
#[test]
#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps")]
fn a_hydrodynamic_retarder_slows_a_flywheel_by_its_square_law() {
    let run = |fill: f64, step: f64| {
        let mut rig = Rig::at(step);
        let shaft = rig.shaft(2.0, 200.0);
        let law = RetarderLaw::hydrodynamic(NewtonMeters::new(2000.0), RadiansPerSecond::new(200.0));
        let r: Handle<Retarder> = rig.line.add(Retarder::new(shaft, law));
        rig.line.get_mut(r).unwrap().set(fill);
        for _ in 0..(0.4 / step).round() as u32 {
            rig.step();
        }
        let w = rig.rate(shaft);
        (w, rig.line.get(r).unwrap().heat_made().value())
    };
    let (w, heat) = run(1.0, 1.0 / 240.0);
    let want = 200.0 / (1.0 + 0.05 * 200.0 * 0.4 / 2.0);
    assert!((w - want).abs() < 1e-2 * want, "full: {w} rad/s against {want}");
    let (fine, _) = run(1.0, 1.0 / 960.0);
    assert!((fine - want).abs() < 2.5e-3 * want, "full at 960 Hz: {fine} rad/s against {want}");
    let lost = 0.5 * 2.0 * (200.0 * 200.0 - w * w);
    assert!((heat - lost).abs() < 5e-3 * lost, "heat {heat} J against the {lost} J lost");
    let (half, _) = run(0.5, 1.0 / 240.0);
    let want = 200.0 / (1.0 + 0.5 * 0.05 * 200.0 * 0.4 / 2.0);
    assert!((half - want).abs() < 1e-2 * want, "half: {half} rad/s against {want}");
}

/// An eddy-current retarder of 1.5 kN·m peak at 100 rad/s, fully excited, on a shaft driven at a steady 1.2 kN·m
/// from rest: it settles where `2 x / (1 + x²)` = 0.8, `x = 0.5` (50 rad/s, on the curve's rising side), to 0.5 %.
/// Excited at 0.9 the peak is 81 % of it, 1.215 kN·m, still above the drive: `x` = 0.76 (76.0 rad/s).
#[test]
fn an_eddy_current_retarder_holds_a_driven_shaft_on_its_curve() {
    let run = |excitation: f64| {
        let mut rig = Rig::new();
        let shaft = rig.shaft(0.5, 0.0);
        let law = RetarderLaw::EddyCurrent { peak: 1500.0, critical: 100.0 };
        let r: Handle<Retarder> = rig.line.add(Retarder::new(shaft, law));
        rig.line.get_mut(r).unwrap().set(excitation);
        // The bench's motor: a steady 1.2 kN·m (a bounded row far from the rate it holds, at its cap).
        rig.line.row((shaft, 1.0), None, RowKind::Bounded { cap: 1200.0, slope: 0.0, rate: 1e6 });
        for _ in 0..240 * 3 {
            rig.step();
        }
        rig.rate(shaft)
    };
    let full = run(1.0);
    assert!((full - 50.0).abs() < 5e-3 * 50.0, "full: {full} rad/s");
    // 2x / (1 + x²) = 1.2 / (0.81 × 1.5): x = (1 − √(1 − r²)) / r with r = 0.98765.
    let r: f64 = 1200.0 / (0.81 * 1500.0);
    let x = (1.0 - (1.0 - r * r).sqrt()) / r;
    let partial = run(0.9);
    assert!((partial - 100.0 * x).abs() < 5e-3 * 100.0 * x, "0.9: {partial} rad/s against {}", 100.0 * x);
}
