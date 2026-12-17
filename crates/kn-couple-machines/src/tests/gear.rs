//! MECH-03 and gear stages (`machines-drivetrain.md` §4, §5.2; `validation.md` MECH-03): a three-stage 27:1 train turns
//! at `−1/27` and holds 270 N·m against its output stop; a lossy mesh passes `η` of the power either way; a planetary
//! set keeps the Willis equation.

use kn_drivetrain::RowKind;
use kn_drivetrain::gearbox::{GearStage, Mesh, Planetary};

use super::rig::Rig;

/// Three 10:30 external stages on four shafts (0.01 kg·m² each), 10 N·m on the input: free, the output turns at
/// `(−1/3)³ = −1/27` of the input; against its end stop at ±0.5 rad (two one-sided rows on the output's angle, their
/// gaps carried by the solver from the first step, `docs/decisions.md` §242), the stop holds `27 × 10` = 270 N·m
/// (Shigley eq. 13-29), both within 0.1 %, and the output stands on it.
#[test]
fn mech_03_a_three_stage_train_turns_at_one_twenty_seventh_and_holds_270() {
    let mut rig = Rig::new();
    let shafts: Vec<_> = (0..4).map(|_| rig.shaft(0.01, 0.0)).collect();
    let stages: Vec<_> = shafts
        .windows(2)
        .map(|w| GearStage::new(&mut rig.line, (w[0], 10.0), (w[1], 30.0), Mesh::External, 1.0))
        .collect();
    let ratio: f64 = stages.iter().map(GearStage::ratio).product();
    for s in stages {
        rig.line.add(s);
    }
    let (input, output) = (shafts[0], shafts[3]);
    // The stop: `θ ≥ −0.5` and `θ ≤ 0.5`, each a row on the output's angle closing its gap at most to zero.
    let lower = rig.line.row((output, 1.0), None, RowKind::Unilateral { gap: 0.5 });
    let upper = rig.line.row((output, -1.0), None, RowKind::Unilateral { gap: 0.5 });
    rig.line.apply(input, 10.0, 0.0);
    let mut free = None;
    for _ in 0..960 {
        rig.step();
        if free.is_none() && rig.rate(input) > 1.0 {
            free = Some(rig.rate(output) / rig.rate(input));
        }
    }
    let free = free.unwrap();
    let held = rig.line.rows()[lower.index()].force - rig.line.rows()[upper.index()].force;
    eprintln!("free ratio {free} ({ratio}), held {held}, output at {}", rig.angle(output));
    assert!((free / (-1.0 / 27.0) - 1.0).abs() < 1e-3, "ratio {free}");
    assert!((ratio + 1.0 / 27.0).abs() < 1e-12);
    assert!((held / 270.0 - 1.0).abs() < 1e-3, "held {held}");
    assert!((rig.angle(output) + 0.5).abs() < 1e-3, "on the stop");
}

/// A 10:30 stage of 98 %: 10 N·m drives the input against a viscous load on the output; in the steady state the
/// output gets `3 × 0.98 × 10` = 29.4 N·m. Driven the other way, from the output, the input's load gets `η` of what
/// the mesh carries: `0.98 × 30 / 3` = 9.8 N·m. Both within 0.1 %.
#[test]
fn a_lossy_mesh_passes_its_efficiency_either_way() {
    for back in [false, true] {
        let mut rig = Rig::new();
        let (a, b) = (rig.shaft(0.02, 0.0), rig.shaft(0.1, 0.0));
        let stage = GearStage::new(&mut rig.line, (a, 10.0), (b, 30.0), Mesh::External, 0.98);
        rig.line.add(stage);
        let c = 2.0;
        let (want, load) = if back {
            rig.line.apply(b, 30.0, 0.0);
            rig.line.apply(a, 0.0, c);
            (0.98 * 30.0 / 3.0, a)
        } else {
            rig.line.apply(a, 10.0, 0.0);
            rig.line.apply(b, 0.0, c);
            (3.0 * 0.98 * 10.0, b)
        };
        for _ in 0..2400 {
            rig.step();
        }
        let got = c * rig.rate(load).abs();
        eprintln!("back {back}: load torque {got} against {want}");
        assert!((got / want - 1.0).abs() < 1e-3, "back {back}: {got} against {want}");
    }
}

/// A 30-tooth sun and 90-tooth ring (`k = 3`), all three members free and driven: the Willis equation
/// `ω_s + k ω_r − (1 + k) ω_c = 0` holds to 1e-9 of the speeds; with the ring held, sun in and carrier out, the set
/// is a `1 + k` = 4 reduction (Naunheimer ch. 5), within 0.1 %.
#[test]
fn dt_03_a_planetary_set_keeps_the_willis_equation() {
    let mut rig = Rig::new();
    let (s, r, c) = (rig.shaft(0.01, 0.0), rig.shaft(0.2, 0.0), rig.shaft(0.05, 0.0));
    let set = Planetary::new(&mut rig.line, (Some(s), Some(r), Some(c)), (30.0, 90.0), 1.0);
    rig.line.add(set);
    rig.line.apply(s, 5.0, 0.0);
    rig.line.apply(r, -3.0, 0.0);
    for _ in 0..240 {
        rig.step();
        let (ws, wr, wc) = (rig.rate(s), rig.rate(r), rig.rate(c));
        assert!((ws + 3.0 * wr - 4.0 * wc).abs() < 1e-9 * (1.0 + ws.abs()), "Willis");
    }
    let mut rig = Rig::new();
    let (s, c) = (rig.shaft(0.01, 0.0), rig.shaft(0.05, 0.0));
    let set = Planetary::new(&mut rig.line, (Some(s), None, Some(c)), (30.0, 90.0), 1.0);
    rig.line.add(set);
    rig.line.apply(s, 5.0, 0.0);
    for _ in 0..240 {
        rig.step();
    }
    let ratio = rig.rate(s) / rig.rate(c);
    eprintln!("ring held: {ratio}");
    assert!((ratio / 4.0 - 1.0).abs() < 1e-3, "ratio {ratio}");
}
