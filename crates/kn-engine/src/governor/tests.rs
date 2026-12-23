//! Weights against a spring: droop that is there whether it is wanted or not, and hunting when they stick.

use super::Governor;

/// A shaft of 1 kg·m² whose engine gives 100 N·m at full rack and lags it by 50 ms, at `load` N·m from `from` s on; the speeds over the last 5 s.
fn runs(mut g: Governor, load: f64) -> Vec<f64> {
    let (dt, mut w, mut rack) = (1.0 / 240.0, g.setpoint, 0.3);
    let mut seen = Vec::new();
    for k in 0..240 * 25 {
        let asked = g.update(w, dt);
        rack += (asked - rack) * dt / (0.05 + dt);
        w += dt * (100.0 * rack - load - 0.02 * w);
        if k >= 240 * 20 {
            seen.push(w);
        }
    }
    seen
}

fn mean_and_swing(v: &[f64]) -> (f64, f64) {
    let mean = v.iter().sum::<f64>() / f64::from(u32::try_from(v.len()).unwrap());
    let swing = v.iter().fold(f64::MIN, |a, b| a.max(*b)) - v.iter().fold(f64::MAX, |a, b| a.min(*b));
    (mean, swing)
}

#[test]
fn weights_let_a_loaded_engine_fall_by_their_droop() {
    let set = 188.5;
    let light = mean_and_swing(&runs(Governor::mechanical(set, 0.08), 5.0));
    let heavy = mean_and_swing(&runs(Governor::mechanical(set, 0.08), 85.0));
    let fell = (light.0 - heavy.0) / set;
    // Eighty of its hundred newton-metres more load is eight tenths of its droop.
    assert!((0.05..0.075).contains(&fell), "it fell {fell:.4}: {light:?} {heavy:?}");
    assert!(light.1 < 0.6 && heavy.1 < 0.6, "it stands still: {light:?} {heavy:?}");
}

#[test]
fn weights_that_stick_hunt() {
    let set = 188.5;
    let mut worn = Governor::mechanical(set, 0.04);
    if let Some(w) = &mut worn.weights {
        w.sticks = 0.015;
    }
    let clean = mean_and_swing(&runs(Governor::mechanical(set, 0.04), 40.0));
    let worn = mean_and_swing(&runs(worn, 40.0));
    assert!(worn.1 > 1.0 && worn.1 > 4.0 * clean.1, "worn {worn:?}, clean {clean:?}");
}
