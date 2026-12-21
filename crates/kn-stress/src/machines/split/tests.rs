//! DT-05 on tyres: the split-μ axle through each differential.

use kn_units::NewtonMeters;

use super::*;

/// What happened when a wheel broke away.
#[derive(Debug)]
struct Breakaway {
    /// The step before it: the axle at its last grip.
    last: AxleReading,
    /// The wheels' greatest speed difference until then, rad/s.
    spread: f64,
    /// Which wheel spun first: 0 left (μ 0.8), 1 right (μ 0.1).
    first: usize,
}

fn run(bias: Bias, locked: bool) -> Breakaway {
    let mut a = SplitAxle::new(bias, locked).unwrap();
    let (mut last, mut spread) = (a.reading(), 0.0_f64);
    for _ in 0..(6 * 240) {
        a.step();
        let r = a.reading();
        spread = spread.max((r.spins[0] - r.spins[1]).abs());
        let spun = r.spins.map(|s| s.abs() > SPUN);
        if spun.iter().any(|&s| s) {
            return Breakaway { last, spread, first: usize::from(!spun[0]) };
        }
        last = r;
    }
    panic!("no wheel broke away");
}

/// The share of a tyre's load its road force reaches at its last grip, against its side's `μ`: at breakaway the
/// tread slides at up to [`SPUN`]'s 0.16 m/s, where Savkoor's dry law leaves 0.961 of the static friction, so the force is
/// within 4.5 % of `μ F_z`.
fn share(r: &AxleReading, k: usize) -> f64 {
    r.traction[k] / (MU[k] * r.loads[k])
}

/// How near `μ F_z` that force is.
const NEAR: f64 = 0.045;

/// Open, helical (`TBR = 3`) and a clutch pack of 50 N·m preload and `k_ramp = 0.3`: the low (μ 0.1) wheel breaks
/// away first, its tyre at `0.1 F_z` within 4.5 %; the open differential splits 50:50 so the axle's traction is twice
/// that, within the same; the helical one's high wheel carries three times the low one's torque, and the clutch pack's
/// `τ_h − τ_l = 50 + 0.3 (τ_h + τ_l)`, each within 1 % (Gillespie ch. 2; Naunheimer ch. 7).
#[test]
fn dt05_on_tyres_open_helical_and_clutch_pack_split_on_split_mu() {
    let low = |b: &Breakaway| b.last.wheels[1];
    let open = run(Bias::Open, false);
    let helical = run(Bias::Helical { tbr: 3.0 }, false);
    let clutch = run(Bias::ClutchPack { preload: NewtonMeters::new(50.0), ramp: 0.3 }, false);
    for (name, b) in [("open", &open), ("helical", &helical), ("clutch pack", &clutch)] {
        println!("{name}: {b:?}; high over low {:.4}", b.last.wheels[0] / low(b));
        assert_eq!(b.first, 1, "{name}: the low wheel spins first");
        assert!((share(&b.last, 1) - 1.0).abs() < NEAR, "{name}: the low tyre at {} of 0.1 F_z", share(&b.last, 1));
    }
    let [l, r] = open.last.wheels;
    assert!((l / r - 1.0).abs() < 1e-6, "open: {l} against {r}");
    let axle = open.last.traction[0] + open.last.traction[1];
    let limit = 2.0 * MU[1] * open.last.loads[1];
    assert!((axle / limit - 1.0).abs() < NEAR, "open: the axle draws {axle} N against {limit}");
    let ratio = helical.last.wheels[0] / low(&helical);
    assert!((ratio / 3.0 - 1.0).abs() < 0.01, "helical: {ratio}");
    let [h, l] = clutch.last.wheels;
    let want = 50.0 + 0.3 * (h + l);
    assert!(((h - l) / want - 1.0).abs() < 0.01, "clutch pack: {} against {want}", h - l);
}

/// Locked: the wheels turn as one, their speeds equal to 1e-9 rad/s until they break away together, and the axle
/// draws both sides' grip, `(0.8 + 0.1) F_z` within 4.5 %.
#[test]
fn dt05_on_tyres_a_locked_differential_turns_its_wheels_as_one() {
    let b = run(Bias::Open, true);
    println!("locked: {b:?}");
    assert!(b.spread < 1e-9, "spread {} rad/s", b.spread);
    let axle = b.last.traction[0] + b.last.traction[1];
    let limit = (MU[0] + MU[1]) * b.last.loads[0];
    assert!((axle / limit - 1.0).abs() < NEAR, "locked: the axle draws {axle} N against {limit}");
}
