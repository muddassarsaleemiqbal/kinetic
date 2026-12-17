//! DT-05 (`machines-drivetrain.md` §5.2, §6.2): an axle on split-μ, its right wheel on ice. Each wheel stands on the
//! road through a Coulomb row capped at `μ N r` (`N` = 5 kN, `r` = 0.4 m: 1,600 N·m on 0.8, 200 N·m on 0.1), a stalled
//! vehicle against its own grip; the carrier's torque rises at 500 N·m/s until a wheel breaks away (Gillespie ch. 2;
//! Naunheimer ch. 7).

use kn_drivetrain::RowKind;
use kn_drivetrain::differential::{Bias, Differential};
use kn_units::NewtonMeters;

use super::rig::Rig;

/// The high and the low wheel's grip, N·m.
const HIGH: f64 = 0.8 * 5000.0 * 0.4;
const LOW: f64 = 0.1 * 5000.0 * 0.4;

/// What happened when a wheel broke away.
#[derive(Debug)]
struct Breakaway {
    /// The carrier's torque, N·m.
    carrier: f64,
    /// The left (high-μ) and right half-shafts' torques.
    wheels: [f64; 2],
    /// The wheels' greatest speed difference over the run, rad/s.
    spread: f64,
    /// Which wheel spun first: 0 left, 1 right.
    first: usize,
}

/// The run, the differential locked or not.
fn run(bias: Bias, locked: bool) -> Breakaway {
    let mut rig = Rig::new();
    let (carrier, left, right) = (rig.shaft(0.3, 0.0), rig.shaft(1.0, 0.0), rig.shaft(1.0, 0.0));
    let mut diff = Differential::new(&mut rig.line, carrier, (left, right), bias);
    diff.set_locked(locked);
    let diff = rig.line.add(diff);
    for (wheel, grip) in [(left, HIGH), (right, LOW)] {
        rig.line.row((wheel, 1.0), None, RowKind::friction(grip));
    }
    let h = rig.h();
    let mut spread: f64 = 0.0;
    for n in 0..1200_u32 {
        rig.line.apply(carrier, 500.0 * h * f64::from(n + 1), 0.0);
        rig.step();
        spread = spread.max((rig.rate(left) - rig.rate(right)).abs());
        let spun = [rig.rate(left).abs() > 1e-6, rig.rate(right).abs() > 1e-6];
        if spun.iter().any(|&s| s) {
            let d = rig.line.get(diff).unwrap();
            return Breakaway {
                carrier: -d.carrier_torque().value(),
                wheels: d.wheel_torques().map(|t| t.value()),
                spread,
                first: usize::from(!spun[0]),
            };
        }
    }
    panic!("no wheel broke away");
}

/// Open: the low wheel breaks away with the high wheel at its torque, 50:50, the axle limited to twice the low
/// wheel's grip; helical with `TBR = 3`: the high wheel carries three times the low one's at breakaway; a clutch pack
/// of 50 N·m preload and `k_ramp = 0.3`: `τ_h − τ_l = 50 + 0.3 (τ_h + τ_l)`, so `τ_h = (1.3 · 200 + 50) / 0.7`. All
/// within 1 %; the high wheel never turns.
#[test]
fn dt_05_open_helical_and_clutch_pack_split_on_split_mu() {
    let cases = [
        ("open", Bias::Open, LOW),
        ("helical", Bias::Helical { tbr: 3.0 }, 3.0 * LOW),
        ("clutch pack", Bias::ClutchPack { preload: NewtonMeters::new(50.0), ramp: 0.3 }, (1.3 * LOW + 50.0) / 0.7),
    ];
    for (name, bias, high) in cases {
        let b = run(bias, false);
        eprintln!("{name}: {b:?}; the high wheel's share {:.4}", b.wheels[0] / b.wheels[1]);
        assert_eq!(b.first, 1, "{name}: the low wheel spins first");
        assert!((b.wheels[1] / LOW - 1.0).abs() < 1e-2, "{name}: low wheel {}", b.wheels[1]);
        assert!((b.wheels[0] / high - 1.0).abs() < 1e-2, "{name}: high wheel {} against {high}", b.wheels[0]);
        assert!((b.carrier / (high + LOW) - 1.0).abs() < 1e-2, "{name}: carrier {}", b.carrier);
    }
}

/// Locked: the wheels turn as one (their speeds equal to 1e-9 of the scale over the whole run) and the axle carries
/// both wheels' grip, 1,800 N·m, before both break away together.
#[test]
fn dt_05_a_locked_differential_turns_its_wheels_as_one() {
    let b = run(Bias::Open, true);
    eprintln!("locked: {b:?}");
    assert!(b.spread < 1e-9, "spread {}", b.spread);
    assert!((b.carrier / (HIGH + LOW) - 1.0).abs() < 1e-2, "carrier {}", b.carrier);
}

/// A viscous coupling's torque across the half-shafts is `c Δω` at the step's end, to 1e-9.
#[test]
fn a_viscous_differential_drags_by_the_speed_difference() {
    let mut rig = Rig::new();
    let (carrier, left, right) = (rig.shaft(0.3, 0.0), rig.shaft(1.0, 0.0), rig.shaft(1.0, 0.0));
    let diff = Differential::new(&mut rig.line, carrier, (left, right), Bias::Viscous { damping: 20.0 });
    let diff = rig.line.add(diff);
    rig.line.row((left, 1.0), None, RowKind::friction(HIGH));
    rig.line.row((right, 1.0), None, RowKind::friction(LOW));
    rig.line.apply(carrier, 600.0, 0.0);
    for _ in 0..240 {
        rig.step();
        let [l, r] = rig.line.get(diff).unwrap().wheel_torques().map(|t| t.value());
        let across = 0.5 * (l - r);
        let want = -20.0 * (rig.rate(left) - rig.rate(right));
        assert!((across - want).abs() < 1e-9 * (1.0 + want.abs()), "across {across} against {want}");
    }
    eprintln!("viscous: right wheel at {} rad/s", rig.rate(right));
    assert!(rig.rate(right) > 1.0, "the low wheel spins");
}
