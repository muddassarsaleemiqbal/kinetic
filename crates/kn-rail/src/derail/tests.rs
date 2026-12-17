//! RL-04, and the fastening's set against its hand value.

use kn_units::{Meters, Newtons, NewtonsPerMeter, Radians};

use super::{Climb, Fastening, Flange, nadal};

fn flange() -> Flange {
    Flange { angle: Radians::new(70f64.to_radians()), friction: 0.35, height: Meters::new(0.028) }
}

/// The run of `ratio` at 5 mrad for up to `metres`: the travel at which it derails, if it does.
fn run(ratio: f64, metres: f64) -> Option<f64> {
    let (f, step) = (flange(), 0.001);
    let (mut climb, mut x) = (Climb::default(), 0.0);
    while x < metres {
        climb = climb.step(&f, ratio, Radians::new(0.005), Meters::new(step));
        x += step;
        if climb.derailed() {
            return Some(x);
        }
    }
    None
}

/// RL-04: Nadal's ratio for `δ` 70° and `μ` 0.35 is 1.2222 by hand (`tan 70° = 2.747477`, so `2.397477/1.961617`).
/// Pushed at 1.10 for 50 m the wheelset holds; at 1.30 it derails, after `h/(ψ tan δ)` = 2.038 m at 5 mrad; and the
/// ratio at which it first derails is Nadal's.
#[test]
fn nadal_climb() {
    let limit = nadal(Radians::new(70f64.to_radians()), 0.35);
    assert!((limit - 1.222_2).abs() < 1e-4, "{limit}");
    assert_eq!(run(1.10, 50.0), None);
    let at = run(1.30, 50.0).unwrap();
    assert!((at - 0.028 / (0.005 * 2.747_477)).abs() < 2e-3, "{at}");
    let (mut lo, mut hi) = (1.0, 1.5);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if run(mid, 50.0).is_some() { hi = mid } else { lo = mid }
    }
    assert!((hi - 1.22).abs() < 0.05 * 1.22, "derails from {hi}");
}

/// Loaded out to twice its yield deflection and back, a 60 kN fastening of 20 MN/m keeps a set of
/// `2 Y/k − Y/k` = 3 mm, pushes back with its full yield load as it yields, and is free at the set.
#[test]
fn fastening_keeps_its_set() {
    let mut f =
        Fastening { stiffness: NewtonsPerMeter::new(20e6), yield_load: Newtons::new(60e3), set: Meters::new(0.0) };
    let mut force = Newtons::new(0.0);
    for i in 0..=60 {
        force = f.load(Meters::new(0.006 * f64::from(i) / 60.0));
    }
    assert!((force.value() - 60e3).abs() < 1e-6);
    assert!((f.set.value() - 0.003).abs() < 1e-12, "{f:?}");
    assert!(f.load(Meters::new(0.003)).value().abs() < 1e-6);
    assert!(!f.dropped());
}
