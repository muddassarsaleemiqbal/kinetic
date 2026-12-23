//! A nozzle in a neck: what it swallows, when it shuts off and what it spills.

use super::{Neck, Nozzle, NozzleSpec};
use kn_units::{Meters, Seconds, SquareMeters};

const DT: f64 = 1.0 / 240.0;

/// A machine's diesel filler: a 32 mm mouth on a 50 mm neck standing a quarter of a metre over the tank.
fn machine() -> Neck {
    Neck {
        mouth: Meters::new(0.032),
        bore: SquareMeters::new(core::f64::consts::PI * 0.025 * 0.025),
        rise: Meters::new(0.25),
    }
}

/// A car's petrol filler: a 24 mm mouth on a narrow 25 mm neck.
fn car() -> Neck {
    Neck {
        mouth: Meters::new(0.024),
        bore: SquareMeters::new(core::f64::consts::PI * 0.0125 * 0.0125),
        rise: Meters::new(0.3),
    }
}

/// Pours into `neck` while the tank's liquid comes up at `fills` metres for every cubic metre in, from `starts`
/// below the foot, until the nozzle shuts off or `most` seconds have gone. Gives the seconds it ran, how far the
/// liquid was below the foot at the end, and what went in, m³.
fn fill(n: &mut Nozzle, neck: &Neck, (starts, fills): (f64, f64), most: f64) -> (f64, f64, f64) {
    let (mut below, mut ran, mut went) = (starts, 0.0, 0.0);
    while ran < most && !n.tripped() {
        let p = n.pour(neck, Meters::new(below), Seconds::new(DT));
        below -= fills * p.into.value() * DT;
        went += p.into.value() * DT;
        ran += DT;
    }
    (ran, below, went)
}

/// A machine's own diesel nozzle pours into its neck without backing it up: 60 L/min against what the neck swallows
/// under its own quarter metre. It runs until the tank's own liquid reaches the neck's foot, and shuts off within a
/// few centimetres of that with the tank full, having put in more than ten litres.
#[test]
fn a_nozzle_runs_until_the_tank_is_full() {
    let mut n = Nozzle::new(NozzleSpec::diesel());
    let neck = machine();
    assert!(n.fits(&neck), "a 25 mm spout does not pass a 32 mm mouth");
    n.squeeze(1.0);
    // A tank 0.2 m² across: every litre in raises it 5 mm.
    let (ran, below, went) = fill(&mut n, &neck, (0.1, 1.0 / 0.2), 600.0);
    assert!(n.tripped(), "it never shut off, after {ran:.0} s");
    // It shuts off as the tank's liquid comes up under the neck: with little drop left to pour into, the column
    // in the neck stands the 35 mm of head that 60 L/min needs through this bore, and that covers the port.
    assert!(below < 0.02, "it shut off with the tank's liquid {:.0} mm short of the neck", 1e3 * below);
    assert!(n.standing().value() < 0.05, "it backed the neck up to {:.0} mm", 1e3 * n.standing().value());
    assert!(went > 0.010, "it put in only {:.1} L", 1e3 * went);
    assert!(n.spilled().value() <= 0.0, "it spilled {:.2} L", 1e3 * n.spilled().value());
}

/// A truck lane's high-flow nozzle in a car's neck shuts off at once and almost dry: 130 L/min against what the
/// narrow neck swallows, so the column reaches the port in a fraction of a second with next to nothing in the tank.
#[test]
fn a_high_flow_nozzle_shuts_off_early_in_a_narrow_neck() {
    let mut n = Nozzle::new(NozzleSpec::high_flow());
    let narrow = car();
    assert!(!n.fits(&narrow), "a 38 mm spout passed a 24 mm mouth");
    let wide = Neck { mouth: Meters::new(0.04), ..narrow };
    n.squeeze(1.0);
    let (ran, _, went) = fill(&mut n, &wide, (0.2, 1.0 / 0.2), 600.0);
    assert!(n.tripped() && ran < 1.0, "it ran {ran:.2} s before it shut off");
    assert!(went < 0.003, "it put in {:.1} L before shutting off", 1e3 * went);
    // Let go and squeezed again, it shuts off again straight away: that is the fight at a truck pump.
    n.reset();
    n.squeeze(1.0);
    let (again, _, _) = fill(&mut n, &wide, (0.2, 1.0 / 0.2), 600.0);
    assert!(n.tripped() && again < 1.0, "the second squeeze ran {again:.2} s");
}

/// Held open past the shut-off, the neck fills to its mouth and the rest runs down the machine.
#[test]
fn held_open_it_spills() {
    let mut n = Nozzle::new(NozzleSpec::high_flow());
    let neck = Neck { mouth: Meters::new(0.04), ..car() };
    n.hold_open(1.0);
    let mut below = 0.2;
    for _ in 0..240 {
        let p = n.pour(&neck, Meters::new(below), Seconds::new(DT));
        below -= 5.0 * p.into.value() * DT;
        n.hold_open(1.0);
    }
    assert!(n.tripped(), "its latch did not drop");
    assert!(n.standing().value() >= 0.3 - 1e-9, "the neck stands at {:.0} mm", 1e3 * n.standing().value());
    assert!(n.spilled().value() > 1e-3, "it spilled only {:.2} L", 1e3 * n.spilled().value());
}

/// A trigger held half way pours half as much, and a nozzle hung up pours nothing.
#[test]
fn it_pours_what_its_trigger_is_given() {
    let mut n = Nozzle::new(NozzleSpec::diesel());
    let neck = machine();
    let hung = n.pour(&neck, Meters::new(0.1), Seconds::new(DT));
    assert!(hung.into.value() <= 0.0, "a nozzle hanging up poured {:.3} L/min", 6e4 * hung.into.value());
    n.squeeze(0.5);
    let half = n.pour(&neck, Meters::new(0.1), Seconds::new(DT));
    assert!((6e4 * half.into.value() - 30.0).abs() < 0.5, "it poured {:.1} L/min", 6e4 * half.into.value());
}
