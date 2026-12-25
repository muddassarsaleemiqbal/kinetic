//! DT-03's shift (`machines-drivetrain.md` §4.2, §6.2): a clutch-to-clutch upshift on one planetary set, its output
//! torque falling monotonically through the overlap with neither tie-up nor flare; and the same shift overlapped too
//! much (tie-up) or too little (flare), which the model must show.
//!
//! The set is a two-speed (Naunheimer et al., *Automotive Transmissions*, 2nd ed. 2011, ch. 5): input on the sun,
//! output on the carrier, `k = z_r / z_s = 2`. First gear holds the ring with a wet brake, `1 + k = 3`; second locks
//! the sun to the carrier with a wet clutch, 1:1. The upshift hands the input torque from the brake to the clutch (the
//! torque phase), then the clutch's slip pulls the engine down to the new ratio (the inertia phase).

use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetClutch, WetSpec};
use kn_drivetrain::gearbox::Planetary;
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, SquareMeters};

use super::rig::Rig;

/// The engine's steady torque, N·m.
const TE: f64 = 200.0;
/// `z_r / z_s`.
const K: f64 = 2.0;

/// A wet pack of eight faces, flat `μ = 0.12` (a paper facing in ATF: an **estimate** of the order Naunheimer gives).
fn pack() -> WetSpec {
    WetSpec {
        plates: ClutchSpec {
            faces: 8.0,
            outer: Meters::new(0.09),
            inner: Meters::new(0.07),
            friction: Stribeck::flat(0.12),
            runaway: KilogramMetersSquared::new(0.0),
        },
        piston: SquareMeters::new(0.008),
        spring: Newtons::new(600.0),
        oil: PascalSeconds::new(0.02),
        gap: Meters::new(1.5e-4),
    }
}

/// How the brake is let go against the clutch's rising capacity `c`: the right overlap releases it as the clutch
/// takes the whole input torque; too much holds it on to `1.4 T_e`; too little lets it go at half.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Overlap {
    Right,
    TooMuch,
    TooLittle,
}

/// What a shift showed.
struct Shift {
    /// The output torque at each step of the torque phase (the brake still holding some).
    overlap: Vec<f64>,
    /// The output torque's least over the shift, from its start to the clutch's lock.
    least: f64,
    /// The ring's least rate over the shift (backwards is the engine flaring).
    ring: f64,
    /// The steps from the shift's start to the clutch's lock.
    lock: Option<u32>,
    /// The engine's speed over the output's after the shift.
    ratio: f64,
    /// The brake's and the clutch's stick–slip flips over the shift.
    flips: (u64, u64),
}

/// A vehicle of 200 kg·m² at the carrier, rolling at 20 rad/s in first under 200 N·m: 0.25 s in first, then the shift
/// (the clutch's capacity rising to `T_e` over 0.12 s and on to `1.4 T_e` over 0.1 s), 1 s in all.
fn shift(overlap: Overlap) -> Shift {
    let mut rig = Rig::new();
    let (sun, ring, carrier) = (rig.shaft(0.25, 60.0), rig.shaft(0.05, 0.0), rig.shaft(200.0, 20.0));
    let set = Planetary::new(&mut rig.line, (Some(sun), Some(ring), Some(carrier)), (30.0, 60.0), 1.0);
    let set = rig.line.add(set);
    let mut brake = WetClutch::new(&mut rig.line, ring, None, pack());
    brake.set_pressure(brake.pressure_for(NewtonMeters::new(2.0 * K * TE)));
    let brake = rig.line.add(brake);
    let clutch = WetClutch::new(&mut rig.line, sun, Some(carrier), pack());
    let clutch = rig.line.add(clutch);
    rig.line.apply(sun, TE, 0.0);
    rig.line.apply(carrier, 0.0, 2.0);
    let h = rig.h();
    let start = 60_u32;
    let mut out = Shift { overlap: Vec::new(), least: f64::INFINITY, ring: 0.0, lock: None, ratio: 0.0, flips: (0, 0) };
    let mut flips0 = (0, 0);
    for n in 0..240_u32 {
        let t = h * f64::from(n.saturating_sub(start));
        if n >= start {
            // The oncoming clutch's capacity, and the offgoing brake's, from the engine's torque as the TCU knows it.
            let c = if t < 0.12 { TE * t / 0.12 } else { TE * (1.0 + 0.4 * ((t - 0.12) / 0.1).min(1.0)) };
            let release = match overlap {
                Overlap::Right => TE,
                Overlap::TooMuch => 1.4 * TE,
                Overlap::TooLittle => 0.5 * TE,
            };
            let b = if c < release { K * 1.2 * (TE - c).max(0.2 * TE) } else { 0.0 };
            let locked = out.lock.is_some();
            let line = &mut rig.line;
            if let Some(x) = line.get_mut(clutch) {
                let c = if locked { 3.0 * TE } else { c };
                x.set_pressure(x.pressure_for(NewtonMeters::new(c)));
            }
            if let Some(x) = line.get_mut(brake) {
                x.set_pressure(if b > 0.0 {
                    x.pressure_for(NewtonMeters::new(b))
                } else {
                    kn_units::Pascals::new(0.0)
                });
            }
        }
        if n == start {
            flips0 = (rig.line.get(brake).unwrap().plates().flips(), rig.line.get(clutch).unwrap().plates().flips());
        }
        rig.step();
        if n < start {
            continue;
        }
        let (b, c) = (rig.line.get(brake).unwrap(), rig.line.get(clutch).unwrap());
        // The torque on the carrier: the set's, `−(1 + k)` times its sun's, and the clutch's on its output.
        let torque = -(1.0 + K) * rig.line.get(set).unwrap().sun_torque().value() - c.torque().value();
        if out.lock.is_none() {
            out.least = out.least.min(torque);
            out.ring = out.ring.min(rig.rate(ring));
            // While the brake's plates hold: let go, it still drags through its oil.
            if b.plates().torque().value() != 0.0 {
                out.overlap.push(torque);
            }
            if c.plates().sticking() {
                out.lock = Some(n - start);
            }
        }
        out.flips = (b.plates().flips() - flips0.0, c.plates().flips() - flips0.1);
    }
    out.ratio = rig.rate(sun) / rig.rate(carrier);
    out
}

/// The right overlap: through the torque phase the output torque falls step by step from first gear's `≈ 3 T_e` to
/// second's `T_e` (monotonic within 1e-6 of its scale), never dips more than 2 % below second gear's level (no tie-up),
/// and the ring never turns backwards (no flare); the clutch then locks once and the box is in second, 1:1. The brake
/// lets go once and the clutch takes hold once: nothing chatters.
#[test]
fn dt_03_a_clutch_to_clutch_upshift_neither_ties_up_nor_flares() {
    let s = shift(Overlap::Right);
    let (first, last) = (s.overlap[0], s.overlap[s.overlap.len() - 1]);
    eprintln!(
        "overlap {} steps from {first:.2} to {last:.2} N·m; least {:.2}; ring least {:.3e}; lock after {:?} steps; \
         ratio {:.6}; flips {:?}",
        s.overlap.len(),
        s.least,
        s.ring,
        s.lock,
        s.ratio,
        s.flips
    );
    assert!(first > 2.9 * TE && last < 1.1 * TE, "the overlap runs from first gear's torque to second's");
    for w in s.overlap.windows(2) {
        assert!(w[1] <= w[0] + 1e-6 * 3.0 * TE, "output torque rose in the overlap: {} to {}", w[0], w[1]);
    }
    assert!(s.least > 0.98 * TE, "tie-up: the output torque dipped to {}", s.least);
    assert!(s.ring > -1e-6, "flare: the ring turned backwards at {}", s.ring);
    assert!(s.lock.is_some_and(|n| n < 120), "the clutch locks");
    assert!((s.ratio - 1.0).abs() < 1e-6, "second gear: {}", s.ratio);
    assert_eq!(s.flips, (1, 1), "one release, one lock");
}

/// The brake held on past the hand-over ties the box up: the output torque dips far below second gear's level
/// while both elements hold (to about half of it here, where the brake's floor of `0.2 k 1.2 T_e` lets it slip). Let go too early, the input torque has nothing to hold it and the engine flares: the
/// ring runs backwards.
#[test]
fn dt_03_too_much_overlap_ties_up_and_too_little_flares() {
    let tie = shift(Overlap::TooMuch);
    let flare = shift(Overlap::TooLittle);
    eprintln!("too much: least {:.2}; too little: ring least {:.3}", tie.least, flare.ring);
    assert!(tie.least < 0.6 * TE, "tie-up should pull the output torque down: {}", tie.least);
    assert!(flare.ring < -1.0, "flare should run the ring backwards: {}", flare.ring);
}
