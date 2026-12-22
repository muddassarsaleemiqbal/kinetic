//! DT-07 (`machines-drivetrain.md` §5.3, §6.2): a tractor's independent 540 rpm PTO brings a 40 kg·m² baler up to
//! speed on its soft-start without stalling the engine, the baler's shear bolt lets go within 1 % of its 1,500 N·m when
//! the rotor jams, and when the PTO is braked the rotor runs down freely on its overrunning clutch (ISO 500-1;
//! ISO 5673-1; Renius ch. 5).
//!
//! The bench: engine (3 kg·m², **estimate**) → PTO clutch and 2,000:540 gear → stub (0.05 kg·m²) with its brake →
//! shear bolt → implement driveline (0.05 kg·m²) → overrunning clutch → rotor (40 kg·m², its drag 2 N·m·s/rad, an
//! **estimate**). The engine is a governed diesel: a droop line from 600 N·m at 2,000 rpm to none at 8 % above, and
//! its 600 N·m full-load torque below (**estimates** of a 100 kW tractor engine).

use kn_drivetrain::clutch::{Clutch, ClutchSpec, Freewheel, ShearBolt, Stribeck, WetSpec};
use kn_drivetrain::pto::TractorPto;
use kn_drivetrain::{Handle, Shaft};
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals, Seconds, SquareMeters};

use super::rig::Rig;

/// The engine's rated speed, 2,000 rpm, rad/s.
const RATED: f64 = 2000.0 * core::f64::consts::PI / 30.0;
/// Its no-load speed on the droop line.
const NO_LOAD: f64 = 1.08 * RATED;
/// Its full-load torque.
const TMAX: f64 = 600.0;
/// The PTO gear, engine over stub at 540 rpm.
const RATIO: f64 = 2000.0 / 540.0;
/// The rotor's drag.
const DRAG: f64 = 2.0;

fn pack(faces: f64) -> WetSpec {
    WetSpec {
        plates: ClutchSpec {
            faces,
            outer: Meters::new(0.1),
            inner: Meters::new(0.07),
            friction: Stribeck::flat(0.12),
            runaway: KilogramMetersSquared::new(0.0),
        },
        piston: SquareMeters::new(0.01),
        spring: Newtons::new(500.0),
        oil: PascalSeconds::new(0.02),
        gap: Meters::new(1.5e-4),
    }
}

struct Bench {
    rig: Rig,
    engine: Shaft,
    stub: Shaft,
    rotor: Shaft,
    pto: Handle<TractorPto>,
    bolt: Handle<ShearBolt>,
    free: Handle<Freewheel>,
    jam: Handle<Clutch>,
}

/// The bench, the engine at its no-load speed, the PTO off; its clutch's 900 N·m reached over `soft` seconds.
fn bench(soft: f64) -> Bench {
    let mut rig = Rig::new();
    let engine = rig.shaft(3.0, NO_LOAD);
    let (stub, line, rotor) = (rig.shaft(0.05, 0.0), rig.shaft(0.05, 0.0), rig.shaft(40.0, 0.0));
    let pto = TractorPto::new(
        &mut rig.line,
        (engine, stub),
        RATIO,
        (pack(8.0), NewtonMeters::new(900.0)),
        (pack(6.0), NewtonMeters::new(1000.0)),
        Seconds::new(soft),
    );
    let pto = rig.line.add(pto);
    // One M8 class 8.8 bolt in double shear: `A_s` = 36.6 mm² (ISO 898-1), `τ_u = α_v R_m` = 0.6 × 800 MPa (EN 1993-1-8
    // Table 3.4), at the radius that rates it 1,500 N·m.
    let (area, shear) = (36.6e-6, 0.6 * 800e6);
    let radius = 1500.0 / (2.0 * shear * area);
    let bolt = ShearBolt::new(
        &mut rig.line,
        (stub, line),
        2.0,
        Pascals::new(shear),
        SquareMeters::new(area),
        Meters::new(radius),
    );
    let bolt = rig.line.add(bolt);
    let free = Freewheel::new(&mut rig.line, line, Some(rotor));
    let free = rig.line.add(free);
    // A jam: the rotor stopped by a slug of crop, a brake on it that grips at once when it comes.
    let spec = ClutchSpec {
        faces: 2.0,
        outer: Meters::new(0.3),
        inner: Meters::new(0.2),
        friction: Stribeck::flat(0.5),
        runaway: KilogramMetersSquared::new(0.0),
    };
    let jam = Clutch::new(&mut rig.line, rotor, None, spec);
    let jam = rig.line.add(jam);
    rig.line.apply(rotor, 0.0, DRAG);
    Bench { rig, engine, stub, rotor, pto, bolt, free, jam }
}

impl Bench {
    /// One step, the governor setting the engine's torque first.
    fn step(&mut self) {
        let w = self.rig.rate(self.engine);
        let d = TMAX / (NO_LOAD - RATED);
        if w >= RATED {
            self.rig.line.apply(self.engine, d * NO_LOAD, d);
        } else {
            self.rig.line.apply(self.engine, TMAX, 0.0);
        }
        self.rig.step();
    }

    fn pto(&mut self) -> &mut TractorPto {
        self.rig.line.get_mut(self.pto).unwrap()
    }

    /// Engages at 0.5 s and runs to `until` seconds: the engine's least speed.
    fn start(&mut self, until: f64) -> f64 {
        let h = self.rig.h();
        let mut least = f64::INFINITY;
        let mut t = 0.0;
        while t < until {
            if (t - 0.5).abs() < 0.5 * h {
                self.pto().engage();
            }
            self.step();
            least = least.min(self.rig.rate(self.engine));
            t += h;
        }
        least
    }
}

/// Soft-started (the clutch's pressure ramped toward its 900 N·m over 12 s, full once it locks: about 75 N·m/s on the
/// engine's side, an **estimate**), the baler reaches 540 rpm (its clutch locked once, the rotor at the engine's speed
/// over the gear) with the engine never below 95 % of its rated speed, on its droop line, and the bolt whole. Dumped
/// (no ramp), the same clutch shears the bolt.
#[test]
fn dt_07_a_soft_start_brings_the_baler_up_without_stalling() {
    let mut soft = bench(12.0);
    let least = soft.start(8.0);
    let (e, r) = (soft.rig.rate(soft.engine), soft.rig.rate(soft.rotor));
    let clutch = soft.rig.line.get(soft.pto).unwrap().clutch().plates();
    eprintln!(
        "soft: engine least {least:.2} rad/s ({:.3} of rated); rotor {:.2} rpm; engine {:.2} rpm; flips {}",
        least / RATED,
        r * 30.0 / core::f64::consts::PI,
        e * 30.0 / core::f64::consts::PI,
        clutch.flips()
    );
    assert!(clutch.sticking() && clutch.flips() == 1, "the clutch locks once");
    assert!((r * RATIO / e - 1.0).abs() < 1e-6, "the rotor turns with the engine over the gear");
    assert!(least > 0.95 * RATED, "the engine sagged to {least}");
    assert!(r * 30.0 / core::f64::consts::PI > 540.0, "at least 540 rpm on the droop line");
    let peak = soft.rig.line.get(soft.bolt).unwrap().peak().value();
    eprintln!("soft: the bolt's peak {peak:.1} N·m");
    assert!(!soft.rig.line.get(soft.bolt).unwrap().sheared(), "the soft start keeps the bolt");
    let mut dumped = bench(0.0);
    dumped.start(2.0);
    assert!(dumped.rig.line.get(dumped.bolt).unwrap().sheared(), "a dumped clutch shears the bolt");
}

/// With the baler running, its rotor jams: the bolt carries the shock up to its rating and shears there, within 1 %
/// of 1,500 N·m, the PTO clutch never slipping (the bolt protects it and the engine); the engine stays governed.
#[test]
fn dt_07_the_shear_bolt_lets_go_at_its_rating() {
    let mut b = bench(12.0);
    b.start(8.0);
    let rating = b.rig.line.get(b.bolt).unwrap().strength().value();
    let jam = b.rig.line.get_mut(b.jam).unwrap();
    jam.set_clamp(Newtons::new(1e6));
    let mut least = f64::INFINITY;
    for _ in 0..240 {
        b.step();
        least = least.min(b.rig.rate(b.engine));
    }
    let bolt = b.rig.line.get(b.bolt).unwrap();
    let clutch = b.rig.line.get(b.pto).unwrap().clutch().plates();
    eprintln!(
        "bolt rating {rating:.3} N·m, peak {:.3}, sheared {}; clutch flips {}; engine least {least:.2}; rotor {:.3e}",
        bolt.peak().value(),
        bolt.sheared(),
        clutch.flips(),
        b.rig.rate(b.rotor)
    );
    assert!((rating / 1500.0 - 1.0).abs() < 1e-12);
    assert!(bolt.sheared(), "the bolt shears");
    assert!((bolt.peak().value() / 1500.0 - 1.0).abs() < 1e-2, "peak {}", bolt.peak().value());
    assert!(clutch.sticking() && clutch.flips() == 1, "the PTO clutch never slipped");
    assert!(least > 0.95 * RATED, "engine {least}");
    assert!(b.rig.rate(b.rotor).abs() < 1e-6, "the rotor is stopped");
}

/// Braked, the stub stops in under a second while the rotor overruns its clutch, which carries nothing: the rotor
/// runs down on its own drag alone, `ω_n = ω_0 / (1 + c h / J)ⁿ` (the drag's implicit step), to 1e-9.
#[test]
fn dt_07_the_rotor_coasts_freely_when_the_pto_brakes() {
    let mut b = bench(12.0);
    b.start(8.0);
    b.pto().disengage();
    let (w0, h) = (b.rig.rate(b.rotor), b.rig.h());
    let mut stopped = None;
    for n in 1..=480_u32 {
        b.step();
        let free = b.rig.line.get(b.free).unwrap();
        assert!(!free.locked(), "the overrunning clutch carried {} N·m", free.torque().value());
        let want = w0 / (1.0 + DRAG * h / 40.0).powi(i32::try_from(n).unwrap());
        assert!((b.rig.rate(b.rotor) / want - 1.0).abs() < 1e-9, "rotor {} against {want}", b.rig.rate(b.rotor));
        if stopped.is_none() && b.rig.rate(b.stub).abs() < 1e-6 {
            stopped = Some(f64::from(n) * h);
        }
    }
    eprintln!("stub stopped after {stopped:?} s; rotor {:.3} of its start", b.rig.rate(b.rotor) / w0);
    assert!(stopped.is_some_and(|t| t < 1.0), "the brake stops the stub");
}

/// A stub geared to a 540 rpm gear on its engine or to its wheels, three turns of the stub a metre (the rear wheels' shaft
/// of 0.8 m radius: `3 · 2π · 0.8` = 15.08 stub turns a wheel turn). On the wheels it turns three times a metre at 1 and
/// at 2 m/s, and backwards in reverse. Moved to the engine's gear while it turns, its dogs grind, dragging its 40 kg·m²
/// implement round from its 18.8 rad/s backwards at 60 N·m, `(56.5 + 18.8 − 5) · 40 / 60` = 46.9 s until they drop in; and
/// off its engine's shaft it stops when that does.
#[test]
fn a_stub_geared_to_the_wheels_turns_by_the_metre_and_grinds_into_a_gear_turning_unlike_it() {
    use core::f64::consts::TAU;
    use kn_drivetrain::pto::GearedPto;
    let mut rig = Rig::new();
    let (engine, wheels, stub) = (rig.shaft(3.0, RATED), rig.shaft(500.0, 0.0), rig.shaft(40.0, 0.0));
    let radius = 0.8;
    let turns = 1.0 / (3.0 * TAU * radius);
    let pto = GearedPto::new(&mut rig.line, stub, &[(engine, RATIO), (wheels, turns)], NewtonMeters::new(60.0));
    let pto = rig.line.add(pto);
    rig.line.apply(engine, 1e5 * RATED, 1e5);
    rig.line.get_mut(pto).unwrap().select(Some(1));
    for speed in [1.0, 2.0, -1.0] {
        rig.line.apply(wheels, 1e6 * speed / radius, 1e6);
        for _ in 0..240 {
            rig.step();
        }
        let per_metre = rig.rate(stub) / TAU / speed;
        assert_eq!(rig.line.get(pto).unwrap().engaged(), Some(1));
        assert!((per_metre - 3.0).abs() < 1e-3, "{per_metre} turns a metre at {speed} m/s");
    }
    let from = rig.rate(stub);
    rig.line.get_mut(pto).unwrap().select(Some(0));
    let mut steps = 0_u32;
    while rig.line.get(pto).unwrap().engaged().is_none() {
        rig.step();
        steps += 1;
    }
    let took = f64::from(steps) * rig.h();
    let want = (RATED / RATIO - from - 5.0) * 40.0 / 60.0;
    eprintln!("in after {took:.2} s of grinding (by hand {want:.2}), {:.0} rad", rig.line.get(pto).unwrap().ground());
    assert!((took / want - 1.0).abs() < 0.01);
    rig.step();
    assert!((rig.rate(stub) - RATED / RATIO).abs() < 0.02, "{} rad/s", rig.rate(stub));
    rig.line.apply(engine, 0.0, 1e5);
    for _ in 0..240 {
        rig.step();
    }
    assert!(rig.rate(stub).abs() < 0.01, "off a shaft that stands it turns at {}", rig.rate(stub));
}
