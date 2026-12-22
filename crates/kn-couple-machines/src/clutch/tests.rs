//! A 330 mm truck clutch launching, held slipping, and worn out.

use kn_drivetrain::Shaft;
use kn_drivetrain::clutch::{ClutchSpec, Cushion, Diaphragm, Release, Stribeck};
use kn_units::{KilogramMetersSquared, Pascals};

use super::*;
use crate::tests::rig::Rig;

const OUTER: Meters = Meters::new(0.165);
const INNER: Meters = Meters::new(0.105);
const AIR: f64 = 313.15;

fn spec(release: Release) -> DryClutchSpec {
    let spring = Diaphragm {
        cone: Meters::new(7.3e-3),
        thickness: Meters::new(4.0e-3),
        outer: Meters::new(0.180),
        inner: Meters::new(0.142),
        load: Meters::new(0.178),
        pivot: Meters::new(0.145),
        modulus: Pascals::new(206e9),
    };
    let set = Meters::new(5.6e-3);
    DryClutchSpec {
        cover: Cover {
            spring,
            set,
            cushion: Cushion { travel: Meters::new(1.0e-3), load: Newtons::new(11e3) },
            fingers: 4.0,
            adjusts: Meters::ZERO,
            release,
        },
        facing: Facing::organic(OUTER, INNER, spring.force(set)),
        plate: Meters::new(0.015),
        flywheel: Meters::new(0.030),
    }
}

/// A crank, a load and the clutch between them.
struct Bench {
    rig: Rig,
    crank: Shaft,
    load: Shaft,
    clutch: Handle<Clutch>,
    dry: DryClutch,
    air: Kelvin,
}

impl Bench {
    fn new(release: Release, (inertia, load): (f64, f64), rate: f64) -> Self {
        let mut rig = Rig::new();
        let (crank, load) = (rig.shaft(inertia, rate), rig.shaft(load, 0.0));
        let make = ClutchSpec {
            faces: 2.0,
            outer: OUTER,
            inner: INNER,
            friction: Stribeck::organic(0.30, 0.28),
            runaway: KilogramMetersSquared::new(1.0),
        };
        let c = Clutch::new(&mut rig.line, crank, Some(load), make);
        let clutch = rig.line.add(c);
        let air = Kelvin::new(AIR).unwrap();
        Self { rig, crank, load, clutch, dry: DryClutch::new(spec(release), clutch, air), air }
    }

    fn step(&mut self, travel: Meters) {
        self.dry.press(&mut self.rig.line, travel);
        self.rig.step();
        let dt = Seconds::new(self.rig.h());
        let speed = RadiansPerSecond::new(self.rig.rate(self.crank));
        self.dry.settle(&self.rig.line, speed, self.air, dt);
    }

    fn torque(&self) -> f64 {
        self.rig.line.get(self.clutch).unwrap().torque().value()
    }

    fn slip(&self) -> f64 {
        self.rig.rate(self.crank) - self.rig.rate(self.load)
    }

    fn face(&self) -> f64 {
        self.dry.face().value() - 273.15
    }
}

/// A launch: a 1.6 kg·m² engine at 150 rad/s making 300 N·m takes up a 7.5 t truck in first (2 kg·m² at the input)
/// over a second of pedal. The clutch locks, its slip's heat is in the iron and the air to a part in a million, the
/// faces end a few kelvin up, and it is as good as new.
#[test]
fn a_launch_warms_the_clutch_a_little() {
    let mut b = Bench::new(Release::Hydraulic, (1.6, 2.0), 150.0);
    let floor = 1.3 * b.dry.cover().bite(Meters::ZERO).value();
    let before = b.dry.heat().value();
    for k in 0..720 {
        b.rig.line.apply(b.crank, 300.0, 0.0);
        let up = (f64::from(k) / 240.0).min(1.0);
        b.step(Meters::new(floor * (1.0 - up)));
    }
    let made = b.rig.line.get(b.clutch).unwrap().slip_energy().value();
    let held = b.dry.heat().value() - before + b.dry.given().value();
    eprintln!("slip {made:.0} J, faces {:.1} °C", b.face());
    assert!(b.slip().abs() < 1e-6, "locked up");
    assert!((held - made).abs() < 1e-6 * made, "{held} J of {made} J");
    assert!((1e4..6e4).contains(&made) && (0.5..40.0).contains(&(b.dry.face().value() - AIR)));
    assert_eq!(b.dry.state(), ClutchState::Sound);
    assert!((b.dry.grip() - 1.0).abs() < 1e-12);
}

/// Held on the pedal against a truck that won't move, a governed engine at 220 rad/s putting 100 kW into it: the
/// faces pass 250 °C in some seconds, the friction falls, the torque with it, and past 320 °C the facing glazes. Let
/// cool, it keeps 70 % of its friction.
#[test]
fn a_clutch_held_slipping_fades_burns_and_stays_weak() {
    let mut b = Bench::new(Release::Hydraulic, (1.6, 1e6), 220.0);
    // Half the pedal: a clamp that carries 450 N·m cool.
    let cover = *b.dry.cover();
    let mut travel = 0.0;
    while cover.clamp(Meters::new(travel), Meters::ZERO).value() * 2.0 * 0.28 * 0.135 > 450.0 {
        travel += 1e-5;
    }
    let (mut faded, mut glazed) = (None, None);
    let mut first = 0.0;
    for k in 0..(20 * 240) {
        let w = b.rig.rate(b.crank);
        b.rig.line.apply(b.crank, 40.0 * 220.0, 40.0);
        b.step(Meters::new(travel));
        if k == 24 {
            first = b.torque().abs();
        }
        assert!(w > 200.0, "the engine holds its speed");
        let t = f64::from(k) / 240.0;
        if b.dry.state() == ClutchState::Fading && faded.is_none() {
            faded = Some(t);
        }
        if b.dry.facing().glazed() && glazed.is_none() {
            glazed = Some(t);
        }
    }
    let (faded, glazed) = (faded.unwrap(), glazed.unwrap());
    let last = b.torque().abs();
    eprintln!(
        "{first:.0} N·m, fades at {faded:.1} s, glazes at {glazed:.1} s, then {last:.0} N·m at {:.0} °C",
        b.face()
    );
    eprintln!("each facing worn {:.3} mm", b.dry.facing().worn().value() * 1e3);
    assert!((430.0..470.0).contains(&first), "{first}");
    assert!((2.0..12.0).contains(&faded) && glazed > faded && last < 0.5 * first);
    for _ in 0..(12 * 3600) {
        b.dry.settle(&b.rig.line, RadiansPerSecond::new(100.0), b.air, Seconds::new(1.0));
    }
    assert!((b.dry.face().value() - AIR).abs() < 1.0);
    assert_eq!(b.dry.state(), ClutchState::Glazed);
    assert!((b.dry.grip() - 0.7).abs() < 1e-9, "{}", b.dry.grip());
}

/// Worn 0.45 mm a side, a plain cover on a rod whose play nobody has taken up holds the clutch part released with the
/// pedal up, so 600 N·m slips it; on a hydraulic release, worn 1.4 mm, the spring has only gone over its peak and it holds.
#[test]
fn a_worn_clutch_on_a_rod_slips_with_the_pedal_up() {
    let rod = Release::Rod(Meters::new(2e-3));
    for (release, worn, slips) in [(rod, 0.45e-3, true), (Release::Hydraulic, 1.4e-3, false)] {
        let mut b = Bench::new(release, (1.6, 20.0), 0.0);
        let warm = Kelvin::new(AIR).unwrap();
        while b.dry.facing().worn().value() < worn {
            b.dry.facing_mut().slip(Joules::new(1e6), warm);
        }
        for _ in 0..240 {
            b.rig.line.apply(b.crank, 600.0, 0.0);
            b.step(Meters::ZERO);
        }
        let holds = b.dry.holds(&b.rig.line).value();
        eprintln!("{release:?}: holds {holds:.0} N·m, slip {:.1} rad/s", b.slip());
        assert_eq!(b.slip() > 10.0, slips);
    }
}
