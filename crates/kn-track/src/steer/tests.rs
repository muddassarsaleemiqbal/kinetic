//! TR-03 (`tracks.md` §8): the shoe belt's turning moment in a pivot turn against `μ_t W L / 4` (3 %), and the shift
//! of the turn's centre under a lateral load against `L F_c / (2 μ_t W)` (10 %); the thrusts by hand.

use kn_terrain_contact::{ShearLocal, SurfaceClass};
use kn_terrain_soil::SoilKind;
use kn_units::{Meters, MetersPerSecond, Newtons, PascalsPerMeter, Seconds};

use super::*;
use crate::shoe::{Belt, Plate, Wrench, sinkage};

const RUN: f64 = 3.6;
const LOAD: f64 = 20_000.0 * 9.806_65 / 2.0;

struct Ground {
    soil: ShearLocal,
    plate: Plate,
    edge: Meters,
    unit_weight: PascalsPerMeter,
}

fn loam() -> Ground {
    let s = SoilKind::Loam.params();
    let soil = ShearLocal {
        cohesion: s.cohesion,
        friction: s.friction,
        modulus: s.shear_modulus,
        residual: 1.0,
        adhesion: s.adhesion,
    };
    let plate =
        Plate { width: Meters::new(0.6), pitch: Meters::new(0.19), grouser: Meters::new(0.05), rigid_friction: 0.5 };
    let z = sinkage(&s.sinkage, plate.width, Meters::new(RUN), Newtons::new(LOAD));
    Ground {
        soil,
        plate,
        edge: z + plate.grouser,
        unit_weight: PascalsPerMeter::new(s.bank_density.value() * 9.806_65),
    }
}

impl Ground {
    /// A shoe's strengths along and across at contact fraction `w` under uniform pressure.
    fn strength(&self, w: f64) -> [Newtons; 2] {
        let n = Newtons::new(LOAD / RUN * self.plate.pitch.value() * w);
        let class = SurfaceClass::Deformable;
        [
            self.plate.strength(&self.soil, class, w, n),
            self.plate.across(&self.soil, class, (w, n), (self.edge, self.unit_weight)),
        ]
    }

    /// The coefficient of lateral resistance `μ_t`: a whole shoe's strength across over its load.
    fn lateral(&self) -> f64 {
        self.strength(1.0)[1].value() / (LOAD / RUN * self.plate.pitch.value())
    }

    /// The run's wrench in steady state with the belt moving at `belt` and each shoe sliding across at
    /// `ω (x − s₀)`, `x` forward of the run's middle.
    fn turn(&self, belt: f64, spin: f64, centre: f64) -> Wrench {
        let mut run = Belt::new(Meters::new(RUN), self.plate.pitch).unwrap();
        let h = 1.0 / 240.0;
        let steps = (0..).find(|k| f64::from(*k) * belt.abs() * h > RUN + 1.0).unwrap_or(1);
        for _ in 0..steps {
            run.advance(Meters::new(belt * h), Seconds::new(h), self.soil.modulus, |s| {
                [MetersPerSecond::new(0.0), MetersPerSecond::new(spin * (RUN / 2.0 - s.value() - centre))]
            });
        }
        run.wrench(self.soil.modulus, self.soil.residual, |_, w| self.strength(w))
    }
}

#[test]
fn tr03_the_pivot_turns_moment_is_steilings() {
    let g = loam();
    let mu = g.lateral();
    // A pivot turn at 0.3 rad/s on tracks 2.4 m apart: the belts run at ω B / 2.
    let w = g.turn(0.36, 0.3, 0.0);
    let want = pivot_moment(mu, Newtons::new(LOAD), Meters::new(RUN));
    println!("μ_t {mu:.3}: moment {:.0} N·m against {want:.0} N·m, side force {:.1} N", -w.moment, w.force[1].value());
    assert!((-w.moment / want - 1.0).abs() < 0.03, "{} against {want}", -w.moment);
    // A single run is not balanced sideways: a shoe carries its shear from where it touched down, so the half it
    // reaches second lags (Wong & Chiang, "A general theory for skid steering of tracked vehicles on firm ground",
    // Proc. IMechE D 215, 2001). The other track's belt runs the other way and lags the other way: the pair cancels.
    let back = g.turn(-0.36, 0.3, 0.0);
    // The two runs' shoes stand at different phases, so they agree to the discreteness of one shoe (1 %).
    assert!((back.moment / w.moment - 1.0).abs() < 0.01, "{} against {}", back.moment, w.moment);
    let (f, b) = (w.force[1].value(), back.force[1].value());
    assert!((f + b).abs() < 0.01 * f.abs(), "{b} against {f}");
}

/// The centre `s₀` at which a slow tight turn's run holds the lateral load `side`.
fn centre(g: &Ground, side: f64) -> f64 {
    let (mut lo, mut hi) = (-RUN / 2.0, RUN / 2.0);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if g.turn(0.36, 0.3, mid).force[1].value() < side { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

#[test]
fn tr03_a_lateral_load_shifts_the_turns_centre_forward() {
    // A lateral load (a side slope's pull, or the centrifugal m V ω) is met by moving the turn's centre forward,
    // so more of the run slides outward: by L ΔF / (2 μ_t W) once the shoes slide at their strength. The shift is
    // taken from the unloaded run's own centre, which its shear memory puts off the middle (see the pivot test).
    let g = loam();
    let mu = g.lateral();
    let free = centre(&g, 0.0);
    for share in [0.1, 0.2] {
        let side = Newtons::new(LOAD * share);
        let got = centre(&g, side.value()) - free;
        let want = icr_shift(Meters::new(RUN), side, mu, Newtons::new(LOAD)).value();
        println!("load {share} W: centre {got:.3} m forward of the unloaded {free:.3} m, against {want:.3} m");
        assert!((got / want - 1.0).abs() < 0.10, "{got} against {want}");
    }
}

#[test]
fn tr03_the_thrusts_by_hand() {
    let (o, i) = thrusts(Newtons::new(8000.0), 60_000.0, Meters::new(2.4));
    assert_eq!((o.value(), i.value()), (4000.0 + 25_000.0, 4000.0 - 25_000.0));
    assert_eq!(thrusts(Newtons::new(1.0), 1.0, Meters::new(0.0)).0.value(), 0.0);
}
