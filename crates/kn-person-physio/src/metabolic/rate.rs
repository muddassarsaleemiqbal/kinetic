//! Walking, running and working: the metabolic rate in watts.

use kn_units::{Kilograms, MetersPerSecond, NewtonMeters, Watts};

/// Above this speed the person runs, and the ACSM running equation replaces Pandolf's walking one, which would
/// give 3,750 W at 5.5 m/s (`person-physiology-camera.md` §1.1). Below it Pandolf holds; the step at the change is
/// real, a walk and a run of one speed costing differently.
pub const RUN_ABOVE: MetersPerSecond = MetersPerSecond::new(2.2);
/// Muscle's efficiency from metabolic to mechanical work, 25 % (Winter, *Biomechanics and Motor Control of Human
/// Movement*, 4th ed., 2009).
pub const MUSCLE_EFFICIENCY: f64 = 0.25;
/// The energy of a litre of oxygen, J: about 5 kcal (ACSM, *Guidelines for Exercise Testing and Prescription*, 9th
/// ed., 2013, its metabolic equations), 4.184 kJ a kcal.
const JOULES_PER_LITRE: f64 = 5.0 * 4_184.0;
/// Resting oxygen uptake, ml/(kg·min): one MET (ACSM 2013).
const RESTING_VO2: f64 = 3.5;
/// The holding cost of a joint torque, W metabolic per N·m held, before muscle's efficiency (estimate, no public
/// source in hand: holding 20 kg at the hands, about 60 N·m over shoulders, elbows and wrists, costs about 100 W
/// above standing).
const ISOMETRIC_PER_NM: f64 = 0.4;

/// How the person rests while not walking: what the body costs doing nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Posture {
    /// Seated, in a cab or on a bench: about 85 W.
    Seated,
    /// Standing, or anything on the feet: about 100 W (`person-physiology-camera.md` §1.1).
    Standing,
}

impl Posture {
    /// The resting metabolic rate.
    #[must_use]
    pub fn basal(self) -> Watts {
        match self {
            Self::Seated => Watts::new(85.0),
            Self::Standing => Watts::new(100.0),
        }
    }
}

/// Walking with a load, by Pandolf, Givoni & Goldman ("Predicting energy expenditure with loads while standing or
/// walking very slowly", *J. Appl. Physiol.* 43(4), 1977):
/// `M = 1.5 W + 2.0 (W + L) (L / W)² + η (W + L) (1.5 v² + 0.35 v G)`, with `W` the body, `L` the load, `v` the speed,
/// `G` the grade in percent and `η` the terrain factor. The equation is fitted on level and uphill ground; a downhill
/// grade is taken as level (estimate, `docs/decisions.md` §460), so going down never costs less than the flat.
#[must_use]
pub fn walking(body: Kilograms, load: Kilograms, speed: MetersPerSecond, grade: f64, terrain: f64) -> Watts {
    let w = body.value().max(1.0);
    let l = load.value().max(0.0);
    let v = speed.value().abs();
    let g = (grade * 100.0).max(0.0);
    let ratio = l / w;
    Watts::new(1.5 * w + 2.0 * (w + l) * ratio * ratio + terrain * (w + l) * (1.5 * v * v + 0.35 * v * g))
}

/// The power of an oxygen uptake of `vo2` ml/(kg·min) by `mass`.
#[must_use]
pub fn oxygen_power(vo2: f64, mass: Kilograms) -> Watts {
    Watts::new(vo2 * mass.value() / 1_000.0 * JOULES_PER_LITRE / 60.0)
}

/// Running, by the ACSM running equation (ACSM 2013): `VO₂ = 0.2 v + 0.9 v G + 3.5` ml/(kg·min) with `v` in m/min
/// and `G` the grade as a fraction, at 5 kcal a litre of oxygen. A carried load runs as more body, and the terrain
/// factor multiplies the moving terms as it does in Pandolf's (both estimates, §460); a downhill grade is level.
#[must_use]
pub fn running(body: Kilograms, load: Kilograms, speed: MetersPerSecond, grade: f64, terrain: f64) -> Watts {
    let per_minute = speed.value().abs() * 60.0;
    let g = grade.max(0.0);
    let vo2 = terrain * (0.2 * per_minute + 0.9 * per_minute * g) + RESTING_VO2;
    oxygen_power(vo2, Kilograms::new(body.value().max(1.0) + load.value().max(0.0)))
}

/// The metabolic rate of moving at `speed` on grade `grade` (rise over run) and terrain factor `terrain`: Pandolf's
/// walking up to [`RUN_ABOVE`], the ACSM running equation above it.
#[must_use]
pub fn locomotion(body: Kilograms, load: Kilograms, speed: MetersPerSecond, grade: f64, terrain: f64) -> Watts {
    if speed.value().abs() > RUN_ABOVE.value() {
        running(body, load, speed, grade, terrain)
    } else {
        walking(body, load, speed, grade, terrain)
    }
}

/// The metabolic cost of holding joint torques whose magnitudes sum to `torque`, before muscle's efficiency.
#[must_use]
pub fn isometric(torque: NewtonMeters) -> Watts {
    Watts::new(ISOMETRIC_PER_NM * torque.value().abs())
}

/// The whole metabolic rate: the larger of rest and locomotion, plus the arms' mechanical and holding power
/// through muscle's efficiency, `M = max(M_basal, M_walk) + (P_mech + P_iso) / 0.25`. The design's `max` over the
/// sum would make light seated work free; the work is added to whichever is larger (§460).
#[must_use]
pub fn total(posture: Posture, locomotion: Watts, mechanical: Watts, holding: Watts) -> Watts {
    let base = posture.basal().max(locomotion);
    base + (mechanical.abs() + holding.abs()) * (1.0 / MUSCLE_EFFICIENCY)
}
