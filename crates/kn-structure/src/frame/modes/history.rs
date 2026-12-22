//! The stress a weld's toe really sees from step to step, to count its fatigue by (`damage-wear-structure.md` §7.2 (2)):
//! the frame's lowest modes ringing at their own displacement, and everything stiffer answering together at the next
//! mode's frequency.
//!
//! A mode's stress is `s q`, `q` its displacement ([`Response`]). What the loads do beyond the modes kept is their static
//! stress less those modes' static part, `σ − Σ s p / ω²` (the mode acceleration method's static correction; Craig and
//! Kurdila, *Fundamentals of Structural Dynamics*, 2nd ed., 2006, §12.4). Taken as it stands, that part follows a step's
//! load at once, and an impact's impulse read as a force over one step (`λ / h`) would be a spike that grows as the step
//! shrinks. No structure answers faster than its modes, so it is driven through an oscillator at the first mode left out,
//! damped as they are: slow loads pass whole, and an impulse `J` rings by `J ω`, whatever the step.

use kn_math::{DVec3, det};
use kn_units::{Meters, Pascals, Seconds};

use super::{Mode, Response};
use crate::{Frame, JointLoad, Member};

/// A place on a beam's surface whose stress along the beam is read: a weld's toe, a hole's edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Toe {
    /// The beam, by its index in the frame.
    pub beam: usize,
    /// How far along it from its middle, towards its second node.
    pub along: Meters,
    /// Where on its section, along the section's y and z from its centre.
    pub fibre: [Meters; 2],
}

impl Toe {
    /// The stress along the beam there, tension positive, under `load` at the beam's middle: `N/A` and both bendings by
    /// the flexure formula (Gere and Goodno, *Mechanics of Materials*, 8th ed., 2013, §5.5 and §6.4).
    #[must_use]
    pub fn stress(&self, member: &Member, load: &JointLoad) -> Pascals {
        let area = member.section.area().value();
        let [iy, iz] = member.section.second_moments().map(kn_units::MetersToFourth::value);
        // The load is the first half's on the second, so its push along x presses; at the toe its moment has the
        // shear's arm from the middle less.
        let moment = load.moment - DVec3::X.cross(load.force) * self.along.value();
        let [y, z] = self.fibre.map(Meters::value);
        Pascals::new(-load.force.x / area - moment.y * z / iy + moment.z * y / iz)
    }
}

/// `ẍ + 2ζω ẋ + ω² x = ω² p` from `(x, ẋ)` over `h` with `p` held, exactly ([`Response`]'s own step, scaled so that `x`
/// settles at `p`).
fn lag((x, v): (f64, f64), p: f64, w: f64, h: f64, zeta: f64) -> (f64, f64) {
    if w <= 0.0 || h <= 0.0 {
        return (p, 0.0);
    }
    let zeta = zeta.clamp(0.0, 0.99);
    let (sigma, wd) = (zeta * w, w * det::sqrt(1.0 - zeta * zeta));
    let x0 = x - p;
    let (e, (s, c)) = (det::exp(-sigma * h), det::sin_cos(wd * h));
    (e * (x0 * c + (v + sigma * x0) / wd * s) + p, e * (v * c - (w * w * x0 + sigma * v) / wd * s))
}

/// The stresses at a frame's toes in time.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StressHistory {
    toes: Vec<(Toe, Member)>,
    /// Each toe's stress in each kept mode's shape, toe by toe, Pa.
    shapes: Vec<Vec<f64>>,
    response: Response,
    /// The first mode left out, rad/s; without one the stiffer part follows the loads at once.
    beyond: Option<f64>,
    /// The toes' static stresses, then the kept modes' forces, each as the stiffer part has it: value and rate.
    lagged: Vec<(f64, f64)>,
    started: bool,
    stresses: Vec<Pascals>,
}

impl StressHistory {
    /// For `toes` of `frame`, whose lowest modes are `modes`: all but the last are kept, and the last sets how fast the
    /// rest answers. A toe on no beam of the frame is left out, so its stress never comes.
    #[must_use]
    pub fn new(frame: &Frame, modes: &[Mode], toes: &[Toe]) -> Self {
        let kept = modes.split_last().map_or(modes, |(_, kept)| kept);
        let toes: Vec<(Toe, Member)> = toes.iter().filter_map(|&t| Some((t, frame.beam(t.beam)?.member))).collect();
        let shapes = toes
            .iter()
            .map(|(t, member)| {
                let load = |m: &Mode| m.members().get(t.beam).copied().unwrap_or_default();
                kept.iter().map(|m| t.stress(member, &load(m)).value()).collect()
            })
            .collect();
        Self {
            lagged: vec![(0.0, 0.0); toes.len() + kept.len()],
            stresses: vec![Pascals::new(0.0); toes.len()],
            toes,
            shapes,
            response: Response::new(kept),
            beyond: modes.last().map(|m| m.omega().value()),
            started: false,
        }
    }

    /// The toes it reads, in the order of its stresses.
    pub fn toes(&self) -> impl Iterator<Item = &Toe> + '_ {
        self.toes.iter().map(|(t, _)| t)
    }

    /// One step of `h` under loads held over it: `statics` gives a beam's load at its middle as the loads would leave it
    /// at rest, and `forces` each mode's force ([`Mode::force`]; `modes` as [`StressHistory::new`] had them). The first
    /// step starts at rest under its loads. Gives each toe's stress at the step's end.
    pub fn step(
        &mut self,
        modes: &[Mode],
        (statics, forces): (impl Fn(usize) -> JointLoad, &[f64]),
        h: Seconds,
        zeta: f64,
    ) -> &[Pascals] {
        let kept = modes.split_last().map_or(modes, |(_, kept)| kept);
        let now = self.toes.iter().map(|(t, m)| t.stress(m, &statics(t.beam)).value());
        let now: Vec<f64> = now.chain(forces.iter().copied().take(kept.len())).collect();
        if !self.started {
            self.started = true;
            self.response = Response::resting_on(kept, forces);
            self.lagged = now.iter().map(|&x| (x, 0.0)).collect();
        }
        self.response.drive(kept, forces, h, zeta);
        for (state, &x) in self.lagged.iter_mut().zip(&now) {
            *state = match self.beyond {
                Some(w) => lag(*state, x, w, h.value(), zeta),
                None => (x, 0.0),
            };
        }
        let (toes, lagged_forces) = self.lagged.split_at(self.toes.len().min(self.lagged.len()));
        for ((out, &(all, _)), shape) in self.stresses.iter_mut().zip(toes).zip(&self.shapes) {
            let ringing: f64 = shape
                .iter()
                .zip(kept)
                .zip(lagged_forces)
                .enumerate()
                .map(|(k, ((s, mode), &(p, _)))| {
                    let w = mode.omega().value();
                    s * (self.response.displacement(k) - p / (w * w))
                })
                .sum();
            *out = Pascals::new(all + ringing);
        }
        &self.stresses
    }
}

#[cfg(test)]
mod tests;
