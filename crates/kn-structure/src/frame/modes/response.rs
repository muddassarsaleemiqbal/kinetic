//! A group's modes driven in time: each mode a damped oscillator `q̈ + 2ζω q̇ + ω² q = p(t)` on its modal force,
//! stepped exactly for a force held over the step (the zero-order hold: the damped free vibration about the step's
//! static displacement; Chopra, *Dynamics of Structures*, 4th ed., 2012, chapter 2 and §5.2, the exact solution for
//! an excitation interpolated over each step). Its part above the static response, `q − p/ω²`
//! times the mode's member loads, is what the structure's motion adds to a check's static loads.

use kn_math::DVec3;
use kn_units::Seconds;

use super::Mode;
use crate::JointLoad;
use crate::frame::Load;

/// The damping ratio of welded steel structure, in the 1 to 3 % the design gives (`damage-wear-structure.md` §7.2;
/// Chopra, table 11.2.1, after Newmark & Hall, gives 2 to 3 % for welded steel at working stress).
pub const DAMPING: f64 = 0.02;

/// The modes' states: each mode's displacement `q`, velocity `q̇` and the modal force last applied.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Response {
    state: Vec<(f64, f64, f64)>,
}

impl Response {
    /// Its modes; none until [`Response::new`] is given some.
    #[must_use]
    pub fn len(&self) -> usize {
        self.state.len()
    }

    /// Whether it has no modes.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.state.is_empty()
    }

    /// At rest, for `modes`.
    #[must_use]
    pub fn new(modes: &[Mode]) -> Self {
        Self { state: vec![(0.0, 0.0, 0.0); modes.len()] }
    }

    /// At rest under `loads` on the frame turning at `omega` (group frame), as a group starts when it spawns or wakes
    /// (`damage-wear-structure.md` §7.2 (3)): each mode at its static response `p / ω²`, still. Started undeformed
    /// instead, it would ring as if its loads had been dropped on it.
    #[must_use]
    pub fn resting(modes: &[Mode], (loads, omega): (&[Load], DVec3)) -> Self {
        let forces: Vec<f64> = modes.iter().map(|m| m.force(loads, omega)).collect();
        Self::resting_on(modes, &forces)
    }

    /// At rest with each mode's force at `forces` ([`Mode::force`]): [`Response::resting`] from modal forces.
    #[must_use]
    pub fn resting_on(modes: &[Mode], forces: &[f64]) -> Self {
        let state = modes
            .iter()
            .zip(forces)
            .map(|(m, &p)| (if m.omega > 0.0 { p / (m.omega * m.omega) } else { 0.0 }, 0.0, p))
            .collect();
        Self { state }
    }

    /// One step of `h` with `loads` held over it (group frame) on the frame turning at `omega` (rad/s, group frame),
    /// damping ratio `zeta` (clamped to `[0, 0.99]`).
    pub fn step(&mut self, modes: &[Mode], (loads, omega): (&[Load], DVec3), h: Seconds, zeta: f64) {
        let forces: Vec<f64> = modes.iter().map(|m| m.force(loads, omega)).collect();
        self.drive(modes, &forces, h, zeta);
    }

    /// One step of `h` with each mode's force held at `forces` over it ([`Mode::force`]), damping ratio `zeta`
    /// (clamped to `[0, 0.99]`).
    pub fn drive(&mut self, modes: &[Mode], forces: &[f64], h: Seconds, zeta: f64) {
        let (h, zeta) = (h.value(), zeta.clamp(0.0, 0.99));
        for ((mode, (q, v, p)), &force) in modes.iter().zip(&mut self.state).zip(forces) {
            let w = mode.omega;
            *p = force;
            if w <= 0.0 || h <= 0.0 {
                continue;
            }
            let (sigma, wd) = (zeta * w, w * (1.0 - zeta * zeta).sqrt());
            let x0 = *q - *p / (w * w);
            let (e, c, s) = (libm::exp(-sigma * h), libm::cos(wd * h), libm::sin(wd * h));
            let x = e * (x0 * c + (*v + sigma * x0) / wd * s);
            *v = e * (*v * c - (w * w * x0 + sigma * *v) / wd * s);
            *q = x + *p / (w * w);
        }
    }

    /// Mode `k`'s displacement `q`, zero past the modes.
    #[must_use]
    pub fn displacement(&self, k: usize) -> f64 {
        self.state.get(k).map_or(0.0, |s| s.0)
    }

    /// Each mode's displacement above its static response to the last step's loads, `q − p/ω²`.
    pub fn excess<'a>(&'a self, modes: &'a [Mode]) -> impl Iterator<Item = f64> + 'a {
        modes
            .iter()
            .zip(&self.state)
            .map(|(m, &(q, _, p))| if m.omega > 0.0 { q - p / (m.omega * m.omega) } else { 0.0 })
    }

    /// Adds to `members` (one a beam, in the frame's order) what the modes' motion adds to the static loads: each
    /// mode's excess times its member loads.
    pub fn add_to(&self, modes: &[Mode], members: &mut [JointLoad]) {
        for (mode, x) in modes.iter().zip(self.excess(modes)) {
            if x == 0.0 {
                continue;
            }
            for (out, m) in members.iter_mut().zip(&mode.members) {
                out.force += m.force * x;
                out.moment += m.moment * x;
            }
        }
    }
}
