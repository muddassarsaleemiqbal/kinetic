//! Cylinders switched off at a light load: their valves are held shut and they get no fuel, so the gas shut in them is only squeezed and
//! let go again. The others take the air that all of them had, so each works harder, against a manifold that is nearer the air's own
//! pressure, and the engine wastes less in pumping its charge past its throttle. A V8 that does it at a fifth of its load burns some
//! 10 to 13 % less (EPA's measurements of an engine that rests any of its eight, SAE 2018-01-0864: 26 % at 1 bar of mean pressure, 13 % at
//! 2, 4 % at 4, more than one that can only rest four).
//!
//! Every other cylinder in the firing order rests, so what is left fires evenly. When they come back is by the manifold's pressure: at
//! the air's own the ones at work can give no more. The bands are **estimates** (`docs/decisions.md` §1165).

use super::cylinder::Cylinder;
use super::io::Inputs;
use super::step::Engine;
use crate::spec::Cylinder as Place;

/// The manifold's pressure over the air's under which the cylinders are rested, and the one with them at rest above which they are
/// woken: what they had doubles when half of them stop drawing.
const BAND: [f64; 2] = [0.42, 0.93];
/// The pressure at the bottom of the stroke that what is shut in settles to, over the crankcase's: what the rings let out while it is squeezed
/// they let back in while it is not, and it is squeezed the harder (estimate: it peaks at some 10 bar).
const SETTLES: f64 = 0.6;
/// The least time between a change and the next, s.
const HOLDS: f64 = 1.0;
/// The crank speeds it is done between, rad/s (about 1,000 and 3,000 rpm), and the least heat of its water, K.
const SPEEDS: [f64; 2] = [105.0, 314.0];
const WARM: f64 = 333.0;

/// The gear that holds valves shut, as it is fitted and as it stands.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Resting {
    /// The cylinders that can rest, by the layout's numbering.
    pub can: Vec<bool>,
    /// Whether it is switched on.
    pub on: bool,
    /// Whether they are at rest now.
    pub resting: bool,
    /// How long that has been so, s.
    since: f64,
}

impl Resting {
    /// Every other cylinder of those that fire as `places` say.
    #[must_use]
    pub fn alternate(places: &[Place]) -> Self {
        let mut can = vec![false; places.len()];
        for (k, p) in places.iter().enumerate() {
            let before = places.iter().filter(|o| o.fire < p.fire - 1e-9).count();
            if let Some(c) = can.get_mut(k) {
                *c = before % 2 == 1;
            }
        }
        Self { can, on: true, resting: false, since: HOLDS }
    }

    /// The share of the cylinders that work.
    #[must_use]
    pub fn working(&self) -> f64 {
        if !self.resting || self.can.is_empty() {
            return 1.0;
        }
        let share = |n: usize| f64::from(u32::try_from(n).unwrap_or(u32::MAX));
        share(self.can.iter().filter(|c| !**c).count()) / share(self.can.len())
    }

    /// Whether cylinder `k` rests from its next stroke on.
    pub(super) fn rests(&self, k: usize) -> bool {
        self.resting && self.can.get(k).copied().unwrap_or(false)
    }

    /// Decides over `dt` with the manifold at `p_intake` and the step's inputs.
    fn decide(&mut self, p_intake: f64, i: &Inputs) {
        self.since += i.dt;
        let load = p_intake / i.p_ambient.max(1.0);
        let [low, high] = SPEEDS;
        let may = self.on && i.fuel_on && i.t_coolant > WARM && (low..high).contains(&i.omega);
        let [rest, wake] = BAND;
        let to = may && load < if self.resting { wake } else { rest };
        // Woken at once; put to rest again only after a while, or a throttle at the band's edge has them changing every turn.
        if to != self.resting && (!to || self.since > HOLDS) {
            (self.resting, self.since) = (to, 0.0);
        }
    }
}

impl Engine {
    /// Fits it with the gear that rests every other cylinder at a light load.
    pub fn fit_resting(&mut self) {
        let g = self.spec.geometry;
        if let Ok(places) = crate::spec::cylinders(self.spec.layout, g.cylinders, g.cycle) {
            self.resting = Some(Resting::alternate(&places));
        }
    }

    /// The step's decision on which cylinders rest.
    pub(super) fn step_resting(&mut self, i: &Inputs) {
        if let Some(r) = &mut self.resting {
            r.decide(self.air.p_intake, i);
        }
    }

    /// The share of its cylinders that work.
    #[must_use]
    pub fn working(&self) -> f64 {
        self.resting.as_ref().map_or(1.0, Resting::working)
    }

    /// Whether cylinder `k` goes to rest at its next stroke.
    pub(super) fn goes_to_rest(&self, k: usize) -> bool {
        self.resting.as_ref().is_some_and(|r| r.rests(k))
    }

    /// What a cylinder that rests has shut in it, kg and K: its own burnt gas, at its walls' heat and [`SETTLES`] of the
    /// crankcase's pressure.
    pub(super) fn shut_in(&self, c: &Cylinder, p: f64) -> (f64, f64) {
        let v = self.table.volume.first().copied().unwrap_or(0.0);
        (SETTLES * p * v / (crate::gas::R * c.wall.max(200.0)), c.wall.max(200.0))
    }
}
