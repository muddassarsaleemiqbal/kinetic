//! A wheelset's treads wearing to a profile as they roll (`rail.md` §1.1's wear state; `kn_rail::worn`).
//!
//! Each contact, tread and flange alike, takes off the steel its own work on its rail does, `T γ`: its creep forces by
//! its slip over the rail for each metre rolled. The spin creep's small moment, which the rows leave out
//! (`decisions.md` §318), is left out of the work too, and so are the rail's own wear and what a locked slide grinds,
//! which is a flat (`flats.rs`).

use kn_physics::World;
use kn_rail::table::{ContactTable, Pair};
use kn_rail::worn::{STEEL, Worn, rolled_off};
use kn_units::{Meters, Pascals, SquareMeters};
use libm::sqrt;

use super::wheelset::Wheelset;

/// The least a wheelset rolls in a step to wear by it, m: standing, it wears nothing.
const ROLLS: f64 = 1e-6;

impl Wheelset {
    /// After [`Self::finish`]: wears both wheels' profiles by the last step, taken `times` over. A wheel lasts some
    /// hundreds of thousands of kilometres, so a world that is to show it worn lets each metre stand for many.
    ///
    /// Its rows go on reading the table they are given: [`Self::profile`] makes the worn wheelset's own, now and then,
    /// as the wear adds up.
    pub fn wear_profile(&mut self, world: &World, times: f64) {
        let Some(pose) = world.pose(self.axle.body) else { return };
        if self.derailed || self.ran < ROLLS || !times.is_finite() || times <= 0.0 {
            return;
        }
        let axis = pose.rotation * self.axle.axis;
        let speed = self.speed;
        for (wheel, worn) in self.wheels.iter().zip(&mut self.worn) {
            for state in wheel.patches.iter().map(|p| &p.state) {
                let ground = state.ground;
                if ground.radius <= 0.0 || ground.long <= 0.0 || state.load <= 0.0 {
                    continue;
                }
                let [t, s] = state.force;
                let [wx, wy] = state.slip;
                let area = core::f64::consts::PI * ground.long * ground.wide;
                // The forces' work for each metre rolled, on the patch it is done on.
                let work = (t * wx + s * wy).abs() / speed / area;
                let volume = rolled_off(Pascals::new(work)) * area * self.ran * times / STEEL.value();
                let gone = SquareMeters::new(volume / (core::f64::consts::TAU * ground.radius));
                // The patch lies along the wheel's face, which leans from the axle by the contact's angle.
                let [normal, ..] = state.frame;
                let lean = normal.dot(axis);
                let half = ground.wide * sqrt((1.0 - lean * lean).max(0.0));
                worn.rub(Meters::new(state.lever.dot(axis).abs()), Meters::new(half), gone);
            }
        }
    }

    /// What has worn off its left and right wheels.
    #[must_use]
    pub const fn worn(&self) -> &[Worn; 2] {
        &self.worn
    }

    /// The contact table of its worn wheels on `pair`'s rail, `pair` as they came new; `None` where a wheel is worn past
    /// meeting its rail. One table serves both wheels, so it is made of what they have worn on the mean.
    #[must_use]
    pub fn profile(&self, pair: &Pair) -> Option<ContactTable> {
        let [left, right] = &self.worn;
        ContactTable::new(&pair.worn(|x| (left.depth(x) + right.depth(x)) * 0.5))
    }

    /// Turns both wheels to their own profile again on a wheel lathe, as deep as the deeper one's hollow, and returns the
    /// radius it took off.
    pub fn turn_wheels(&mut self) -> Meters {
        let deepest = self.worn.iter().map(|w| w.hollow().value()).fold(0.0, f64::max);
        for worn in &mut self.worn {
            worn.turn(Meters::new(deepest));
        }
        self.treads = Default::default();
        Meters::new(deepest)
    }
}
