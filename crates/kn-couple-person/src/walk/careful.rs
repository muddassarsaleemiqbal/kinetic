//! Walking where the ground holds the boots poorly (`person-body-balance.md` §2.2, `docs/decisions.md` §966).
//!
//! A walking step throws the free leg forward and the body from one foot over to the other, and both take grip: on a floor of
//! half a dry one's the boot that stands slides from under it. So the slicker the ground ([`Person::grip`]), the slower
//! and shorter the steps ([`kn_person_motion::Cadence::gripped`]), and under [`ICY`] they are no walk's at all: the person goes as they step to a spot
//! ([`super::spot`]), one foot after the other, the body over the one that stays before the other lifts.
//!
//! People look where they are going, and ice they see ([`Ground::grip`]) they walk up to and stop, and step onto the same way.
//! What nobody could see takes their feet from under them, as it does anyone's.

use kn_math::{DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_motion::gait::plan::Ground;
use kn_physics::World;
use kn_units::MetersPerSecond;

use crate::rig::Person;

/// The grip under which a person goes a careful step at a time (tried, §966).
const ICY: f64 = 0.29;
/// How far ahead the place lies that they step toward, m: farther than one step goes.
const ONWARD: f64 = 0.4;
/// How far ahead they look for it, m, and as much farther over their speed, s: a walk takes a step and a half to stop
/// (estimates, §966). And how far apart they look, m.
const LOOKS: f64 = 1.0;
const LOOKS_ON: f64 = 0.8;
const APART: f64 = 0.2;
/// How still, m/s, and how near the middle between the feet across the way, m, the body is before they walk on (tried, §966):
/// set off any sooner, one walk in twenty-four drifted off to a side and fell.
const CALM: (f64, f64) = (0.04, 0.015);
/// The share of the ground's hold that a wind takes from which nobody steps on over ice (tried, §1593: of 96 who cross ice of 0.1, 3 fall
/// at a seventh of it, 5 m/s, for half a minute, 8 at 0.28 and 46 at 0.42, and none who stand and wait).
const BLOWN: f64 = 0.25;

impl Person {
    /// Whether the ground is as slick as ice is.
    pub(crate) fn on_ice(&self) -> bool {
        self.footing() < ICY
    }

    /// The least grip of what the boots stand on and what they see they come to.
    pub(super) fn footing(&self) -> f64 {
        det::min(self.grip(), self.soles.sees.unwrap_or(f64::INFINITY))
    }

    /// Looks at the ground on the way `toward` of one who walks at `speed`.
    pub(super) fn looks_ahead(&mut self, world: &World, toward: DVec3, speed: MetersPerSecond, ground: &impl Ground) {
        let c = self.centre_of_mass(world).0;
        let far = LOOKS + LOOKS_ON * speed.value();
        let at = (0_u32..=20).map(|i| f64::from(i) * APART).take_while(|d| speed.value() > 0.0 && *d <= far);
        let seen = at.filter_map(|d| ground.grip(c.x + toward.x * d, c.z + toward.z * d));
        self.soles.sees = seen.reduce(det::min);
        let treads = speed.value() > 0.0 && self.on_ice();
        self.soles.careful = treads || (self.soles.careful && (self.is_turning() || !self.is_calm(world)));
    }

    /// Whether they stand still over the middle between their feet, to set off walking from.
    fn is_calm(&self, world: &World) -> bool {
        let (c, v) = self.centre_of_mass(world);
        let across = DVec3::Y.cross(self.facing());
        (v - self.support.velocity).length() < CALM.0
            && self.ankles(world).is_none_or(|mid| (c - mid).dot(across).abs() < CALM.1)
    }

    /// Whether what they lean against, a wind, takes more than [`BLOWN`] of what the ground holds them with.
    fn is_blown(&self) -> bool {
        self.support.feed.length() > BLOWN * self.footing() * G
    }

    /// Where someone asked to go toward `asked` at `speed` steps to instead of walking there; done with it, where they bring
    /// their feet side by side, for no walk sets off well from a long stance; none off the ice. In a wind that takes
    /// too much of their grip ([`BLOWN`]) they go no farther over it and stand.
    pub(super) fn treads_on(&self, world: &World, asked: DVec3, speed: MetersPerSecond) -> Option<DVec3> {
        if !self.soles.careful {
            return None;
        }
        let onward = if speed.value() > 0.0 && self.on_ice() && !self.is_blown() { ONWARD } else { 0.0 };
        self.ankles(world).map(|mid| mid + asked * onward)
    }
}
