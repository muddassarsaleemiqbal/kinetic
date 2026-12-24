//! Breath under water, and drowning (`person.md` §9.3; `docs/decisions.md` §961): the airway of [`kn_person_physio::Airway`], stepped with whether the
//! mouth is under the water last put on the body, at what the person is doing.
//!
//! One who passes out goes limp, whatever they were at; with the mouth in the air again in time they come round by themselves and get up. Once the
//! heart has stopped they stay out until they are brought round ([`Person::come_round`]). Water in the lungs takes their air's place, so
//! a drowned body sinks: [`LUNGS`] of the chest's volume is gone once they are full.

use kn_person_balance::fall::GOOD;
use kn_person_body::Segment;
use kn_person_physio::{Airway, crush};
use kn_physics::World;
use kn_units::{Seconds, Watts};

use crate::rig::Person;
use crate::step::Gait;

/// The metabolic rate for each kg of body, W/kg, lying limp, standing, treading water, walking or getting up, and at the crawl: 0.9, 1.3, 3.5, 4.5 and 7 times rest's
/// 1.2 (the Compendium of Physical Activities' multiples for water, recalled, not looked up).
const LIMP: f64 = 1.1;
const STANDS: f64 = 1.6;
const TREADS: f64 = 4.2;
const WALKS: f64 = 5.4;
const CRAWLS: f64 = 8.4;
/// The air that breathed water takes the place of, m³: 22 mL a kilogram, which few of the drowned breathe in more than (Modell, recalled, not looked up).
const LUNGS: f64 = 1.8e-3;

/// A person's airway, and whether it is what put them out.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Drowning {
    airway: Airway,
    put_out: bool,
}

impl Person {
    /// The person's breath under water, and whether they are drowning.
    #[must_use]
    pub const fn airway(&self) -> &Airway {
        &self.drowning.airway
    }

    /// Moves the breath on by a step of the world: passing out, and coming round.
    pub(crate) fn breathe(&mut self, world: &World) {
        let under = self.afloat(world).is_some_and(|level| self.mouth(world) < level);
        let work = self.effort() * self.layout.build.mass().value();
        let dt = Seconds::new(world.settings().step.value());
        // A load lying on the chest takes its share of the breath, as water takes all of it.
        self.drowning.airway.crushed(crush::breathes(self.pressed()));
        self.drowning.airway.step((under, !self.is_out()), Watts::new(work), dt);
        let (out, before) = (self.drowning.airway.out(), self.drowning.put_out);
        if out && !before && !self.is_out() {
            self.drowning.put_out = true;
            self.put_out(GOOD);
        } else if before && !out {
            self.come_round();
        }
    }

    /// Forgets all want of breath: someone brought the person round.
    pub(crate) fn breathes_again(&mut self) {
        self.drowning = Drowning::default();
    }

    /// The volume of air that water has taken the place of in `segment`, m³.
    pub(crate) fn flooded(&self, segment: Segment) -> f64 {
        if segment == Segment::Torso { LUNGS * self.drowning.airway.flooded() } else { 0.0 }
    }

    /// The metabolic rate for each kg of body now, W/kg.
    fn effort(&self) -> f64 {
        if self.is_out() {
            LIMP
        } else if self.is_swimming() {
            if self.is_crawling() { CRAWLS } else { TREADS }
        } else if self.walk.is_some() || self.getup.is_some() || self.gait != Gait::Standing {
            WALKS
        } else {
            STANDS
        }
    }
}
