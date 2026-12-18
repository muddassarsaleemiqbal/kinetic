//! Leaning into a support that holds the body up (PER-02 (e)'s tether at the waist).
//!
//! A person leaning forward into a tether keeps the body straight and lets the ankles go: the tether, not the
//! ankles, holds the lean. So every joint holds its rest at full stiffness, each ankle passes no torque (its pitch
//! slack, as a standing ankle's is) and no step is called. Past the end of the ankles' dorsiflexion their stops
//! ([`crate::stop`]) carry the shank, and a deeper lean lifts the heels: the body turns over the toes. Released, the
//! balance law ([`Person::balance_posture`]) takes over from rest, the ankles' torques rising from none through
//! their low-pass (`docs/decisions.md` §400).

use kn_math::DVec3;

use crate::hold::Posture;
use crate::rig::Person;
use crate::step::Gait;

impl Person {
    /// The posture of a person leaning into a support that holds them: the body straight at rest, the ankles
    /// slack, no balance law and no step. The ankles' torques are taken as none from here, so the law's torque
    /// rises from none once released.
    #[must_use]
    pub fn leaning_posture(&mut self) -> Posture {
        self.gait = Gait::Standing;
        self.pike = (0.0, 0.0);
        self.rise = None;
        self.sink = 0.0;
        self.ankle_torques = [Some(DVec3::ZERO); 2];
        Posture { ankle_torques: [Some(DVec3::ZERO); 2], ..Posture::default() }
    }
}
