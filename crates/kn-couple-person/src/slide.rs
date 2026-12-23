//! Sliding down a slope too steep to stand on, sitting (`person-body-balance.md` §2.4; `docs/decisions.md` §1218).
//!
//! A slope steeper than a boot's friction holds nobody: whoever stands on it goes down it. They sit into it: the hips go down and back onto the slope behind them,
//! the knees stay bent over feet flat ahead, the trunk leans back and both hands go down beside and behind. Boots, seat and hands then rub on the slope, each by its own
//! contact, and that friction alone is what slows them: `g (sin θ − μ cos θ)` along it. At its foot they come to rest and get up ([`Person::gets_up_again`]).

use kn_math::{DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_physics::World;

use crate::hold::Posture;
use crate::leg::{Bend, Leg};
use crate::rig::Person;

/// How far each knee is up off the line from the hip to the ankle, seen from the slope: the thigh's angle over it and the shank's under it, rad (estimate: 35°, the knees
/// give over a bump and do not lock).
const RAISED: f64 = 0.61;
/// The trunk's lean back from square to the slope, and so of the hands behind, rad (estimate: 10° short of upright on 35°).
const BACK: f64 = 0.30;
/// The arms: down and back from the trunk, out from it, and the elbows' bend, rad (estimates).
const ARMS: [f64; 3] = [0.75, 0.30, 0.25];
/// How long sitting down into the slope takes, s (estimate: half a second faster than onto a chair, for the slope behind is near).
const SITS: f64 = 0.7;
/// The drives' share of their standing stiffness, sat down: enough to keep the knees bent, not to throw the body over a bump (estimate).
const GIVES: f64 = 0.5;

/// A slide under way.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slide {
    /// How far down onto the slope they have sat, 0 to 1.
    pub sat: f64,
}

impl Person {
    /// The posture of a slide down a slope `steep` rad steep, `down` its way down (horizontal, unit), and the slide gone on by a step of `world`: first the hips go down onto it. They face down it.
    pub fn sliding_posture(&self, world: &World, slide: &mut Slide, (steep, down): (f64, DVec3)) -> Posture {
        slide.sat = det::min(slide.sat + world.settings().step.value() / SITS, 1.0);
        let s = slide.sat;
        let mut posture = Posture::default();
        let right = down.cross(DVec3::Y).normalize_or(DVec3::Z);
        // From standing to sitting along the slope: the thighs `RAISED` over it, the shanks as much under, the soles on it.
        let thigh = core::f64::consts::FRAC_PI_2 + RAISED - steep;
        let bend = Bend { hip: s * thigh, knee: s * 2.0 * RAISED, out: 0.0 };
        for side in 0..2 {
            let leg = Leg::of(side);
            let Some((hip, knee)) = self.bend_offsets_from(leg, bend, self.upright) else { continue };
            let level = self.spawned.get(leg.foot.index()).copied().unwrap_or(DQuat::IDENTITY);
            let sole = DQuat::from_axis_angle(right, -steep) * level;
            posture.set(leg.hip, hip);
            posture.set(leg.knee, knee);
            if let Some(ankle) = self.foot_offset_from(leg, self.upright, hip, knee, sole) {
                posture.set(leg.ankle, ankle);
            }
        }
        // Forward while the hips go down, so that they go back; then back.
        let lean = 0.6 * det::sin(core::f64::consts::PI * s) - BACK * s;
        posture.set(Joint::Lumbar, self.upright.inverse() * DQuat::from_axis_angle(right, -lean) * self.upright);
        let [behind, out, elbow] = ARMS.map(|a| a * s);
        for (shoulder, bends, side) in
            [(Joint::ShoulderLeft, Joint::ElbowLeft, 1.0), (Joint::ShoulderRight, Joint::ElbowRight, -1.0)]
        {
            let turn = DQuat::from_axis_angle(down, side * out) * DQuat::from_axis_angle(right, -behind);
            for (joint, turn) in [(shoulder, turn), (bends, DQuat::from_axis_angle(right, elbow))] {
                let parent = self.spawned.get(joint.parent().index()).copied().unwrap_or(DQuat::IDENTITY);
                posture.set(joint, parent.inverse() * turn * parent);
            }
        }
        posture.stiffness = 1.0 + (GIVES - 1.0) * s;
        posture
    }

    /// Gets up from where a slide or a scramble has left them, sitting or on all fours: they lie down and get up as after a fall, by [`Person::balance_posture`] from here on.
    pub fn gets_up_again(&mut self) {
        self.fall.goes_down();
    }
}
