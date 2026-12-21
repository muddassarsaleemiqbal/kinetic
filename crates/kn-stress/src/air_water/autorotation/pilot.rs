//! AERO-08's pilot: what a light helicopter's handbook asks of one after an engine failure. Lower the collective to
//! 2°; glide at the cruise airspeed on the cyclic and hold the rotor's speed on the collective; flare at 15 m, nose up
//! to trade the airspeed for sink; then level the skids and raise the collective, spending the rotor's stored energy
//! to cushion the touchdown (Leishman 2006 ch. 5; Prouty 1995).

use kn_aero_rotor::Controls;
use kn_math::{DVec3, det};
use kn_physics::Pose;
use kn_units::Radians;

use super::{Reading, SPEED};

/// The collective it lowers to when the engine stops, rad: 2° (AERO-08).
const LOWERED: f64 = 0.034_906_585;
/// The highest collective, rad: 14°.
const RAISED: f64 = 0.244_346_1;
/// How fast its hand moves the collective, rad/s.
const HAND: f64 = 0.25;
/// The height the flare starts at, m, and the height it levels at to cushion.
const FLARE: f64 = 15.0;
const LEVEL: f64 = 1.5;

/// What the pilot is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// The engine running, level at the cruise speed.
    Cruise,
    /// The engine dead, gliding at the cruise speed on the air alone.
    Glide,
    /// Below 15 m, nose up.
    Flare,
    /// Skids level near the ground, the collective coming up.
    Cushion,
}

/// The pilot and what its hands and feet hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pilot {
    /// What it is doing.
    pub phase: Phase,
    /// The height it cruises at, m.
    cruise: f64,
    /// The collective, rad, and the slow trims of its loops: collective, cyclic fore-and-aft and sideways, pedals, and
    /// the nose angle that holds the airspeed.
    collective: f64,
    trim: [f64; 5],
    /// The rotor's speed over the nominal a step ago, for the pilot to hear it rise or fall.
    heard: f64,
}

impl Pilot {
    /// A pilot in cruise at `height`.
    #[must_use]
    pub const fn cruising(height: f64) -> Self {
        Self {
            phase: Phase::Cruise,
            cruise: height,
            collective: 0.147,
            trim: [0.147, -0.07, 0.014, 0.175, -0.07],
            heard: 1.0,
        }
    }

    /// The engine stops.
    pub const fn cut(&mut self) {
        self.phase = Phase::Glide;
        self.trim[0] = LOWERED;
    }

    /// The swashplate and the tail rotor's collective for the coming step of `dt` seconds.
    pub fn fly(&mut self, now: &Reading, pose: Pose, (v, w): (DVec3, DVec3), dt: f64) -> (Controls, Radians) {
        if self.phase == Phase::Glide && now.height < FLARE {
            self.phase = Phase::Flare;
            self.trim[0] = self.collective;
        }
        if self.phase == Phase::Flare && now.height < LEVEL {
            self.phase = Phase::Cushion;
        }
        let back = pose.rotation.inverse();
        let (body_v, body_w) = (back * v, back * w);
        let wanted = self.collective(now, dt);
        self.collective += det::clamp(wanted - self.collective, -HAND * dt, HAND * dt);
        let pitch = match self.phase {
            // Nose up to slow, down to gather speed.
            Phase::Cruise | Phase::Glide => {
                let fast = now.speed - SPEED;
                self.trim[4] = det::clamp(self.trim[4] + 0.004 * fast * dt, -0.15, 0.15);
                det::clamp(self.trim[4] + 0.02 * fast, -0.2, 0.2)
            }
            // Nose up while there is speed to lose, eased when the rotor runs fast.
            Phase::Flare => det::clamp(0.03 * (now.speed - 8.0), 0.05, 0.25) - 1.5 * det::max(now.rotor - 1.06, 0.0),
            Phase::Cushion => 0.05,
        };
        let starboard = pose.rotation * DVec3::Z;
        let roll = -starboard.y;
        let pitch_off = pitch - now.pitch;
        let roll_off = roll - det::clamp(-0.05 * body_v.z, -0.2, 0.2);
        self.trim[1] = det::clamp(self.trim[1] + 0.5 * pitch_off * dt, -0.12, 0.12);
        self.trim[2] = det::clamp(self.trim[2] + 0.5 * roll_off * dt, -0.12, 0.12);
        // The signs are `heli`'s: positive sine lifts the nose, positive cosine rolls to port.
        let sine = det::clamp(self.trim[1] + 0.6 * pitch_off - 0.3 * body_w.z, -0.17, 0.17);
        let cosine = det::clamp(self.trim[2] + 0.6 * roll_off + 0.3 * body_w.x, -0.17, 0.17);
        let forward = pose.rotation * DVec3::X;
        let off = det::atan2(-forward.z, forward.x);
        self.trim[3] = det::clamp(self.trim[3] - 0.5 * off * dt, -0.2, 0.3);
        let pedal = det::clamp(self.trim[3] - 0.8 * off - 0.4 * body_w.y, -0.25, 0.4);
        let main = Controls {
            collective: Radians::new(self.collective),
            cosine: Radians::new(cosine),
            sine: Radians::new(sine),
        };
        (main, Radians::new(pedal))
    }

    /// The collective it wants: on the climb rate with an engine or the ground near, on the rotor's speed in the glide.
    fn collective(&mut self, now: &Reading, dt: f64) -> f64 {
        let rising = (now.rotor - self.heard) / dt;
        self.heard = now.rotor;
        let (error, slow, quick) = match self.phase {
            Phase::Cruise => {
                let climb = det::clamp(0.3 * (self.cruise - now.height), -2.0, 2.0);
                (climb - now.climb, 0.02, 0.02)
            }
            Phase::Glide => (now.rotor - 1.0 + 0.8 * rising, 0.08, 0.4),
            // A sink that eases with the height left.
            Phase::Flare | Phase::Cushion => (-(0.6 + 0.45 * now.height) - now.climb, 0.05, 0.04),
        };
        self.trim[0] = det::clamp(self.trim[0] + slow * error * dt, LOWERED, RAISED);
        det::clamp(self.trim[0] + quick * error, LOWERED, RAISED)
    }
}
