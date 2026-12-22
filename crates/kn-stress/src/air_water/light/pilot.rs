//! The light helicopter's pilot: enough to fly the lab's lanes and AERO-08, each loop on what a pilot sees and hears.
//!
//! - **Under power:** the collective holds the height or the climb rate, the cyclic the speed ahead through the nose's
//!   angle, the pedals the heading.
//! - **After the engine stops** ([`Pilot::cut`]), what a light helicopter's handbook asks: lower the collective to 2°;
//!   glide at 62 kt on the cyclic and hold the rotor's speed on the collective; flare at 15 m, nose up to trade the
//!   airspeed for sink; then level the skids and raise the collective, spending the rotor's stored energy to cushion
//!   the touchdown (Leishman 2006 ch. 5; Prouty 1995).
//! - **On to a deck** ([`Pilot::settle`]): it stays over the spot by eye, going with the ship, and comes down at a rate it sees
//!   against the deck and not against the horizon; and once the skids are down it lowers the collective, so that the deck's next
//!   heave does not throw it off.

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
/// The rotor's speed over the nominal below which it eases the collective under power.
const DROOP: f64 = 0.985;
/// The most it climbs or sinks at to reach a height, m/s.
const CLIMB: f64 = 2.0;

/// How fast it closes on its spot, 1/s, and at the most, m/s; and the skids' height it takes for down, m.
const NEARS: (f64, f64) = (0.3, 2.0);
const TOUCHED: f64 = 0.03;
/// How fast it finds the bank that holds it there, rad/s for each m/s it slides at.
const LEANS: f64 = 0.01;

/// The cyclic's reach either way, rad, and how long a push-over's shove lasts, s.
const STICK: f64 = 0.17;
const SHOVE: f64 = 1.0;

/// What the pilot is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Phase {
    /// The engine running, holding a height, m, at a speed ahead, m/s: a hover at 0.
    Hold {
        /// The skids' height, m.
        height: f64,
        /// The speed ahead, m/s.
        speed: f64,
    },
    /// The engine running, sinking straight down with no speed ahead at a rate, m/s.
    Sink {
        /// The rate.
        rate: f64,
    },
    /// The engine running, coming down on the deck under it at a rate over the deck's own, m/s, and staying there.
    Settle {
        /// The rate.
        rate: f64,
    },
    /// Standing on it, the collective down.
    Down,
    /// The engine dead, gliding at 62 kt on the air alone.
    Glide,
    /// Below 15 m, nose up.
    Flare,
    /// Skids level near the ground, the collective coming up.
    Cushion,
    /// Pushing the nose over with the collective down, weight off the rotor, and then fighting the roll that follows with
    /// the cyclic: what a two-bladed helicopter's handbook forbids. Seconds since it began.
    PushOver {
        /// The time, s.
        since: f64,
    },
}

/// The pilot and what its hands and feet hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pilot {
    /// What it is doing.
    phase: Phase,
    /// The controls last set.
    set: Controls,
    /// The slow trims of its loops: collective, cyclic fore-and-aft and sideways, pedals, and the nose angle that
    /// holds the speed.
    trim: [f64; 5],
    /// The rotor's speed over the nominal a step ago, for the pilot to hear it rise or fall.
    heard: f64,
    /// The spot it stays over and how that moves, world axes, if it has one.
    spot: Option<(DVec3, DVec3)>,
    /// The bank that holds it over that against its tail rotor's push, rad.
    lean: f64,
}

impl Pilot {
    /// A pilot holding `height` at `speed` ahead, its hands near the trim for a hover or the cruise.
    #[must_use]
    pub fn holding(height: f64, speed: f64) -> Self {
        let cruise = det::clamp(speed / SPEED, 0.0, 1.0);
        let mix = |hover: f64, ahead: f64| hover + (ahead - hover) * cruise;
        let collective = mix(0.175, 0.147);
        Self {
            phase: Phase::Hold { height, speed },
            set: Controls { collective: Radians::new(collective), ..Controls::default() },
            trim: [collective, mix(0.0, -0.07), 0.014, mix(0.26, 0.175), mix(0.0, -0.07)],
            heard: 1.0,
            spot: None,
            lean: 0.0,
        }
    }

    /// What it is doing.
    #[must_use]
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// The swashplate as last set.
    #[must_use]
    pub const fn controls(&self) -> Controls {
        self.set
    }

    /// Whether its engine runs.
    #[must_use]
    pub const fn powered(&self) -> bool {
        !matches!(self.phase, Phase::Glide | Phase::Flare | Phase::Cushion)
    }

    /// Flies on under power: hold `height` at `speed` ahead.
    pub const fn hold(&mut self, height: f64, speed: f64) {
        if self.powered() {
            self.phase = Phase::Hold { height, speed };
        }
    }

    /// Stops the helicopter over the ground and lets it down at `rate` m/s: straight into its own wake.
    pub const fn sink(&mut self, rate: f64) {
        if self.powered() {
            self.phase = Phase::Sink { rate };
        }
    }

    /// Comes down on the deck under it at `rate` m/s over the deck's own rise, and stays there.
    pub const fn settle(&mut self, rate: f64) {
        if self.powered() {
            self.phase = Phase::Settle { rate };
        }
    }

    /// Keeps it over a spot that moves, as `(place, velocity)`, world axes; or lets it go where it goes.
    pub const fn aim(&mut self, spot: Option<(DVec3, DVec3)>) {
        self.spot = spot;
    }

    /// Pushes over from the cruise, rotor unloaded, and catches the roll with full cyclic.
    pub const fn push_over(&mut self) {
        if self.powered() {
            self.phase = Phase::PushOver { since: 0.0 };
        }
    }

    /// The engine stops.
    pub const fn cut(&mut self) {
        if self.powered() {
            self.phase = Phase::Glide;
            self.trim[0] = LOWERED;
        }
    }

    /// The swashplate and the tail rotor's collective for the coming step of `dt` seconds.
    pub fn fly(&mut self, now: &Reading, pose: Pose, (v, w): (DVec3, DVec3), dt: f64) -> (Controls, Radians) {
        if self.phase == Phase::Glide && now.height < FLARE {
            self.phase = Phase::Flare;
            self.trim[0] = self.set.collective.value();
        }
        if self.phase == Phase::Flare && now.height < LEVEL {
            self.phase = Phase::Cushion;
        }
        if matches!(self.phase, Phase::Settle { .. }) && now.height < TOUCHED {
            self.phase = Phase::Down;
        }
        let back = pose.rotation.inverse();
        // How fast it is to go to stay over its spot, along its nose and to starboard.
        let [toward, aside] = self.spot.map_or([0.0; 2], |(at, drift)| {
            let off = at - pose.position;
            let go = drift + DVec3::new(off.x, 0.0, off.z).clamp_length_max(NEARS.1 / NEARS.0) * NEARS.0;
            [go.dot(pose.rotation * DVec3::X), go.dot(pose.rotation * DVec3::Z)]
        });
        let (body_v, body_w) = (back * v, back * w);
        if let Phase::PushOver { since } = &mut self.phase {
            *since += dt;
            let since = *since;
            return self.shove(since, (pose.rotation * DVec3::Z).y, dt);
        }
        let wanted = self.collective(now, dt);
        let held = self.set.collective.value();
        if self.phase == Phase::Down {
            // The stick in the middle, the feet where they were.
            let collective = det::max(held - HAND * dt, LOWERED);
            self.set = Controls { collective: Radians::new(collective), ..Controls::default() };
            return (self.set, Radians::new(self.trim[3] * collective / self.trim[0]));
        }
        let collective = held + det::clamp(wanted - held, -HAND * dt, HAND * dt);
        let pitch = self.nose(now, toward, dt);
        let starboard = pose.rotation * DVec3::Z;
        let roll = -starboard.y;
        let pitch_off = pitch - now.pitch;
        let slides = body_v.z - aside;
        if self.spot.is_some() {
            self.lean = det::clamp(self.lean - LEANS * slides * dt, -0.1, 0.1);
        }
        let roll_off = roll - det::clamp(self.lean - 0.05 * slides, -0.2, 0.2);
        self.trim[1] = det::clamp(self.trim[1] + 0.5 * pitch_off * dt, -0.12, 0.12);
        self.trim[2] = det::clamp(self.trim[2] + 0.5 * roll_off * dt, -0.12, 0.12);
        // The signs are `heli`'s: positive sine lifts the nose, positive cosine rolls to port.
        let sine = det::clamp(self.trim[1] + 0.6 * pitch_off - 0.3 * body_w.z, -STICK, STICK);
        let cosine = det::clamp(self.trim[2] + 0.6 * roll_off + 0.3 * body_w.x, -STICK, STICK);
        let forward = pose.rotation * DVec3::X;
        let off = det::atan2(-forward.z, forward.x);
        self.trim[3] = det::clamp(self.trim[3] - 0.5 * off * dt, -0.2, 0.4);
        let pedal = det::clamp(self.trim[3] - 0.8 * off - 0.4 * body_w.y, -0.25, 0.45);
        self.set =
            Controls { collective: Radians::new(collective), cosine: Radians::new(cosine), sine: Radians::new(sine) };
        (self.set, Radians::new(pedal))
    }

    /// A push-over's hands, `since` s into it: the nose shoved down and the weight taken off the rotor, then full cyclic
    /// against the roll, which the starboard side's `rise` shows. The feet stay where they were.
    fn shove(&mut self, since: f64, rise: f64, dt: f64) -> (Controls, Radians) {
        let collective = det::max(self.set.collective.value() - HAND * dt, LOWERED);
        let (sine, cosine) =
            if since < SHOVE { (-STICK, self.set.cosine.value()) } else { (0.0, -STICK * rise.signum()) };
        self.set =
            Controls { collective: Radians::new(collective), cosine: Radians::new(cosine), sine: Radians::new(sine) };
        (self.set, Radians::new(self.trim[3]))
    }

    /// The nose's angle above the horizon it wants, rad: up to slow, down to gather speed.
    fn nose(&mut self, now: &Reading, toward: f64, dt: f64) -> f64 {
        let speed = match self.phase {
            Phase::Hold { speed, .. } => speed + toward,
            Phase::Settle { .. } => toward,
            Phase::Sink { .. } => 0.0,
            Phase::Glide => SPEED,
            // Nose up while there is speed to lose, eased when the rotor runs fast.
            Phase::Flare => {
                return det::clamp(0.03 * (now.speed - 8.0), 0.05, 0.25) - 1.5 * det::max(now.rotor - 1.06, 0.0);
            }
            Phase::Cushion | Phase::PushOver { .. } | Phase::Down => return 0.05,
        };
        let fast = now.speed - speed;
        self.trim[4] = det::clamp(self.trim[4] + 0.004 * det::clamp(fast, -5.0, 5.0) * dt, -0.15, 0.15);
        det::clamp(self.trim[4] + 0.02 * fast, -0.2, 0.2)
    }

    /// The collective it wants: on the climb rate with an engine or the ground near, on the rotor's speed in the glide.
    fn collective(&mut self, now: &Reading, dt: f64) -> f64 {
        let rising = (now.rotor - self.heard) / dt;
        self.heard = now.rotor;
        let (error, slow, quick) = match self.phase {
            Phase::Hold { height, .. } => {
                (det::clamp(0.3 * (height - now.height), -CLIMB, CLIMB) - now.climb, 0.02, 0.02)
            }
            Phase::Sink { rate } => (-rate - now.climb, 0.02, 0.02),
            Phase::Settle { rate } => (now.rise - rate - now.climb, 0.02, 0.04),
            Phase::Glide => (now.rotor - 1.0 + 0.8 * rising, 0.08, 0.4),
            // A sink that eases with the height left.
            Phase::Flare | Phase::Cushion | Phase::PushOver { .. } | Phase::Down => {
                (-(0.6 + 0.45 * now.height) - now.climb, 0.05, 0.04)
            }
        };
        // Under power it never pulls the rotor down past what the engine can hold.
        let droop = if self.powered() { det::max(DROOP - now.rotor, 0.0) } else { 0.0 };
        let held = if droop > 0.0 { det::min(error, 0.0) } else { error };
        self.trim[0] = det::clamp(self.trim[0] + slow * held * dt, LOWERED, RAISED);
        det::clamp(self.trim[0] + quick * error - 2.0 * droop, LOWERED, RAISED)
    }
}
