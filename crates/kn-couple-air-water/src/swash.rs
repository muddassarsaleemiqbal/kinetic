//! The run of rods from a pilot's hands to a rotor's swashplate (`air-water-aero.md` §4.1): it bends, its boost holds only so
//! much, and what the boost does not hold the hands feel.
//!
//! The blades' own moments come back down the pitch links ([`kn_aero_rotor::Links`]) and must be held at every pitch.
//! Each of the three pitches, the collective and the cyclic's two, stands on a spring, the run's own give, between where
//! the controls are set and where the blades let it be, and settles there in [`SETTLES`]. The most that spring can push
//! is what holds its other end: the boost's servo to the limit of its pressure, and past it the pilot. So a run with a sound
//! boost follows the hands and tells them nothing; one that has lost it is heavy; and a rotor loaded past what both hold
//! moves the controls by itself, which pilots of boosted helicopters call servo transparency, or jack stall: hard pulls at
//! speed stall the retreating blades, their pressure runs back, and the collective is pushed down whatever the hand asks.
//!
//! Virtual work ties the hand to the blade: a hand moving `s` for each radian of pitch carries the moment over `s`.

use kn_aero_rotor::{Controls, Links, Rotor};
use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons, Radians, RadiansPerSecond, Seconds};

/// How long a freed control takes to settle on its spring, s. An estimate: a few turns of a light rotor.
pub const SETTLES: f64 = 0.05;
/// How stiff the run is, as the blade's natural rate in pitch on it over the rotor's speed: 5 a turn, among the 3 to 8
/// that helicopters' blades are built with (an estimate).
const PITCH_RATE: f64 = 5.0;
/// The most a pilot pulls on a stick fore and aft, 100 lbf, and sideways, 67 lbf (14 CFR 27.397, limit pilot forces).
pub const STRONGEST: [Newtons; 2] = [Newtons::new(444.8), Newtons::new(298.0)];

/// A rotor's control run and where its swashplate stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ControlRun {
    /// How far the hand moves for each radian of collective.
    pub lever: Meters,
    /// How far it moves for each radian of cyclic.
    pub stick: Meters,
    /// The most the boost's servos hold against the blades on the collective; nothing without a boost or once it fails.
    pub boost: NewtonMeters,
    /// The run's give at the blades, N·m/rad: the collective's, and half of it for each part of the cyclic.
    stiffness: f64,
    /// The pitches the swashplate gives now: collective, cosine and sine, rad.
    at: [f64; 3],
    /// What the hands hold: the collective lever, and the stick against each part of the cyclic, N.
    hands: [f64; 3],
}

impl ControlRun {
    /// The run of a `rotor` that turns at `spin`, set to `controls`, worked through a collective lever and a cyclic stick
    /// that move `lever` and `stick` for each radian, with no boost.
    #[must_use]
    pub fn new(rotor: &Rotor, spin: RadiansPerSecond, (lever, stick): (Meters, Meters), controls: &Controls) -> Self {
        let rate = PITCH_RATE * spin.value();
        let stiffness = f64::from(rotor.blade.count) * rotor.feathering().value() * rate * rate;
        let at = [controls.collective, controls.cosine, controls.sine].map(Radians::value);
        Self { lever, stick, boost: NewtonMeters::new(0.0), stiffness, at, hands: [0.0; 3] }
    }

    /// Where the swashplate stands.
    #[must_use]
    pub const fn controls(&self) -> Controls {
        let [collective, cosine, sine] = self.at;
        Controls { collective: Radians::new(collective), cosine: Radians::new(cosine), sine: Radians::new(sine) }
    }

    /// What the hands hold: up on the collective lever, and the stick's whole pull.
    #[must_use]
    pub fn hands(&self) -> [Newtons; 2] {
        let [collective, cosine, sine] = self.hands;
        [Newtons::new(collective), Newtons::new(det::hypot(cosine, sine))]
    }

    /// Moves the swashplate over `dt` toward what the hands ask, `asked`, against the blades' `links`, and returns where
    /// it stands.
    pub fn step(&mut self, asked: &Controls, links: &Links, dt: Seconds) -> Controls {
        let asked = [asked.collective, asked.cosine, asked.sine].map(Radians::value);
        let loads = [links.collective, links.cosine, links.sine].map(NewtonMeters::value);
        let [ahead, sideways] = STRONGEST.map(Newtons::value);
        // The cyclic's parts carry half the collective's spring and boost: each blade gives them the mean of cos².
        let axes =
            [(1.0, self.lever.value(), ahead), (0.5, self.stick.value(), sideways), (0.5, self.stick.value(), ahead)];
        let settled = 1.0 - det::exp(-dt.value() / SETTLES);
        let states = self.at.iter_mut().zip(&mut self.hands);
        for (((at, hand), (asked, load)), (part, travel, strongest)) in
            states.zip(asked.into_iter().zip(loads)).zip(axes)
        {
            let (spring, boost) = (part * self.stiffness, part * self.boost.value());
            let travel = det::max(travel, 1.0e-6);
            let most = boost + strongest * travel;
            let spring = det::max(spring, 1.0e-9);
            let bent = spring * (asked - *at);
            let push = det::clamp(bent, -most, most);
            // Inside what holds it the spring settles where the blades' load bends it to; past that the load less the
            // most that is held carries the pitch off, against the same damping.
            *at += if push == bent {
                (asked - load / spring - *at) * settled
            } else {
                (push - load) * dt.value() / (SETTLES * spring)
            };
            let past = det::max(push.abs() - boost, 0.0);
            *hand = if push < 0.0 { -past } else { past } / travel;
        }
        self.controls()
    }
}

#[cfg(test)]
mod tests;
