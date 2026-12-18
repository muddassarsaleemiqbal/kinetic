//! Turning a steering wheel hand over hand (`person-motion-interaction.md` §2.2's `steering_wheel`, PER-10 (c)).
//!
//! Both hands start at home, 9 and 3 o'clock, and turn with the rim. No hand is carried more than 140° from its home:
//! there the wrist and shoulder run out of comfortable range, so the hand lets go, goes home and grips the rim again
//! while the other hand holds the wheel. The hands take turns: once both have been carried 70° together, the one
//! carried further lets go first, so they stagger, and one hand always holds. Should both reach 140° (a hand still on
//! its way home), the wheel waits for it.

use kn_math::det;
use kn_units::{Radians, Seconds};

/// The farthest a hand is carried from its home, rad: 140° (§2.2).
pub const LIMIT: f64 = 140.0 * core::f64::consts::PI / 180.0;
/// How far both hands are carried together before one lets go to stagger them, rad: half the limit (estimate,
/// `docs/decisions.md` §419).
const STAGGER: f64 = 0.5 * LIMIT;
/// How long a hand takes to go home and grip again, s (estimate, §419).
pub const REGRIP: Seconds = Seconds::new(0.25);

/// One hand on the rim.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hand {
    /// Its home on the rim, in the cab: 0 at 3 o'clock, counter-clockwise positive, rad.
    pub home: f64,
    /// Where it grips the rim, in the wheel's frame, rad.
    pub on: f64,
    /// Time left until it grips again, s (0 while it holds).
    pub away: f64,
}

impl Hand {
    /// Whether it holds the rim.
    #[must_use]
    pub fn holds(&self) -> bool {
        self.away <= 0.0
    }
}

/// A wheel held in two hands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheel {
    /// The wheel's angle, counter-clockwise positive, rad.
    pub angle: f64,
    /// The left hand (home at 9 o'clock) and the right (3 o'clock).
    pub hands: [Hand; 2],
    /// How many times a hand has let go and gripped again.
    pub regrips: u32,
}

impl Default for Wheel {
    fn default() -> Self {
        let pi = core::f64::consts::PI;
        Self {
            angle: 0.0,
            hands: [Hand { home: pi, on: pi, away: 0.0 }, Hand { home: 0.0, on: 0.0, away: 0.0 }],
            regrips: 0,
        }
    }
}

impl Wheel {
    /// How far a holding hand has been carried from its home, rad.
    #[must_use]
    pub fn travel(&self, hand: &Hand) -> f64 {
        hand.on + self.angle - hand.home
    }

    /// Turns the wheel toward `angle` over `dt`, as far as the hands allow, letting go and gripping again as they
    /// must; the angle reached.
    pub fn turn(&mut self, angle: Radians, dt: Seconds) -> Radians {
        // Hands on their way home grip again when their time is up, at home.
        for h in &mut self.hands {
            if h.away > 0.0 {
                h.away -= dt.value();
                if h.away <= 0.0 {
                    h.away = 0.0;
                    h.on = h.home - self.angle;
                    self.regrips = self.regrips.saturating_add(1);
                }
            }
        }
        // As far as the holding hands may be carried.
        let want = angle.value() - self.angle;
        let mut most = want.abs();
        for h in self.hands.iter().filter(|h| h.holds()) {
            let t = self.travel(h) * want.signum();
            most = det::min(most, det::max(LIMIT - t, 0.0));
        }
        self.angle += want.signum() * most;
        // A hand at its limit, or the further of two carried together past the stagger, lets go while the other
        // holds.
        let [a, b] = self.hands;
        let travel = [self.travel(&a).abs(), self.travel(&b).abs()];
        let holds = [a.holds(), b.holds()];
        let first = if travel[0] > travel[1] + 1e-9 { 0 } else { 1 };
        for i in [first, 1 - first] {
            let (Some(&t), Some(&mine), Some(&other)) = (travel.get(i), holds.get(i), holds.get(1 - i)) else {
                continue;
            };
            let both = mine && other;
            if mine && other && (t >= LIMIT - 1e-9 || (both && t >= STAGGER && i == first)) {
                if let Some(h) = self.hands.get_mut(i) {
                    h.away = REGRIP.value();
                }
                break;
            }
        }
        Radians::new(self.angle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// PER-10 (c): the wheel turned to +360° and back to −360° at 2 rad/s, stepped at 240 Hz: one hand always holds,
    /// no holding hand is ever carried past 140° from home, the hands re-grip in turn, and the wheel gets there.
    #[test]
    fn per10c_hand_over_hand() {
        let mut wheel = Wheel::default();
        let dt = Seconds::new(1.0 / 240.0);
        let mut worst = 0.0_f64;
        let mut lonely = 0;
        for goal in [360.0_f64, -360.0] {
            let goal = goal.to_radians();
            for _ in 0..(240 * 12) {
                let step = det::clamp(goal - wheel.angle, -2.0 * dt.value(), 2.0 * dt.value());
                wheel.turn(Radians::new(wheel.angle + step), dt);
                let held: Vec<_> = wheel.hands.iter().filter(|h| h.holds()).collect();
                if held.is_empty() {
                    lonely += 1;
                }
                for h in held {
                    worst = worst.max(wheel.travel(h).abs());
                }
            }
            assert!((wheel.angle - goal).abs() < 1e-9, "{} {goal}", wheel.angle);
        }
        eprintln!("regrips {}, the most a hand was carried {:.1}°", wheel.regrips, worst.to_degrees());
        assert_eq!(lonely, 0);
        assert!(worst <= LIMIT + 1e-9);
        assert!(wheel.regrips >= 8, "{}", wheel.regrips);
    }
}
