//! Climbing a ladder with three points of contact (`person-motion-interaction.md` §3.2; ISO 2867; EN ISO 14122-4).
//!
//! The climber holds rungs with both hands and both feet, and moves one limb at a time one rung up, in the order
//! right hand, right foot, left hand, left foot, so three always hold. Quasi-statically, the feet carry the weight
//! down the ladder and the hands hold the body to it: about the feet, the hands pull `(W d + F h_F) / h_H`, the weight
//! `W` hanging `d` out from the rungs and a gust's push `F` at `h_F` over the feet, the hands `h_H` over them. A hand
//! lets go only when the other hand alone can carry that pull within its pull-off cap with a margin; while it cannot,
//! the climber waits, and the nearer the pull is to the cap the slower each limb moves. A rung that breaks releases
//! the limb on it at once; with the assist on, the limb grips the nearest whole rung within reach again.
//!
//! This is the reduced climber: the limbs' holds as states over time and the grips' loads by statics.
//! `kn-couple-person`'s `climb` drives the fifteen-body tree up a ladder in the world by it (`docs/decisions.md`
//! §447).

use kn_units::{Meters, Newtons, Seconds};

use crate::grip::pull_off;

/// A limb: the right hand, the right foot, the left hand, the left foot, in the order they move.
pub const ORDER: [usize; 4] = [0, 1, 2, 3];
/// Which limbs are hands.
const HANDS: [usize; 2] = [0, 2];
/// A limb's move at ease, s: a 4 m ladder's 14 rungs in about 8.4 s, a rung every 0.6 s (§3.2's 8–14 s and
/// 0.5–0.7 s a rung, from memory there; estimate, `docs/decisions.md` §419).
pub const MOVE: f64 = 0.15;
/// The margin a lone hand keeps on its cap before the other lets go (estimate, §419).
const MARGIN: f64 = 1.25;
/// How far the body's weight hangs out from the rungs, m (estimate, §419).
const HANG: f64 = 0.25;
/// The hands' height over the feet, in rungs: five 280 mm rungs, 1.4 m.
const REACH_RUNGS: u32 = 5;
/// A gust's push's height over the feet, m (estimate, §419).
const GUST_HEIGHT: f64 = 1.0;

/// A ladder's conditions.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Conditions {
    /// The climber's weight, with what is strapped on.
    pub weight: Newtons,
    /// How wet or icy the rungs are, 0 to 1.
    pub wet: f64,
    /// A gust's push on the body away from the ladder.
    pub gust: Newtons,
    /// Whether the grip assist is on.
    pub assist: bool,
}

/// A climber on a ladder.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Climber {
    /// The rung pitch.
    pub pitch: Meters,
    /// The rungs, 0 the lowest; a broken one is false.
    pub rungs: Vec<bool>,
    /// The rung each limb holds, by [`ORDER`] (none while it moves or has lost its hold).
    pub holds: [Option<u32>; 4],
    /// The limb moving, the time left in its move and the rung it goes to.
    pub moving: Option<(usize, f64, u32)>,
    /// The next limb to move, by [`ORDER`].
    pub next: usize,
    /// The highest pull a lone hand has carried, N.
    pub worst_pull: f64,
    /// Whether the climber is still stepping onto the lowest rung from the ground ([`Climber::mounting`]).
    pub mounting: bool,
}

impl Climber {
    /// A climber at the foot of a ladder of `rungs` rungs `pitch` apart, the feet on the lowest rung and the hands
    /// [`REACH_RUNGS`] above.
    #[must_use]
    pub fn at_foot(pitch: Meters, rungs: u32) -> Self {
        Self {
            pitch,
            rungs: (0..rungs).map(|_| true).collect(),
            holds: [Some(REACH_RUNGS), Some(0), Some(REACH_RUNGS), Some(0)],
            moving: None,
            next: 0,
            worst_pull: 0.0,
            mounting: false,
        }
    }

    /// A climber standing on the ground at the foot of a ladder, its hands on the rungs [`REACH_RUNGS`] up: each foot
    /// in turn, right then left, steps onto the lowest rung, and then the climb goes on as from [`Climber::at_foot`].
    #[must_use]
    pub fn mounting(pitch: Meters, rungs: u32) -> Self {
        Self {
            holds: [Some(REACH_RUNGS), None, Some(REACH_RUNGS), None],
            mounting: true,
            ..Self::at_foot(pitch, rungs)
        }
    }

    /// The limbs holding.
    #[must_use]
    pub fn holding(&self) -> usize {
        self.holds.iter().filter(|h| h.is_some()).count()
    }

    /// The feet's rung, the lower of the two holding.
    #[must_use]
    pub fn feet(&self) -> Option<u32> {
        [self.holds[1], self.holds[3]].into_iter().flatten().min()
    }

    /// The pull the hands must give to hold the body to the ladder, N.
    fn pull(&self, c: &Conditions) -> f64 {
        let h = f64::from(REACH_RUNGS) * self.pitch.value();
        (c.weight.value() * HANG + c.gust.value() * GUST_HEIGHT) / h
    }

    /// Breaks rung `rung`: any limb on it lets go at once and, with the assist, grips the nearest whole rung below; without it, it takes hold again in its own time ([`Climber::step`]).
    pub fn break_rung(&mut self, rung: u32, c: &Conditions) {
        if let Some(r) = self.rungs.get_mut(usize::try_from(rung).unwrap_or(usize::MAX)) {
            *r = false;
        }
        let below = (0..rung).rev().find(|k| self.rungs.get(usize::try_from(*k).unwrap_or(usize::MAX)) == Some(&true));
        for h in &mut self.holds {
            if *h == Some(rung) {
                *h = if c.assist { below } else { None };
            }
        }
        // One on its way there finds nothing.
        self.moving = self.moving.filter(|(.., to)| *to != rung);
    }

    /// The whole rung that `limb`, holding nothing, takes: where its fellow holds, or else by the other two limbs, or the nearest under that.
    fn regrips(&self, limb: usize) -> Option<u32> {
        let hold = |l: usize| self.holds.get(l).copied().flatten();
        let fellow = hold((limb + 2) % 4);
        let across = [(limb + 1) % 4, (limb + 3) % 4].into_iter().filter_map(hold).min();
        let near = if HANDS.contains(&limb) {
            fellow.or_else(|| Some(across? + REACH_RUNGS))
        } else {
            fellow.or_else(|| Some(across?.saturating_sub(REACH_RUNGS)))
        };
        (0..=near?).rev().find(|k| self.rungs.get(usize::try_from(*k).unwrap_or(usize::MAX)) == Some(&true))
    }

    /// Moves the climb on by `dt` toward the top: the limb moving lands when its time is up; the next lets go when
    /// the rest can hold (a hand only when the other hand alone carries the pull with a margin).
    pub fn step(&mut self, dt: Seconds, c: &Conditions) {
        let pull = self.pull(c);
        let cap = pull_off(1.0, c.wet, c.assist).value();
        if let Some((limb, left, to)) = self.moving {
            let left = left - dt.value();
            if left > 0.0 {
                self.moving = Some((limb, left, to));
                return;
            }
            self.moving = None;
            if let Some(h) = self.holds.get_mut(limb) {
                *h = Some(to);
            }
        }
        if self.mounting {
            // The feet step on one at a time, the hands holding; then the climb starts with the right hand.
            if let Some(limb) = [1, 3].into_iter().find(|l| self.holds.get(*l).is_some_and(Option::is_none)) {
                self.moving = Some((limb, MOVE, 0));
                return;
            }
            self.mounting = false;
            self.next = 0;
        }
        // A limb whose rung broke takes hold again before the climb goes on.
        if let Some(limb) = (0..4).find(|l| self.holds.get(*l).is_some_and(Option::is_none)) {
            if let Some(to) = self.regrips(limb) {
                self.moving = Some((limb, MOVE, to));
            }
            return;
        }
        let top = u32::try_from(self.rungs.len()).unwrap_or(0).saturating_sub(1);
        if self.feet().is_some_and(|f| f + REACH_RUNGS >= top) || self.holding() < 4 {
            return;
        }
        let limb = ORDER.get(self.next).copied().unwrap_or(0);
        let is_hand = HANDS.contains(&limb);
        if is_hand {
            if pull * MARGIN > cap {
                return;
            }
            self.worst_pull = self.worst_pull.max(pull);
        }
        // The nearer the lone hand's pull to its cap, the slower the move: at half the cap, at ease.
        let ease = if cap > 0.0 { (1.0 - pull / cap).clamp(0.1, 0.5) / 0.5 } else { 0.1 };
        let Some(h) = self.holds.get_mut(limb) else { return };
        let to = h.map_or(0, |r| r + 1);
        // Past a rung that has broken.
        let to = (to..=to + 1).find(|k| self.rungs.get(usize::try_from(*k).unwrap_or(usize::MAX)) == Some(&true));
        let Some(to) = to else { return };
        *h = None;
        self.moving = Some((limb, MOVE / ease, to));
        self.next = (self.next + 1) % 4;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Climbs a 4 m ladder of 280 mm rungs at 240 Hz under `c`; the time to the top, the fewest holds seen, the
    /// worst pull.
    fn climb(c: &Conditions, break_at: Option<(f64, u32)>) -> (f64, usize, Climber) {
        let mut climber = Climber::at_foot(Meters::new(0.28), 20);
        let dt = Seconds::new(1.0 / 240.0);
        let mut least = 4;
        for k in 0..(240 * 60) {
            let t = f64::from(k) * dt.value();
            if let Some((when, rung)) = break_at
                && (t - when).abs() < 0.5 * dt.value()
            {
                climber.break_rung(rung, c);
            }
            climber.step(dt, c);
            least = least.min(climber.holding());
            // The feet 14 rungs up, 3.92 m: the 4 m ladder climbed.
            if climber.feet().is_some_and(|f| f >= 14) && climber.moving.is_none() {
                return (t, least, climber);
            }
        }
        (f64::INFINITY, least, climber)
    }

    /// PER-12: (a) dry, three holds at every step and the 4 m ladder in 8–14 s; (b) icy rungs in a 15 m/s gust
    /// (about 96 N on the body), slower, the lone hand's pull under its icy cap; (c) the top rung the right hand
    /// holds breaks mid-climb: the hand lets go cleanly and, with the assist, grips the rung below.
    #[test]
    fn per12_three_points() {
        let weight = Newtons::new(80.0 * 9.806_65);
        let dry = Conditions { weight, wet: 0.0, gust: Newtons::new(0.0), assist: false };
        let (t_dry, least, climber) = climb(&dry, None);
        // 15 m/s on about 0.7 m² of drag area: ½ ρ v² C_d A with ρ 1.225 kg/m³.
        let gust = Newtons::new(0.5 * 1.225 * 15.0 * 15.0 * 0.7);
        let icy = Conditions { wet: 1.0, gust, ..dry };
        let (t_icy, least_icy, icy_climber) = climb(&icy, None);
        eprintln!(
            "dry {t_dry:.2} s, least holds {least}, worst pull {:.0} N; icy and gusty {t_icy:.2} s, worst {:.0} N of {:.0} N",
            climber.worst_pull,
            icy_climber.worst_pull,
            pull_off(1.0, 1.0, false).value()
        );
        assert!(least >= 3 && least_icy >= 3);
        assert!((8.0..=14.0).contains(&t_dry), "{t_dry}");
        assert!(t_icy > t_dry && t_icy.is_finite());
        assert!(icy_climber.worst_pull * MARGIN <= pull_off(1.0, 1.0, false).value());
        let assisted = Conditions { assist: true, ..dry };
        let mut broken = Climber::at_foot(Meters::new(0.28), 20);
        let dt = Seconds::new(1.0 / 240.0);
        // Mid-climb, the right hand on a rung of its own.
        while broken.holds[0].is_none() || broken.holds[0] == broken.holds[2] || broken.feet() < Some(3) {
            broken.step(dt, &assisted);
        }
        let Some(rung) = broken.holds[0] else { panic!("the right hand moving") };
        let others = [broken.holds[1], broken.holds[2], broken.holds[3]];
        let mut regrip = broken.clone();
        broken.break_rung(rung, &dry);
        assert_eq!(broken.holds[0], None);
        assert_eq!([broken.holds[1], broken.holds[2], broken.holds[3]], others);
        // Unhelped, it takes hold beside the other and climbs on past the gap.
        for _ in 0..240 * 20 {
            broken.step(dt, &dry);
            assert!(!broken.holds.contains(&Some(rung)) && broken.holding() >= 2, "{broken:?}");
        }
        assert!(broken.feet() >= Some(14), "{broken:?}");
        regrip.break_rung(rung, &assisted);
        assert_eq!(regrip.holds[0], Some(rung - 1));
    }

    /// From the ground the right foot steps onto the lowest rung, then the left, the hands holding throughout; then
    /// the right hand moves first, as from the foot.
    #[test]
    fn mounts_from_the_ground() {
        let c = Conditions { weight: Newtons::new(784.5), wet: 0.0, gust: Newtons::new(0.0), assist: false };
        let mut climber = Climber::mounting(Meters::new(0.28), 20);
        let dt = Seconds::new(1.0 / 240.0);
        climber.step(dt, &c);
        assert_eq!(climber.moving.map(|m| (m.0, m.2)), Some((1, 0)));
        let mut seen = Vec::new();
        for _ in 0..240 {
            climber.step(dt, &c);
            assert!(climber.holds[0].is_some() || climber.holds[2].is_some());
            if let Some((limb, _, _)) = climber.moving
                && seen.last() != Some(&limb)
            {
                seen.push(limb);
            }
        }
        assert!(!climber.mounting);
        assert_eq!(seen.get(..3), Some(&[1, 3, 0][..]));
    }
}
