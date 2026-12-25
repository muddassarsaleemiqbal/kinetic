//! The person lab's wind blower (`person.md` §8.2, bench 2's; it blows on any bench): a wind against everyone who stands or walks, that rises to what is asked and dies away.

use kn_couple_person::Person;
use kn_math::{DVec3, det};
use kn_physics::World;
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, Newtons};

use super::deck::{Motion, Rider};

/// What it can be set to, m/s: still, a fresh breeze, a near gale, a gale.
const SPEEDS: [f64; 4] = [0.0, 10.0, 15.0, 20.0];
/// How fast it rises and dies away, m/s².
const RISES: f64 = 2.5;
/// P2's storm: the crane's gusts, from this to this every so many seconds (`person.md` §5.1's 20 m/s), and a Force 6's wind over the boats, m/s (12 on the Beaufort scale's 10.8 to 13.8).
const CRANE: (f64, f64, f64) = (8.0, 20.0, 12.0);
const SEA: f64 = 12.0;
/// Air at 15 °C at the sea.
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.225);

/// The blower.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gale {
    set: usize,
    now: f64,
    /// How hard it pushed the first of them at the last step, N.
    push: f64,
}

impl Gale {
    /// Sets it to the next of its speeds, round to still.
    pub const fn turn(&mut self) {
        self.set = (self.set + 1) % SPEEDS.len();
    }

    /// The wind now, and how hard it pushes the first of those it blows on.
    #[must_use]
    pub const fn blows(&self) -> (MetersPerSecond, Newtons) {
        (MetersPerSecond::new(self.now), Newtons::new(self.push))
    }

    /// Whether it blows, or is about to.
    #[must_use]
    pub const fn on(&self) -> bool {
        self.set > 0 || self.now > 0.0
    }

    /// Blows on `people`, who face `x` and it, for the next step of `world`: before their postures are asked for.
    pub(super) fn drive<'a>(&mut self, world: &mut World, people: impl Iterator<Item = &'a mut Person>) {
        if !self.on() {
            return;
        }
        let most = RISES * world.settings().step.value();
        let asked = SPEEDS.get(self.set).copied().unwrap_or(0.0);
        self.now += det::clamp(asked - self.now, -most, most);
        let wind = -DVec3::X * self.now;
        for (k, person) in people.enumerate() {
            let push = person.in_wind(world, |_| wind, AIR);
            if k == 0 {
                self.push = push.length();
            }
        }
    }
}

/// P2's storm on `riders` at time `t`, s, all of it along `−x`: gusts over the crane's walkways, a Force 6 over the boats, and on the truck beds the air they drive through.
pub(super) fn storm<'a>(world: &mut World, riders: impl Iterator<Item = &'a mut Rider>, t: f64) {
    let (low, high, every) = CRANE;
    let gust = low + (high - low) * 0.5 * (1.0 - det::cos(core::f64::consts::TAU * t / every));
    // It gets up in the first seconds.
    let up = det::clamp(t / 4.0, 0.0, 1.0);
    for rider in riders {
        let blows = match rider.deck.motion {
            Motion::Sway => gust,
            Motion::Heave | Motion::Pitch => SEA,
            Motion::Truck | Motion::TruckCalm | Motion::Braking | Motion::Field => 0.0,
        };
        let wind = -DVec3::X * (blows * up);
        let _ = rider.person.in_wind(world, |_| wind, AIR);
    }
}

#[cfg(test)]
mod tests {
    use crate::person::{Lane, LaneKind, PersonBench, Walker};

    /// Ten seconds in a fresh breeze of 10 m/s and in a near gale of 15: the breeze takes nobody down who keeps their feet in still air but one who mounts the 380 mm step, off which it blows them (§1302), and the gale walkers in mud, in snow or up the ramp too, and off the ice, for its 102 N is 0.13 of their weight and ice holds a boot by 0.1; those who stand, on the ground or on a moving deck, and those who walk on hard ground lean into some 90 N. On the bed of a truck that drives into it at 6 m/s, off and to a stop at 3 m/s², two hands on a rail may not be enough.
    #[test]
    fn a_near_gale_leaves_them_on_their_feet() {
        for bench in [PersonBench::Balance, PersonBench::Platforms] {
            for turns in [0, 1, 2] {
                let mut site = bench.build(false).unwrap();
                (0..60).for_each(|_| _ = site.frame());
                (0..turns).for_each(|_| site.blow());
                (0..600).for_each(|_| _ = site.frame());
                println!("{} {:?}: {:?}, {}", bench.name(), site.gale().blows(), site.tally(), site.status());
                let soft = |w: &&crate::person::Walker| {
                    w.lane.kind.soil().is_some()
                        || matches!(w.lane.kind, crate::person::LaneKind::Ramp(_) | crate::person::LaneKind::Icy)
                };
                let mired: u32 = site.walkers().filter(soft).map(|w| w.falls).sum();
                let mounts = site.walkers().filter(|w| matches!(w.lane.kind, crate::person::LaneKind::Step(_)));
                let mounts: u32 = mounts.map(|w| w.falls).sum();
                // On stairs one start in some fifteen misses a tread, wind or none: that is asked for over many starts (`kn-couple-person`, `stairs.rs`).
                let stairs = site.walkers().filter(|w| w.lane.kind == crate::person::LaneKind::Stairs);
                let stairs: u32 = stairs.map(|w| w.falls).sum();
                // The truck drives into it at 6 m/s, off and to a stop at 3 m/s²: that is past two hands on a rail.
                let driven = site.riders().filter(|r| r.deck.motion == crate::person::Motion::Truck);
                let driven: u32 = driven.map(|r| r.falls).sum();
                let falls = site.tally().falls
                    - stairs
                    - (driven + mounts) * u32::from(turns > 0)
                    - if turns == 2 { mired } else { 0 };
                assert_eq!(falls, 0, "{} at {turns}: {}", bench.name(), site.status());
            }
        }
    }

    /// One who walks a lane of `kind` for `seconds` against a wind that rises to `blows` m/s, having waited `wait` steps more: what became of them.
    fn walks_into(kind: LaneKind, wait: u32, blows: f64, seconds: u32) -> (Walker, f64) {
        let lane = Lane { kind, start: 0.0, z: 0.0, floor: 0.0 };
        let mut world = kn_physics::World::new(kn_physics::Settings::default());
        lane.build(&mut world).unwrap();
        let mut walker = Walker::new(&mut world, lane, 2, wait).unwrap();
        let mut farthest = 0.0_f64;
        for k in 0..240 * seconds {
            let wind = -kn_math::DVec3::X * (f64::from(k) / 96.0).min(blows);
            walker.person.in_wind(&mut world, |_| wind, super::AIR);
            walker.control(&mut world);
            world.step();
            walker.advance(&mut world).unwrap();
            farthest = farthest.max(walker.person.centre_of_mass(&world).0.x);
        }
        (walker, farthest)
    }

    /// Two who set off at other times go up the 380 mm step and home again against 5 m/s (§1302): they fell on its top, where they stood with one foot ahead and could not lean on into it.
    #[test]
    fn a_high_step_is_mounted_in_a_gentle_wind() {
        for wait in [0, 60] {
            let (walker, _) = walks_into(LaneKind::Step(0.38), wait, 5.0, 30);
            assert_eq!((walker.laps, walker.falls), (1, 0), "waiting {wait}");
        }
    }

    /// Against 5 m/s they walk over 3 m of ice, and onto it but no farther against 10, which takes more than half of what it holds a boot with
    /// (§1593): every one of 96 fell there within half a minute.
    #[test]
    fn ice_is_crossed_in_a_gentle_wind_and_not_in_a_fresh_one() {
        let lane = Lane { kind: LaneKind::Icy, start: 0.0, z: 0.0, floor: 0.0 };
        let [begins, ends] = lane.ice().unwrap();
        let over = [0, 45, 90].map(|wait| walks_into(LaneKind::Icy, 300 + wait, 5.0, 45));
        let crossed = over.iter().filter(|(w, far)| w.falls == 0 && *far > ends + 0.5).count();
        assert!(crossed >= 2, "{:?}", over.map(|(w, far)| (w.falls, far)));
        for wait in [0, 60] {
            let (walker, far) = walks_into(LaneKind::Icy, 300 + wait, 10.0, 30);
            assert!(walker.falls == 0 && far < begins + 1.0, "{} falls, {far:.2} m", walker.falls);
        }
    }

    /// P2 in its storm, through two of the crane's gusts to 20 m/s and a truck bed's whole trip: everyone on the walkways and the boats' decks, heaving or pitching by 5°, keeps their feet.
    #[test]
    fn they_ride_out_the_storm() {
        let mut site = crate::person::PersonKind::Platforms.build(1).unwrap();
        for second in 0..26 {
            (0..60).for_each(|_| _ = site.frame());
            let fell: Vec<_> = site.riders().filter(|r| r.falls > 0).map(|r| r.deck.motion).collect();
            if second % 5 == 4 || !fell.is_empty() {
                println!("{} s: fell on {fell:?}; {}", second + 1, site.status());
            }
        }
        assert_eq!(site.tally().falls, 0);
    }
}
