//! What the site's people are told of their work and the air for their physiology, and what the site tells of itself.

use kn_person::physio::Activity;
use kn_person::physio::metabolic::Surface;
use kn_person::physio::thermal::{Surroundings, Wet};
use kn_physics::World;
use kn_units::{Kelvin, Kilograms, MetersPerSecond};

use super::heated::Heated;
use super::{MELTWATER, Party, Tally};
use crate::Hasher;
use crate::person::lane::LaneKind;

impl Party {
    /// What each worker did over the last second, for their physiology.
    pub(super) fn expose(&mut self, world: &World) {
        let air = Kelvin::STANDARD_AMBIENT;
        for (i, (w, id)) in self.walkers.iter().enumerate() {
            let around =
                self.climate.iter().find(|(k, _)| *k == i).map_or_else(|| Surroundings::still_air(air), |(_, a)| *a);
            let blows = self.gale.blows().0;
            let around =
                Surroundings { air_speed: MetersPerSecond::new(around.air_speed.value().max(blows.value())), ..around };
            let speed = w.speed();
            let surface = match w.lane.kind {
                LaneKind::Mud => Surface::Bog,
                LaneKind::Snow => Surface::Snow { depth: w.sinkage() },
                _ => Surface::Paved,
            };
            let grade = match w.lane.kind {
                LaneKind::Ramp(deg) => kn_math::det::tan(deg.to_radians()),
                _ => 0.0,
            };
            let load = if w.lane.kind == LaneKind::Carrying { w.load.value() } else { 0.0 };
            let activity = if speed > 0.0 {
                Activity { surface, grade, load: Kilograms::new(load), ..Activity::moving(MetersPerSecond::new(speed)) }
            } else {
                Activity::STANDING
            };
            self.people.expose(*id, activity, around);
            let rain = self.rained.iter().find(|(k, _)| *k == i).map_or(Wet::DRY, |(_, w)| *w);
            self.people.wet(*id, Wet { under: w.person.soaked(world), water: MELTWATER, ..rain });
        }
        let standing = self.riders.iter().map(|(_, id)| *id).chain(self.climbers.iter().map(|(_, id)| *id));
        let standing = standing.chain(self.doorman.iter().map(|(_, id)| *id));
        let standing = standing.chain(self.pushers.iter().map(|(_, id)| *id));
        let standing = standing.chain(self.slopers.iter().map(|(_, id)| *id));
        let seated = self.cabs.iter().map(|(_, id)| *id).chain(self.drivers.iter().map(|(_, id)| *id));
        let still = Surroundings::still_air(air);
        if let Some(cab) = &mut self.heated {
            cab.second();
        }
        let within = self.heated.as_ref().map_or(still, Heated::around);
        let all: Vec<_> = standing
            .map(|id| (id, Activity::STANDING, still))
            .chain(seated.map(|id| (id, Activity::SEATED, within)))
            .collect();
        for (id, activity, around) in all {
            self.people.expose(id, activity, around);
        }
    }

    /// What has happened so far.
    #[must_use]
    pub fn tally(&self) -> Tally {
        let (mut laps, mut falls) = (0, 0);
        for w in self.walkers() {
            laps += w.laps;
            falls += w.falls;
        }
        falls += self.riders().map(|r| r.falls).sum::<u32>();
        let ([_, reduced], [_, afar]) = (self.near.counts(), self.by_sight());
        Tally {
            laps,
            falls,
            full: self.persons().count() - afar,
            reduced: afar + reduced,
            seated: self.cabs.len(),
            changes: self.changed,
            crowd: self.people.crowd().counts(),
        }
    }

    /// Each lane kind's workers walking, standing and down, as a line of text.
    #[must_use]
    pub fn status_in(&self, world: &World) -> String {
        let mut out = String::new();
        let riding = self.riders().filter(|r| !r.is_down()).count();
        if !self.riders.is_empty() {
            out.push_str(&format!("riders: {riding} of {} up; ", self.riders.len()));
        }
        if !self.cabs.is_empty() {
            let (mut belt, mut slide, mut arms) = (0.0_f64, 0.0_f64, 0);
            for c in self.cabs() {
                belt = belt.max(-c.belt_forces(world).iter().sum::<f64>());
                slide = slide.max(c.slide(world).abs());
                arms += c.hands.iter().filter(|h| **h).count();
            }
            out.push_str(&format!("cabs: belts to {belt:.0} N, slid to {:.0} mm, {arms} hands on rims; ", 1e3 * slide));
        }
        if !self.people.crowd().is_empty() {
            let [f, r, k, st] = self.people.crowd().counts();
            let seam = self.near.seam();
            out.push_str(&format!(
                "crowd: {f} full, {r} reduced, {k} kinematic, {st} statistical; seam {} crossings ({} body to body), \
                 worst {:.1e} m, {:.1e} m/s, {:.1e} of a cycle; ",
                seam.crossings, seam.between, seam.position, seam.velocity, seam.phase
            ));
        }
        let mut kinds: Vec<String> = Vec::new();
        for w in self.walkers() {
            let name = format!("{:?}", w.lane.kind);
            if !kinds.contains(&name) {
                kinds.push(name);
            }
        }
        for name in kinds {
            let (mut walking, mut down, mut laps) = (0, 0, 0);
            for w in self.walkers().filter(|w| format!("{:?}", w.lane.kind) == name) {
                walking += usize::from(w.is_walking());
                down += usize::from(w.is_down());
                laps += w.laps;
            }
            let sinks =
                self.walkers().find(|w| format!("{:?}", w.lane.kind) == name).map_or(0.0, |w| w.sinkage().value());
            let sinks = if sinks > 0.0 { format!(", boots {:.0} mm deep", 1e3 * sinks) } else { String::new() };
            out.push_str(&format!("{name}: {walking} walking, {down} down, {laps} laps{sinks}; "));
        }
        out
    }

    /// Adds the person world's state (physiology and crowd), the workers' laps and falls and the crowd's seam to a
    /// hash.
    pub fn mix(&self, h: &mut Hasher) {
        h.u64(self.people.hash());
        for w in self.walkers() {
            h.u64(u64::from(w.laps));
            h.u64(u64::from(w.falls));
        }
        for r in self.riders() {
            h.u64(u64::from(r.falls));
        }
        let seam = self.near.seam();
        h.u64(u64::from(seam.crossings));
        h.f64(seam.position);
        h.f64(seam.velocity);
        h.f64(seam.phase);
    }
}
