//! Bench 4's workboat that weighs her anchor (`docs/decisions.md` §1090): 30 m of 8 mm chain in 8 m of water, and a windlass of a kilowatt that has to bring it in ([`kn_couple_machines::Windlass`]).
//!
//! In a breeze she comes up to her anchor, breaks it out with her chain up and down, and has it at her bow in two minutes, 15 A on the gypsy and some 170 as it breaks out. A gale hardly slows a windlass of this size, which pulls nearly four kilonewtons against the wind's one and a half: what it costs is current, three times as much all the way, and her batteries sag with it (to 11.5 V as the anchor breaks out, whatever the wind).
//! With the anchor under a rock the chain comes in until it is bar taut; then the windlass stalls on it, the stopper takes the strain, and the motor draws hundreds of amperes until its breaker trips. Her bow is pulled down meanwhile.

use kn_couple_air_water::Swell;
use kn_couple_machines::{Heave, Windlass, WindlassSpec, Wound};
use kn_hydro::{Holds, Kind, Mooring, Seabed, Tackle};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{Kilograms, Meters, Newtons, Seconds, Volts};

use super::boat::{Boat, Class};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};

/// The water's depth and the chain that is out, m.
const DEPTH: f64 = 8.0;
const PAID: f64 = 30.0;
/// Her tackle: 25 kg and 8 mm.
const TACKLE: Tackle = Tackle { anchor: (Kind::Fluke, Kilograms::new(25.0)), bar: Meters::new(0.008) };
/// The breeze and the gale, m/s, and their gusts' share and period, s.
const WINDS: [f64; 2] = [6.0, 19.0];
const GUSTS: (f64, f64) = (0.25, 11.0);
/// How long she lies before her skipper heaves, s.
const LIES: f64 = 8.0;
/// How long her skipper leaves a tripped breaker, s.
const COOLS: f64 = 60.0;
/// Her windage from ahead and abeam, m² of plate, and its middle, and where her chain comes aboard, from her middle, m.
const WINDAGE: [f64; 2] = [6.0, 17.0];
const WHEELHOUSE: DVec3 = DVec3::new(0.7, 1.1, 0.0);
const BOW: DVec3 = DVec3::new(5.6, 0.7, 0.0);
const AIR: f64 = 1.225;
/// Her batteries at rest, V, and their and their leads' resistance, Ω.
const BOARD: (f64, f64) = (12.7, 0.006);
/// The chain that is left out with her anchor on its roller, m.
const HOME: f64 = 0.6;
/// How much of the straight way from the bow to the anchor the chain is hauled in to at the shortest: the rest is its stretch.
const TAUT: f64 = 0.998;
/// How many boxes the chain is drawn as.
const LINKS: u32 = 12;

/// What she heaves against.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Against {
    /// A breeze.
    #[default]
    Breeze,
    /// A gale.
    Gale,
    /// A rock that her anchor is under.
    Rock,
}

/// How it goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Weighs {
    /// Time, s, and the wind, m/s.
    pub time: f64,
    /// See `time`.
    pub wind: f64,
    /// The chain that is out, m, and what it pulls her bow with, N.
    pub out: f64,
    /// See `out`.
    pub pulls: f64,
    /// Whether her anchor is off the bed, and whether it is home.
    pub aweigh: bool,
    /// See `aweigh`.
    pub home: bool,
    /// What her windlass does, and whether its breaker has tripped.
    pub windlass: Wound,
    /// See `windlass`.
    pub tripped: bool,
    /// Her batteries' voltage.
    pub volts: f64,
    /// Her bow's dip under level, rad.
    pub dips: f64,
}

/// The bench.
pub struct Heaving {
    /// What she heaves against.
    pub against: Against,
    scene: Scene,
    boat: Option<Boat>,
    mooring: Mooring,
    windlass: Windlass,
    holds: Option<Holds>,
    /// Where her chain comes aboard now, m.
    bow: DVec3,
    waits: f64,
    reading: Weighs,
}

impl Default for Heaving {
    fn default() -> Self {
        Self::new(Against::Breeze)
    }
}

impl Heaving {
    /// She lies to her anchor, dug in.
    #[must_use]
    pub fn new(against: Against) -> Self {
        let mut scene = Scene::new(None);
        let boat = Boat::launch(scene.world_mut(), Class::Workboat, DVec3::ZERO, 0.0, false).ok().map(|mut boat| {
            boat.drives.clear();
            boat
        });
        let ahead = det::sqrt(PAID * PAID - (DEPTH + 1.0) * (DEPTH + 1.0)) - 2.0;
        let bed = DVec3::new(BOW.x + ahead, -DEPTH, 0.0);
        let mut mooring = Mooring::drop(TACKLE, Meters::new(PAID), (Seabed::Sand, bed));
        mooring.fouled = against == Against::Rock;
        let reading = Weighs {
            time: 0.0,
            wind: 0.0,
            out: PAID,
            pulls: 0.0,
            aweigh: false,
            home: false,
            windlass: Wound::default(),
            tripped: false,
            volts: BOARD.0,
            dips: 0.0,
        };
        let windlass = Windlass::new(WindlassSpec::kilowatt());
        let bow = DVec3::new(BOW.x, BOW.y, 0.0);
        Self { against, scene, boat, mooring, windlass, holds: None, bow, waits: 0.0, reading }
    }

    /// The bench's one act: the next thing to heave against.
    pub fn act(&mut self) {
        *self = Self::new(match self.against {
            Against::Breeze => Against::Gale,
            Against::Gale => Against::Rock,
            Against::Rock => Against::Breeze,
        });
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            self.step(1.0 / f64::from(STEPS));
        }
    }

    fn step(&mut self, h: f64) {
        let dt = Seconds::new(h);
        let (gusts, period) = GUSTS;
        let steady = if self.against == Against::Gale { WINDS[1] } else { WINDS[0] };
        let now = self.reading.time;
        let wind = steady * (now / 5.0).min(1.0) * (1.0 + gusts * det::sin(core::f64::consts::TAU * now / period));
        self.reading.wind = wind;
        self.heave(h);
        let world = self.scene.world_mut();
        if let Some(boat) = &mut self.boat {
            let _ = boat.load(world, &|_| Meters::new(0.0), Swell::CALM, dt);
            let body = boat.body();
            if let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) {
                let past = pose.rotation.inverse() * (DVec3::X * -wind - v);
                let [ahead, abeam] = WINDAGE;
                let blows = DVec3::new(ahead * past.x.abs() * past.x, 0.0, abeam * past.z.abs() * past.z);
                world.apply_force(
                    body,
                    pose.rotation * blows * (0.5 * AIR),
                    pose.position + pose.rotation * WHEELHOUSE,
                );
                let bow = pose.position + pose.rotation * BOW;
                self.bow = bow;
                let held = self.mooring.step(bow, dt);
                world.apply_force(body, held.force, bow);
                self.holds = Some(held);
                self.reading.pulls = held.force.length();
                self.reading.dips = -det::asin((pose.rotation * DVec3::X).y.clamp(-1.0, 1.0));
            }
        }
        let _ = self.scene.step();
        self.reading.time += h;
    }

    /// Her skipper on the switch, and what comes in by it.
    fn heave(&mut self, h: f64) {
        let r = &mut self.reading;
        r.home |= self.mooring.paid.value() <= HOME;
        // A tripped breaker is left to cool, and pushed in again.
        self.waits = if self.windlass.tripped() { self.waits + h } else { 0.0 };
        if self.waits > COOLS {
            self.windlass.reset();
        }
        let heave = if r.time > LIES && !r.home { Heave::Up } else { Heave::Stop };
        let (rest, leads) = BOARD;
        r.volts = rest - leads * r.windlass.draws.value();
        r.windlass = self.windlass.step(heave, Volts::new(r.volts), Newtons::new(r.pulls), Seconds::new(h));
        // The gypsy cannot haul in a chain that is already bar taut: a fifth of a percent of stretch is more than its cone holds, and it slips.
        let taut = TAUT * (self.bow - self.mooring.anchor).length();
        let paid = (self.mooring.paid.value() - r.windlass.comes.value() * h).max(taut);
        self.mooring.paid = Meters::new(paid);
        (r.out, r.aweigh, r.tripped) = (self.mooring.paid.value(), self.mooring.aweigh(), self.windlass.tripped());
    }

    /// How it goes.
    #[must_use]
    pub const fn reading(&self) -> Weighs {
        self.reading
    }

    /// Her windlass, to draw.
    #[must_use]
    pub const fn windlass(&self) -> &Windlass {
        &self.windlass
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Her hull's body.
    #[must_use]
    pub fn body(&self) -> Option<BodyId> {
        self.boat.as_ref().map(Boat::body)
    }

    /// Where she is.
    #[must_use]
    pub fn pose(&self) -> Option<Pose> {
        self.world().pose(self.body()?)
    }

    /// Her hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boat.iter().flat_map(|boat| boat.faces(self.world())).collect()
    }

    /// Her anchor, its rock and its chain, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = vec![(DVec3::new(0.6, 0.15, 0.7), Pose::at(self.mooring.anchor))];
        if self.against == Against::Rock {
            out.push((DVec3::new(1.6, 0.9, 1.8), Pose::at(self.mooring.anchor + DVec3::new(0.5, 0.35, 0.0))));
        }
        let (Some(pose), Some(holds)) = (self.pose(), &self.holds) else { return out };
        if self.mooring.parted() {
            return out;
        }
        let bow = pose.position + pose.rotation * BOW;
        let mut last = self.mooring.anchor;
        for i in 1..=LINKS {
            let next = holds.chain.along_it(&self.mooring, bow, f64::from(i) / f64::from(LINKS));
            let way = next - last;
            let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
            out.push((DVec3::new(way.length(), 0.06, 0.06), Pose::new(0.5 * (last + next), turn)));
            last = next;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn runs(against: Against, seconds: u32) -> Weighs {
        let mut h = Heaving::new(against);
        for k in 0..60 * seconds {
            h.frame();
            if k % 1_200 == 1_199 {
                println!("{against:?} {:.2?}", h.reading());
            }
        }
        h.reading()
    }

    /// In a breeze her anchor is home within three minutes, its breaker never tripped.
    #[test]
    fn she_weighs_in_a_breeze() {
        let r = runs(Against::Breeze, 170);
        assert!(r.home && r.aweigh && !r.tripped);
    }

    /// A gale hardly slows it. What it costs is current: three times as much while it hauls, and the batteries sag.
    #[test]
    fn a_gale_costs_current_and_not_much_time() {
        let weighs = |against| {
            let mut h = Heaving::new(against);
            let (mut draws, mut steps, mut volts) = (0.0, 0u32, 0.0);
            while !h.reading().home && h.reading().time < 300.0 {
                h.frame();
                let r = h.reading();
                if r.windlass.motor.value() > 1.0 {
                    (draws, steps, volts) = (draws + r.windlass.draws.value(), steps + 1, volts + r.volts);
                }
            }
            let (mean, held) = (draws / f64::from(steps.max(1)), volts / f64::from(steps.max(1)));
            println!("{against:?}: {:.0} s, {mean:.0} A while hauling, {held:.2} V on the board", h.reading().time);
            (h.reading().time, mean, held)
        };
        let (breeze, gale) = (weighs(Against::Breeze), weighs(Against::Gale));
        assert!(gale.0 < breeze.0 + 30.0 && gale.1 > 2.5 * breeze.1 && gale.2 < breeze.2 - 0.05);
    }

    /// Under a rock the anchor stays: the chain comes in to bar taut, the windlass stalls on it, her bow is pulled down and the breaker trips.
    #[test]
    fn a_rock_keeps_it() {
        let r = runs(Against::Rock, 170);
        println!("{r:.2?}");
        assert!(!r.aweigh && r.tripped && r.out > DEPTH && r.windlass.stopped && r.dips > 0.02);
    }
}
