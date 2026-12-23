//! Two workboats at anchor in a short sea (`docs/catalogue/marine.md`, `mooring_fitting`): both lie to 40 kg of fluke anchor on 40 m of 8 mm chain in 8 m of water, dug into sand, with waves of
//! 1.2 m running in on them and 15 m/s of wind. One lies to the chain itself, and every sea that throws her back when it is all but straight brings her up on it at once and plucks her anchor a
//! little further. The other has eight metres of 12 mm nylon hooked on it, which gives (`kn_hydro::Snubber`), and hers stays where it is. `act` hooks nylon on the first's too.

use kn_couple_air_water::Swell;
use kn_hydro::{Holds, Kind, Mooring, Seabed, Snubber, Tackle};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{Kilograms, Meters, Newtons, Seconds};

use super::boat::{Boat, Class};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::gale::{Seas, blow};

/// The water's depth, m, and how far the boats lie apart.
const DEPTH: f64 = 8.0;
const APART: f64 = 24.0;
/// Their tackle, and how much of its chain is out.
const TACKLE: Tackle = Tackle { anchor: (Kind::Fluke, Kilograms::new(40.0)), bar: Meters::new(0.008) };
const PAID: f64 = 40.0;
/// The second's snubber: 8 m of 12 mm nylon, 3 m of chain slack beside it.
const NYLON: Snubber = Snubber { length: Meters::new(8.0), parts: Newtons::new(29.4e3), slack: Meters::new(3.0) };
/// The waves, how long they and the wind take to get up, s, and the wind, m/s.
const SEAS: Seas = Seas { high: 1.2, period: 4.0 };
const RISES: f64 = 15.0;
const WIND: f64 = 15.0;
/// The bow roller from her middle, m.
const BOW: DVec3 = DVec3::new(5.6, 0.7, 0.0);
/// How many boxes a chain is drawn as.
const LINKS: u32 = 12;

/// One of the boats.
struct Rides {
    boat: Boat,
    mooring: Mooring,
    holds: Option<Holds>,
    /// The hardest her bow has been snatched, N.
    snatched: f64,
}

/// The two of them.
pub struct Snatch {
    scene: Scene,
    rides: Vec<Rides>,
    clock: u32,
}

/// How a boat rides.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rode {
    /// What her chain and anchor do.
    pub holds: Holds,
    /// How far her anchor has dragged, m, and the hardest she has been snatched, N.
    pub plucked: [f64; 2],
    /// Whether she has nylon on.
    pub nylon: bool,
}

impl Default for Snatch {
    fn default() -> Self {
        Self::new()
    }
}

impl Snatch {
    /// Both dug in, head to the sea.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let rides = [(None, 0.5), (Some(NYLON), -0.5)]
            .into_iter()
            .filter_map(|(snubber, side)| {
                let at = DVec3::Z * (side * APART);
                let mut boat = Boat::launch(world, Class::Workboat, at, 0.0, false).ok()?;
                boat.drives.clear();
                let ahead = det::sqrt(PAID * PAID - (DEPTH + 1.0) * (DEPTH + 1.0)) - 1.0;
                let bed = at + DVec3::new(BOW.x + ahead, -DEPTH, 0.0);
                let mut mooring = Mooring::drop(TACKLE, Meters::new(PAID), (Seabed::Sand, bed)).dug_in();
                mooring.snubber = snubber;
                Some(Rides { boat, mooring, holds: None, snatched: 0.0 })
            })
            .collect();
        Self { scene, rides, clock: 0 }
    }

    /// The first has nylon hooked on too; past that both come to anchor afresh.
    pub fn act(&mut self) {
        match self.rides.first_mut() {
            Some(first) if first.mooring.snubber.is_none() => {
                first.mooring.snubber = Some(NYLON);
                first.snatched = 0.0;
            }
            _ => *self = Self::new(),
        }
    }

    /// How much of the sea and the wind there is.
    fn blows(&self) -> f64 {
        (f64::from(self.clock) / f64::from(STEPS) / RISES).min(1.0)
    }

    /// The water's height at `x`, m.
    #[must_use]
    pub fn surface(&self, x: f64) -> f64 {
        SEAS.at(self.clock, self.blows(), x).0
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        for _ in 0..PER_FRAME {
            let (clock, share) = (self.clock, self.blows());
            let surface = |p: DVec3| Meters::new(SEAS.at(clock, share, p.x).0);
            let world = self.scene.world_mut();
            for rides in &mut self.rides {
                let swell = Swell::under(&rides.boat.hull, world, SEAS.wavenumber(), |p| {
                    let (_, lift, velocity) = SEAS.at(clock, share, p.x);
                    (lift, velocity)
                });
                let _ = rides.boat.load(world, &surface, swell, dt);
                rides.ride(world, WIND * share, dt);
            }
            let _ = self.scene.step();
            self.clock += 1;
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Whether `body` is one of the boats, whose shells are drawn for them.
    #[must_use]
    pub fn is_boat(&self, body: BodyId) -> bool {
        self.rides.iter().any(|r| r.boat.body() == body)
    }

    /// Their hulls' shells where they are, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.rides.iter().flat_map(|r| r.boat.faces(self.world())).collect()
    }

    /// How each rides, the one on her chain first.
    pub fn rides(&self) -> impl Iterator<Item = Rode> + '_ {
        self.rides.iter().filter_map(|r| {
            Some(Rode {
                holds: r.holds?,
                plucked: [r.mooring.dragged().value(), r.snatched],
                nylon: r.mooring.snubber.is_some(),
            })
        })
    }

    /// The anchors, their chains and the nylon, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for r in &self.rides {
            out.push((DVec3::new(0.6, 0.15, 0.7), Pose::at(r.mooring.anchor)));
            let (Some(pose), Some(holds)) = (self.world().pose(r.boat.body()), r.holds) else { continue };
            if r.mooring.parted() {
                continue;
            }
            let bow = pose.position + pose.rotation * BOW;
            let mut last = r.mooring.anchor;
            for i in 1..=LINKS {
                let next = holds.chain.along_it(&r.mooring, bow, f64::from(i) / f64::from(LINKS));
                let way = next - last;
                let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
                out.push((DVec3::new(way.length(), 0.06, 0.06), Pose::new(0.5 * (last + next), turn)));
                last = next;
            }
        }
        out
    }
}

impl Rides {
    /// The wind's push on her and her anchor's, for the coming step.
    fn ride(&mut self, world: &mut World, wind: f64, dt: Seconds) {
        let body = self.boat.body();
        blow(world, body, wind);
        let Some(pose) = world.pose(body) else { return };
        let bow = pose.position + pose.rotation * BOW;
        let held = self.mooring.step(bow, dt);
        world.apply_force(body, held.force, bow);
        self.snatched = det::max(self.snatched, held.force.length());
        self.holds = Some(held);
    }
}

#[cfg(test)]
mod tests {
    use super::{Rode, Snatch};

    /// The boat on her chain alone is snatched as hard as her anchor holds, sea after sea, and it walks; the one on nylon stays. With nylon on hers too it walks no further.
    #[test]
    fn nylon_takes_the_seas() {
        let mut bay = Snatch::new();
        let run = |bay: &mut Snatch, seconds: u32| {
            for _ in 0..60 * seconds {
                bay.frame();
            }
            let rides: Vec<Rode> = bay.rides().collect();
            println!("{:.2?}", rides.iter().map(|r| (r.plucked, r.nylon)).collect::<Vec<_>>());
            rides
        };
        let early = run(&mut bay, 60);
        let late = run(&mut bay, 60);
        let walks = |n: usize| late[n].plucked[0] - early[n].plucked[0];
        assert!(walks(0) > 0.8 && walks(1) < 0.1, "{early:?} then {late:?}");
        assert!(late[1].plucked[0] < 0.6 * late[0].plucked[0], "{late:?}");
        bay.act();
        let hooked = run(&mut bay, 15);
        let held = run(&mut bay, 60);
        assert!(held[0].plucked[0] - hooked[0].plucked[0] < 0.1, "{hooked:?} then {held:?}");
    }
}
