//! Bench 4's open roadstead (`docs/decisions.md` §1181): two workboats at anchor in a light wind, as the swell of a gale that blew itself out the
//! day before, 250 km off, comes in across it ([`kn_water_surface::Swell`]). The one on her anchor alone lies to the wind and takes the
//! swell on her side; the other has a second anchor out astern, which holds her head to it.

use kn_couple_air_water::Swell;
use kn_hydro::{Kind, Mooring, Seabed, Tackle};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{Kilograms, Meters, MetersPerSecond, Radians, Seconds};
use kn_water_surface::{Ocean, OceanFrame, SeaState};

use super::boat::{Boat, Class};
use super::crew::Scene;
use super::fleet::{PER_FRAME, SEED, STEPS};
use super::gale::blow;

/// The water's depth over the anchors, m, and how far the boats lie apart.
const DEPTH: f64 = 12.0;
const APART: f64 = 40.0;
/// Their tackle, and what each anchor has out, m.
const TACKLE: Tackle = Tackle { anchor: (Kind::Fluke, Kilograms::new(20.0)), bar: Meters::new(0.008) };
const PAID: f64 = 60.0;
/// Where her chains come aboard, ahead and astern, from her middle, m.
const ENDS: [DVec3; 2] = [DVec3::new(5.6, 0.7, 0.0), DVec3::new(-5.4, 0.3, 0.0)];
/// The breeze now, m/s, from `+x`, and the fetch it has, m.
const BREEZE: (f64, f64) = (3.0, 2.0e3);
/// The gale that was: its wind, m/s, and fetch, m; how far off and how broad, m; when it began and how long it blew, s.
const GALE: [f64; 6] = [17.0, 1.0e5, 2.5e5, 2.5e5, 5.0e4, 3.6e4];
/// How long the boats have to come to their anchors before their rolling is reckoned, s.
const SETTLES: f64 = 20.0;

/// How one of them lies.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rolls {
    /// Her heel, rad, and its root mean square since she came to her anchor.
    pub roll: [f64; 2],
    /// Her bow's bearing from the wind, rad.
    pub heads: f64,
    /// The pull on her bower's chain, N.
    pub pull: f64,
}

struct Moored {
    boat: Boat,
    chains: Vec<(Mooring, DVec3)>,
    rolls: Rolls,
    sum: f64,
}

/// The roadstead.
pub struct Roadstead {
    scene: Scene,
    boats: Vec<Moored>,
    ocean: Ocean,
    frame: OceanFrame,
    /// The swell, and whether it comes in.
    swell: kn_water_surface::Swell,
    /// Whether it does.
    pub comes: bool,
    clock: u32,
}

impl Default for Roadstead {
    fn default() -> Self {
        Self::new(true)
    }
}

/// The gale's sea, running to `−z`.
fn gale() -> kn_water_surface::Swell {
    let [wind, fetch, away, breadth, since, lasted] = GALE;
    let storm = SeaState {
        wind: MetersPerSecond::new(wind),
        fetch: Meters::new(fetch),
        peakedness: 3.3,
        spreading: 10.0,
        heading: Radians::new(-core::f64::consts::FRAC_PI_2),
    };
    let [away, breadth] = [away, breadth].map(Meters::new);
    let [since, lasted] = [since, lasted].map(Seconds::new);
    kn_water_surface::Swell { storm, away, breadth, since, lasted }
}

impl Roadstead {
    /// Both just come to anchor, with the swell or without.
    #[must_use]
    pub fn new(comes: bool) -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let drop = |at: DVec3, way: DVec3| {
            let ahead = det::sqrt(PAID * PAID - (DEPTH + 1.0) * (DEPTH + 1.0)) - 3.0;
            let bed = at + way * ahead - DVec3::Y * DEPTH;
            Mooring::drop(TACKLE, Meters::new(PAID), (Seabed::Sand, DVec3::new(bed.x, -DEPTH, bed.z)))
        };
        let [bow, stern] = ENDS;
        // Head to the wind along `+x`, and head to the swell along `+z`.
        let boats = [(0.5, 0.0, false), (-0.5, -core::f64::consts::FRAC_PI_2, true)]
            .into_iter()
            .filter_map(|(side, heading, both)| {
                let at = DVec3::Z * (side * APART);
                let mut boat = Boat::launch(world, Class::Workboat, at, heading, false).ok()?;
                boat.drives.clear();
                let turn = world.pose(boat.body())?.rotation;
                let mut chains = vec![(drop(at + turn * bow, turn * DVec3::X), bow)];
                if both {
                    chains.push((drop(at + turn * stern, turn * -DVec3::X), stern));
                }
                Some(Moored { boat, chains, rolls: Rolls::default(), sum: 0.0 })
            })
            .collect();
        let swell = gale();
        let (wind, fetch) = BREEZE;
        let breeze = SeaState {
            wind: MetersPerSecond::new(wind),
            fetch: Meters::new(fetch),
            heading: Radians::new(core::f64::consts::PI),
            ..swell.storm
        };
        let ocean = Ocean::crossed(SEED, &breeze, comes.then_some(&swell), None);
        let frame = ocean.frame(Seconds::ZERO);
        Self { scene, boats, ocean, frame, swell, comes, clock: 0 }
    }

    /// The same with the swell gone, or come back.
    pub fn act(&mut self) {
        *self = Self::new(!self.comes);
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        let now = f64::from(self.clock) / f64::from(STEPS);
        self.frame = self.ocean.frame(Seconds::new(now));
        let peak = self.swell.peak().value();
        let k = peak * peak / super::boat::GRAVITY;
        let sea = &self.frame;
        for _ in 0..PER_FRAME {
            let world = self.scene.world_mut();
            for m in &mut self.boats {
                let swell = Swell::under(&m.boat.hull, world, k, |p| {
                    let here = sea.surface(p.x, p.z);
                    (here.lift, here.velocity)
                });
                let read = sea.reader();
                let _ = m.boat.load(world, &|p: DVec3| Meters::new(read.level(p.x, p.z)), swell, dt);
                let body = m.boat.body();
                blow(world, body, BREEZE.0);
                let Some(pose) = world.pose(body) else { continue };
                for (n, (mooring, end)) in m.chains.iter_mut().enumerate() {
                    let at = pose.position + pose.rotation * *end;
                    let held = mooring.step(at, dt);
                    world.apply_force(body, held.force, at);
                    if n == 0 {
                        m.rolls.pull = held.force.length();
                    }
                }
            }
            let _ = self.scene.step();
            self.clock += 1;
        }
        let kept = now - SETTLES;
        for m in &mut self.boats {
            let Some(pose) = self.scene.world().pose(m.boat.body()) else { continue };
            let (nose, side) = (pose.rotation * DVec3::X, pose.rotation * DVec3::Z);
            let roll = det::asin(det::clamp(-side.y, -1.0, 1.0));
            if kept > 0.0 {
                m.sum += roll * roll / 60.0;
                m.rolls.roll[1] = det::sqrt(m.sum / (kept + 1.0 / 60.0));
            }
            m.rolls.roll[0] = roll;
            m.rolls.heads = det::atan2(nose.z, nose.x);
        }
    }

    /// The swell: its height, m, and its peak period, s.
    #[must_use]
    pub fn swell(&self) -> [f64; 2] {
        [self.swell.height().value(), core::f64::consts::TAU / self.swell.peak().value()]
    }

    /// How each lies, the one on a single anchor first.
    pub fn lies(&self) -> impl Iterator<Item = Rolls> + '_ {
        self.boats.iter().map(|m| m.rolls)
    }

    /// The sea's height at a place, m.
    #[must_use]
    pub fn surface(&self, x: f64, z: f64) -> f64 {
        self.frame.level(x, z)
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Whether `body` is one of the boats, whose shells are drawn for them.
    #[must_use]
    pub fn is_boat(&self, body: BodyId) -> bool {
        self.boats.iter().any(|m| m.boat.body() == body)
    }

    /// Their hulls' shells where they are, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boats.iter().flat_map(|m| m.boat.faces(self.world())).collect()
    }

    /// Their chains' first lengths from the boats and their buoys over the anchors, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for m in &self.boats {
            let Some(pose) = self.world().pose(m.boat.body()) else { continue };
            for (mooring, end) in &m.chains {
                let from = pose.position + pose.rotation * *end;
                let way = mooring.anchor - from;
                let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
                out.push((DVec3::new(way.length(), 0.06, 0.06), Pose::new(from + 0.5 * way, turn)));
                out.push((DVec3::new(0.6, 0.15, 0.7), Pose::at(mooring.anchor)));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Seventy seconds of it.
    fn lies(comes: bool) -> [Rolls; 2] {
        let mut r = Roadstead::new(comes);
        (0..70 * 60).for_each(|_| r.frame());
        let [a, b] = r.lies().collect::<Vec<_>>()[..] else { unreachable!() };
        println!("{comes} {:.2?}: {a:.3?} {b:.3?}", r.swell());
        [a, b]
    }

    /// The swell rolls the boat that lies to the wind many times as far as the breeze's own sea does; the one held head to it rolls far less.
    #[test]
    fn a_swell_across_the_wind_rolls_who_lies_to_the_wind() {
        let (with, without) = (std::thread::spawn(|| lies(true)), lies(false));
        let [free, held] = with.join().unwrap();
        assert!(free.roll[1] > 4.0 * without[0].roll[1] && free.roll[1] > 2.0 * held.roll[1], "{free:?} {held:?}");
        assert!(free.heads.abs() < 0.6 && (held.heads.abs() - 1.571).abs() < 0.4, "{free:?} {held:?}");
    }
}
