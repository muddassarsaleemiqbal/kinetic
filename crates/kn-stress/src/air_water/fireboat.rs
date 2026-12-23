//! Bench 4's fire boat (`docs/decisions.md` §1188): an 8 t workboat on a calm, a monitor on its wheelhouse throwing 7,200 L of sea a minute at a launch as big that lies adrift
//! 30 m off ([`kn_couple_machines::WaterJet`]). What leaves the nozzle pushes back on her: she goes astern, or heels where it points abeam, unless her screws hold her;
//! and where it lands it pushes the launch away.

use kn_couple_air_water::Swell;
use kn_couple_machines::{Thrown, WaterJet};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, Seconds};

use super::boat::{Boat, Class, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};

/// The monitor's nozzle, m across, on her wheelhouse, from her middle, m, how far up it points, rad, and what its pump gives, m³/s, and how fast that comes on, 1/s.
const NOZZLE: f64 = 0.06;
const MOUNT: DVec3 = DVec3::new(1.0, 3.2, 0.0);
const RAISED: f64 = 0.05;
const PUMP: (f64, f64) = (0.12, 0.5);
/// How far off the launch lies, m.
const OFF: f64 = 30.0;
/// Where her screws push, from her middle, m, and what they give against how far she has gone from her place and how fast, N/m and N s/m.
const SCREWS: DVec3 = DVec3::new(-4.0, -0.6, 0.0);
const HOLDS: [f64; 2] = [2_000.0, 6_000.0];

/// How she works it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Plays {
    /// Over her bow, her screws stopped.
    #[default]
    Adrift,
    /// Over her bow, her screws holding her.
    Held,
    /// Over her side, her screws stopped.
    Abeam,
}

/// What it does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Playing {
    /// The water it throws, m³/s, how fast it leaves, m/s, and how hard it pushes back, N.
    pub jet: [f64; 3],
    /// How far she has gone from her place, m, and how fast she goes, m/s.
    pub gone: [f64; 2],
    /// How far she heels, rad.
    pub heel: f64,
    /// How hard it pushes the launch, N, and how far it has gone, m.
    pub launch: [f64; 2],
}

/// The scene.
pub struct Fireboat {
    /// How she works it.
    pub plays: Plays,
    scene: Scene,
    boats: Vec<Boat>,
    jet: Option<WaterJet>,
    flow: f64,
    last: Thrown,
}

impl Default for Fireboat {
    fn default() -> Self {
        Self::new(Plays::Adrift)
    }
}

impl Fireboat {
    /// Both lying still, the pump just started.
    #[must_use]
    pub fn new(plays: Plays) -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let way = if plays == Plays::Abeam { DVec3::Z } else { DVec3::X };
        // The launch lies across the jet.
        let across = if plays == Plays::Abeam { 0.0 } else { core::f64::consts::FRAC_PI_2 };
        let boats: Vec<Boat> = [(DVec3::ZERO, 0.0), (way * OFF, across)]
            .into_iter()
            .filter_map(|(at, heading)| {
                let mut boat = Boat::launch(world, Class::Workboat, at, heading, false).ok()?;
                boat.drives.clear();
                Some(boat)
            })
            .collect();
        let (sin, cos) = det::sin_cos(RAISED);
        let points = (MOUNT, way * cos + DVec3::Y * sin);
        let jet = boats.first().map(|b| WaterJet::new(b.body(), points, Meters::new(NOZZLE)));
        Self { plays, scene, boats, jet, flow: 0.0, last: Thrown::default() }
    }

    /// The next way to work it.
    pub fn act(&mut self) {
        *self = Self::new(match self.plays {
            Plays::Adrift => Plays::Held,
            Plays::Held => Plays::Abeam,
            Plays::Abeam => Plays::Adrift,
        });
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        let (most, comes) = PUMP;
        for _ in 0..PER_FRAME {
            let world = self.scene.world_mut();
            for boat in &mut self.boats {
                let _ = boat.load(world, &|_: DVec3| Meters::ZERO, Swell::CALM, dt);
            }
            self.flow += (most - self.flow) * comes * dt.value();
            if let Some(jet) = &self.jet {
                self.last = jet.throw(world, CubicMetersPerSecond::new(self.flow), KilogramsPerCubicMeter::new(SEA));
                if self.plays == Plays::Held
                    && let (Some(pose), Some((v, _))) = (world.pose(jet.body), world.velocity(jet.body))
                {
                    let [stiff, damps] = HOLDS;
                    let push = -stiff * pose.position.x - damps * v.x;
                    world.apply_force(jet.body, DVec3::X * push, pose.transform_point(SCREWS));
                }
            }
            let _ = self.scene.step();
        }
    }

    /// What it does.
    #[must_use]
    pub fn playing(&self) -> Option<Playing> {
        let [boat, launch] = self.boats.as_slice() else { return None };
        let world = self.world();
        let (pose, (v, _)) = (world.pose(boat.body())?, world.velocity(boat.body())?);
        let level = |p: DVec3| DVec3::new(p.x, 0.0, p.z);
        let from = if self.plays == Plays::Abeam { DVec3::Z } else { DVec3::X } * OFF;
        Some(Playing {
            jet: [self.flow, self.last.speed.value(), self.last.push.value()],
            gone: [level(pose.position).length(), level(v).length()],
            heel: det::asin(det::clamp(-(pose.rotation * DVec3::Z).y, -1.0, 1.0)),
            launch: [
                self.last.lands.map_or(0.0, |(.., push)| push.value()),
                (level(world.pose(launch.body())?.position) - from).length(),
            ],
        })
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Whether `body` is one of the boats, whose shells are drawn for them.
    #[must_use]
    pub fn is_boat(&self, body: BodyId) -> bool {
        self.boats.iter().any(|b| b.body() == body)
    }

    /// Their hulls' shells where they are, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boats.iter().flat_map(|b| b.faces(self.world())).collect()
    }

    /// Her wheelhouse with the monitor on it, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let Some((pose, jet)) = self.jet.as_ref().and_then(|j| Some((self.world().pose(j.body)?, j))) else {
            return Vec::new();
        };
        let house = Pose::at(DVec3::new(0.6, 1.8, 0.0));
        let turn = DQuat::from_rotation_arc(DVec3::X, jet.mouth.1);
        let barrel = Pose::new(MOUNT - jet.mouth.1 * 0.4, turn);
        vec![(DVec3::new(2.2, 2.2, 1.8), pose.compose(&house)), (DVec3::new(0.8, 0.14, 0.14), pose.compose(&barrel))]
    }

    /// The jet as lengths of water (size, m, and place), wider the further it has come.
    #[must_use]
    pub fn water(&self) -> Vec<(DVec3, Pose)> {
        let Some(jet) = &self.jet else { return Vec::new() };
        let path = jet.path(self.world(), CubicMetersPerSecond::new(self.flow));
        let lengths = path.windows(2).filter_map(|w| Some((*w.first()?, *w.get(1)?)));
        let mut wide = NOZZLE;
        lengths
            .map_while(|(a, b)| {
                let along = b - a;
                wide += 0.02 * along.length();
                let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::X));
                (a.y > 0.0).then(|| (DVec3::new(along.length(), wide, wide), Pose::new(0.5 * (a + b), turn)))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand it pushes back with `ρ Q² / A` = 5.2 kN. That sets her adrift astern, and the launch off ahead of it; her screws hold her within three metres;
    /// abeam it heels her by some degrees.
    #[test]
    fn a_monitor_drives_its_boat_astern_or_heels_her() {
        let runs = [Plays::Adrift, Plays::Held, Plays::Abeam].map(|plays| {
            std::thread::spawn(move || {
                let mut f = Fireboat::new(plays);
                let mut struck = 0.0_f64;
                for _ in 0..30 * 60 {
                    f.frame();
                    struck = struck.max(f.playing().unwrap().launch[0]);
                }
                println!("{plays:?} {struck:.0} N, {:.3?}", f.playing());
                (f.playing().unwrap(), struck)
            })
        });
        let [adrift, held, abeam] = runs.map(|r| r.join().unwrap());
        let ((adrift, _), (held, struck), (abeam, _)) = (adrift, held, abeam);
        assert!((adrift.jet[2] / 5_220.0 - 1.0).abs() < 0.01, "{adrift:?}");
        assert!(adrift.gone[0] > 15.0 && adrift.launch[1] > 3.0, "{adrift:?}");
        assert!(held.gone[0] < 3.0 && struck > 3_000.0 && held.launch[1] > 10.0, "{struck} N, {held:?}");
        assert!((0.04..0.35).contains(&abeam.heel.abs()), "{abeam:?}");
    }
}
