//! Two workboats with their engines dead in a gale and no ground under them (`docs/catalogue/marine.md`, `anchor`: sea anchors): 20 m/s of wind and waves of 2 m. One lies as she will, falls off
//! beam to the sea and is blown away over it. The other streams a sea anchor of 12 ft on 60 m of 14 mm nylon from her bow ([`kn_hydro::Drogue`]), and lies to it. `act` has the first stream hers.

use kn_couple_air_water::Swell;
use kn_hydro::{Drogue, Streamed};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, Seconds};

use super::boat::{Boat, Class};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::gale::{Seas, blow};

/// The waves, how long they and the wind take to get up, s, and the wind, m/s.
const SEAS: Seas = Seas { high: 2.0, period: 6.0 };
const RISES: f64 = 15.0;
const WIND: f64 = 20.0;
/// How far the boats lie apart, m.
const APART: f64 = 40.0;
/// The canopy, m across, its rode and what that parts at, and how deep it swims, m.
const CANOPY: f64 = 3.66;
const RODE: (Meters, Newtons) = (Meters::new(60.0), Newtons::new(40e3));
const DEEP: f64 = 4.0;
/// The bow cleat from her middle, m, and sea water, kg/m³.
const BOW: DVec3 = DVec3::new(5.6, 0.7, 0.0);
const SEA: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1025.0);
/// How many boxes a rode is drawn as.
const PIECES: u32 = 12;

/// The two of them.
pub struct Adrift {
    scene: Scene,
    boats: Vec<(Boat, Option<Streamed>, [f64; 2])>,
    clock: u32,
}

/// How a boat lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drifting {
    /// How far off the wind her bow is, how far she heels, the most she has, rad, and how fast she is blown away, m/s.
    pub lies: [f64; 4],
    /// Her rode's pull, N, if she has a sea anchor out.
    pub pull: Option<f64>,
}

impl Default for Adrift {
    fn default() -> Self {
        Self::new()
    }
}

impl Adrift {
    /// Both head to a wind just getting up, the first a little off it.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let boats = [(0.5, false), (-0.5, true)]
            .into_iter()
            .filter_map(|(side, streams)| {
                let mut boat = Boat::launch(world, Class::Workboat, DVec3::Z * (side * APART), 0.1, false).ok()?;
                boat.drives.clear();
                let streamed = streams.then(|| Self::streamed(world, boat.body())).flatten();
                Some((boat, streamed, [0.0; 2]))
            })
            .collect();
        Self { scene, boats, clock: 0 }
    }

    /// A sea anchor put over ahead of `body`, its rode paid out.
    fn streamed(world: &World, body: BodyId) -> Option<Streamed> {
        let bow = world.pose(body)?.transform_point(BOW);
        let ahead = det::sqrt(RODE.0.value() * RODE.0.value() - DEEP * DEEP);
        let at = DVec3::new(bow.x + ahead, -DEEP, bow.z);
        Some(Streamed::new(Drogue::canopy(Meters::new(CANOPY), RODE, SEA), at))
    }

    /// The first streams a sea anchor too; past that both begin afresh.
    pub fn act(&mut self) {
        let world = self.scene.world();
        match self.boats.first_mut() {
            Some((boat, streamed @ None, most)) => {
                *streamed = Self::streamed(world, boat.body());
                *most = [0.0; 2];
            }
            _ => *self = Self::new(),
        }
    }

    /// How much of the gale there is.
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
        let k = SEAS.wavenumber();
        for _ in 0..PER_FRAME {
            let (clock, share) = (self.clock, self.blows());
            let surface = |p: DVec3| Meters::new(SEAS.at(clock, share, p.x).0);
            let world = self.scene.world_mut();
            for (boat, streamed, [most, pull]) in &mut self.boats {
                let swell = Swell::under(&boat.hull, world, k, |p| {
                    let (_, lift, velocity) = SEAS.at(clock, share, p.x);
                    (lift, velocity)
                });
                let _ = boat.load(world, &surface, swell, dt);
                let body = boat.body();
                blow(world, body, WIND * share);
                let Some(pose) = world.pose(body) else { continue };
                *most = det::max(*most, heel(&pose));
                let Some(streamed) = streamed else { continue };
                let bow = pose.transform_point(BOW);
                // Down there less of the waves is left.
                let flow = SEAS.at(clock, share, streamed.at.x).2 * det::exp(k * streamed.at.y.min(0.0));
                let pulls = streamed.step(bow, flow, SEA, dt);
                *pull = pulls.length();
                world.apply_force(body, pulls, bow);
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

    /// Between the two of them, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> DVec3 {
        let at = |(boat, ..): &(Boat, _, _)| self.world().pose(boat.body()).map_or(DVec3::ZERO, |p| p.position);
        self.boats.iter().map(at).sum::<DVec3>() * 0.5
    }

    /// Whether `body` is one of the boats, whose shells are drawn for them.
    #[must_use]
    pub fn is_boat(&self, body: BodyId) -> bool {
        self.boats.iter().any(|(boat, ..)| boat.body() == body)
    }

    /// Their hulls' shells where they are, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boats.iter().flat_map(|(boat, ..)| boat.faces(self.world())).collect()
    }

    /// How each lies, the one with nothing out first.
    pub fn lies(&self) -> impl Iterator<Item = Drifting> + '_ {
        self.boats.iter().filter_map(|(boat, streamed, [most, pull])| {
            let (pose, (v, _)) = (self.world().pose(boat.body())?, self.world().velocity(boat.body())?);
            let ahead = pose.rotation * DVec3::X;
            let off = det::atan2(ahead.z.abs(), ahead.x);
            Some(Drifting { lies: [off, heel(&pose), *most, -v.x], pull: streamed.map(|_| *pull) })
        })
    }

    /// The sea anchors and their rodes, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for (boat, streamed, _) in &self.boats {
            let (Some(pose), Some(streamed)) = (self.world().pose(boat.body()), streamed) else { continue };
            let bow = pose.transform_point(BOW);
            let whole = bow - streamed.at;
            let turn = DQuat::from_rotation_arc(DVec3::X, whole.normalize_or(DVec3::X));
            // An open canopy is two thirds as wide as its cloth.
            let mouth = CANOPY * 2.0 / 3.0;
            out.push((DVec3::new(0.4 * mouth, mouth, mouth), Pose::new(streamed.at, turn)));
            for i in 0..PIECES {
                let middle = streamed.at + whole * ((f64::from(i) + 0.5) / f64::from(PIECES));
                out.push((DVec3::new(whole.length() / f64::from(PIECES), 0.05, 0.05), Pose::new(middle, turn)));
            }
        }
        out
    }
}

/// How far a boat at `pose` heels, rad.
fn heel(pose: &Pose) -> f64 {
    let side = pose.rotation * DVec3::Z;
    det::atan2(side.y.abs(), det::hypot(side.x, side.z))
}

#[cfg(test)]
mod tests {
    use super::{Adrift, Drifting};

    /// Three minutes on the one with nothing out lies beam to the sea, rolling, and is blown away over it; the other's bow points into it, and she gives way more slowly.
    #[test]
    fn a_sea_anchor_keeps_her_head_to_the_sea() {
        let mut gale = Adrift::new();
        let run = |gale: &mut Adrift, seconds: u32| {
            let mut sum = vec![[0.0; 2]; 2];
            for _ in 0..60 * seconds {
                gale.frame();
                for (sum, l) in sum.iter_mut().zip(gale.lies()) {
                    sum[0] += l.lies[0].to_degrees() / f64::from(60 * seconds);
                    sum[1] += l.lies[3] / f64::from(60 * seconds);
                }
            }
            let lies: Vec<Drifting> = gale.lies().collect();
            println!("{sum:.2?} {lies:.2?}");
            (sum, lies)
        };
        for _ in 0..5 {
            let _ = run(&mut gale, 30);
        }
        let (sum, lies) = run(&mut gale, 60);
        assert!(sum[0][0] > 60.0 && sum[1][0] < 30.0, "{sum:?}");
        assert!(sum[0][1] > 1.5 * sum[1][1] && lies[0].lies[2] > 1.5 * lies[1].lies[2], "{sum:?} {lies:?}");
    }
}
