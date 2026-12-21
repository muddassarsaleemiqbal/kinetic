//! The jet boat (`air-water.md` §8.2, bench 4): the 10 m workboat of [`super::boat`] on its hull with its screw
//! stopped and a waterjet through its transom ([`kn_hydro::waterjet`]), whose bucket drops over the nozzle to bring the
//! boat up and back it away with the pump running all the while.

use kn_hydro::waterjet::bucket_thrust;
use kn_math::{DVec3, det};
use kn_physics::World;
use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians, Seconds};

use super::boat::{Boat, Class, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use kn_couple_air_water::Swell;

/// The nozzle's diameter, m, the pump's flow, m³/s, and the bucket's angle right down, rad (140°): the jet it turns
/// clears the transom.
const JET: (f64, f64, f64) = (0.25, 0.8, 2.443_460_95);
/// How fast the bucket swings, rad/s: about two seconds over.
const SWING: f64 = 1.2;

/// The boat, its jet and its bucket.
pub struct JetBoat {
    scene: Scene,
    boat: Option<Boat>,
    /// Whether the bucket is called down.
    pub reversed: bool,
    bucket: f64,
    thrust: f64,
}

/// What it shows: speed through the water, m/s, the jet's thrust, N, and the bucket's angle, rad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Underway {
    /// Speed ahead, m/s.
    pub speed: f64,
    /// The jet's thrust ahead, N.
    pub thrust: f64,
    /// The bucket's angle from clear of the jet, rad.
    pub bucket: f64,
}

impl Default for JetBoat {
    fn default() -> Self {
        Self::new()
    }
}

impl JetBoat {
    /// The boat at rest on calm water, its pump running and its bucket up.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let mut boat = Boat::launch(scene.world_mut(), Class::Workboat, DVec3::ZERO, 0.0, false).ok();
        if let Some(boat) = &mut boat {
            boat.shaft = 0.0;
        }
        Self { scene, boat, reversed: false, bucket: 0.0, thrust: 0.0 }
    }

    /// Drops or lifts the bucket.
    pub const fn act(&mut self) {
        self.reversed = !self.reversed;
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let Some(boat) = &mut self.boat else { return };
        let (nozzle, flow, down) = JET;
        let dt = 1.0 / f64::from(STEPS);
        for _ in 0..PER_FRAME {
            let aim = if self.reversed { down } else { 0.0 };
            self.bucket += det::clamp(aim - self.bucket, -SWING * dt, SWING * dt);
            let world = self.scene.world_mut();
            let _ = boat.load(world, &|_| Meters::new(0.0), Swell::CALM, Seconds::new(dt));
            if let (Some(pose), Some((v, _))) = (world.pose(boat.body()), world.velocity(boat.body())) {
                let ahead = pose.rotation * DVec3::X;
                self.thrust = bucket_thrust(
                    KilogramsPerCubicMeter::new(SEA),
                    Meters::new(nozzle),
                    CubicMetersPerSecond::new(flow),
                    MetersPerSecond::new(v.dot(ahead)),
                    Radians::new(self.bucket),
                )
                .value();
                let size = boat.class.size();
                // Just over the keel at the transom.
                let stern = pose.position + pose.rotation * DVec3::new(-0.5 * size.x, 0.15 - 0.5 * size.y, 0.0);
                world.apply_force(boat.body(), ahead * self.thrust, stern);
            }
            let _ = self.scene.step();
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Where the boat is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.boat.as_ref()?.body())?.position)
    }

    /// What it shows.
    #[must_use]
    pub fn underway(&self) -> Option<Underway> {
        let body = self.boat.as_ref()?.body();
        let (pose, (v, _)) = (self.world().pose(body)?, self.world().velocity(body)?);
        Some(Underway { speed: v.dot(pose.rotation * DVec3::X), thrust: self.thrust, bucket: self.bucket })
    }
}

#[cfg(test)]
mod tests {
    use super::JetBoat;

    /// The bucket stops the running boat and backs it away, the pump never slowing.
    #[test]
    fn the_bucket_stops_the_boat_and_backs_it_away() {
        let mut jet = JetBoat::new();
        for _ in 0..60 * 15 {
            jet.frame();
        }
        let ahead = jet.underway().unwrap();
        assert!(ahead.speed > 3.0 && ahead.thrust > 0.0, "{ahead:?}");
        jet.act();
        for _ in 0..60 * 15 {
            jet.frame();
        }
        let astern = jet.underway().unwrap();
        assert!(astern.speed < -1.0 && astern.thrust < 0.0, "{astern:?}");
    }
}
