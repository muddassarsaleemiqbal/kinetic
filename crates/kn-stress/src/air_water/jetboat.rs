//! The jet boat (`air-water.md` §8.2, bench 4): the 10 m workboat of [`super::boat`] on its hull without its
//! engines and screws and a waterjet through its transom ([`kn_hydro::waterjet`]), whose bucket drops over the nozzle to bring the
//! boat up and back it away with the pump running all the while. An engine turns the pump
//! ([`kn_hydro::waterjet::pump`]): opened up from rest it revs past what the still water feeds, and cavitates until the
//! boat's way rams the pump full.

use kn_hydro::waterjet::bucket_thrust;
use kn_hydro::waterjet::pump::{Intake, Pump, Running};
use kn_hydro::{BSeries, Screw};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{
    CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, Radians, RadiansPerSecond, Seconds,
};

use super::boat::{Boat, Class, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::seen::{Sweep, screw};
use kn_couple_air_water::Swell;

/// The pump: 0.8 m³/s through a 0.25 m nozzle at 110 rad/s, whose 16.3 m/s jet and its losses ask for 13.8 m of head.
const PUMP: Pump = Pump {
    nozzle: Meters::new(0.25),
    speed: RadiansPerSecond::new(110.0),
    flow: CubicMetersPerSecond::new(0.8),
    head: Meters::new(13.81),
    efficiency: 0.88,
    shut_off: 1.6,
    suction: 4.0,
    losses: (0.3, 0.02),
};
/// The bucket's angle right down, rad (140°): the jet it turns clears the transom.
const DOWN: f64 = 2.443_460_95;
/// The engine at the pump's shaft: its power, W, its most torque, N·m, the speed its governor holds, rad/s, the
/// governor's droop, N·m per rad/s, and its flywheel and pump's inertia, kg·m².
const ENGINE: (f64, f64, f64, f64, f64) = (260e3, 2_200.0, 135.0, 400.0, 6.0);
/// The intake's mouth, fore and aft, m: it lies in the bottom, and a stern that lifts clears it over this height.
const MOUTH: f64 = 0.3;
/// Standard air pressure and sea water's vapour pressure at 15 °C, Pa.
const PRESSURES: (Pascals, Pascals) = (Pascals::new(101_325.0), Pascals::new(1_671.0));
/// The nozzle's length as drawn, m, and how far the bucket swings on its hinge to turn the jet right down, rad.
const NOZZLE: f64 = 0.5;
const RAISED: f64 = 1.4;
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
    /// The pump's shaft speed, rad/s, its angle, rad, and what the pump did last.
    shaft: f64,
    turned: f64,
    pump: Running,
}

/// What it shows: speed through the water, m/s, the jet's thrust, N, the bucket's angle, rad, and the pump.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Underway {
    /// Speed ahead, m/s.
    pub speed: f64,
    /// The jet's thrust ahead, N.
    pub thrust: f64,
    /// The bucket's angle from clear of the jet, rad.
    pub bucket: f64,
    /// The pump's shaft speed, rad/s.
    pub shaft: f64,
    /// What the pump does.
    pub pump: Running,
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
            boat.drives.clear();
        }
        Self {
            scene,
            boat,
            reversed: false,
            bucket: 0.0,
            thrust: 0.0,
            shaft: 0.0,
            turned: 0.0,
            pump: Running::default(),
        }
    }

    /// Drops or lifts the bucket.
    pub const fn act(&mut self) {
        self.reversed = !self.reversed;
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let Some(boat) = &mut self.boat else { return };
        let dt = 1.0 / f64::from(STEPS);
        for _ in 0..PER_FRAME {
            let aim = if self.reversed { DOWN } else { 0.0 };
            self.bucket += det::clamp(aim - self.bucket, -SWING * dt, SWING * dt);
            let world = self.scene.world_mut();
            let _ = boat.load(world, &|_| Meters::new(0.0), Swell::CALM, Seconds::new(dt));
            if let (Some(pose), Some((v, _))) = (world.pose(boat.body()), world.velocity(boat.body())) {
                let ahead = pose.rotation * DVec3::X;
                let way = MetersPerSecond::new(v.dot(ahead));
                let size = boat.class.size();
                // Just over the keel at the transom, over calm water at y 0.
                let at = boat.class.amidships() + DVec3::new(-0.5 * size.x, 0.15 - 0.5 * size.y, 0.0);
                let stern = pose.transform_point(at);
                let intake = Intake {
                    density: KilogramsPerCubicMeter::new(SEA),
                    pressures: PRESSURES,
                    depth: Meters::new(-stern.y),
                    wet: det::clamp(0.5 - stern.y / MOUTH, 0.0, 1.0),
                    way,
                };
                self.pump = PUMP.run(RadiansPerSecond::new(self.shaft), &intake);
                let (power, most, governed, droop, inertia) = ENGINE;
                let pull = det::min(power / det::max(self.shaft, 1.0), most);
                let engine = det::clamp(droop * (governed - self.shaft), 0.0, pull);
                self.shaft = det::max(self.shaft + (engine - self.pump.torque.value()) * dt / inertia, 0.0);
                self.turned = (self.turned + self.shaft * dt).rem_euclid(core::f64::consts::TAU);
                let wet = KilogramsPerCubicMeter::new(SEA * intake.wet);
                self.thrust = bucket_thrust(wet, PUMP.nozzle, self.pump.flow, way, Radians::new(self.bucket)).value();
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

    /// Her body, whose shell is drawn for it.
    #[must_use]
    pub fn body(&self) -> Option<BodyId> {
        self.boat.as_ref().map(Boat::body)
    }

    /// Her hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boat.as_ref().map(|b| b.faces(self.world())).unwrap_or_default()
    }

    /// Where the boat is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.boat.as_ref()?.body())?.position)
    }

    /// What of the jet the boat's own body does not show, as boxes (size, m, and place): the nozzle's two walls, top and bottom through
    /// the transom, and the bucket on its hinge over them.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let Some(out) = self.nozzle() else { return Vec::new() };
        let (bore, wall) = (PUMP.nozzle.value(), 0.03);
        let side = |up: f64| {
            let at = Pose::at(DVec3::new(0.0, up * 0.5 * (bore + wall), 0.0));
            (DVec3::new(NOZZLE, wall, bore + 2.0 * wall), out.compose(&at))
        };
        // The bucket: a back plate a bore behind its hinge over the nozzle, and two cheeks to it, up out of the jet and swinging down.
        let high = 0.8 * bore;
        let hinge = DVec3::new(-0.3 * NOZZLE, high, 0.0);
        let swing = out.compose(&Pose::new(hinge, DQuat::from_rotation_z((self.bucket / DOWN - 1.0) * RAISED)));
        let reach = 1.8 * bore;
        let back = (DVec3::new(wall, 1.6 * bore, 1.5 * bore), swing.compose(&Pose::at(DVec3::new(-reach, -high, 0.0))));
        let cheek = |z: f64| {
            let at = Pose::at(DVec3::new(-0.5 * reach, -0.5 * high, z * 0.75 * bore));
            (DVec3::new(reach, 1.4 * bore, wall), swing.compose(&at))
        };
        vec![side(1.0), side(-1.0), back, cheek(1.0), cheek(-1.0)]
    }

    /// The pump's rotor in the nozzle, turning as fast as its shaft.
    #[must_use]
    pub fn sweep(&self) -> Option<Sweep> {
        let shaft = self.nozzle()?;
        let bore = PUMP.nozzle.value();
        let wheel = BSeries { diameter: Meters::new(bore), pitch_ratio: 1.2, area_ratio: 0.7, blades: 4 };
        Some(screw(Screw::Open(wheel), shaft, self.turned, self.shaft))
    }

    /// The nozzle's middle, half of it out of the transom just over the keel, its own `x` ahead.
    fn nozzle(&self) -> Option<Pose> {
        let boat = self.boat.as_ref()?;
        let size = boat.class.size();
        let at = boat.class.amidships() + DVec3::new(-0.5 * size.x - 0.25 * NOZZLE, 0.15 - 0.5 * size.y, 0.0);
        Some(self.world().pose(boat.body())?.compose(&Pose::at(at)))
    }

    /// What it shows.
    #[must_use]
    pub fn underway(&self) -> Option<Underway> {
        let body = self.boat.as_ref()?.body();
        let (pose, (v, _)) = (self.world().pose(body)?, self.world().velocity(body)?);
        Some(Underway {
            speed: v.dot(pose.rotation * DVec3::X),
            thrust: self.thrust,
            bucket: self.bucket,
            shaft: self.shaft,
            pump: self.pump,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::JetBoat;

    /// Opened up from rest, the engine revs the pump past what the still water feeds and it cavitates; the boat's way
    /// feeds it, and the bucket then stops the boat and backs it away with the pump never stopping.
    #[test]
    fn it_cavitates_from_rest_and_the_bucket_backs_it_away() {
        let mut jet = JetBoat::new();
        let mut starved = 0;
        for frame in 0..60 * 20 {
            jet.frame();
            let now = jet.underway().unwrap();
            if now.pump.margin < 1.0 {
                starved = frame;
            }
            if frame % 60 == 0 {
                println!(
                    "{:.1} m/s, {:.0} rad/s, {:.1} kN, margin {:.2}, {:.0} kW",
                    now.speed,
                    now.shaft,
                    now.thrust / 1e3,
                    now.pump.margin,
                    now.shaft * now.pump.torque.value() / 1e3
                );
            }
        }
        let ahead = jet.underway().unwrap();
        assert!((60..60 * 15).contains(&starved), "starved until frame {starved}");
        assert!(ahead.speed > 5.0 && ahead.pump.margin > 1.0, "{ahead:?}");
        jet.act();
        for _ in 0..60 * 15 {
            jet.frame();
        }
        let astern = jet.underway().unwrap();
        assert!(astern.speed < -1.0 && astern.thrust < 0.0 && astern.shaft > 100.0, "{astern:?}");
    }
}
