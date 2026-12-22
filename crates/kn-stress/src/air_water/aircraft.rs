//! One aircraft of AW5 flying a step (`air-water.md` §5.1): its autopilot's settings to five servos that hold each
//! surface's hinge against the air's hinge moment (the moment carried by the hinge joint in `kn-physics`, so the
//! surface feels it and the airframe the rest of the wing's load); a constant-speed propeller whose governor turns
//! the blades' pitch to hold the shaft's speed while the engine's torque follows the throttle; Wieselsberger's ground
//! effect on the wing and tailplane; the ridge's wind, the propeller's slipstream over the tail and other aircraft's
//! wakes on every strip; ice on the wings and the propeller in the icing cloud; and its own wake shed behind it.

use kn_aero_rotor::Controls;
use kn_aero_surface::Icing;
use kn_atmo::wake::VortexSegment;
use kn_couple_air_water::{AeroBody, Jet, Medium, RotorMount};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, Drive, JointId, JointMotion, World};
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons,
    PascalSeconds, Radians, Seconds,
};

use super::airframe::{FUSELAGE, PROPELLER, Parts, WING};
use super::pilot::{Pilot, Reading, Sortie};
use super::ridge::Ridge;
use super::wake::{Shedding, Wake, induced, tips};

/// The servos' stiffness, N·m/rad, and damping, N·m·s/rad.
const SERVO: (f64, f64) = (6_000.0, 110.0);
/// The engine's most torque, N·m: 135 kW at the governed speed.
const ENGINE: f64 = 540.0;
/// The governor's gain: blade pitch, rad/s, per rad/s of overspeed; and the pitch's range, rad.
const GOVERNOR: (f64, (f64, f64)) = (0.01, (0.05, 0.9));
/// The icing cloud: its base and top, m, liquid water, kg/m³, droplets' median diameter, m, and temperature, K
/// (a stratus of FAR 25 Appendix C's continuous maximum).
const CLOUD: (f64, f64, f64, f64, f64) = (700.0, 1_100.0, 5.0e-4, 20.0e-6, 265.15);
/// How long the icing aircraft have flown in the cloud before the run, s.
const ICED: u32 = 600;

/// The icing cloud's air.
fn cloud() -> Option<Icing> {
    let (.., water, droplet, temperature) = CLOUD;
    Some(Icing {
        water: KilogramsPerCubicMeter::new(water),
        droplet: Meters::new(droplet),
        temperature: Kelvin::new(temperature)?,
        viscosity: PascalSeconds::new(1.7e-5),
        density: KilogramsPerCubicMeter::new(1.225),
    })
}

/// Sea-level air.
const fn air(wind: DVec3) -> Medium {
    Medium {
        wind,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789_4e-5),
        sound: MetersPerSecond::new(340.3),
    }
}

/// One aircraft.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Aircraft {
    /// Its airframe's aerodynamics.
    pub aero: AeroBody,
    /// Its propeller.
    pub propeller: RotorMount,
    /// Its autopilot.
    pub pilot: Pilot,
    /// Its wake.
    pub wake: Wake,
    /// The propeller's blade pitch at 0.75 R, rad.
    pub pitch: f64,
    surfaces: Vec<(BodyId, JointId)>,
    links: Vec<(usize, usize, usize)>,
    hinge: [f64; 5],
}

impl Aircraft {
    /// An aircraft built by `parts`, flying `pilot`'s sortie; in the icing sortie it has been in the cloud for
    /// [`ICED`].
    #[must_use]
    pub fn new(world: &World, parts: Parts, pilot: Pilot) -> Self {
        let Parts { body, wings, surfaces, links, propeller } = parts;
        let mut out = Self {
            aero: AeroBody::new(body, kn_aero_surface::Shape::cuboid(FUSELAGE.0, Meters::new(0.3)), wings),
            propeller,
            pilot,
            wake: Wake::default(),
            pitch: 0.35,
            surfaces,
            links,
            hinge: [0.0; 5],
        };
        if matches!(pilot.sortie, Sortie::Icing { .. }) {
            for _ in 0..ICED {
                out.ice(world, 1.0);
            }
        }
        out
    }

    /// Its airframe.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.aero.body
    }

    /// Grows ice on the wings and the propeller for `dt` s at the speed it flies.
    fn ice(&mut self, world: &World, dt: f64) {
        let Some(cloud) = cloud() else { return };
        let (still, dt) = (air(DVec3::ZERO), Seconds::new(dt));
        let _ = self.aero.ice(world, &still, &cloud, MetersPerSecond::ZERO, dt);
        let _ = self.propeller.ice(world, &still, &cloud, MetersPerSecond::ZERO, dt);
    }

    /// Flies the coming step at time `now`, s, over `ridge` and through `wakes` (other aircraft's segments near it),
    /// shedding its own wake if `shed`.
    pub fn fly(&mut self, world: &mut World, (now, ridge): (f64, &Ridge), wakes: &[VortexSegment], shed: bool) {
        let body = self.body();
        let (Some(pose), Some((velocity, spin))) = (world.pose(body), world.velocity(body)) else { return };
        let dt = world.settings().step.value();
        let wind = ridge.wind(pose.position);
        let medium = air(wind);
        let ground = ridge.ground(pose.position.x);
        let reading = Reading { pose, velocity, spin, wind, ground };
        let commands = self.pilot.command(&reading, dt);
        // The servos, the air's hinge moments of the last step on each hinge.
        for (k, ((_, joint), wanted)) in self.surfaces.iter().zip(commands.surfaces).enumerate() {
            let angle = match world.joint_motion(*joint) {
                Some(JointMotion::Turning { angle, .. }) => angle.value(),
                _ => 0.0,
            };
            for &(w, i, s) in &self.links {
                if s == k
                    && let Some(m) = self.aero.wings.get_mut(w)
                {
                    m.wing.set_flap(i, Radians::new(angle));
                }
            }
            let air_moment = self.hinge.get(k).copied().unwrap_or(0.0);
            let torque = SERVO.0 * (wanted - angle) + air_moment;
            let drive =
                Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(SERVO.1) };
            world.set_joint_drive(*joint, drive);
        }
        // Ground effect on the main wing and the tailplane.
        for m in self.aero.wings.iter_mut().take(2) {
            let height = pose.transform_point(m.origin).y - ground;
            m.wing.set_ground((height < WING.0).then(|| Meters::new(height.max(0.1))));
        }
        let ahead = pose.rotation * DVec3::X;
        let jet = self.engine(world, &medium, commands.throttle, ahead);
        let field = |at: DVec3| induced(wakes, at, now);
        let jets: Vec<Jet> = jet.into_iter().collect();
        let _ = self.aero.load_with(world, &medium, &jets, &field);
        self.read_hinges();
        let speed = (wind - velocity).length();
        if matches!(self.pilot.sortie, Sortie::Icing { .. }) && pose.position.y > CLOUD.0 && pose.position.y < CLOUD.1 {
            self.ice(world, dt);
        }
        if shed {
            self.shed(now, pose.position + pose.rotation * WING.3, pose.rotation * DVec3::Z, (speed, wind));
        }
    }

    /// The engine's torque, the governor's pitch and the propeller's load; returns its slipstream.
    fn engine(&mut self, world: &mut World, medium: &Medium, throttle: f64, ahead: DVec3) -> Option<Jet> {
        let (radius, .., speed, place, _) = PROPELLER;
        let rate = match world.joint_motion(self.propeller.shaft) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => speed,
        };
        let (gain, (low, high)) = GOVERNOR;
        self.pitch = det::clamp(self.pitch + gain * (rate - speed) * world.settings().step.value(), low, high);
        let drive = Drive::Torque {
            torque: NewtonMeters::new(ENGINE * det::clamp(throttle, 0.0, 1.0)),
            damping: NewtonMeterSecondsPerRadian::new(0.0),
        };
        world.set_joint_drive(self.propeller.shaft, drive);
        let controls = Controls { collective: Radians::new(self.pitch), ..Controls::default() };
        let _ = self.propeller.load(world, medium, &controls, None);
        // Momentum theory's far slipstream, `√(V² + 2T/ρA) − V`, along the shaft behind the disc.
        let thrust = self.propeller.last().force.z.max(0.0);
        let pose = world.pose(self.body())?;
        let flow = (medium.wind - world.velocity(self.body())?.0).length();
        let area = core::f64::consts::PI * radius * radius;
        let gain = det::sqrt(flow * flow + 2.0 * thrust / (medium.density.value() * area)) - flow;
        Some(Jet { start: pose.transform_point(place), axis: -ahead, radius, gain })
    }

    /// The air's hinge moment on each surface at the last solve.
    fn read_hinges(&mut self) {
        self.hinge = [0.0; 5];
        for &(w, i, s) in &self.links {
            let moment = self.aero.wings.get(w).and_then(|m| m.wing.hinge_moment(i)).map_or(0.0, NewtonMeters::value);
            if let Some(h) = self.hinge.get_mut(s) {
                *h += moment;
            }
        }
    }

    /// Sheds a pair of wake segments from the main wing at `centre` with its span along `starboard`.
    fn shed(&mut self, now: f64, centre: DVec3, starboard: DVec3, (speed, wind): (f64, DVec3)) {
        let lift = self.aero.wings.first().map_or(0.0, |m| m.wing.strip_forces().iter().map(|f| f.z).sum());
        self.wake.shed(now, tips(centre, starboard, Meters::new(WING.0)), &shedding(lift, speed, wind));
    }
}

/// What an aircraft's wake is shed from at `lift`, N, airspeed `speed`, m/s, and in `wind`.
#[must_use]
pub fn shedding(lift: f64, speed: f64, wind: DVec3) -> Shedding {
    Shedding {
        lift: Newtons::new(lift.max(0.0)),
        span: Meters::new(WING.0),
        density: KilogramsPerCubicMeter::new(1.225),
        speed: MetersPerSecond::new(speed.max(1.0)),
        wind,
    }
}
