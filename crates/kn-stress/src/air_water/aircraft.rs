//! One aircraft of AW5 flying a step (`air-water.md` §5.1): its autopilot's settings to five servos that hold each
//! surface's hinge against the air's hinge moment (the moment carried by the hinge joint in `kn-physics`, so the
//! surface feels it and the airframe the rest of the wing's load); a constant-speed propeller whose governor turns
//! the blades' pitch to hold the shaft's speed while the engine's torque follows the throttle; Wieselsberger's ground
//! effect on the wing and tailplane; the ridge's wind, the propeller's slipstream over the tail and other aircraft's
//! wakes on every strip; ice on the wings and the propeller in the icing cloud; its own wake shed behind it; and three sprung wheels to
//! come down on. The air is the standard atmosphere's at its height ([`kn_atmo::isa`]), and its engine makes less of thinner air.

use kn_aero_rotor::Controls;
use kn_aero_surface::Icing;
use kn_atmo::isa::SurfaceWeather;
use kn_atmo::turbulence::scales;
use kn_atmo::wake::{Over, Shedding, Trail, VortexSegment, tips};
use kn_couple_air_water::{AeroBody, Governor, Hub, Jet, Medium, RotorMount};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, Drive, JointId, JointMotion, Pose, World};
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons,
    PascalSeconds, Pascals, Radians, RadiansPerSecond, Seconds,
};

use super::airframe::{FUSELAGE, PROPELLER, Parts, WING};
use super::pilot::{Pilot, Reading, Sortie};
use super::ridge::Ridge;
use super::seen::{Seen, rotor};
use super::wake::induced;
use super::wheel::{Strut, Wheel};

/// The servos' stiffness, N·m/rad, and damping, N·m·s/rad.
const SERVO: (f64, f64) = (6_000.0, 110.0);
/// The engine's most torque, N·m: 135 kW at the governed speed.
const ENGINE: f64 = 540.0;
/// Which of its surfaces the elevator is.
const ELEVATOR: usize = 3;
/// The slowest its engine turns its oil pumps at, rad/s.
const PUMPS: f64 = 40.0;
/// How fast its pilot winds the elevator's trim tab, rad/s, the hinge moment they still feel, N·m, and how far the tab goes, rad.
const WINDS: (f64, f64, f64) = (0.02, 2.0, 0.35);
/// The standard air's density at the sea, kg/m³.
const SEA_LEVEL: f64 = 1.225;
/// Its wheels' mounts under the fuselage's floor, the airframe's axes: the nosewheel, which steers, and the two mains, and what a dry
/// runway holds.
const LEGS: [DVec3; 3] = [DVec3::new(1.9, -0.7, 0.0), DVec3::new(-0.4, -0.7, -1.3), DVec3::new(-0.4, -0.7, 1.3)];
const RUNWAY: f64 = 0.8;
/// The speed its brakes let go under, m/s.
const CREEP: f64 = 0.5;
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
        density: KilogramsPerCubicMeter::new(SEA_LEVEL),
    })
}

/// The standard atmosphere at `height` m over the sea.
fn air(wind: DVec3, height: f64) -> Medium {
    let still = kn_atmo::isa::standard(Meters::new(height), SurfaceWeather::STANDARD);
    Medium {
        wind,
        density: still.density,
        viscosity: kn_atmo::transport::dynamic_viscosity(still.temperature),
        sound: still.speed_of_sound,
    }
}

/// What a piston engine that breathes for itself makes of its sea-level torque in air of `density`: `σ − (1 − σ) / 7.55`, its friction staying as
/// its charge thins (F. Gagg and E. V. Farrar, "Altitude performance of aircraft engines equipped with gear-driven superchargers",
/// SAE Transactions 29, 1934).
fn breathed(density: KilogramsPerCubicMeter) -> f64 {
    let share = density.value() / SEA_LEVEL;
    share - (1.0 - share) / 7.55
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
    pub wake: Trail,
    /// The propeller's hub and governor, on the engine's oil: the blades' pitch at 0.75 R.
    pub governor: Governor,
    /// Where the elevator's trim tab is set, rad.
    pub trim: f64,
    surfaces: Vec<(BodyId, JointId)>,
    links: Vec<(usize, usize, usize)>,
    hinge: [f64; 5],
    /// Its wheels: the nosewheel and the two mains.
    wheels: [Wheel; 3],
    /// The load on its nosewheel and its mains at the last step, N.
    pub legs: [f64; 3],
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
            wake: Trail::default(),
            governor: Governor::new(Hub::LIGHT, RadiansPerSecond::new(PROPELLER.3), Radians::new(0.35)),
            trim: 0.0,
            surfaces,
            links,
            hinge: [0.0; 5],
            wheels: [0, 1, 2]
                .map(|k: usize| Wheel::new(LEGS.get(k).copied().unwrap_or(DVec3::ZERO), k == 0, Strut::AIRCRAFT)),
            legs: [0.0; 3],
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

    /// Its propeller turning and its wheels.
    pub fn show(&self, world: &World, out: &mut Seen) {
        out.sweeps.extend(rotor(world, &self.propeller));
        if let Some(pose) = world.pose(self.body()) {
            out.wheels.extend(self.wheels.iter().map(|w| w.seen(&pose)));
        }
    }

    /// Grows ice on the wings and the propeller for `dt` s at the speed it flies.
    fn ice(&mut self, world: &World, dt: f64) {
        let Some(cloud) = cloud() else { return };
        let height = world.pose(self.body()).map_or(0.0, |p| p.position.y);
        let (still, dt) = (air(DVec3::ZERO, height), Seconds::new(dt));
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
        let medium = air(wind, pose.position.y);
        let ground = ridge.ground(pose.position.x);
        let [_, port, starboard] = self.legs;
        let reading = Reading { pose, velocity, spin, wind, ground, down: port + starboard > 0.0 };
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
        self.stand(world, (pose, velocity, spin), ridge, commands.ground);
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
        self.wind_trim(dt);
        let speed = (wind - velocity).length();
        if matches!(self.pilot.sortie, Sortie::Icing { .. }) && pose.position.y > CLOUD.0 && pose.position.y < CLOUD.1 {
            self.ice(world, dt);
        }
        if shed {
            let wing = pose.position + pose.rotation * WING.3;
            self.shed((now, ridge), wing, pose.rotation * DVec3::Z, &medium, speed);
        }
    }

    /// Its wheels on the ground of `ridge` for the coming step, the mains braked with `brakes` of their load and the nosewheel turned `steer`
    /// rad to port.
    fn stand(
        &mut self,
        world: &mut World,
        (pose, velocity, spin): (Pose, DVec3, DVec3),
        ridge: &Ridge,
        (brakes, steer): (f64, f64),
    ) {
        let (body, ahead) = (self.body(), velocity.dot(pose.rotation * DVec3::X));
        // The brakes let go as it stops, or they would push it back.
        let pull = -brakes * det::clamp(ahead / CREEP, -1.0, 1.0);
        for (k, wheel) in self.wheels.iter_mut().enumerate() {
            let x = pose.transform_point(wheel.mount).x;
            let last = self.legs.get(k).copied().unwrap_or(0.0);
            let drive = if k == 0 { 0.0 } else { pull * last };
            let ground = (ridge.ground(x), ridge.normal(x));
            let load = wheel.press(world, (body, pose, (velocity, spin)), ground, (steer, drive, RUNWAY));
            if let Some(l) = self.legs.get_mut(k) {
                *l = load;
            }
        }
    }

    /// The engine's torque, the governor's pitch and the propeller's load; returns its slipstream.
    fn engine(&mut self, world: &mut World, medium: &Medium, throttle: f64, ahead: DVec3) -> Option<Jet> {
        let (radius, .., speed, place, _) = PROPELLER;
        let rate = match world.joint_motion(self.propeller.shaft) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => speed,
        };
        let oil = if rate > PUMPS { Governor::PUMPED } else { Pascals::new(0.0) };
        let links = self.propeller.state.links();
        let pitch = self.governor.step(RadiansPerSecond::new(rate), &links, oil, world.settings().step);
        let drive = Drive::Torque {
            torque: NewtonMeters::new(ENGINE * breathed(medium.density) * det::clamp(throttle, 0.0, 1.0)),
            damping: NewtonMeterSecondsPerRadian::new(0.0),
        };
        world.set_joint_drive(self.propeller.shaft, drive);
        let controls = Controls { collective: pitch, ..Controls::default() };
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

    /// Its pilot winds the elevator's trim tab against the hinge moment they feel, as a pilot trims an aeroplane to fly hands off.
    fn wind_trim(&mut self, dt: f64) {
        let (fast, light, far) = WINDS;
        let felt = self.hinge.get(ELEVATOR).copied().unwrap_or(0.0);
        if felt.abs() > light {
            self.trim = det::clamp(self.trim + fast * dt * felt.signum(), -far, far);
        }
        for &(w, i, _) in self.links.iter().filter(|&&(_, _, s)| s == ELEVATOR) {
            if let Some(m) = self.aero.wings.get_mut(w) {
                m.wing.set_tab(i, Radians::new(self.trim));
            }
        }
    }

    /// Sheds a pair of wake segments from the main wing at `centre` with its span along `starboard`, over `ridge`.
    fn shed(&mut self, (now, ridge): (f64, &Ridge), centre: DVec3, starboard: DVec3, air: &Medium, speed: f64) {
        let lift = self.aero.wings.first().map_or(0.0, |m| m.wing.strip_forces().iter().map(|f| f.z).sum());
        let from = shedding(lift, speed, (centre, air.density), ridge);
        let over = Over { ground: &|at| ridge.ground(at.x), wind: &|at| ridge.wind(at) };
        self.wake.shed(Seconds::new(now), tips(centre, starboard, Meters::new(WING.0)), &from, &over);
    }
}

/// The turbulence's intensity aloft, m/s: light.
const ALOFT: f64 = 1.5;

/// What an aircraft's wake is shed from at `lift`, N, and airspeed `speed`, m/s, in air of `density` at `at` over `ridge`, the turbulence there its wind's.
#[must_use]
pub fn shedding(lift: f64, speed: f64, (at, density): (DVec3, KilogramsPerCubicMeter), ridge: &Ridge) -> Shedding {
    let over = Meters::new(at.y - ridge.ground(at.x));
    let wind = MetersPerSecond::new(ridge.wind.length());
    Shedding {
        lift: Newtons::new(lift.max(0.0)),
        span: Meters::new(WING.0),
        density,
        speed: MetersPerSecond::new(speed.max(1.0)),
        rough: scales(over, wind, MetersPerSecond::new(ALOFT)).dissipation(),
    }
}
