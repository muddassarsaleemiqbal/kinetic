//! One aircraft of AW5 flying a step (`air-water.md` §5.1): its autopilot's settings to five servos that hold each
//! surface's hinge against the air's hinge moment (the moment carried by the hinge joint in `kn-physics`, so the
//! surface feels it and the airframe the rest of the wing's load); a constant-speed propeller whose governor turns
//! the blades' pitch to hold the shaft's speed while the engine's torque follows the throttle; Wieselsberger's ground
//! effect on the wing and tailplane; the ridge's wind, the propeller's slipstream over the tail and other aircraft's
//! wakes on every strip; ice on the wings and the propeller in the icing cloud; its own wake shed behind it; three sprung wheels to
//! come down on, the nosewheel on an oleo and a castor's leg with its shimmy damper, the mains on steel legs that bend for good; and blades that strike what is in their way near the ground, and
//! jolt the crank behind them. The air is the standard atmosphere's at its height ([`kn_atmo::isa`]), and its engine makes less of thinner air.

use kn_aero_rotor::Controls;
use kn_aero_surface::Icing;
use kn_atmo::isa::SurfaceWeather;
use kn_atmo::turbulence::scales;
use kn_atmo::wake::{Over, Shedding, Trail, VortexSegment, tips};
use kn_couple_air_water::{AeroBody, CableRun, CrankNose, Governor, Hub, Jet, Medium, RotorMount, Wire};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Burden, Drive, JointId, JointMotion, Material, Pose, Shape, World};
use kn_suspension::gas::Strut as Leg;
use kn_tyre::castor::Castor;
use kn_units::{
    CubicMeters, Joules, Kelvin, KilogramMetersSquared, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Newtons, PascalSeconds, Pascals, Radians,
    RadiansPerSecond, Seconds, SquareMeters,
};

use super::airframe::{FUSELAGE, PROPELLER, Parts, SPAR, WING, hinges, part, planes};
use super::pilot::{Pilot, Reading, Sortie};
use super::ridge::Ridge;
use super::seen::{Seen, rotor};
use super::wake::induced;
use super::wheel::{Oleo, Strut, Wheel};

/// The servos' stiffness, N·m/rad, and damping, N·m·s/rad.
const SERVO: (f64, f64) = (6_000.0, 110.0);
/// Cables instead of servos: how far it is from the cabin to each surface, m, in the order of [`Parts`], and the arm they pull each by; what they are rigged at, N
/// (40 lbf, a light single's); and what a surface's hinges, its pulleys and the air about it damp, N·m·s/rad.
const RUNS: [(f64, f64); 5] = [(5.5, 0.08), (5.5, 0.08), (3.5, 0.10), (4.8, 0.09), (4.8, 0.10)];
const RIGGED: f64 = 178.0;
const RUBS: f64 = 12.0;
/// The engine's most torque, N·m: 135 kW at the governed speed.
const ENGINE: f64 = 540.0;
/// With its throttle shut: what its friction and pumping hold back, N·m (2 bar of mean pressure over 5.9 litres, a four-stroke's `p V / 4π`),
/// the speed it idles at and the one it stops under, rad/s; and how hard its idle jet catches it, N·m per rad/s.
const SHUT: (f64, f64, f64) = (94.0, 70.0, 25.0);
const CATCHES: f64 = 15.0;
/// Which of its surfaces the ailerons and the flaps are.
const PORT: usize = 0;
/// See [`PORT`].
const STARBOARD: usize = 1;
/// See [`PORT`].
const FLAPS: usize = 2;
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
/// The nosewheel's leg: a light single's, its tyre 5 cm behind it with a relaxation length of about twice its width (as R. F. Smiley and
/// W. B. Horne chart for aircraft tyres, NACA TN 4110, 1958), a hydraulic shimmy damper of about twice what it asks for at touchdown, and
/// the pedals' spring; estimates for a generic machine but the relaxation length.
pub const NOSE: Castor = Castor {
    trail: Meters::new(0.05),
    relaxation: Meters::new(0.28),
    inertia: KilogramMetersSquared::new(0.12),
    damper: NewtonMeterSecondsPerRadian::new(25.0),
    spring: NewtonMetersPerRadian::new(2_000.0),
    stop: Radians::new(0.5),
};
/// The nosewheel's oleo: 64 mm of bore at 3.1 bar with nothing on it, 0.2 m of stroke, its orifice about 9 mm across (estimates about a
/// light single's), over a tyre of 120 kN/m.
const OLEO: Oleo = Oleo {
    strut: Leg {
        bore: Meters::new(0.064),
        stroke: Meters::new(0.2),
        precharge: Pascals::new(4.1e5),
        gas: CubicMeters::new(8.5e-4),
        orifice: SquareMeters::new(6.7e-5),
        oil: CubicMeters::new(0.0),
        locked: None,
    },
    tyre: 1.2e5,
};
/// Its crank's nose: 60 mm of steel 0.3 m long that shears at 800 MPa, between the propeller's two blades and the rest of its spinning
/// parts.
pub const CRANK: CrankNose = CrankNose {
    diameter: Meters::new(0.06),
    length: Meters::new(0.3),
    rigidity: Pascals::new(8.0e10),
    strength: Pascals::new(8.0e8),
    propeller: KilogramMetersSquared::new(2.0),
    crank: KilogramMetersSquared::new(PROPELLER.5 - 2.0),
};
/// The work that takes a length of propeller blade off, J, and the height its blades are watched under, m.
const SHEARS: (f64, f64) = (4_000.0, 10.0);
/// How thick its legs are drawn, m.
const LEG: f64 = 0.06;
/// How far under its mount a folded leg leaves its wheel, m.
const FOLDED: f64 = 0.05;
/// The speed a blow takes off the propeller under which it only scrapes, rad/s.
const SCRAPES: f64 = 1.0;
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
    /// Its control cables, where it has them in place of servos.
    runs: Option<[CableRun; 5]>,
    /// How warm it is, where that is not the standard air's, K.
    pub warm: Option<Kelvin>,
    /// Its wheels: the nosewheel and the two mains.
    wheels: [Wheel; 3],
    /// The load on its nosewheel and its mains at the last step, N.
    pub legs: [f64; 3],
    /// The blows its propeller has struck, the most any twisted the crank, N·m, and whether that parted it.
    pub struck: (u32, f64, bool),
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
            runs: None,
            warm: None,
            wheels: [
                Wheel::new(LEGS[0], true, Strut::AIRCRAFT).castored(NOSE).on_oleo(OLEO),
                Wheel::new(LEGS[1], false, Strut::AIRCRAFT),
                Wheel::new(LEGS[2], false, Strut::AIRCRAFT),
            ],
            legs: [0.0; 3],
            struck: (0, 0.0, false),
        };
        out.aero.bend(0, SPAR.0, SPAR.1);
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

    /// Leaves its shimmy damper `left` of what it was.
    pub fn wear_damper(&mut self, left: f64) {
        if let Some(leg) = self.wheels[0].leg() {
            leg.damper = NOSE.damper * left;
        }
    }

    /// Moves its surfaces by cables and no longer by servos that hold them whatever the air does.
    pub fn rig(&mut self) {
        let run = |(long, arm)| CableRun::new(Wire::EIGHTH, Meters::new(long), Meters::new(arm), Newtons::new(RIGGED));
        self.runs = Some(RUNS.map(run));
    }

    /// Parts the cable that pulls its elevator up.
    pub fn cut_elevator(&mut self) {
        if let Some(run) = self.runs.as_mut().and_then(|r| r.get_mut(ELEVATOR)) {
            run.parted[0] = true;
        }
    }

    /// Its elevator's angle, rad, down positive, and what the cables that pull it up and down carry, N.
    #[must_use]
    pub fn elevator(&self, world: &World) -> (f64, [f64; 2]) {
        let angle = match self.surfaces.get(ELEVATOR).and_then(|(_, j)| world.joint_motion(*j)) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        };
        let run = self.runs.as_ref().and_then(|r| r.get(ELEVATOR));
        (angle, run.map_or([0.0; 2], |r| r.pulls().map(Newtons::value)))
    }

    /// Folds its nose leg away from under it.
    pub const fn fold_nose(&mut self) {
        self.wheels[0].fold(FOLDED);
    }

    /// How far its main legs have been bent for good, m.
    #[must_use]
    pub const fn bent(&self) -> [f64; 2] {
        [self.wheels[1].bent(), self.wheels[2].bent()]
    }

    /// How far its nosewheel is turned to port, rad.
    #[must_use]
    pub const fn nosewheel(&self) -> f64 {
        self.wheels[0].turned()
    }

    /// Its propeller turning, its wing and its tail, and its wheels on their legs.
    pub fn show(&self, world: &World, out: &mut Seen) {
        out.sweeps.extend(rotor(world, &self.propeller));
        if let Some(pose) = world.pose(self.body()) {
            out.wheels.extend(self.wheels.iter().map(|w| w.seen(&pose)));
            let [(wing, at), tail @ ..] = planes();
            out.plates.extend(self.halves(wing, at).map(|(size, place)| (size, pose.compose(&place))));
            out.plates.extend(tail.map(|(size, at)| (size, pose.compose(&Pose::at(at)))));
            out.plates.extend(self.wheels.iter().map(|w| w.hung(&pose, LEG)));
        }
    }

    /// How the starboard half of its wing (0) or the port one (1) lies on the airframe about the wing's middle: raised and twisted as it is bent.
    fn turned(&self, half: usize) -> Option<DQuat> {
        let flex = self.aero.bent(0)?;
        let [(size, _), ..] = planes();
        let side = if half == 0 { 1.0 } else { -1.0 };
        let rise = 2.0 * flex.rises().get(half)?.value() / size.z;
        // Its middle has some two thirds of its tip's twist.
        Some(DQuat::from_rotation_x(-side * rise) * DQuat::from_rotation_z(0.7 * flex.twists().get(half)?.value()))
    }

    /// The ailerons and the flaps as plates that go with the wing's bending, half by half, and which bodies those are: to draw in the bodies' place
    /// where a wing bends far. What is on a half that has come off is gone with it.
    pub fn on_wing(&self, world: &World) -> (Vec<(DVec3, Pose)>, [Option<BodyId>; 3]) {
        let bodies = [PORT, STARBOARD, FLAPS].map(|k| self.surfaces.get(k).map(|(body, _)| *body));
        let Some(pose) = world.pose(self.body()) else { return (Vec::new(), bodies) };
        let [(_, at), ..] = planes();
        let lines = hinges();
        let mut out = Vec::new();
        for (half, off) in self.broken().into_iter().enumerate().filter(|(_, off)| !off) {
            let (Some(turn), false) = (self.turned(half), off) else { continue };
            let (side, aileron) = if half == 0 { (1.0, STARBOARD) } else { (-1.0, PORT) };
            for k in [aileron, FLAPS] {
                let (Some((line, _, size)), Some((_, joint))) = (lines.get(k), self.surfaces.get(k)) else { continue };
                let angle = match world.joint_motion(*joint) {
                    Some(JointMotion::Turning { angle, .. }) => angle.value(),
                    _ => 0.0,
                };
                // Its own half of the flaps, which go across.
                let (line, size) = if k == FLAPS {
                    (*line + DVec3::Z * (side * 0.25 * size.z), DVec3::new(size.x, size.y, 0.5 * size.z))
                } else {
                    (*line, *size)
                };
                let set = DQuat::from_rotation_z(angle);
                let middle = line - at - set * DVec3::X * (0.5 * size.x);
                out.push((size, pose.compose(&Pose::new(at + turn * middle, turn * set))));
            }
        }
        (out, bodies)
    }

    /// The two halves of its wing, a plate of `size` with its middle `at`, each bent up and twisted as it is, or the stub that is left where one has come off.
    fn halves(&self, size: DVec3, at: DVec3) -> impl Iterator<Item = (DVec3, Pose)> + '_ {
        let long = 0.5 * size.z;
        [1.0, -1.0].into_iter().enumerate().filter_map(move |(k, side)| {
            let turn = self.turned(k)?;
            let middle = at + turn * DVec3::Z * (side * 0.5 * long);
            if self.broken().get(k) != Some(&false) {
                let stub = SPAR.1.value();
                return Some((DVec3::new(size.x, size.y, stub), Pose::at(at + DVec3::Z * (side * 0.5 * stub))));
            }
            Some((DVec3::new(size.x, size.y, long), Pose::new(middle, turn)))
        })
    }

    /// Its wing's halves that broke at the last step fly loose, each one's aileron a part of it from then on, and the flaps with the last.
    fn shed_halves(&mut self, world: &mut World, before: [bool; 2]) {
        let (Some(pose), Some((v, w))) = (world.pose(self.body()), world.velocity(self.body())) else { return };
        let now = self.broken();
        for (k, side) in [1.0, -1.0].into_iter().enumerate() {
            if now.get(k) == before.get(k) {
                continue;
            }
            let [(size, at), ..] = planes();
            let long = 0.5 * size.z - SPAR.1.value();
            let size = DVec3::new(WING.1, size.y, long);
            let out = pose.rotation * (at + DVec3::Z * (side * (SPAR.1.value() + 0.5 * long)));
            let mass = SPAR.0.mass * long;
            let moments = [mass * long * long / 12.0, mass * long * long / 12.0, mass * WING.1 * WING.1 / 12.0];
            let place = Pose::new(pose.position + out, pose.rotation);
            let _ = part(world, (Shape::cuboid(size), place), (mass, moments), (v + w.cross(out), w), 0);
            let aileron = if k == 0 { STARBOARD } else { PORT };
            for gone in [aileron, FLAPS].into_iter().take(if now == [true; 2] { 2 } else { 1 }) {
                if let Some((body, _)) = self.surfaces.get(gone) {
                    world.remove_body(*body);
                }
            }
        }
    }

    /// Which halves of its wing have come off, the starboard one first.
    #[must_use]
    pub fn broken(&self) -> [bool; 2] {
        self.aero.bent(0).map_or([false; 2], kn_aero_surface::Flex::broken)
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
        let whole = self.broken();
        self.load(world, (now, ridge), wakes, shed);
        self.breaks(world, ridge, whole);
    }

    /// What comes off it in the coming step, its loads on: its propeller's blades on the ground, and the halves of its wing
    /// that broke since they were `whole` ([`Aircraft::broken`]).
    pub fn breaks(&mut self, world: &mut World, ridge: &Ridge, whole: [bool; 2]) {
        self.strike(world, ridge);
        self.shed_halves(world, whole);
    }

    /// Its loads for the coming step ([`Aircraft::fly`]), which touch nothing but itself.
    pub fn load(&mut self, world: &mut impl Burden, (now, ridge): (f64, &Ridge), wakes: &[VortexSegment], shed: bool) {
        let body = self.body();
        let (Some(pose), Some((velocity, spin))) = (world.pose(body), world.velocity(body)) else { return };
        let dt = world.settings().step.value();
        let held = dt - world.world().settings().step.value();
        let wind = ridge.wind(pose.position);
        let medium = air(wind, pose.position.y);
        let ground = ridge.ground(pose.position.x);
        let [_, port, starboard] = self.legs;
        let reading = Reading { pose, velocity, spin, wind, ground, down: port + starboard > 0.0 };
        let commands = self.pilot.command(&reading, dt);
        // Sound goes at √(γ R T) in dry air.
        let still = medium.sound.value() * medium.sound.value() / (1.4 * 287.05);
        let warm = self.warm.or_else(|| Kelvin::new(still)).unwrap_or(Kelvin::STANDARD_AMBIENT);
        // The servos or the cables, the air's hinge moments of the last step on each hinge.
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
            let (torque, damping) = match self.runs.as_mut().and_then(|r| r.get_mut(k)) {
                Some(run) => {
                    let (pull, stiff) = run.turn(Radians::new(wanted), Radians::new(angle), warm);
                    // The spring at the step's end, so that a light surface on a firm cable stays calm.
                    (pull.value() + air_moment, RUBS + stiff.value() * dt)
                }
                // Held for more steps than one, its spring at the end of them too.
                None => (SERVO.0 * (wanted - angle) + air_moment, SERVO.1 + SERVO.0 * held),
            };
            let drive =
                Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(damping) };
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
            self.ice(world.world(), dt);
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
        world: &mut impl Burden,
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
    fn engine(&mut self, world: &mut impl Burden, medium: &Medium, throttle: f64, ahead: DVec3) -> Option<Jet> {
        let (radius, .., speed, place, _) = PROPELLER;
        let rate = match world.joint_motion(self.propeller.shaft) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => speed,
        };
        let oil = if rate > PUMPS { Governor::PUMPED } else { Pascals::new(0.0) };
        let links = self.propeller.state.links();
        let pitch = self.governor.step(RadiansPerSecond::new(rate), &links, oil, world.settings().step);
        world.set_joint_drive(self.propeller.shaft, self.turns(rate, breathed(medium.density), throttle));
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

    /// What its engine puts on the propeller's shaft at `rate`, rad/s, in air that lets it make `breathes` of its sea-level torque: nothing once
    /// the crank has parted, and only its friction once it has stopped.
    fn turns(&self, rate: f64, breathes: f64, throttle: f64) -> Drive {
        let (drags, idle, stops) = SHUT;
        let throttle = det::clamp(throttle, 0.0, 1.0);
        let (torque, damping) = if self.struck.2 {
            (0.0, 0.0)
        } else if rate < stops {
            (0.0, drags / stops)
        } else {
            let fed = det::clamp(CATCHES * (idle - rate), 0.0, 2.0 * drags);
            (ENGINE * breathes * throttle - drags * (1.0 - throttle) + fed, 0.0)
        };
        Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(damping) }
    }

    /// Its propeller's blades swept over the coming step near the ground of `ridge`: what breaks off them flies loose, and each blow twists the
    /// crank behind them.
    fn strike(&mut self, world: &mut World, ridge: &Ridge) {
        let (through, under) = SHEARS;
        let Some(pose) = world.pose(self.body()) else { return };
        let (hub, axis) = (pose.transform_point(PROPELLER.4), pose.rotation * DVec3::X);
        if hub.y > ridge.ground(hub.x) + under {
            return;
        }
        let ground = |at: DVec3| ridge.ground(at.x);
        for blow in self.propeller.strike(world, Joules::new(through), Some(&ground), &[]) {
            let lost = (blow.at - hub).cross(blow.impulse).dot(axis) / CRANK.propeller.value();
            let twist = CRANK.jolted(RadiansPerSecond::new(lost)).value();
            let (blows, most, parted) = self.struck;
            // Blades that only scrape round on the ground are not counted.
            self.struck = (
                blows + u32::from(lost.abs() > SCRAPES),
                det::max(most, twist),
                parted || twist > CRANK.parts_at().value(),
            );
            if let Some(piece) = blow.thrown {
                let _ = world.add_body(&piece.body(Material::ALUMINIUM));
            }
        }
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
