//! A light piston helicopter flown by a scripted pilot ([`pilot`]), for the lab's helicopter bench
//! (`air-water.md` §8.2, bench 2) and for AERO-08, its engine failure (`air-water-aero.md` §7.1; plan 1.22): 620 kg on
//! AERO-04's two-bladed teetering rotor.
//!
//! Nothing here knows the words hover, vortex ring or autorotation. The world holds a fuselage and three spinning leaves
//! (the main rotor, the engine's flywheel and the tail rotor); the engine drives the main rotor through one freewheel
//! row, the tail rotor is geared to the main rotor by another, so it turns on after the engine stops; and the air's
//! loads are `kn_couple_air_water::RotorMount`'s blade elements and the wind on the fuselage's skin.
//!
//! The helicopter is generic (R1). Its rotor is AERO-04's (`R` 3.85 m, `c` 0.18 m, NACA 0012, −8° twist, 55.5 rad/s),
//! its tail rotor AERO-11's, and its rotor's profile drag Bailey's polar for NACA 0012 (NACA Report 716, 1941:
//! `0.0087 − 0.0216 α + 0.4 α²`, kept to its even part).

mod cloud;
mod deck;
mod failing;
mod pilot;
#[cfg(test)]
mod tests;

use kn_aero_rotor::{Blade, Controls, Hub, MEASURED_INDUCED, Rotor, Twist, measured_slope, tip_factor};
use kn_aero_surface::{Section, Shape as AeroShape};
use kn_atmo::wake::DownwashEmitter;
use kn_couple_air_water::{AeroBody, ControlRun, Medium, RotorMount, Strike, Wash, freewheel};
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    Assembly, BodyDesc, BodyId, Drive, JointDesc, JointId, JointMotion, MassProperties, Material, Part, Parts, Pose,
    Settings, Shape, World,
};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian,
    NewtonMeters, NewtonMetersPerRadian, PascalSeconds, Radians, RadiansPerSecond,
};

pub use cloud::{Cloud, Heats};
pub use deck::Deck;
pub use pilot::{Phase, Pilot};

use super::aero::blow_through;
use super::boat::GRAVITY;
use super::heli::{gear, hinge, hinge_of};

/// The rotor's nominal speed, rad/s (AERO-04).
pub const NOMINAL: f64 = 55.5;
/// The cruise and glide speed, m/s: 62 kt, inside AERO-08's 60–65 kt.
pub const SPEED: f64 = 32.0;
/// The fuselage: its skin's box (length, height, width), m, its mass, kg, and its moments about x, y and z with the
/// tail boom, kg·m².
const FUSELAGE: (DVec3, f64, [f64; 3]) = (DVec3::new(2.4, 1.3, 1.2), 526.0, [230.0, 700.0, 700.0]);
/// How far its blades teeter before they meet the mast, rad: 10°.
const STOP: f64 = 0.174_532_9;
/// The skids' depth under the fuselage's centre, m; and each one's length, thickness and place to its side, m, a tenth of a metre
/// ahead of it.
const SKIDS: f64 = 1.3;
const SKID: (f64, f64, f64) = (2.6, 0.06, 0.75);
/// The ground's box, m.
const GROUND: DVec3 = DVec3::new(4_000.0, 1.0, 4_000.0);
/// The main rotor's hub on the fuselage, its spinning leaf's mass, kg, and one blade's inertia about the hub, kg·m².
const MAIN: (DVec3, f64, f64) = (DVec3::new(0.0, 1.3, 0.0), 35.0, 35.0);
/// The engine's flywheel on the fuselage: its place, mass, kg, and polar moment, kg·m² (its crank geared to the
/// rotor's speed).
const ENGINE: (DVec3, f64, f64) = (DVec3::new(0.0, 0.3, 0.0), 55.0, 0.6);
/// The tail rotor's hub on the fuselage, its leaf's mass, kg, and its speed over the main rotor's (267 rad/s, AERO-11).
const TAIL: (DVec3, f64, f64) = (DVec3::new(-4.4, 0.5, 0.0), 4.0, 267.0 / NOMINAL);
/// How far the pilot's hand moves for each radian of pitch, m: 0.22 m of lever over 14° of collective, and 0.3 m of stick
/// over 20° of cyclic.
const HANDS: (Meters, Meters) = (Meters::new(0.9), Meters::new(0.86));
/// The engine governor's droop, N·m per rad/s, the most torque the engine gives at the rotor's speed, N·m (92 kW), and
/// the dead engine's drag, N·m per rad/s.
const GOVERNOR: f64 = 1_000.0;
const MOST: f64 = 92_000.0 / NOMINAL;
const DRAG: f64 = 0.3;
/// The speed the governor droops from, over the nominal, so that it holds near the nominal in cruise.
const SET: f64 = 1.02;

/// What a step left the helicopter doing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The skids' height above the ground, m.
    pub height: f64,
    /// Its climb rate, m/s (sinking is negative).
    pub climb: f64,
    /// How fast what is under it rises, m/s: a ship's deck in a swell.
    pub rise: f64,
    /// Its speed ahead over the ground (the air is still), m/s.
    pub speed: f64,
    /// Its nose's angle above the horizon, rad.
    pub pitch: f64,
    /// The main rotor's speed over the nominal.
    pub rotor: f64,
    /// The engine's speed over the nominal.
    pub engine: f64,
    /// The power the main rotor takes from its shaft, W (negative while the air drives it).
    pub power: f64,
    /// How deep the main rotor sits in the vortex ring state, 0 to 1 (`kn_aero_rotor::wake::depth`).
    pub ring: f64,
    /// The moment its blades put on the hub by driving onto their teeter stops, N·m (`State::bump`).
    pub bump: f64,
}

/// The helicopter in its own world.
pub struct LightHelicopter {
    /// The world.
    pub world: World,
    /// Its main rotor.
    pub main: RotorMount,
    /// Its tail rotor.
    pub tail: RotorMount,
    /// Its engine's shaft.
    pub engine: JointId,
    /// Its pilot.
    pub pilot: Pilot,
    /// The rods from the pilot's hands to the main rotor's swashplate, with no boost.
    pub run: ControlRun,
    /// Loose boxes on the ground about it, in the air it moves.
    pub loose: Vec<AeroBody>,
    struck: Vec<Strike>,
    flown: usize,
    wash: Wash,
    /// The icing cloud it flies in, if it does.
    pub cloud: Option<Cloud>,
    /// The barge under it, if it flies over one.
    pub deck: Option<Deck>,
    skin: AeroShape,
    medium: Medium,
}

/// NACA 0012 with Bailey's drag polar over `c_l = 5.73 α`, for a small helicopter's blade at three quarters of its span: 160 m/s over 0.18 m, 2 million.
const fn naca_0012() -> Section {
    Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.008_7,
        drag_lift: 0.4 / (5.73 * 5.73),
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
        reynolds: 2.0e6,
    }
}

/// A two-bladed teetering rotor of `radius` and `chord`, twisted by `twist` degrees, each blade of `inertia` about the
/// hub.
fn rotor((radius, chord): (f64, f64), twist: f64, inertia: f64, tip: f64) -> Rotor {
    let blade = Blade {
        radius: Meters::new(radius),
        chord: Meters::new(chord),
        count: 2,
        root: 0.15,
        twist: Twist::Linear(Radians::new(twist.to_radians())),
        section: naca_0012(),
        slope: measured_slope(Meters::new(radius), Meters::new(chord)),
        induced: MEASURED_INDUCED,
    };
    Rotor {
        blade,
        hub: Hub::Teetering,
        inertia: KilogramMetersSquared::new(inertia),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(STOP),
        tip: tip_factor(2, tip),
    }
}

/// A body of `shape` at `pose` with `mass` and principal moments `inertia`, moving at `velocity` and spinning at
/// `spin`; the helicopter's bodies are one group and never touch each other.
fn body(
    world: &mut World,
    (shape, pose): (Shape, Pose),
    (mass, inertia): (f64, [f64; 3]),
    (velocity, spin): (DVec3, DVec3),
) -> Option<BodyId> {
    let mut desc = BodyDesc::dynamic(shape, Material::ALUMINIUM, pose);
    desc.mass = Some(MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    desc.velocity = velocity;
    desc.angular_velocity = spin;
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, 1);
    Some(id)
}

/// A leaf of `(mass, polar moment)` spinning at `spin` about `axis` (world) through `at`, hinged to `carrier` and moving
/// with it; on a mast ([`failing::mast`]) down to its bearing, if it has one.
fn leaf(
    world: &mut World,
    carrier: BodyId,
    (at, axis): (DVec3, DVec3),
    (mass, polar): (f64, f64),
    spin: f64,
    masted: bool,
) -> Option<(BodyId, JointId)> {
    let shape = Shape::Cylinder { half_length: Meters::new(0.02), radius: Meters::new(0.2) };
    let pose = Pose::new(at, DQuat::from_rotation_arc(DVec3::X, axis));
    let velocity = world.velocity(carrier)?.0;
    let id = body(world, (shape, pose), (mass, [polar, polar / 2.0, polar / 2.0]), (velocity, axis * spin))?;
    if !masted {
        return Some((id, hinge(world, (carrier, id), at, axis)?));
    }
    let desc = hinge_of(world, (carrier, id), at - axis * failing::BEARING, axis)?;
    Some((id, world.add_joint(carrier, id, &JointDesc { member: Some(failing::mast()), ..desc }).ok()?))
}

/// The torque `torque` on a shaft, with `damping` taken implicitly.
const fn drive(torque: f64, damping: f64) -> Drive {
    Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(damping) }
}

/// What the fuselage's skin box leaves out of the airframe, as boxes (size, m, and place on the fuselage): the tail boom, the
/// mast, and its skids' legs.
#[must_use]
pub fn airframe() -> Vec<(DVec3, Pose)> {
    let (size, main, tail) = (FUSELAGE.0, MAIN.0, TAIL.0);
    let boom = [DVec3::new(-0.5 * size.x, 0.35, 0.0), DVec3::new(tail.x, tail.y, 0.0)];
    let (middle, way) = (0.5 * (boom[0] + boom[1]), boom[1] - boom[0]);
    let mut out = vec![
        (
            DVec3::new(way.length(), 0.22, 0.18),
            Pose::new(middle, DQuat::from_rotation_arc(DVec3::NEG_X, way.normalize())),
        ),
        (DVec3::new(0.12, main.y - 0.5 * size.y, 0.12), Pose::at(DVec3::Y * (0.5 * main.y + 0.25 * size.y))),
    ];
    for side in [-SKID.2, SKID.2] {
        for x in [-0.6, 0.8] {
            let leg = [DVec3::new(x, -0.5 * size.y, 0.6 * side), DVec3::new(x, 0.03 - SKIDS, side)];
            let down = leg[1] - leg[0];
            let turn = DQuat::from_rotation_arc(DVec3::NEG_Y, down.normalize());
            out.push((DVec3::new(0.05, down.length(), 0.05), Pose::new(0.5 * (leg[0] + leg[1]), turn)));
        }
    }
    out
}

/// A world with nothing in it but gravity.
fn open() -> World {
    World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() })
}

/// The fuselage on its skids, weighing what it did.
fn skidded() -> Option<Assembly> {
    let (size, mass, moments) = FUSELAGE;
    let (long, thick, aside) = SKID;
    let skid = |side: f64| {
        Part::new(Shape::cuboid(DVec3::new(long, thick, thick)), DVec3::new(0.1, 0.5 * thick - SKIDS, side * aside))
    };
    let parts = Parts::new(vec![Part::new(Shape::cuboid(size), DVec3::ZERO), skid(-1.0), skid(1.0)])?;
    let inertia = DMat3::from_diagonal(DVec3::from_array(moments));
    Some(Assembly { parts, mass: Kilograms::new(mass), centre: DVec3::ZERO, inertia })
}

impl LightHelicopter {
    /// The helicopter flying ahead (+x) at `speed` in still air at sea level's density, its skids `height` m above flat
    /// ground at y 0, its engine running and its rotors at speed. `None` only if the world refuses a part.
    #[must_use]
    pub fn new(height: f64, speed: f64) -> Option<Self> {
        let mut world = open();
        let ground = Pose::at(DVec3::new(GROUND.x / 2.0 - 100.0, -GROUND.y / 2.0, 0.0));
        world.add_body(&BodyDesc::fixed(Shape::cuboid(GROUND), Material::CONCRETE, ground)).ok()?;
        Self::raise(world, height, speed)
    }

    /// The helicopter hovering `height` m over the deck of a barge that lies in a swell ([`Deck`]).
    #[must_use]
    pub fn over_deck(height: f64) -> Option<Self> {
        let mut world = open();
        let deck = Deck::launch(&mut world)?;
        let floor = deck.beneath(&world, DVec3::ZERO)?.0;
        let mut out = Self::raise(world, floor + height, 0.0)?;
        out.deck = Some(deck);
        out.pilot.hold(height, 0.0);
        Some(out)
    }

    /// The helicopter in `world`, its skids `height` m up, flying ahead at `speed`.
    fn raise(mut world: World, height: f64, speed: f64) -> Option<Self> {
        let (size, mass, moments) = FUSELAGE;
        let at = DVec3::Y * (height + SKIDS);
        let ahead = (DVec3::X * speed, DVec3::ZERO);
        let fuselage = body(&mut world, (Shape::cuboid(size), Pose::at(at)), (mass, moments), ahead)?;
        if !world.reshape(fuselage, &skidded()?) {
            return None;
        }
        let (place, mass, inertia) = MAIN;
        let (disc, shaft) = leaf(&mut world, fuselage, (at + place, DVec3::Y), (mass, 2.0 * inertia), NOMINAL, true)?;
        // Hub axes: x aft (the fuselage's −x), z up the mast (its +y).
        let up = DQuat::from_mat3(&DMat3::from_cols(-DVec3::X, DVec3::Z, DVec3::Y));
        let blades = rotor((3.85, 0.18), -8.0, inertia, 0.002_4);
        let main = RotorMount::new(blades, fuselage, disc, shaft, Pose::new(place, up), Radians::new(0.0));
        let (place, mass, polar) = ENGINE;
        let (_, engine) = leaf(&mut world, fuselage, (at + place, DVec3::Y), (mass, polar), NOMINAL, false)?;
        freewheel(&mut world, engine, shaft).ok()?;
        let (place, mass, ratio) = TAIL;
        let mut blades = Rotor { pitch_flap: 1.0, ..rotor((0.535, 0.101), 0.0, 1.0, 0.01) };
        // Lock number 4 (AERO-11).
        blades.inertia = KilogramMetersSquared::new(blades.lock(KilogramsPerCubicMeter::new(1.225)) / 4.0);
        let polar = 2.0 * blades.inertia.value();
        let (disc, tail_shaft) =
            leaf(&mut world, fuselage, (at + place, DVec3::Z), (mass, polar), ratio * NOMINAL, false)?;
        if !gear(&mut world, shaft, tail_shaft, ratio) {
            return None;
        }
        // Hub axes: z to starboard along the shaft, x aft.
        let side = DQuat::from_mat3(&DMat3::from_cols(-DVec3::X, -DVec3::Y, DVec3::Z));
        let tail = RotorMount::new(blades, fuselage, disc, tail_shaft, Pose::new(place, side), Radians::new(0.0));
        let medium = Medium {
            wind: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        let skin = AeroShape::cuboid(size, Meters::new(0.3));
        let (pilot, loose, wash) = (Pilot::holding(height, speed), Vec::new(), Wash::default());
        let struck = Vec::new();
        let run = ControlRun::new(&main.rotor, RadiansPerSecond::new(NOMINAL), HANDS, &pilot.controls());
        Some(Self {
            world,
            main,
            tail,
            engine,
            pilot,
            run,
            loose,
            struck,
            flown: 0,
            wash,
            cloud: None,
            deck: None,
            skin,
            medium,
        })
    }

    /// Stands a box of `size` weighing `mass`, kg, on the ground at `(x, z)`, loose in the wind.
    pub fn stand(&mut self, size: DVec3, mass: f64, (x, z): (f64, f64)) -> Option<BodyId> {
        let shape = Shape::cuboid(size);
        let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
        let at = Pose::at(DVec3::new(x, 0.5 * size.y, z));
        let desc = BodyDesc::dynamic(shape, Material { density, ..Material::WOOD }, at);
        let id = self.world.add_body(&desc).ok()?;
        self.loose.push(AeroBody::new(id, AeroShape::cuboid(size, Meters::new(0.0)), Vec::new()));
        Some(id)
    }

    /// Puts it in an icing cloud ([`Cloud`]), in the cloud's own colder, denser air.
    pub fn enter_cloud(&mut self) {
        self.cloud = Cloud::new();
        if let Some(cloud) = &self.cloud {
            self.medium = Medium { wind: self.medium.wind, ..cloud.medium() };
        }
    }

    /// The height of what is under `at`, m, and how fast it rises, m/s.
    fn under(&self, at: DVec3) -> (f64, f64) {
        self.deck.as_ref().and_then(|d| d.beneath(&self.world, at)).unwrap_or((0.0, 0.0))
    }

    /// The slipstreams its rotors sent out in the last step, and the air they are in.
    pub fn blowing(&self) -> (impl Iterator<Item = DownwashEmitter> + '_, Medium) {
        (self.wash.emitters(), self.medium)
    }

    /// A shaft's speed relative to the fuselage, over the nominal.
    fn turning(&self, shaft: JointId) -> f64 {
        match self.world.joint_motion(shaft) {
            Some(JointMotion::Turning { rate, .. }) => rate.value() / NOMINAL,
            _ => 0.0,
        }
    }

    /// What it is doing now; `None` only if its fuselage has left the world.
    #[must_use]
    pub fn reading(&self) -> Option<Reading> {
        let pose = self.world.pose(self.main.carrier)?;
        let (v, _) = self.world.velocity(self.main.carrier)?;
        let ahead = pose.rotation * DVec3::X;
        let rotor = self.turning(self.main.shaft);
        let (floor, rise) = self.under(pose.position);
        Some(Reading {
            height: pose.position.y - SKIDS - floor,
            climb: v.y,
            rise,
            speed: v.dot((ahead - DVec3::Y * ahead.y).normalize_or_zero()),
            pitch: kn_math::det::asin(ahead.y.clamp(-1.0, 1.0)),
            rotor,
            engine: self.turning(self.engine),
            power: -self.main.last().moment.z * rotor * NOMINAL,
            ring: self.main.ring(),
            bump: self.main.state.bump(),
        })
    }

    /// One 240 Hz step: the pilot's controls, the engine's torque, the air's loads and the world's step.
    pub fn step(&mut self) -> Option<Reading> {
        let now = self.reading()?;
        let pose = self.world.pose(self.main.carrier)?;
        let motion = self.world.velocity(self.main.carrier)?;
        if let Some(deck) = &mut self.deck {
            deck.float(&mut self.world);
            self.pilot.aim(deck.spot(&self.world));
        }
        let (main, pedal) = self.pilot.fly(&now, pose, motion, self.world.settings().step.value());
        let main = self.run.step(&main, &self.main.state.links(), self.world.settings().step);
        let engine = if !self.pilot.powered() {
            drive(0.0, DRAG)
        } else if GOVERNOR * (SET - now.engine) * NOMINAL > MOST {
            drive(MOST, 0.0)
        } else {
            drive(GOVERNOR * SET * NOMINAL, GOVERNOR)
        };
        self.world.set_joint_drive(self.engine, engine);
        let hub = now.height + SKIDS + MAIN.0.y;
        let near = (hub < 4.0 * self.main.rotor.blade.radius.value()).then_some(Meters::new(hub.max(0.5)));
        let _ = self.main.load(&mut self.world, &self.medium, &main, near);
        let pedal = Controls { collective: pedal, ..Controls::default() };
        let _ = self.tail.load(&mut self.world, &self.medium, &pedal, None);
        self.sweep();
        let rotors = [&self.main, &self.tail].map(|r| (r, self.medium));
        self.wash.read(&self.world, rotors);
        let (wash, pad) = (&self.wash, Meters::new(self.under(pose.position).0));
        let field = |at: DVec3| wash.at(at, pad);
        if let Some(cloud) = &mut self.cloud {
            cloud.step(&mut self.world, &self.medium, [&mut self.main, &mut self.tail], now.engine);
        }
        let air = (self.medium.wind, self.medium.density, self.medium.viscosity);
        blow_through(&mut self.world, self.main.carrier, &self.skin, air, &field);
        for loose in &mut self.loose {
            let _ = loose.load_with(&mut self.world, &self.medium, &[], &field);
        }
        self.world.step();
        self.reading()
    }
}
