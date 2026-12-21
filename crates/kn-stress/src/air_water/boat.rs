//! One boat of AW1: a box hull on its own body, its shell's pressure and the water it carries
//! ([`kn_couple_air_water::HullBody`], with its radiation memory from its own sections), its calm-water resistance
//! from its own wetted particulars ([`kn_hydro::resist`]), one B-series screw at a set shaft speed, and for the
//! flooding boats watertight compartments filling through a breach ([`kn_flood::Flooding`]) whose water weighs on
//! the hull. Its Kelvin wake is the fleet's ([`super::fleet`]).
//!
//! The boats are generic boxes, not built vehicles (R1): the scene times the water's models on the design's counts
//! (128 triangles, 4–6 compartments, a screw each), not a particular boat.

use kn_couple_air_water::{HullBody, Swell};
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::{BSeries, Hull, HydroMesh, Immersion, Water};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, Pascals,
    RadiansPerSecond, Seconds,
};

use super::shell::{compartments, shell};

/// Sea water's density, kg/m³ (ITTC 2011, 15 °C).
pub const SEA: f64 = 1025.0;
/// Sea water's dynamic viscosity at 15 °C, Pa·s (ITTC 2011).
const VISCOSITY: f64 = 1.188_3e-3;
/// Standard gravity, m/s².
pub const GRAVITY: f64 = 9.806_65;
/// The breach's diameter, m: a 15 cm hole low in the bow compartment.
const BREACH: f64 = 0.15;

/// The two kinds of boat AW1 carries (`air-water.md` §5.1): their size, mass and screw.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Class {
    /// A 10 m workboat of 8 t, one 0.6 m three-bladed screw at 30 rev/s, four compartments.
    Workboat,
    /// A 24 m trawler of 300 t, one 2.2 m four-bladed screw at 4 rev/s, six compartments.
    Trawler,
}

impl Class {
    /// Its box: length (x), height (y) and beam (z), m.
    #[must_use]
    pub const fn size(self) -> DVec3 {
        match self {
            Self::Workboat => DVec3::new(10.0, 1.8, 3.2),
            Self::Trawler => DVec3::new(24.0, 4.0, 7.0),
        }
    }

    /// Its mass, kg.
    #[must_use]
    pub const fn mass(self) -> f64 {
        match self {
            Self::Workboat => 8_000.0,
            Self::Trawler => 300_000.0,
        }
    }

    /// Its screw (Wageningen B-series; Oosterveld & van Oossanen 1975).
    #[must_use]
    pub const fn screw(self) -> BSeries {
        match self {
            Self::Workboat => BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.55, blades: 3 },
            Self::Trawler => BSeries { diameter: Meters::new(2.2), pitch_ratio: 0.8, area_ratio: 0.55, blades: 4 },
        }
    }

    /// Its shaft speed, rad/s.
    #[must_use]
    pub fn shaft(self) -> f64 {
        let revs = match self {
            Self::Workboat => 30.0,
            Self::Trawler => 4.0,
        };
        core::f64::consts::TAU * revs
    }

    /// How many watertight compartments it has.
    #[must_use]
    pub const fn compartments(self) -> u32 {
        match self {
            Self::Workboat => 4,
            Self::Trawler => 6,
        }
    }
}

/// One boat.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Boat {
    /// Its kind.
    pub class: Class,
    /// Its hull in the water.
    pub hull: HullBody,
    /// Its particulars at its floating draft, for its resistance.
    pub particulars: Option<Hull>,
    /// Its compartments and breach, for a boat taking on water.
    pub flooding: Option<Flooding>,
    /// The other boats' wakes at its centre, read each 60 Hz frame: the rise and the water's velocity.
    pub felt: (f64, DVec3),
    /// Its shaft's speed, rad/s: its class's from the launch.
    pub shaft: f64,
    /// The screw's last thrust, N.
    pub thrust: f64,
}

/// The water the boats float in.
#[must_use]
pub fn water() -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(SEA),
        viscosity: PascalSeconds::new(VISCOSITY),
        gravity: MetersPerSecondSquared::new(GRAVITY),
    }
}

impl Boat {
    /// A boat of `class`, floating level at `at` heading `heading` (radians from x toward z), its
    /// compartments breached when `breached`.
    ///
    /// # Errors
    /// The world's refusal of its body.
    pub fn launch(
        world: &mut World,
        class: Class,
        at: DVec3,
        heading: f64,
        breached: bool,
    ) -> Result<Self, kn_physics::BodyError> {
        let size = class.size();
        let volume = size.x * size.y * size.z;
        let material = Material { density: KilogramsPerCubicMeter::new(class.mass() / volume), ..Material::WOOD };
        let draft = class.mass() / (SEA * size.x * size.z);
        let rotation = DQuat::from_rotation_y(-heading);
        let position = at + DVec3::Y * (0.5 * size.y - draft);
        let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, Pose::new(position, rotation)))?;
        let hull_shell: HydroMesh = shell(size);
        let floating = CubicMeters::new(class.mass() / SEA);
        let hull = HullBody::estimated(
            body,
            hull_shell.clone(),
            floating,
            (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY)),
        );
        let level = |_: DVec3| Meters::new(0.0);
        let rest = DVec3::Y * (0.5 * size.y - draft);
        let particulars = kn_hydro::resist::measure(&hull_shell, (rest, DQuat::IDENTITY), &level, DVec3::X);
        let flooding = breached.then(|| breach(class));
        Ok(Self { class, hull, particulars, flooding, felt: (0.0, DVec3::ZERO), shaft: class.shaft(), thrust: 0.0 })
    }

    /// Its body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.hull.body
    }

    /// Puts the water's forces on the body for the coming step: the shell's pressure under `surface` with the
    /// waves' `swell`, the screw's thrust, the calm-water resistance, and the flooded water's weight; steps the
    /// flooding over `dt`. Returns `false` for a body the world no longer moves.
    pub fn load(&mut self, world: &mut World, surface: &impl Fn(DVec3) -> Meters, swell: Swell, dt: Seconds) -> bool {
        let density = KilogramsPerCubicMeter::new(SEA);
        if !self.hull.load_in(world, density, surface, swell) {
            return false;
        }
        let (Some(pose), Some((v, _))) = (world.pose(self.body()), world.velocity(self.body())) else { return false };
        let ahead = pose.rotation * DVec3::X;
        let size = self.class.size();
        let shaft = -0.5 * size.y - 0.3 * self.class.screw().diameter.value();
        let stern = pose.position + pose.rotation * DVec3::new(-0.5 * size.x, shaft, 0.0);
        let depth = surface(stern).value() - stern.y;
        let immersion = Immersion {
            depth: Meters::new(depth),
            atmosphere: Pascals::new(101_325.0),
            vapour: Pascals::new(1_705.0),
            gravity: MetersPerSecondSquared::new(GRAVITY),
        };
        let inflow = MetersPerSecond::new(v.dot(ahead));
        let turning = RadiansPerSecond::new(self.shaft);
        let loads = self.class.screw().loads(density, turning, inflow, &immersion);
        self.thrust = if depth > 0.0 { loads.thrust.value() } else { 0.0 };
        world.apply_force(self.body(), ahead * self.thrust, stern);
        let along = v.dot(ahead);
        let [viscous, wave] = self.resistance(along.abs());
        world.apply_force(self.body(), -ahead * ((viscous + wave) * along.signum()), pose.position);
        let body = self.body();
        if let Some(flooding) = &mut self.flooding {
            let placed = (pose.position, pose.rotation);
            let _ = flooding.step(placed, surface(pose.position), dt, MetersPerSecondSquared::new(GRAVITY));
            for compartment in flooding.compartments() {
                let water = compartment.water().value();
                if water > 0.0 {
                    let centre = compartment.sound(placed).centre;
                    world.apply_force(body, DVec3::Y * (-SEA * GRAVITY * water), centre);
                }
            }
        }
        true
    }

    /// Its calm-water resistance at `speed` m/s, viscous and wave-making, N.
    #[must_use]
    pub fn resistance(&self, speed: f64) -> [f64; 2] {
        self.particulars.as_ref().map_or([0.0; 2], |hull| calm(hull, speed))
    }

    /// The water in its compartments, m³.
    #[must_use]
    pub fn flooded(&self) -> f64 {
        self.flooding.as_ref().map_or(0.0, |f| f.water().value())
    }
}

/// The calm-water resistance of `hull` at `speed` m/s, viscous and wave-making, N.
pub(super) fn calm(hull: &Hull, speed: f64) -> [f64; 2] {
    let (speed, w) = (MetersPerSecond::new(speed), water());
    let form = kn_hydro::resist::form_factor(hull);
    let viscous = kn_hydro::resist::viscous(hull, &w, speed, form, 0.0).value();
    [viscous, kn_hydro::resist::wave_making(hull, &w, speed).value()]
}

/// `class`'s compartments, dry, with a breach to the sea low in the foremost.
fn breach(class: Class) -> Flooding {
    let size = class.size();
    let rooms: Vec<Compartment> = compartments(size, class.compartments())
        .into_iter()
        .map(|s| Compartment::new(s, CubicMeters::new(0.0)))
        .collect();
    let bow = u32::try_from(rooms.len()).unwrap_or(1).saturating_sub(1);
    let fore = size.x * (0.5 - 0.5 / f64::from(class.compartments().max(1)));
    let hole = DVec3::new(fore, -0.4 * size.y, 0.5 * size.z);
    let opening =
        Opening::round(hole, Meters::new(BREACH), [Room::Sea, Room::Compartment(usize::try_from(bow).unwrap_or(0))]);
    Flooding::new(rooms, vec![opening])
}
