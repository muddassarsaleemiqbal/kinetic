//! The ship of AW2 (`air-water.md` §5.1): 100,000 welded parts in one rigid group on one body, a 512-triangle hull
//! shell in 24 watertight compartments, four shafted screws, two bow thrusters holding its heading, and 256 panels of
//! superstructure in the wind. Two seconds in, two bow compartments are holed; at three, the weld line under the
//! superstructure breaks, the parts are split into groups again (the re-split hitch is what is timed), the hull keeps
//! its own parts' mass (its body's origin staying where the whole ship's centre of mass was) and the superstructure
//! rides on the deck on a body of its own, which floats if it goes over the side.
//!
//! The ship is a generic box with a tapered bow and lattices of parts, not a built vessel (R1): the scene times the
//! water's and the welds' models on the design's counts.

use std::time::Instant;

use kn_aero_surface::Shape as AeroShape;
use kn_couple_air_water::{HullBody, Swell};
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::{BSeries, Hull, Immersion};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, Pascals, RadiansPerSecond, Seconds,
};

use super::aero::{blow, superstructure};
use super::boat::{GRAVITY, SEA, water};
use super::shell::{compartments_at, shell, shell_cut};
use super::weldment::{Group, Weldment};

/// The hull's box: length (x), height (y) and beam (z), m.
pub const SIZE: DVec3 = DVec3::new(120.0, 12.0, 20.0);
/// The hull's parts' mass and the superstructure's, kg.
const MASS: [f64; 2] = [11.0e6, 1.0e6];
/// The hull's lattice of parts and the superstructure's: 90,000 and 10,000.
const LATTICE: [[usize; 3]; 2] = [[150, 20, 30], [25, 16, 25]];
/// The superstructure's box and its centre in the hull's frame (on the deck, aft), m.
const HOUSE: (DVec3, DVec3) = (DVec3::new(20.0, 10.0, 16.0), DVec3::new(-40.0, 11.0, 0.0));
/// The shell's cells along the length, the height and the beam: 512 triangles.
const CUTS: [u32; 3] = [14, 4, 4];
/// Watertight compartments.
const COMPARTMENTS: u32 = 24;
/// The holed compartments, and the holes' diameter, m.
const HOLED: ([usize; 2], f64) = ([21, 22], 0.8);
/// The main screws: Wageningen B-series (Oosterveld & van Oossanen 1975), their shaft speed, rev/s, and their places
/// across the beam, m.
const SCREW: (BSeries, f64, [f64; 4]) =
    (BSeries { diameter: Meters::new(4.2), pitch_ratio: 0.9, area_ratio: 0.6, blades: 4 }, 2.2, [-8.0, -3.5, 3.5, 8.0]);
/// The bow thrusters' screw, their top speed, rev/s, and their place in the hull's frame.
const THRUSTER: (BSeries, f64, DVec3) = (
    BSeries { diameter: Meters::new(1.8), pitch_ratio: 1.0, area_ratio: 0.55, blades: 4 },
    8.0,
    DVec3::new(50.0, -3.0, 0.0),
);
/// The heading hold's gains: thruster rev/s per radian off course, and per radian a second of swing.
const HOLD: [f64; 2] = [80.0, 400.0];

/// The superstructure after it has broken away: a floating box on its own body.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Wreck {
    hull: HullBody,
    aero: AeroShape,
}

/// One ship.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Ship {
    parts: Weldment,
    houses: core::ops::Range<usize>,
    /// The hull's centre of mass in the box's frame at launch: the body's origin.
    centre: DVec3,
    hull: HullBody,
    particulars: Option<Hull>,
    flooding: Flooding,
    aero: AeroShape,
    wreck: Option<Wreck>,
    heading: f64,
    /// The four screws' last summed thrust, N.
    pub thrust: f64,
    groups: usize,
}

impl Ship {
    /// The ship floating level at `at` heading `heading` (radians from x toward z).
    ///
    /// # Errors
    /// The world's refusal of its body.
    pub fn launch(world: &mut World, at: DVec3, heading: f64) -> Result<Self, kn_physics::BodyError> {
        let (parts, houses) = weld();
        let mut parts = parts;
        let groups = parts.groups();
        let whole = groups.first().cloned().unwrap_or_default();
        let centre = whole.centre;
        let draft = whole.mass / (SEA * SIZE.x * SIZE.z);
        let rotation = DQuat::from_rotation_y(-heading);
        let position = at + DVec3::Y * (0.5 * SIZE.y - draft) + rotation * centre;
        let collider = Shape::cuboid(DVec3::new(SIZE.x, 2.0 * (0.5 * SIZE.y - centre.y), SIZE.z));
        let desc = BodyDesc::dynamic(collider, Material::STEEL, Pose::new(position, rotation)).with_mass(mass(&whole));
        let body = world.add_body(&desc)?;
        let hull_shell = shell_cut(SIZE, CUTS, -centre);
        let rho_g = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let hull = HullBody::estimated(body, hull_shell.clone(), CubicMeters::new(whole.mass / SEA), rho_g);
        let rest = DVec3::Y * (0.5 * SIZE.y - draft) + centre;
        let level = |_: DVec3| Meters::new(0.0);
        let particulars = kn_hydro::resist::measure(&hull_shell, (rest, DQuat::IDENTITY), &level, DVec3::X);
        let (house, house_centre) = HOUSE;
        Ok(Self {
            parts,
            houses,
            centre,
            hull,
            particulars,
            flooding: rooms(centre),
            aero: superstructure(house_centre - centre, house),
            wreck: None,
            heading,
            thrust: 0.0,
            groups: groups.len(),
        })
    }

    /// Its body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.hull.body
    }

    /// The water in its compartments, m³.
    #[must_use]
    pub fn flooded(&self) -> f64 {
        self.flooding.water().value()
    }

    /// The rigid groups its parts make now.
    #[must_use]
    pub const fn groups(&self) -> usize {
        self.groups
    }

    /// Opens the holes in the two bow compartments.
    pub fn hole(&mut self) {
        for o in self.flooding.openings_mut() {
            *o = Opening::round(o.centre, Meters::new(HOLED.1), o.between);
        }
    }

    /// Breaks the weld line under the superstructure, splits the parts into rigid groups again and puts the
    /// superstructure on a body of its own; the time taken, ms.
    pub fn break_off(&mut self, world: &mut World) -> f64 {
        let started = Instant::now();
        let houses = self.houses.clone();
        let _ = self.parts.break_where(|w| houses.contains(&w.a) != houses.contains(&w.b));
        let groups = self.parts.groups();
        self.groups = groups.len();
        let (Some(pose), Some((v, w))) = (world.pose(self.body()), world.velocity(self.body())) else {
            return started.elapsed().as_secs_f64() * 1e3;
        };
        for g in &groups {
            if g.parts.first().is_some_and(|p| houses.contains(p)) {
                let offset = pose.rotation * (g.centre - self.centre);
                let at = Pose::new(pose.position + offset, pose.rotation);
                let size = HOUSE.0;
                let mut desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, at).with_mass(mass(g));
                desc.velocity = v + w.cross(offset);
                desc.angular_velocity = w;
                if let Ok(body) = world.add_body(&desc) {
                    let rho_g = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
                    let hull = HullBody::estimated(body, shell(size), CubicMeters::new(g.mass / SEA), rho_g);
                    self.wreck = Some(Wreck { hull, aero: superstructure(DVec3::ZERO, size) });
                }
            } else {
                let _ = world.set_mass(self.body(), mass(g));
            }
        }
        self.aero = AeroShape::default();
        started.elapsed().as_secs_f64() * 1e3
    }

    /// Puts the water's and the wind's forces on the ship for the coming step: the shell's pressure under `surface`
    /// with the waves' `swell`, the screws and thrusters, the calm-water resistance, the flooded water's weight and
    /// `wind` (world frame, m/s) on the superstructure, wherever it is; steps the flooding over `dt`.
    pub fn load(
        &mut self,
        world: &mut World,
        surface: &impl Fn(DVec3) -> Meters,
        (swell, wind): (Swell, DVec3),
        dt: Seconds,
    ) {
        let density = KilogramsPerCubicMeter::new(SEA);
        if !self.hull.load_in(world, density, surface, swell) {
            return;
        }
        let (Some(pose), Some((v, w))) = (world.pose(self.body()), world.velocity(self.body())) else { return };
        let ahead = pose.rotation * DVec3::X;
        let along = v.dot(ahead);
        let (screw, revs, across) = SCREW;
        self.thrust = 0.0;
        for z in across {
            let at = DVec3::new(-0.5 * SIZE.x, -0.5 * SIZE.y - 0.3 * screw.diameter.value(), z) - self.centre;
            let thrust =
                push(world, self.body(), (screw, revs), (pose.position + pose.rotation * at, ahead, along), surface);
            self.thrust += thrust;
        }
        let course = det::atan2(ahead.z, ahead.x);
        let off = det::atan2(det::sin(course - self.heading), det::cos(course - self.heading));
        let command = -(HOLD[0] * off - HOLD[1] * w.y);
        let (thruster, top, place) = THRUSTER;
        let side = pose.rotation * DVec3::Z * command.signum();
        let bow = pose.position + pose.rotation * (place - self.centre);
        let _ = push(world, self.body(), (thruster, command.abs().min(top)), (bow, side, 0.0), surface);
        if let Some(hull) = &self.particulars {
            let speed = MetersPerSecond::new(along.abs());
            let w = water();
            let form = kn_hydro::resist::form_factor(hull);
            let drag = kn_hydro::resist::viscous(hull, &w, speed, form, 0.0).value()
                + kn_hydro::resist::wave_making(hull, &w, speed).value();
            world.apply_force(self.body(), -ahead * (drag * along.signum()), pose.position);
        }
        blow(world, self.body(), &self.aero, wind);
        let placed = (pose.position, pose.rotation);
        let g = MetersPerSecondSquared::new(GRAVITY);
        let _ = self.flooding.step(placed, surface(pose.position), dt, g);
        for compartment in self.flooding.compartments() {
            let water = compartment.water().value();
            if water > 0.0 {
                world.apply_force(self.body(), DVec3::Y * (-SEA * GRAVITY * water), compartment.sound(placed).centre);
            }
        }
        if let Some(wreck) = &mut self.wreck
            && wreck.hull.load_in(world, density, surface, swell)
        {
            blow(world, wreck.hull.body, &wreck.aero, wind);
        }
    }
}

/// A screw of `(propeller, rev/s)` at `(place, along, inflow)` pushing along the unit vector `along` with `inflow`
/// m/s coming into it; its thrust, N, none when it is out of the water.
fn push(
    world: &mut World,
    body: BodyId,
    (propeller, revs): (BSeries, f64),
    (place, along, inflow): (DVec3, DVec3, f64),
    surface: &impl Fn(DVec3) -> Meters,
) -> f64 {
    let depth = surface(place).value() - place.y;
    if depth <= 0.0 || revs <= 0.0 {
        return 0.0;
    }
    let immersion = Immersion {
        depth: Meters::new(depth),
        atmosphere: Pascals::new(101_325.0),
        vapour: Pascals::new(1_705.0),
        gravity: MetersPerSecondSquared::new(GRAVITY),
    };
    let turning = RadiansPerSecond::new(core::f64::consts::TAU * revs);
    let loads = propeller.loads(KilogramsPerCubicMeter::new(SEA), turning, MetersPerSecond::new(inflow), &immersion);
    let thrust = loads.thrust.value();
    world.apply_force(body, along * thrust, place);
    thrust
}

/// A group's mass properties.
fn mass(group: &Group) -> MassProperties {
    MassProperties {
        mass: Kilograms::new(group.mass),
        inertia: group.inertia.map(KilogramMetersSquared::new),
        volume: CubicMeters::new(group.mass / 7_850.0),
    }
}

/// The ship's parts: the hull's lattice filling its box, the superstructure's on its deck, and a weld from each of
/// the superstructure's lowest parts down to the deck's part under it; the superstructure's parts' indices.
fn weld() -> (Weldment, core::ops::Range<usize>) {
    let mut parts = Weldment::default();
    let h = SIZE / 2.0;
    let [hull, house] = LATTICE;
    let _ = parts.lattice((-h, h), hull, MASS[0]);
    let (size, centre) = HOUSE;
    let houses = parts.lattice((centre - size / 2.0, centre + size / 2.0), house, MASS[1]);
    let [nx, ny, nz] = hull;
    // The lattice cell along a span of `n` cells whose centre is nearest `x`.
    let cell = |x: f64, span: f64, n: usize| {
        let centre = |i: usize| {
            span * ((f64::from(u32::try_from(i).unwrap_or(0)) + 0.5) / f64::from(u32::try_from(n).unwrap_or(1)) - 0.5)
        };
        (0..n).min_by(|&a, &b| (centre(a) - x).abs().total_cmp(&(centre(b) - x).abs())).unwrap_or(0)
    };
    let [hx, _, hz] = house;
    for k in 0..hz {
        for i in 0..hx {
            let top = houses.start + k * hx * house[1] + i;
            let Some(part) = parts.parts.get(top).copied() else { continue };
            let (ci, ck) = (cell(part.at.x, SIZE.x, nx), cell(part.at.z, SIZE.z, nz));
            parts.weld((ck * ny + ny - 1) * nx + ci, top);
        }
    }
    (parts, houses)
}

/// The 24 compartments, dry, in the body's axes, with the two bow holes shut.
fn rooms(centre: DVec3) -> Flooding {
    let rooms: Vec<Compartment> = compartments_at(SIZE, COMPARTMENTS, -centre)
        .into_iter()
        .map(|s| Compartment::new(s, CubicMeters::new(0.0)))
        .collect();
    let step = SIZE.x / f64::from(COMPARTMENTS);
    let openings = HOLED
        .0
        .map(|c| {
            let x = -0.5 * SIZE.x + step * (f64::from(u32::try_from(c).unwrap_or(0)) + 0.5);
            let hole = DVec3::new(x, -0.4 * SIZE.y, 0.5 * SIZE.z) - centre;
            Opening::round(hole, Meters::new(0.0), [Room::Sea, Room::Compartment(c)])
        })
        .to_vec();
    Flooding::new(rooms, openings)
}
