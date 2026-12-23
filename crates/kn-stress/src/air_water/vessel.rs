//! The ship of AW2 (`air-water.md` §5.1): 100,000 welded parts in one rigid group on one body, a 512-triangle hull
//! shell in 24 watertight compartments, four shafted screws, two bow thrusters holding its heading, and 256 panels of
//! superstructure in the wind. Two seconds in, two bow compartments are holed; at three, the weld line under the
//! superstructure breaks, the parts are split into groups again (the re-split hitch is what is timed), the hull keeps
//! its own parts' mass about their own centre (`World::reshape`: its body's axes stay where they were) and the superstructure
//! rides on the deck on a body of its own, which floats if it goes over the side.
//!
//! Two [`Rudders`] stand in the inner screws' wash and steer it, four [`Crane`]s work containers on its deck, and its [`Plant`], which its
//! owner keeps beside it, gives the cranes and the bilge pumps their power.
//!
//! The ship is a generic box with a tapered bow and lattices of parts, not a built vessel (R1): the scene times the
//! water's and the welds' models on the design's counts.

use std::time::Instant;

use core::f64::consts::TAU;
use kn_aero_surface::Shape as AeroShape;
use kn_couple_air_water::{Hold, HullBody, Jet, Swell};
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::propeller::{jet_speed, push_left, slipstream};

use kn_hydro::{BSeries, Immersion, Screw};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{Assembly, BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, Newtons, Pascals, RadiansPerSecond, Seconds,
};

use super::aero::{blow, superstructure};
use super::boat::{GRAVITY, SEA, water};
use super::seen::{Seen, screw};
use super::shell::{compartments_at, shell, shell_cut, weighed};
use super::steering::{Gear, Rudders};
use super::weldment::{Group, Weldment};

mod crane;
mod plant;

pub use crane::Crane;
pub use plant::Plant;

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

/// Its rudders: 1 % of the length times the draught, more for a beamy ship, `T L / 100 (1 + 25 (B / L)²)` (DNV's rule for the least
/// rudder area), is 9.9 m² on 120 m by 20 m drawing 4.9 m, 4.95 m² a blade; turned from 35° one side to 30° the other in 28 s, SOLAS's
/// least (chapter II-1, regulation 29.3.2). The helm's gains are estimates.
const STEERING: Gear = Gear {
    blade: (2.6, 1.9),
    hard: 0.610_865,
    speed: 65.0 * core::f64::consts::PI / 180.0 / 28.0,
    most: 2.0e5,
    helm: [1.5, 20.0],
};
/// The deck cranes' feet along the ship, m from amidships, and what each is into its minute's work, s.
const CRANES: [(f64, f64); 4] = [(44.0, 0.0), (22.0, 15.0), (0.0, 30.0), (-22.0, 45.0)];
/// Where the bilge pumps' hoses go out through the hull's side, m aft of amidships and over its middle.
const OUTLETS: [f64; 2] = [30.0, 5.0];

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
    hold: Hold,
    aero: AeroShape,
    wreck: Option<Wreck>,
    /// Its rudders.
    pub rudders: Rudders,
    /// Its deck cranes.
    pub cranes: Vec<Crane>,
    heading: f64,
    /// How far the screws have turned, rad.
    turned: f64,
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
        let desc = BodyDesc::dynamic(Shape::cuboid(SIZE), Material::STEEL, Pose::new(position, rotation))
            .with_mass(mass(&whole));
        let body = world.add_body(&desc)?;
        if let Some(made) = boxed(&whole, centre) {
            world.reshape(body, &made);
        }
        let cranes = CRANES
            .into_iter()
            .filter_map(|(x, into)| Crane::stand(world, body, DVec3::new(x, 0.5 * SIZE.y, 0.0) - centre, into))
            .collect();
        let [_, port, starboard, _] =
            SCREW.2.map(|z| screw_at(z) - centre - DVec3::X * (0.5 * SCREW.0.diameter.value()));
        let hull_shell = shell_cut(SIZE, CUTS, -centre);
        let rho_g = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let hull =
            HullBody::estimated(body, hull_shell, CubicMeters::new(whole.mass / SEA), rho_g).keeled(water().viscosity);
        let (house, house_centre) = HOUSE;
        Ok(Self {
            parts,
            houses,
            centre,
            hull,
            hold: Hold::new(rooms(centre)),
            aero: superstructure(house_centre - centre, house),
            wreck: None,
            rudders: Rudders::new(body, &[port, starboard], STEERING),
            cranes,
            heading,
            turned: 0.0,
            thrust: 0.0,
            groups: groups.len(),
        })
    }

    /// Its body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.hull.body
    }

    /// Its hull in the water.
    #[must_use]
    pub const fn hull(&self) -> &HullBody {
        &self.hull
    }

    /// The water in its compartments, m³.
    #[must_use]
    pub fn flooded(&self) -> f64 {
        self.hold.flooding.water().value()
    }

    /// The rigid groups its parts make now.
    #[must_use]
    pub const fn groups(&self) -> usize {
        self.groups
    }

    /// The power plant a ship like this has, its pumps on this one's compartments. `None` if a set cannot be built.
    #[must_use]
    pub fn plant(&self) -> Option<Plant> {
        let outlets = OUTLETS.map(|x| DVec3::new(-x, 0.4 * SIZE.y, 0.5 * SIZE.z) - self.centre);
        Plant::new(&self.hold.flooding, outlets)
    }

    /// Works its cranes on `plant` and runs that, and its pumps on the ship's compartments, for the coming step of
    /// 1/240 s with the sea at `sea` around it.
    pub fn work(&mut self, world: &mut World, plant: &mut Plant, sea: Meters) {
        let Some(pose) = world.pose(self.body()) else { return };
        let (powered, dt) = (plant.powered(), world.settings().step.value());
        let cranes: f64 = self.cranes.iter_mut().map(|c| c.work(world, powered, dt)).sum();
        plant.run(&mut self.hold.flooding, (pose.position, pose.rotation), sea, cranes);
    }

    /// Opens the holes in the two bow compartments.
    pub fn hole(&mut self) {
        for o in self.hold.flooding.openings_mut() {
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
                    let hull = HullBody::estimated(body, shell(size), CubicMeters::new(g.mass / SEA), rho_g)
                        .dragged(water().viscosity);
                    self.wreck = Some(Wreck { hull, aero: superstructure(DVec3::ZERO, size) });
                }
            } else if let Some(made) = boxed(g, self.centre) {
                let _ = world.reshape(self.body(), &made);
            }
        }
        self.aero = AeroShape::default();
        started.elapsed().as_secs_f64() * 1e3
    }

    /// Its screws turning and its rudders; its bow thrusters are in their tunnels.
    pub fn show(&self, world: &World, out: &mut Seen) {
        let Some(pose) = world.pose(self.body()) else { return };
        let (series, revs, across) = SCREW;
        out.sweeps.extend(across.iter().map(|&z| {
            let shaft = pose.compose(&Pose::at(screw_at(z) - self.centre));
            screw(Screw::Open(series), shaft, self.turned, TAU * revs)
        }));
        out.plates.extend(self.rudders.seen(world));
    }

    /// Puts the water's and the wind's forces on the ship for the coming step: the shell's pressure and drag under `surface`
    /// with the waves' `swell`, the screws and thrusters, the flooded water's weight and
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
        self.turned = (self.turned + TAU * revs * dt.value()).rem_euclid(TAU);
        let water = (density, MetersPerSecondSquared::new(GRAVITY));
        let behind = self.hull.behind(water, MetersPerSecond::new(along), (across.len(), screw.diameter));
        let inflow = behind.inflow(MetersPerSecond::new(along));
        // A screw's wash runs aft from it, faster than the water it works in.
        let wash = across.map(|z| {
            let at = pose.position + pose.rotation * (screw_at(z) - self.centre);
            let thrust = screwed((screw, revs), inflow, surface(at).value() - at.y);
            world.apply_force(self.body(), ahead * thrust * (1.0 - behind.deduction), at);
            self.thrust += thrust;
            let jet = slipstream(Newtons::new(thrust), inflow, screw.diameter, density);
            Jet {
                start: at,
                axis: -ahead,
                radius: jet.radius.value(),
                gain: jet.speed.value() - det::max(inflow.value(), 0.0),
            }
        });
        let course = det::atan2(ahead.z, ahead.x);
        let off = det::atan2(det::sin(course - self.heading), det::cos(course - self.heading));
        self.rudders.steer(world, (off, w.y), surface, (swell.orbit, &wash), dt.value());
        let command = -(HOLD[0] * off - HOLD[1] * w.y);
        let (thruster, top, place) = THRUSTER;
        let side = pose.rotation * DVec3::Z * command.signum();
        let bow = pose.position + pose.rotation * (place - self.centre);
        let depth = surface(bow).value() - bow.y;
        let push = screwed((thruster, command.abs().min(top)), MetersPerSecond::new(0.0), depth);
        let jet = jet_speed(Newtons::new(push), thruster.diameter, density);
        world.apply_force(self.body(), side * push * push_left(MetersPerSecond::new(along), jet, true), bow);
        blow(world, self.body(), &self.aero, wind);
        let body = self.body();
        let _ = self.hold.load(world, body, (density, surface(pose.position)), dt);
        if let Some(wreck) = &mut self.wreck
            && wreck.hull.load_in(world, density, surface, swell)
        {
            blow(world, wreck.hull.body, &wreck.aero, wind);
        }
    }
}

/// The thrust, N, of a screw of `(propeller, rev/s)` its shaft `depth` m deep with the water coming at `inflow`; none when it is out of
/// the water.
fn screwed((propeller, revs): (BSeries, f64), inflow: MetersPerSecond, depth: f64) -> f64 {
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
    propeller.loads(KilogramsPerCubicMeter::new(SEA), turning, inflow, &immersion).thrust.value()
}

/// Where a main screw stands, `z` across the beam, in the box's frame.
fn screw_at(z: f64) -> DVec3 {
    DVec3::new(-0.5 * SIZE.x, -0.5 * SIZE.y - 0.3 * SCREW.0.diameter.value(), z)
}

/// The hull's box weighing what `group`'s parts do about their own centre, in the axes of a body whose origin is at `origin` in the box's
/// frame.
fn boxed(group: &Group, origin: DVec3) -> Option<Assembly> {
    let inertia = group.inertia.map(KilogramMetersSquared::new);
    weighed((SIZE, -origin), Kilograms::new(group.mass), group.centre - origin, inertia)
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

#[cfg(test)]
mod tests;
