//! A single-drum vibratory roller (`terrain.md` §3.7): 12 t, bent in the middle to steer, that goes back and forth over loose soil until it
//! is a road.
//!
//! Its drum rolls in the front frame, shaken by the eccentric in it ([`Vibrator`]), and two tyres on the rear one. A motor in each hub and one
//! in the drum drive it, each on a relief valve, as far as the soil under it holds. Its driver holds it on its lane by the joint between the frames, stops at each end and comes back, and
//! shakes the drum only while it goes, as standing it would dig itself in.
//!
//! The masses, the sizes, 30 Hz and 1.9 mm are a 12 t soil roller's (makers' tables for the class); the relief, the steering's gains and how the
//! mass lies in the frames are **estimates**.

use kn_couple_terrain::Vibrator;
use kn_couple_traction::GroundTyre;
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Material, Pose, RowSide,
    Shape, World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather, cell_middle};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_tool::{Drum, Goes};
use kn_terrain_world::{CELL, CellPos, World as Ground};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, Newtons, RadiansPerSecond, Seconds};

use super::Machine;
use super::dozer::cell;
use super::drawn::{self, Rolls};
use crate::Hasher;
use crate::save::part;
use crate::traction::crawler::{body, box_inertia};

/// The drum: its shaking mass, radius and width, and its eccentric, 1.9 mm of its mass.
const DRUM: Drum =
    Drum { mass: Kilograms::new(4_200.0), radius: Meters::new(0.75), width: Meters::new(2.13), unbalance: 7.9 };
/// The front frame, the rear one with its engine, and a wheel: kg and m.
const FRONT: (f64, DVec3) = (2_600.0, DVec3::new(1.6, 0.5, 2.3));
const REAR: (f64, DVec3) = (4_600.0, DVec3::new(2.6, 1.3, 1.8));
const WHEEL: f64 = 300.0;
const TYRE: &str = "600/65R28 154D";
/// Behind the drum's axle: the joint, the rear frame's middle and the rear axle, m; and the wheels either side of the middle.
const JOINT: f64 = 1.5;
const MIDDLE: f64 = 2.9;
const AXLE: f64 = 3.1;
const GAUGE: f64 = 0.8;
/// Each hub's most torque and the drum's, N·m, the steering's, and the drum's steel's grip on the soil.
const RELIEF: [f64; 2] = [14e3, 22e3];
const STEERS: f64 = 60e3;
const GRIPS: f64 = 0.5;
/// The most the joint bends, rad, how fast, rad/s, and the driver's gains on his heading and on his miss, 1/m.
const BENDS: f64 = 0.6;
const TURNS: f64 = 0.3;
const HOLDS: (f64, f64) = (1.5, 0.4);
/// How fast it takes up speed, m/s², and how fast its eccentric does, 1/s.
const STARTS: f64 = 0.6;
const SPINS: f64 = 1.0;

/// How it is worked.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rolling {
    /// Its speed over the ground, m/s.
    pub speed: f64,
    /// Its eccentric's turns a second; none to roll by weight alone.
    pub shakes: f64,
}

impl Default for Rolling {
    /// 4 km/h at 30 Hz.
    fn default() -> Self {
        Self { speed: 1.1, shakes: 30.0 }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RollerReading {
    /// Its drum's place along its lane, m, how fast it goes, m/s, and how many times it has gone over.
    pub along: (f64, f64),
    /// Its passes begun.
    pub passes: u32,
    /// The load on its drum and the hardest its blows press, N.
    pub drum: (f64, f64),
    /// How the drum goes on the ground.
    pub goes: Goes,
    /// The compaction meter's value, and the drum's swing either way, m.
    pub meter: (f64, f64),
    /// What its eccentric takes, W.
    pub power: f64,
    /// The soil the drum feels, its modulus in Pa.
    pub modulus: f64,
}

/// The roller.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Roller {
    works: Rolling,
    front: BodyId,
    rear: BodyId,
    drum: Vibrator,
    /// The drum's own body.
    steel: BodyId,
    bend: JointId,
    tyres: Vec<GroundTyre>,
    /// The hubs' motors, the drum's, the steering, and the drum's hold on the soil at its lowest point.
    rows: [ExternalRowId; 5],
    lane: (f64, [f64; 2]),
    /// Which way it goes, how fast, m/s, and its eccentric's speed, rad/s.
    way: f64,
    pace: f64,
    spin: f64,
    passes: u32,
    #[serde(skip)]
    reading: RollerReading,
}

/// A round body of `mass` about `z` at `at`, `size` its radius and width.
fn round(world: &mut World, mass: f64, [r, wide]: [f64; 2], at: Pose, id: u32) -> Option<BodyId> {
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * wide), radius: Meters::new(r) };
    let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
    let made = world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, at)).ok()?;
    world.set_group(made, id);
    Some(made)
}

impl Roller {
    /// Numbered `id`, on the lane at `z` between the ends `[from, to]` of its drum's path, its drum at `from` on ground `height` high under the drum
    /// and at nothing under its wheels, about to go to `to`. `None` if a part cannot be built.
    #[must_use]
    pub fn new(world: &mut World, id: u32, works: Rolling, (z, ends): (f64, [f64; 2]), height: f64) -> Option<Self> {
        let [from, _] = ends;
        let size = Generated::from(&Designation::parse(TYRE)?, None)?;
        let r = DRUM.radius.value();
        let across = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let hinge = |a: DVec3, b: DVec3, axis: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, a, b, axis);
        let hub_at = DVec3::new(from - JOINT, r + height, z);
        let (front_at, rear_at) = (DVec3::new(from - 0.5, r + height, z), DVec3::new(from - MIDDLE, 1.2, z));
        let front = body(world, FRONT, box_inertia(FRONT.0, FRONT.1), Pose::at(front_at), id)?;
        let rear = body(world, REAR, box_inertia(REAR.0, REAR.1), Pose::at(rear_at), id)?;
        let bend = world.add_joint(rear, front, &hinge(hub_at - rear_at, hub_at - front_at, DVec3::Y)).ok()?;
        let axle_at = DVec3::new(from, r + height, z);
        let on = Pose::new(axle_at, across);
        let steel = round(world, DRUM.mass.value(), [r, DRUM.width.value()], on, id)?;
        let mut desc = hinge(axle_at - front_at, DVec3::ZERO, DVec3::Z);
        desc.frame_child = across.inverse() * desc.frame_child;
        let axle = world.add_joint(front, steel, &desc).ok()?;
        let load = Newtons::new(9.81 * (DRUM.mass.value() + FRONT.0));
        let drum = Vibrator::new(world, (front, id * 100 + 1), axle_at - front_at, DRUM, load).ok()?;
        let (mut hubs, mut tyres) = (Vec::new(), Vec::new());
        for (n, side) in (2u32..).zip([-GAUGE, GAUGE]) {
            let at = DVec3::new(from - AXLE, size.free.value(), z + side);
            let (free, wide) = (size.free.value(), size.width.value());
            let rim = round(world, WHEEL, [free, wide], Pose::new(at, across), id)?;
            let mut desc = hinge(at - rear_at, DVec3::ZERO, DVec3::Z);
            desc.frame_child = across.inverse() * desc.frame_child;
            let hub = world.add_joint(rear, rim, &desc).ok()?;
            tyres.push(GroundTyre::new(world, (rim, hub, id * 100 + n), DVec3::X, size, size.placard).ok()?);
            hubs.push(hub);
        }
        let hubs: [JointId; 2] = hubs.try_into().ok()?;
        let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let [left, right] = hubs;
        let [turn_l, turn_r, turn_d, steers] =
            [left, right, axle, bend].map(|joint| RowSide::Joint { joint, j: DVec3::X });
        let rows = [turn_l, turn_r, turn_d, steers, holds(steel, on.position, DVec3::X)]
            .map(|side| world.add_external_row(&[side], still).ok());
        let [Some(a), Some(b), Some(roll), Some(steer), Some(hold)] = rows else { return None };
        Some(Self {
            works,
            front,
            rear,
            drum,
            bend,
            tyres,
            rows: [a, b, roll, steer, hold],
            steel,
            lane: (z, ends),
            way: 1.0,
            pace: 0.0,
            spin: 0.0,
            passes: 1,
            reading: RollerReading::default(),
        })
    }

    /// What it shows now.
    #[must_use]
    pub const fn reading(&self) -> RollerReading {
        self.reading
    }

    /// Works it as `works` from now on.
    pub const fn work(&mut self, works: Rolling) {
        self.works = works;
    }

    /// The driver: turns about at the lane's ends, and gives the joint's rate that holds it on its lane.
    fn drives(&mut self, world: &World, dt: f64) -> Option<f64> {
        let place = self.drum.shoe().place(world)?;
        let (z, [low, high]) = self.lane;
        let x = place.position.x;
        let past = if self.way > 0.0 { x > high } else { x < low };
        if past {
            self.way = -self.way;
            self.passes += 1;
        }
        let step = STARTS * dt;
        self.pace += (self.way * self.works.speed - self.pace).clamp(-step, step);
        let shakes = if self.pace.abs() > 0.5 * self.works.speed { self.works.shakes } else { 0.0 };
        let most = core::f64::consts::TAU * self.works.shakes.max(1.0) * SPINS * dt;
        self.spin += (core::f64::consts::TAU * shakes - self.spin).clamp(-most, most);
        // The driver steers the end that leads: the drum forward, the tyres' axle backward. Watched from the drum as the machine
        // backed, the tyres it follows swung wider from pass to pass (decisions §1442).
        let (lead, off) = if self.way > 0.0 {
            (world.pose(self.front)?.rotation * DVec3::X, place.position.z - z)
        } else {
            let rear = world.pose(self.rear)?;
            (rear.rotation * DVec3::X, rear.position.z - z)
        };
        let (heads, holds) = HOLDS;
        let want = self.way * heads * lead.z + holds * off;
        let (angle, _) = turning(world, self.bend);
        Some((3.0 * (want.clamp(-BENDS, BENDS) - angle)).clamp(-TURNS, TURNS))
    }
}

/// The soil's hold on the drum `steel` with its axle at `at`, along `ahead` at its lowest point.
fn holds(steel: BodyId, at: DVec3, ahead: DVec3) -> RowSide {
    RowSide::Body { body: steel, force: ahead, point: at - DVec3::Y * DRUM.radius.value(), moment: DVec3::ZERO }
}

/// A hinge's angle and rate.
fn turning(world: &World, joint: JointId) -> (f64, f64) {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
        _ => (0.0, 0.0),
    }
}

impl Machine for Roller {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let dt = world.settings().step.value();
        let bends = self.drives(world, dt).unwrap_or(0.0);
        let _ = self.drum.prepare(world, ground, RadiansPerSecond::new(self.spin));
        for tyre in &mut self.tyres {
            let _ = tyre.prepare(world, ground);
        }
        let load = self.drum.shoe().force(world).map_or(0.0, |f| f.value().max(0.0));
        let bounded = |cap: f64, rate: f64| ExternalKind::Bounded { cap, slope: 0.0, rate };
        let free = self.tyres.first().map_or(0.7, |t| t.tyre().size().free.value());
        let kinds = [
            bounded(RELIEF[0], -self.pace / free),
            bounded(RELIEF[0], -self.pace / free),
            bounded(RELIEF[1], -self.pace / DRUM.radius.value()),
            bounded(STEERS, bends),
            bounded(GRIPS * load, 0.0),
        ];
        if let (Some(at), Some(front)) = (world.pose(self.steel), world.pose(self.front)) {
            let side = holds(self.steel, at.position, (front.rotation * DVec3::X).with_y(0.0).normalize_or(DVec3::X));
            world.set_external_row_sides(self.rows[4], &[side]);
        }
        for (row, kind) in self.rows.into_iter().zip(kinds) {
            world.set_external_row(row, kind);
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.drum.commits(world, ground));
        for tyre in &mut self.tyres {
            tyre.finish(world);
            out.extend(tyre.commits(world, ground));
        }
        let shaking = self.drum.shaking();
        let load = self.drum.shoe().force(world).map_or(0.0, |f| f.value());
        self.reading = RollerReading {
            along: (self.drum.shoe().place(world).map_or(0.0, |p| p.position.x), self.drum.shoe().pace(world).value()),
            passes: self.passes,
            drum: (load, shaking.blow().map_or(load, |f| f.value())),
            goes: shaking.goes(),
            meter: (shaking.meter(), shaking.swings().value()),
            power: shaking.power().value(),
            modulus: self.drum.bed(world, ground).map_or(0.0, |b| b.modulus.value()),
        };
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        let (Some(front), Some(rear)) = (world.pose(self.front), world.pose(self.rear)) else { return };
        let near = DVec3::X * (0.5 - JOINT);
        let free = self.tyres.first().map_or(0.7, |t| t.tyre().size().free.value());
        let rolls = Rolls {
            drum: DVec3::X * 0.5,
            joint: [near, rear.inverse().transform_point(front.transform_point(near))],
            axle: DVec3::new(MIDDLE - AXLE, free - 1.2, 0.0),
            size: [DRUM.radius.value(), DRUM.width.value()],
        };
        drawn::roller([&front, &rear], &rolls, out);
        out.clad.extend([self.front, self.rear]);
    }

    fn describe(&self) -> String {
        let r = &self.reading;
        let goes = match r.goes {
            Goes::Still => "not shaking",
            Goes::Pressing => "on the soil",
            Goes::Lifting => "lifting off each turn",
            Goes::Jumping => "DOUBLE JUMPING, the soil is as packed as it gets",
        };
        format!(
            "roller: pass {}, {:.0} kN on its drum, blows of {:.0} kN, {goes}; meter {:.0}, {:.0} MPa under it",
            r.passes,
            1e-3 * r.drum.0,
            1e-3 * r.drum.1,
            r.meter.0,
            1e-6 * r.modulus
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a roller")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a roller")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.pace);
        h.f64(self.spin);
        h.f64(self.drum.shaking().angle().value());
    }
}

/// A lift to roll: loam laid loose from `from` to `to` m along and `wide` m about `middle`, `thick` m thick, run out to nothing over the
/// first `ramp` m as a truck climbs on and off it. What was laid.
pub(super) fn lift(
    terrain: &mut Terrain,
    ([from, to], ramp): ([f64; 2], f64),
    (middle, wide): (f64, f64),
    thick: f64,
) -> Ledger {
    let c = CELL.value();
    let whole = c * c * thick * SoilKind::Loam.params().loose_density.value();
    let (mut laid, mut placed) = (Vec::new(), Ledger::default());
    for x in cell(from)..cell(to) {
        let along = (cell_middle(CellPos::new(x, 0)).x - from) / ramp.max(c);
        let Some(ticks) =
            ticks_in(Kilograms::new(whole * along.clamp(0.0, 1.0))).and_then(|(t, _)| u32::try_from(t).ok())
        else {
            continue;
        };
        for z in cell(middle - 0.5 * wide)..cell(middle + 0.5 * wide) {
            if placed.add(SoilKind::Loam, u64::from(ticks)) {
                let sub = u32::try_from(laid.len()).unwrap_or(u32::MAX);
                let edit = Edit::Deposit { cell: CellPos::new(x, z), kind: SoilKind::Loam, ticks };
                laid.push(Commit { body: 0, sub, edit });
            }
        }
    }
    let _ = terrain.step(laid, &Weather::default(), Seconds::new(1.0 / 240.0));
    placed
}

/// The mean density of the fill at `at` (x and z), kg/m³, and how thick it stands, m.
#[must_use]
pub fn packed(ground: &Ground, at: [f64; 2]) -> Option<(f64, f64)> {
    let cell = CellPos::under(Meters::new(at[0]), Meters::new(at[1]));
    let layers = ground.fill(cell);
    let (ticks, units) = layers.iter().fold((0.0, 0.0), |(t, u), l| (t + f64::from(l.ticks), u + f64::from(l.units)));
    (units > 0.0).then(|| (ticks / units, units * kn_terrain_world::UNIT.value()))
}

#[cfg(test)]
mod tests;
