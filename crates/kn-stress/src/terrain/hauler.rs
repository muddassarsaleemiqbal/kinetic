//! Scene T6's dump trucks and the crews they make with T1's excavators (`terrain.md` §7.1).
//!
//! What carries a dump truck's bed is its own ([`Haul`]): a machine on tyres with its engine (`machines/dumper.rs`,
//! T6-engines), or the ideal rig of plan 1.10's T6, whose machines had no engines yet: a 12 t body on four rigid test
//! wheels (`kn_couple_terrain::Shoe::wheel`) that sink on Bekker's curve and leave their ruts, held to its lane and
//! its heading by rows, its speed changed at no more than 1 m/s² (a loaded truck's gentle start), and let down onto
//! the ground over its first 2 s, as T2's vehicles are (§137). Its bed carries what it is given as a payload on its
//! body (`kn_couple_terrain::Load`), so the truck is heavier loaded and sinks deeper.
//!
//! A crew is an excavator and its truck. The truck stands across the trench from the spoil line, beside the segment
//! being dug; while it stands there, each pass's load is tipped from 3 m up straight into its bed at Beverloo's rate
//! through the bucket's mouth, as T1 pours on the ground (`Bucket::tip`, `Load::fill`: the soil's fall into the bed
//! is not followed). Once it holds 10 t and no pass is going into it, it backs east to its tip 112–152 m along, past
//! the trench's end, each nearer than the last, and tips there through its tailgate, taken as a circular opening 1 m across for Beverloo's law
//! as the bucket's mouth is (§137), the soil leaving at the tailgate's velocity as parcels in flight; then it comes
//! back. While it is away, the excavator pours on its spoil line as in T1, so the digging never waits.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_tool::circular_discharge;
use kn_terrain_world::{GRAVITY, Strata, World as Ground};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared};

use super::trench::Excavator;
use super::{Machine, drawn};
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;
use kn_couple_terrain::{Load, Shoe};

/// The truck: a 6 m by 1.2 m by 2.4 m body of 12 t, its bed's floor on top, 4 m by 2.2 m.
pub(crate) const BODY: DVec3 = DVec3::new(6.0, 1.2, 2.4);
pub(crate) const MASS: f64 = 12_000.0;
const BED: [f64; 2] = [4.0, 2.2];
/// Its wheels: 0.55 m radius and 0.4 m wide, on axles 2 m either side of the middle and 1 m either side of the centre
/// line, at the body's bottom.
const WHEEL: [f64; 2] = [0.55, 0.4];
const AXLES: [f64; 2] = [-2.0, 2.0];
const TRACK: f64 = 1.0;
/// What it carries before it goes, kg.
const CAPACITY: f64 = 10_000.0;
/// Its top speed, m/s, how fast its speed may change, m/s², and the time the crane takes to let it down, s.
pub(crate) const TOP: f64 = 5.0;
pub(crate) const ACCEL: f64 = 1.0;
pub(crate) const LOWER: f64 = 2.0;
/// How fast the drive takes up a miss in place and in heading, 1/s.
pub(crate) const GAIN: f64 = 2.0;
/// How near its mark it must stand, m, and how still, m/s, to count as standing there.
pub(crate) const NEAR: f64 = 0.25;
pub(crate) const STILL: f64 = 0.05;
/// Its tips: the farthest this far along, m, then each a few metres nearer, over six, so that it never has to back over a
/// heap it tipped before.
pub(crate) const TIP: f64 = 152.0;
const TIP_STEP: f64 = 8.0;
const TIPS: u32 = 6;
/// The tailgate as a circular opening for Beverloo's law, m.
const TAILGATE: f64 = 1.0;
/// The pressure the haul road was rolled at, Pa: under a heavy smooth-drum roller, 600 to 800 kPa on gravel (R. D. Holtz,
/// W. D. Kovacs and T. C. Sheahan, *An Introduction to Geotechnical Engineering*, 2nd ed., 2011, §5.5).
pub(crate) const ROLLED: f64 = 700e3;
/// 40 µm units in a metre.
const PER_METER: i32 = 25_000;
/// The rows' caps: far above any drive, so the drives are ideal.
const DRIVE: f64 = 1e8;

/// Where a truck is in its round.
#[derive(Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Round {
    /// Going to, or standing at, its excavator's chute.
    Loading,
    /// Backing to its tip.
    Hauling,
    /// Standing at its tip and tipping.
    Tipping,
}

/// What carries a dump truck's bed along its lane, facing west: its body, and how it goes to a mark.
pub(crate) trait Haul: Send + Sync {
    /// The body its bed stands on.
    fn body(&self) -> BodyId;
    /// Before the world's step: sets it going to `mark` along x with `load` kg on its bed; whether it stands there.
    fn drive(&mut self, world: &mut World, mark: f64, load: f64) -> bool;
    /// Phase 1: its wheels' rows from the ground.
    fn prepare(&mut self, world: &mut World, ground: &Ground);
    /// Phase 3: its wheels' ruts as the terrain's commits.
    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>);
    /// Its state, as bytes.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save_state(&self) -> Result<Vec<u8>, String>;
    /// Reads [`Self::save_state`]'s bytes back.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a state.
    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String>;
    /// Adds its wheels that are no bodies to `out`, for a drawing.
    fn show(&self, _world: &World, _out: &mut Moving) {}
    /// Its state in the site's hash.
    fn hash(&self, h: &mut Hasher);
    /// What it is doing beside its round, for a reader.
    fn describe(&self) -> String {
        String::new()
    }
}

/// A dump truck, facing west, its tailgate east.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Truck {
    id: u32,
    bed: Load,
    round: Round,
    /// Its tips so far, mass to tip this step left over from whole ticks, and its commits' count.
    trips: u32,
    spare: f64,
    sub: u32,
    /// Where it stood along x after its last drive, m.
    at: f64,
    /// How far its bed is seen up, rad.
    up: f64,
}

/// A truck's rig of ideal drives on four rigid test wheels.
#[derive(serde::Serialize, serde::Deserialize)]
struct Ideal {
    z: f64,
    body: BodyId,
    wheels: Vec<Shoe>,
    /// Velocity rows along x and z, the heading row about y, and the crane.
    drive: [ExternalRowId; 4],
    /// Its speed of the moment along x, m/s, and the time since it set off, s.
    speed: f64,
    time: f64,
}

/// The speed to go at for a mark `miss` m on, m/s: no faster than it can stop from at its gentle rate, `v = √(2 a d)`
/// (constant deceleration), so it stops at its mark and does not run past it.
pub(crate) fn toward(miss: f64) -> f64 {
    let stop = libm::sqrt(2.0 * ACCEL * miss.abs());
    (miss * GAIN).clamp(-TOP.min(stop), TOP.min(stop))
}

impl Haul for Ideal {
    fn body(&self) -> BodyId {
        self.body
    }

    /// Sets its rows toward `mark` along x; whether it stands there.
    fn drive(&mut self, world: &mut World, mark: f64, load: f64) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let Some((v, _)) = world.velocity(self.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        let ease = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / LOWER).min(1.0));
        let miss = mark - pose.position.x;
        self.speed = toward(miss).clamp(self.speed - ACCEL * h, self.speed + ACCEL * h);
        let f = pose.transform_point(DVec3::X) - pose.position;
        let w = wrap(core::f64::consts::PI - libm::atan2(-f.z, f.x)) * GAIN;
        let crane = (MASS + load) * GRAVITY * (1.0 - ease);
        let rows = [
            (DVec3::X, DVec3::ZERO, self.speed, DRIVE),
            (DVec3::Z, DVec3::ZERO, (self.z - pose.position.z) * GAIN, DRIVE),
            (DVec3::ZERO, DVec3::Y, w, DRIVE),
            (DVec3::Y, DVec3::ZERO, 0.0, crane),
        ];
        for (row, (force, moment, rate, cap)) in self.drive.iter().zip(rows) {
            let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
            let _ = world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap, slope: 0.0, rate });
        }
        miss.abs() < NEAR && v.x.abs() < STILL && ease >= 1.0
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        for wheel in &mut self.wheels {
            let _ = wheel.prepare(world, ground);
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        for wheel in &mut self.wheels {
            out.extend(wheel.commits(world, ground));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a truck's rig")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a truck's rig")?;
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.roll(world, &self.wheels);
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.speed);
        h.f64(self.time);
    }
}

impl Truck {
    /// Where it is going along x.
    fn mark(&self, chute: f64) -> f64 {
        match self.round {
            Round::Loading => chute,
            Round::Hauling | Round::Tipping => TIP - TIP_STEP * f64::from(self.trips % TIPS),
        }
    }

    /// The ticks to tip this step: Beverloo's flow through the tailgate, of the kind the bed holds most of.
    fn tip_ticks(&mut self, world: &World) -> u64 {
        let load = self.bed.soil();
        let Some(kind) = SoilKind::ALL.into_iter().max_by_key(|&k| load.ticks(k)) else { return 0 };
        let p = kind.params();
        let g = MetersPerSecondSquared::new(world.settings().gravity.length());
        let flow = circular_discharge(p.loose_density, g, Meters::new(TAILGATE), p.grain).value();
        let mass = flow * world.settings().step.value() + self.spare;
        let Some((ticks, rest)) = ticks_in(Kilograms::new(mass)) else { return 0 };
        self.spare = rest.value();
        ticks
    }

    /// Tips this step's share through the tailgate as parcels in flight, one commit a kind.
    fn tip(&mut self, world: &mut World, body: BodyId, out: &mut Vec<Commit>) {
        let ticks = self.tip_ticks(world);
        let Some(pose) = world.pose(body) else { return };
        let Some((v, w)) = world.velocity(body) else { return };
        let gate = pose.transform_point(DVec3::new(-0.5 * BODY.x - 0.2, 0.5 * BODY.y, 0.0));
        let speed = v + w.cross(gate - pose.position);
        let soil = self.bed.pour(world, ticks);
        for kind in SoilKind::ALL {
            let mut left = soil.ticks(kind);
            while left > 0 {
                let n = u32::try_from(left).unwrap_or(u32::MAX);
                left -= u64::from(n);
                self.sub = self.sub.wrapping_add(1);
                let m = |x: f64| Meters::new(x);
                let s = |x: f64| MetersPerSecond::new(x);
                out.push(Commit {
                    body: self.id * 100,
                    sub: self.sub,
                    edit: Edit::Launch {
                        kind,
                        ticks: n,
                        position: [m(gate.x), m(gate.y), m(gate.z)],
                        velocity: [s(speed.x), s(speed.y), s(speed.z)],
                    },
                });
            }
        }
    }
}

/// An excavator and its dump truck.
pub(crate) struct Crew {
    dig: Excavator,
    /// What carries the truck's bed.
    rig: Box<dyn Haul>,
    truck: Truck,
    /// Whether the truck stood at its mark after the last step's drive.
    there: bool,
}

impl Machine for Crew {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let (chute, _) = self.dig.chute();
        let mark = self.truck.mark(chute);
        if let Some(pose) = world.pose(self.rig.body()) {
            self.truck.at = pose.position.x;
        }
        self.truck.up = drawn::tipped(self.truck.up, self.truck.round == Round::Tipping, world.settings().step.value());
        self.there = self.rig.drive(world, mark, self.truck.bed.soil().mass().value());
        self.dig.ready = self.truck.round == Round::Loading && self.there;
        self.dig.prepare(world, ground);
        self.rig.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.dig.commits(world, ground, out);
        let mut tipped = self.dig.take_tipped();
        if tipped.total() > 0 && !self.truck.bed.fill(world, &mut tipped) {
            // The bed took nothing (a count would overflow): the soil stays with the excavator's account.
            self.dig.keep_tipped(tipped);
        }
        self.rig.commits(world, ground, out);
        let full = self.truck.bed.soil().mass().value() >= CAPACITY;
        self.truck.round = match self.truck.round {
            Round::Loading if full && !self.dig.loading() => Round::Hauling,
            Round::Hauling if self.there => Round::Tipping,
            Round::Tipping if self.truck.bed.soil().total() == 0 => {
                self.truck.trips += 1;
                self.truck.spare = 0.0;
                Round::Loading
            }
            r => r,
        };
        if self.truck.round == Round::Tipping {
            self.truck.tip(world, self.rig.body(), out);
        }
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.dig.fill(world, id, soil)
    }

    fn carried(&self) -> Ledger {
        let mut soil = self.dig.carried();
        let _ = soil.absorb(&mut self.truck.bed.soil().clone());
        soil
    }

    fn describe(&self) -> String {
        let round = match self.truck.round {
            Round::Loading => "loading",
            Round::Hauling => "hauling",
            Round::Tipping => "tipping",
        };
        let bed = self.truck.bed.soil().mass().value();
        let rig = self.rig.describe();
        let and = if rig.is_empty() { "" } else { ", " };
        format!(
            "{}; truck {round}, {bed:.0} kg in it, {} loads tipped{and}{rig}",
            self.dig.describe(),
            self.truck.trips,
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let Self { dig, rig, truck, there } = self;
        part::write(&(dig.save_state()?, rig.save_state()?, truck, there), "an excavator's crew")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (dig, rig, truck, there): (Vec<u8>, Vec<u8>, Truck, _) = part::read(bytes, "an excavator's crew")?;
        self.rig.load_state(&rig)?;
        (self.truck, self.there) = (truck, there);
        self.dig.load_state(&dig)
    }

    fn show(&self, world: &World, out: &mut Moving) {
        self.dig.show(world, out);
        self.rig.show(world, out);
        let body = self.rig.body();
        if let Some(on) = world.pose(body) {
            let soil = self.truck.bed.soil();
            let kind = SoilKind::ALL.into_iter().max_by_key(|&k| soil.ticks(k)).unwrap_or(SoilKind::Loam);
            let deep = soil.mass().value() / (kind.params().loose_density.value() * BED[0] * BED[1]);
            drawn::truck(&on, (kind, deep), self.truck.up, out);
            out.clad.push(body);
        }
    }

    fn hash(&self, h: &mut Hasher) {
        self.dig.hash(h);
        h.u64(u64::from(self.truck.trips));
        self.rig.hash(h);
        h.f64(self.truck.spare);
    }
}

/// `a` brought into (-π, π].
fn wrap(a: f64) -> f64 {
    let tau = core::f64::consts::TAU;
    let r = libm::remainder(a, tau);
    if r <= -core::f64::consts::PI { r + tau } else { r }
}

/// The crew of `dig` and a truck numbered `id` on an ideal rig, standing at the excavator's first chute facing west.
pub(super) fn crew(world: &mut World, dig: Excavator, id: u32) -> Option<Crew> {
    let rig = ideal(world, dig.chute(), id)?;
    crew_on(dig, Box::new(rig), id)
}

/// The crew of `dig` and a truck numbered `id` on `rig`, which stands at the excavator's first chute facing west.
pub(crate) fn crew_on(dig: Excavator, rig: Box<dyn Haul>, id: u32) -> Option<Crew> {
    let bed = Load::new(rig.body(), DVec3::Y * (0.5 * BODY.y), Meters::new(BED[0]), Meters::new(BED[1]))?;
    let (at, _) = dig.chute();
    let truck = Truck { id, bed, round: Round::Loading, trips: 0, spare: 0.0, sub: 0, at, up: 0.0 };
    Some(Crew { dig, rig, truck, there: false })
}

/// A truck's ideal rig numbered `id`, standing at (`x`, `z`) facing west.
fn ideal(world: &mut World, (x, z): (f64, f64), id: u32) -> Option<Ideal> {
    let at = DVec3::new(x, WHEEL[0] + 0.5 * BODY.y, z);
    let material =
        Material { density: KilogramsPerCubicMeter::new(MASS / (BODY.x * BODY.y * BODY.z)), ..Material::STEEL };
    let west = DQuat::from_xyzw(0.0, 1.0, 0.0, 0.0);
    let body =
        world.add_body(&BodyDesc::dynamic(kn_physics::Shape::cuboid(BODY), material, Pose::new(at, west))).ok()?;
    let mut wheels = Vec::new();
    for (n, (ax, side)) in (1u32..).zip(AXLES.iter().flat_map(|&ax| [(ax, -TRACK), (ax, TRACK)])) {
        let local = DVec3::new(ax, -0.5 * BODY.y, side);
        wheels.push(Shoe::wheel(world, (body, id * 100 + n), local, WHEEL.map(Meters::new)).ok()?);
    }
    let drive = [
        row(world, body, at, DVec3::X, DVec3::ZERO)?,
        row(world, body, at, DVec3::Z, DVec3::ZERO)?,
        row(world, body, at, DVec3::ZERO, DVec3::Y)?,
        row(world, body, at, DVec3::Y, DVec3::ZERO)?,
    ];
    Some(Ideal { z, body, wheels, drive, speed: 0.0, time: 0.0 })
}

/// The haul road the trucks on tyres run on, as sites lay one: 0.5 m of gravel in place of T1's loam, over its clay and
/// its sand, rolled ([`ROLLED`]). On the bare loam a loaded truck's tyres, 5.5 t on each, sank 23 cm, on loose gravel 14,
/// and it could not pull away.
pub(crate) fn road() -> Strata {
    let m = |halves: i64| halves * i64::from(PER_METER) / 2;
    Strata::new(&[(SoilKind::Gravel, m(1)), (SoilKind::Clay, m(2)), (SoilKind::Sand, m(2))])
}

/// An ideal drive's row on `body` through `at`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}
