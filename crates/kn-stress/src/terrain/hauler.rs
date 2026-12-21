//! Scene T6's dump trucks and the crews they make with T1's excavators (`terrain.md` §7.1).
//!
//! A dump truck is a rig with ideal drives, as plan 1.10 has its machines until 1e: a 12 t body on four rigid test
//! wheels (`kn_couple_terrain::Shoe::wheel`) that sink on Bekker's curve and leave their ruts, held to its lane and
//! its heading by rows, its speed changed at no more than 1 m/s² (a loaded truck's gentle start), and let down onto
//! the ground over its first 2 s, as T2's vehicles are (§137). Its bed carries what it is given as a payload on its
//! body (`kn_couple_terrain::Load`), so the truck is heavier loaded and sinks deeper.
//!
//! A crew is an excavator and its truck. The truck stands across the trench from the spoil line, beside the segment
//! being dug; while it stands there, each pass's load is tipped from 3 m up straight into its bed at Beverloo's rate
//! through the bucket's mouth, as T1 pours on the ground (`Bucket::tip`, `Load::fill`: the soil's fall into the bed
//! is not followed). Once it holds 10 t and no pass is going into it, it backs east to its tip 112–128 m along, past
//! the trench's end, and tips there through its tailgate, taken as a circular opening 1 m across for Beverloo's law
//! as the bucket's mouth is (§137), the soil leaving at the tailgate's velocity as parcels in flight; then it comes
//! back. While it is away, the excavator pours on its spoil line as in T1, so the digging never waits.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, World};
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_tool::circular_discharge;
use kn_terrain_world::{GRAVITY, World as Ground};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared};

use super::Machine;
use super::trench::Excavator;
use crate::Hasher;
use crate::save::part;
use kn_couple_terrain::{Load, Shoe};

/// The truck: a 6 m by 1.2 m by 2.4 m body of 12 t, its bed's floor on top, 4 m by 2.2 m.
const BODY: DVec3 = DVec3::new(6.0, 1.2, 2.4);
const MASS: f64 = 12_000.0;
const BED: [f64; 2] = [4.0, 2.2];
/// Its wheels: 0.55 m radius and 0.4 m wide, on axles 2 m either side of the middle and 1 m either side of the centre
/// line, at the body's bottom.
const WHEEL: [f64; 2] = [0.55, 0.4];
const AXLES: [f64; 2] = [-2.0, 2.0];
const TRACK: f64 = 1.0;
/// What it carries before it goes, kg.
const CAPACITY: f64 = 10_000.0;
/// Its top speed, m/s, how fast its speed may change, m/s², and the time the crane takes to let it down, s.
const TOP: f64 = 5.0;
const ACCEL: f64 = 1.0;
const LOWER: f64 = 2.0;
/// How fast the drive takes up a miss in place and in heading, 1/s.
const GAIN: f64 = 2.0;
/// How near its mark it must stand, m, and how still, m/s, to count as standing there.
const NEAR: f64 = 0.25;
const STILL: f64 = 0.05;
/// Its tips: the first this far along, m, then each a few metres on, over three.
const TIP: f64 = 112.0;
const TIP_STEP: f64 = 8.0;
/// The tailgate as a circular opening for Beverloo's law, m.
const TAILGATE: f64 = 1.0;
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

/// A dump truck, facing west, its tailgate east.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Truck {
    id: u32,
    z: f64,
    body: BodyId,
    wheels: Vec<Shoe>,
    bed: Load,
    /// Velocity rows along x and z, the heading row about y, and the crane.
    drive: [ExternalRowId; 4],
    round: Round,
    /// Its tips so far, its speed of the moment along x, m/s, the time since it set off, s, mass to tip this step
    /// left over from whole ticks, and its commits' count.
    trips: u32,
    speed: f64,
    time: f64,
    spare: f64,
    sub: u32,
    /// Where it stood along x after its last drive, m.
    at: f64,
}

impl Truck {
    /// Where it is going along x.
    fn mark(&self, chute: f64) -> f64 {
        match self.round {
            Round::Loading => chute,
            Round::Hauling | Round::Tipping => TIP + TIP_STEP * f64::from(self.trips % 3),
        }
    }

    /// Sets its rows toward `mark` along x; whether it stands there.
    fn drive(&mut self, world: &mut World, mark: f64) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let Some((v, _)) = world.velocity(self.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        self.at = pose.position.x;
        let ease = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / LOWER).min(1.0));
        let miss = mark - pose.position.x;
        // No faster than it can stop from at its gentle rate, v = sqrt(2 a d) (constant deceleration), so it stops
        // at its mark and does not run past it.
        let stop = libm::sqrt(2.0 * ACCEL * miss.abs());
        let want = (miss * GAIN).clamp(-TOP.min(stop), TOP.min(stop));
        self.speed = want.clamp(self.speed - ACCEL * h, self.speed + ACCEL * h);
        let f = pose.transform_point(DVec3::X) - pose.position;
        let w = wrap(core::f64::consts::PI - libm::atan2(-f.z, f.x)) * GAIN;
        let crane = (MASS + self.bed.soil().mass().value()) * GRAVITY * (1.0 - ease);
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
    fn tip(&mut self, world: &mut World, out: &mut Vec<Commit>) {
        let ticks = self.tip_ticks(world);
        let Some(pose) = world.pose(self.body) else { return };
        let Some((v, w)) = world.velocity(self.body) else { return };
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
pub(super) struct Crew {
    dig: Excavator,
    truck: Truck,
    /// Whether the truck stood at its mark after the last step's drive.
    there: bool,
}

impl Machine for Crew {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let (chute, _) = self.dig.chute();
        let mark = self.truck.mark(chute);
        self.there = self.truck.drive(world, mark);
        self.dig.ready = self.truck.round == Round::Loading && self.there;
        self.dig.prepare(world, ground);
        for wheel in &mut self.truck.wheels {
            let _ = wheel.prepare(world, ground);
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.dig.commits(world, ground, out);
        let mut tipped = self.dig.take_tipped();
        if tipped.total() > 0 && !self.truck.bed.fill(world, &mut tipped) {
            // The bed took nothing (a count would overflow): the soil stays with the excavator's account.
            self.dig.keep_tipped(tipped);
        }
        for wheel in &mut self.truck.wheels {
            out.extend(wheel.commits(world, ground));
        }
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
            self.truck.tip(world, out);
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
        format!(
            "{} | truck {round} {bed:.0} kg at x {:.1} m, {} tipped",
            self.dig.describe(),
            self.truck.at,
            self.truck.trips
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let Self { dig, truck, there } = self;
        part::write(&(dig.save_state()?, truck, there), "an excavator's crew")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (dig, truck, there): (Vec<u8>, _, _) = part::read(bytes, "an excavator's crew")?;
        (self.truck, self.there) = (truck, there);
        self.dig.load_state(&dig)
    }

    fn hash(&self, h: &mut Hasher) {
        self.dig.hash(h);
        h.u64(u64::from(self.truck.trips));
        h.f64(self.truck.speed);
        h.f64(self.truck.time);
        h.f64(self.truck.spare);
    }
}

/// `a` brought into (-π, π].
fn wrap(a: f64) -> f64 {
    let tau = core::f64::consts::TAU;
    let r = libm::remainder(a, tau);
    if r <= -core::f64::consts::PI { r + tau } else { r }
}

/// The crew of `dig` and a truck numbered `id`, standing at the excavator's first chute facing west.
pub(super) fn crew(world: &mut World, dig: Excavator, id: u32) -> Option<Crew> {
    let (x, z) = dig.chute();
    let at = DVec3::new(x, WHEEL[0] + 0.5 * BODY.y, z);
    let material =
        Material { density: KilogramsPerCubicMeter::new(MASS / (BODY.x * BODY.y * BODY.z)), ..Material::STEEL };
    let west = DQuat::from_xyzw(0.0, 1.0, 0.0, 0.0);
    let body =
        world.add_body(&BodyDesc::dynamic(kn_physics::Shape::cuboid(BODY), material, Pose::new(at, west))).ok()?;
    let bed = Load::new(body, DVec3::Y * (0.5 * BODY.y), Meters::new(BED[0]), Meters::new(BED[1]))?;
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
    let truck = Truck {
        id,
        z,
        body,
        wheels,
        bed,
        drive,
        round: Round::Loading,
        trips: 0,
        speed: 0.0,
        time: 0.0,
        spare: 0.0,
        sub: 0,
        at: x,
    };
    Some(Crew { dig, truck, there: false })
}

/// An ideal drive's row on `body` through `at`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}
