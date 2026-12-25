//! Scene T1 (`terrain.md` §7.1; plan 17.7): an excavator digging a 100 m trench, 2 m wide, to bedrock 2.5 m down
//! through loam, clay and sand, and pouring a spoil heap along it; `k` excavators in `k` trenches 12 m apart at
//! scale `k`.
//!
//! The excavator is a rig with ideal drives, as plan 1.10 has it until the machines of 1e: its bucket follows its
//! dig cycle through rows that hold the bucket's velocity and keep it square, as a hydraulic arm under a stiff
//! controller would, and its carrier rests on the ground's columns (`kn_couple_terrain::Rest`) and is driven along
//! the trench to stay ahead of the face. The bucket's lip cuts through its row at Reece's draft, its swept cells go
//! to the terrain as sorted cuts, the soil rides in the bucket as a payload and is poured beside the trench at
//! Beverloo's rate through the bucket's mouth (`kn_couple_terrain::Bucket`).
//!
//! The trench is dug in 2.5 m segments; in each, the 1 m bucket makes 0.3 m passes, each lane in turn, from the
//! trench already open behind it, so the lip enters the bank only as it advances; a bucket that is heaped full comes up, tips, and
//! goes back for the rest of its pass. The first segment starts from a
//! pit dug out at the start, its soil dropped on the spoil line.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, MassProperties, Material, Notes, Pose, RowSide, Settings, Shape,
    World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_tool::circular_discharge;
use kn_terrain_world::{CellPos, Design, MacroMap, Strata, World as Ground};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, MetersPerSecondSquared, Radians, SquareMeters};

pub(crate) mod drawn;

use super::halved::{self, Halved};
use super::{Machine, Site};
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;

pub(crate) use drawn::{house, over};
use kn_couple_terrain::{Bucket, Rest};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The trench's segments, each this long: 40 make 100 m.
const SEGMENT: f64 = 2.5;
const SEGMENTS: u32 = 40;
/// Each pass's depth, and the passes to bedrock in each lane (the last stops at it).
const LEVEL: f64 = 0.3;
const LEVELS: u32 = 9;
/// Bedrock, which it is dug to, m.
const FLOOR: f64 = -2.5;
/// Lanes across the 2 m trench, one bucket wide each.
const LANES: u32 = 2;
/// The bucket's speed in the air and through the bank, m/s.
const AIR: f64 = 2.0;
const DRAG: f64 = 1.0;
/// The height the bucket swings at, m.
const SWING: f64 = 1.5;
/// The spoil line's distance from the trench's middle, m.
const SPOIL: f64 = 3.5;
/// The height the bucket tips into a truck from, m: its bottom clear of a loaded truck's sides (scene T6).
const HIGH: f64 = 3.0;
/// Trenches apart at scale `k`, m.
const SPACING: f64 = 12.0;
/// Where the carrier stands ahead of the face, m along the trench.
const AHEAD: f64 = 4.0;
/// Where it stands at the start: ahead of the first segment's face.
pub(crate) const STAND: f64 = SEGMENT + AHEAD;
/// The bucket's mouth as a circular opening for Beverloo's law: 0.8 m across (`docs/decisions.md` §137).
const MOUTH: f64 = 0.8;
/// The leg a pass pours on, once its bucket is over where it tips (leg 4 brings it there).
pub(crate) const POURING: u32 = 5;
/// The rows' caps: far above any draft or load, so the drives are ideal.
const DRIVE: f64 = 1e8;

/// The bucket: a 1 m by 0.6 m by 1 m steel box; its lip along the front face's bottom edge.
pub(crate) const BUCKET: DVec3 = DVec3::new(1.0, 0.6, 1.0);
/// The bucket's steel that its soil touches, m²: its floor, its back and its two sides.
const INSIDE: f64 = 1.0 + 0.6 + 2.0 * 0.6;
/// Soil no more than sticks to that steel, kg: not worth a trip to the spoil line.
const COAT: f64 = 50.0;
/// Its lip's thickness, a 20 t excavator's plate (an estimate from cutting edges sold for the class).
const THICK: Meters = Meters::new(0.03);
/// How far back of where it came out full it goes in again, m.
const BACK_UP: f64 = 0.5;
pub(crate) const LIP: DVec3 = DVec3::new(0.5, -0.3, 0.0);

/// One excavator.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Excavator {
    /// Its trench's middle line, z.
    line: f64,
    bucket: Bucket,
    body: BodyId,
    /// The bucket's drive rows: x, y, z, then turning about x, y, z; none under a carrier that moves it itself.
    drive: Option<[ExternalRowId; 6]>,
    /// What carries it.
    #[serde(skip, default = "nothing")]
    carrier: Box<dyn Carrier>,
    /// The pass under way, and its leg.
    pass: u32,
    leg: u32,
    /// Where along the trench this go at the pass starts, m, where the last came out of it full; and whether this one has too.
    from: Option<f64>,
    full: bool,
    /// Mass to pour this step left over from whole ticks.
    spare: f64,
    /// Whether a truck stands under its chute (set by its crew each step), whether this pass's load goes into it,
    /// and what it tipped in this step, for the crew to hand on.
    pub(super) ready: bool,
    into: bool,
    tipped: Ledger,
    /// Whether a person has its levers, and whether what they left in its bucket is still to be tipped before it takes
    /// up its pass again.
    taken: bool,
    theirs: bool,
}

impl Excavator {
    /// The lip's target for the current leg and the speed to reach it; `None` once the trench is done.
    fn target(&self) -> Option<(DVec3, f64)> {
        if self.pass >= SEGMENTS * LEVELS * LANES {
            return None;
        }
        let s = f64::from(self.pass / (LEVELS * LANES));
        let level = f64::from(self.pass % (LEVELS * LANES) / LANES);
        let lane = f64::from(self.pass % LANES);
        let end = SEGMENT * (s + 1.0);
        let start = self.from.map_or(SEGMENT * s - 0.5, |x| x - BACK_UP);
        let out = self.from.filter(|_| self.full).unwrap_or(end);
        let z = self.line - 0.5 + lane;
        let floor = -LEVEL * (level + 1.0);
        Some(match self.leg {
            0 => (DVec3::new(start, SWING, z), AIR),
            1 => (DVec3::new(start, floor, z), AIR),
            2 => (DVec3::new(end, floor, z), DRAG),
            3 => (DVec3::new(out, SWING, z), AIR),
            _ if self.into => {
                let (x, z) = self.chute();
                (DVec3::new(x, HIGH, z), AIR)
            }
            _ => (DVec3::new(SEGMENT * (s + 0.5) + self.carrier.places()[0], SWING, self.line + SPOIL), AIR),
        })
    }

    /// Where a truck stands to be loaded, (x, z): under the chute, across the trench from the spoil line, beside the
    /// segment being dug.
    pub(crate) fn chute(&self) -> (f64, f64) {
        let s = f64::from(self.pass.min(SEGMENTS * LEVELS * LANES - 1) / (LEVELS * LANES));
        let [nearer, clear] = self.carrier.places();
        (SEGMENT * (s + 0.5) + nearer, self.line - SPOIL - clear)
    }

    /// Whether this pass's load is going into the truck: the truck must not leave yet.
    pub(super) const fn loading(&self) -> bool {
        self.into
    }

    /// Takes what it tipped into the truck this step.
    pub(super) fn take_tipped(&mut self) -> Ledger {
        core::mem::take(&mut self.tipped)
    }

    /// Gives back soil it tipped that the truck could not take, to keep in its own account.
    pub(super) fn keep_tipped(&mut self, mut soil: Ledger) {
        let _ = self.tipped.absorb(&mut soil);
    }

    /// The face's x: where the passes under way end.
    fn face(&self) -> f64 {
        SEGMENT * f64::from(self.pass.min(SEGMENTS * LEVELS * LANES - 1) / (LEVELS * LANES) + 1)
    }

    /// Sets the bucket's drive rows to move its lip toward `target` at up to `speed`, square.
    fn drive(&mut self, world: &mut World, target: DVec3, speed: f64) -> bool {
        let (Some(pose), Some(drive)) = (world.pose(self.body), self.drive) else { return false };
        let lip = pose.transform_point(LIP);
        let h = world.settings().step.value();
        let to = target - lip;
        let v = self.carrier.arm(to, speed, h);
        // A holder's own motion at the bucket, which the rows' relative rates leave out: the bucket is held to its
        // way and square in the world, as its operator steers it, whatever the machine under it does.
        let (held, spin) = self
            .carrier
            .holds()
            .and_then(|c| Some((world.pose(c)?, world.velocity(c)?)))
            .map_or((DVec3::ZERO, DVec3::ZERO), |(c, (lin, ang))| (lin + ang.cross(pose.position - c.position), ang));
        let axes = [DVec3::X, DVec3::Y, DVec3::Z];
        let mut ok = true;
        for (i, (row, axis)) in drive.iter().zip(axes.iter().chain(&axes)).enumerate() {
            let (force, moment, rate) = if i < 3 {
                (*axis, DVec3::ZERO, (v - held).dot(*axis))
            } else {
                (DVec3::ZERO, *axis, -spin.dot(*axis))
            };
            let side = RowSide::Body { body: self.body, force, point: pose.position, moment };
            let sides = self.carrier.holds().map(|c| side_on(c, side));
            let sides: &[RowSide] = match &sides {
                Some(both) => both,
                None => core::slice::from_ref(&side),
            };
            ok &= world.set_external_row_sides(*row, sides)
                && world.set_external_row(*row, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate });
        }
        ok
    }

    /// A person has its levers, or has just let go of them. While they have, it leaves the cycle where it stood. Once it is
    /// given back it tips what they left in its bucket and digs the pass it was on from its start.
    fn heed(&mut self, held: bool) {
        if held {
            if !self.taken {
                self.bucket.open(SquareMeters::new(INSIDE));
            }
            (self.taken, self.into) = (true, false);
        } else if self.taken {
            self.taken = false;
            self.theirs = self.bucket.load().soil().mass().value() > COAT;
            self.leg = if self.theirs { 3 } else { 0 };
        }
    }

    /// The ticks to pour this step: Beverloo's flow through the mouth, of the kind the load holds most of.
    fn pour_ticks(&mut self, world: &World) -> u64 {
        let load = self.bucket.load().soil();
        let Some(kind) = SoilKind::ALL.into_iter().max_by_key(|&k| load.ticks(k)) else { return 0 };
        let p = kind.params();
        let g = MetersPerSecondSquared::new(world.settings().gravity.length());
        let flow = circular_discharge(p.loose_density, g, Meters::new(MOUTH), p.grain).value();
        let mass = flow * world.settings().step.value() + self.spare;
        let Some((ticks, rest)) = ticks_in(Kilograms::new(mass)) else { return 0 };
        self.spare = rest.value();
        ticks
    }
}

impl Halved for Excavator {
    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        self.carrier.foresee(world, ground);
        Notes::default()
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        self.heed(self.carrier.by_hand());
        if self.taken {
            self.carrier.prepare(world, ground, self.face() + AHEAD);
            let _ = self.bucket.prepare(world, ground);
            return;
        }
        let lip = world.pose(self.body).map(|p| p.transform_point(LIP));
        if let (Some((target, speed)), Some(lip)) = (self.target(), lip) {
            let pouring = self.leg >= POURING;
            if self.leg == 2 && self.bucket.full().is_some_and(|f| f >= 1.0) {
                // Full before the end: up with it, and back for the rest.
                (self.leg, self.from, self.full) = (3, Some(lip.x), true);
            } else if !pouring && (target - lip).length() < self.carrier.reach() {
                self.leg += 1;
                if self.leg == 4 {
                    self.into = self.ready;
                }
            }
            let (target, speed) = self.target().unwrap_or((target, speed));
            if !self.carrier.work(target, speed, self.leg) {
                let _ = self.drive(world, target, speed);
            }
        } else if let Some(lip) = lip
            && !self.carrier.work(lip, 0.0, POURING - 1)
        {
            let _ = self.drive(world, lip, 0.0);
        }
        self.carrier.prepare(world, ground, self.face() + AHEAD);
        let _ = self.bucket.prepare(world, ground);
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.carrier.tell(world, ground)
    }

    fn rest(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.bucket.commits(world, ground));
        self.carrier.rest(world);
        if self.taken {
            out.extend(self.bucket.discharge(world));
            return;
        }
        let reached = self
            .target()
            .zip(world.pose(self.body))
            .is_some_and(|((t, _), p)| (t - p.transform_point(LIP)).length() < self.carrier.reach());
        if self.leg >= POURING - 1 && (self.leg >= POURING || reached) {
            self.leg = POURING;
            let ticks = if self.carrier.open(world) { self.pour_ticks(world) } else { 0 };
            if self.into {
                let mut soil = self.bucket.tip(world, ticks);
                let _ = self.tipped.absorb(&mut soil);
            } else {
                out.extend(self.bucket.pour(world, ticks));
            }
            if self.bucket.load().soil().total() == 0 {
                if !(self.theirs || self.full) {
                    (self.pass, self.from) = (self.pass + 1, None);
                }
                self.full = false;
                self.theirs = false;
                self.leg = 0;
                self.spare = 0.0;
                self.into = false;
            }
        }
    }
}

impl Machine for Excavator {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        halved::commits(self, world, ground, out);
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.bucket.id() && self.bucket.fill(world, soil)
    }

    fn carried(&self) -> Ledger {
        let mut soil = *self.bucket.load().soil();
        let _ = soil.absorb(&mut self.tipped.clone());
        soil
    }

    fn bucket(&mut self) -> Option<&mut Bucket> {
        Some(&mut self.bucket)
    }

    fn describe(&self) -> String {
        let load = self.bucket.load().soil().mass().value();
        let does = match self.leg {
            0 => "reaching in",
            1 => "letting the bucket down",
            2 => "digging",
            3 => "lifting out",
            4 => "swinging over",
            _ => "tipping",
        };
        let carrier = self.carrier.describe();
        let and = if carrier.is_empty() { "" } else { "; " };
        format!("digger: pass {}, {does}, load {load:.0} kg{and}{carrier}", self.pass + 1)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self, self.carrier.save_state()?), "an excavator")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (saved, carrier): (Self, Vec<u8>) = part::read(bytes, "an excavator")?;
        self.carrier.load_state(&carrier)?;
        let carrier = core::mem::replace(&mut self.carrier, nothing());
        *self = Self { carrier, ..saved };
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        self.carrier.show(world, out);
        let Some(bucket) = world.pose(self.body) else { return };
        if let Some((body, stand)) = self.carrier.stands().and_then(|c| Some((c, world.pose(c)?))) {
            drawn::show(body, &stand, &bucket, out);
        }
        let soil = self.bucket.load().soil();
        let kind = SoilKind::ALL.into_iter().max_by_key(|&k| soil.ticks(k)).unwrap_or(SoilKind::Loam);
        let deep = soil.mass().value() / (kind.params().loose_density.value() * BUCKET.x * BUCKET.z);
        drawn::bucket(&bucket, self.carrier.ears(), (kind, deep), out);
        out.clad.push(self.body);
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.pass));
        h.u64(u64::from(self.leg));
        h.f64(self.spare);
        h.u64(u64::from(self.into));
        self.carrier.hash(h);
    }
}

/// The ground: 0.5 m of loam over 1 m of clay over 1 m of sand on bedrock.
pub(crate) fn ground() -> MacroMap {
    let m = |x: i64| x * PER_METER;
    MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, m(1) / 2), (SoilKind::Clay, m(1)), (SoilKind::Sand, m(1))]))
}

/// One excavator on the trench along `line`, numbered `id`: its carrier resting on the ground's columns, driven by
/// an ideal row along the trench, and its bucket's drives pushing against the world.
pub(super) fn excavator(world: &mut World, id: u32, line: f64) -> Option<Excavator> {
    let (body, bucket, at) = bucket(world, id, line, None)?;
    let drive = rows(world, (body, at), None)?;
    let carrier = Box::new(Ideal::new(world, line)?);
    Some(Excavator::new(line, (bucket, body, Some(drive)), carrier))
}

/// One excavator on the trench along `line`, numbered `id`, its bucket `mass` kg, on the carrier `carrier` builds,
/// against which its bucket's drives push: as a hydraulic arm, massless here, carries the bucket's load and the
/// soil's draft into the machine that holds it.
pub(crate) fn carried(
    world: &mut World,
    (id, line, mass): (u32, f64, f64),
    carrier: impl FnOnce(&mut World) -> Option<Box<dyn Carrier>>,
) -> Option<Excavator> {
    let (body, bucket, at) = bucket(world, id, line, Some(mass))?;
    let mut carrier = carrier(world)?;
    let drive = rows(world, (body, at), carrier.holds())?;
    carrier.carry(body, drive);
    Some(Excavator::new(line, (bucket, body, Some(drive)), carrier))
}

/// One excavator on the trench along `line`, numbered `id`, whose carrier moves its bucket itself: `carrier` builds
/// it, given the bucket's builder (its pose to its body, `mass` kg).
pub(crate) fn wielded(
    world: &mut World,
    (id, line, mass): (u32, f64, f64),
    carrier: impl FnOnce(&mut World, &dyn Fn(&mut World, Pose) -> Option<BodyId>) -> Option<(Box<dyn Carrier>, BodyId)>,
) -> Option<Excavator> {
    let make = |world: &mut World, pose: Pose| shell(world, pose, Some(mass));
    let (carrier, body) = carrier(world, &make)?;
    let bucket = lip(world, body, id)?;
    Some(Excavator::new(line, (bucket, body, None), carrier))
}

/// Where the first pass's lip starts, above the pit behind the trench along `line`.
pub(crate) fn start(line: f64) -> DVec3 {
    DVec3::new(-0.5, SWING, line - 0.5)
}

impl Excavator {
    fn new(
        line: f64,
        (bucket, body, drive): (Bucket, BodyId, Option<[ExternalRowId; 6]>),
        carrier: Box<dyn Carrier>,
    ) -> Self {
        let (ready, into, tipped) = (false, false, Ledger::default());
        let (taken, theirs) = (false, false);
        let (from, full, pass, leg, spare) = (None, false, 0, 0, 0.0);
        Self { line, bucket, body, drive, carrier, pass, leg, from, full, spare, ready, into, tipped, taken, theirs }
    }
}

/// The bucket at its start above the pit behind the trench along `line`, its tool numbered `id`, of `mass` kg (a solid
/// steel box where `None`); with where its centre starts.
fn bucket(world: &mut World, id: u32, line: f64, mass: Option<f64>) -> Option<(BodyId, Bucket, DVec3)> {
    let at = start(line) - LIP;
    let body = shell(world, Pose::at(at), mass)?;
    Some((body, lip(world, body, id)?, at))
}

/// The bucket's box at `pose`, `mass` kg, or solid steel where `None`.
fn shell(world: &mut World, pose: Pose, mass: Option<f64>) -> Option<BodyId> {
    let shape = Shape::cuboid(BUCKET);
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose);
    if let Some(m) = mass {
        let (l, h, w) = (BUCKET.x, BUCKET.y, BUCKET.z);
        let inertia = [m * (h * h + w * w) / 12.0, m * (l * l + w * w) / 12.0, m * (l * l + h * h) / 12.0];
        let inertia = inertia.map(KilogramMetersSquared::new);
        desc = desc.with_mass(MassProperties { mass: Kilograms::new(m), inertia, volume: shape.volume() });
    }
    world.add_body(&desc).ok()
}

/// The cutting lip and the load of the bucket `body`, numbered `id`.
fn lip(world: &mut World, body: BodyId, id: u32) -> Option<Bucket> {
    let ends = [LIP - DVec3::Z * 0.5, LIP + DVec3::Z * 0.5];
    let floor = (DVec3::new(0.0, -0.3, 0.0), Meters::new(1.0), Meters::new(1.0));
    let bucket = Bucket::new(world, (body, id), ends, Radians::new(60f64.to_radians()), floor).ok()?;
    Some(bucket.of(THICK, CubicMeters::new(BUCKET.x * BUCKET.y * BUCKET.z)))
}

/// The bucket's six drive rows through `at`, against `holder` where it has one and the world where not.
fn rows(world: &mut World, (body, at): (BodyId, DVec3), holder: Option<BodyId>) -> Option<[ExternalRowId; 6]> {
    let row = |world: &mut World, force: DVec3, moment: DVec3| {
        let side = RowSide::Body { body, force, point: at, moment };
        let kind = ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 };
        match holder {
            Some(c) => world.add_external_row(&side_on(c, side), kind).ok(),
            None => world.add_external_row(&[side], kind).ok(),
        }
    };
    Some([
        row(world, DVec3::X, DVec3::ZERO)?,
        row(world, DVec3::Y, DVec3::ZERO)?,
        row(world, DVec3::Z, DVec3::ZERO)?,
        row(world, DVec3::ZERO, DVec3::X)?,
        row(world, DVec3::ZERO, DVec3::Y)?,
        row(world, DVec3::ZERO, DVec3::Z)?,
    ])
}

/// A row's side on the bucket and its reaction on `holder` through the same point: the row's rate the bucket's
/// motion relative to the holder's there.
fn side_on(holder: BodyId, side: RowSide) -> [RowSide; 2] {
    let reaction = match side {
        RowSide::Body { force, point, moment, .. } => RowSide::Body { body: holder, force, point, moment }.reversed(),
        other => other.reversed(),
    };
    [side, reaction]
}

/// What carries an excavator's bucket and stands it beside its trench.
pub(crate) trait Carrier: Send + Sync {
    /// Phase 1: drives it toward standing with its centre at `x` along the trench, and sets its rows from the ground.
    fn prepare(&mut self, world: &mut World, ground: &Ground, x: f64);
    /// Works out what [`Self::prepare`] will find under it, without touching the world.
    fn foresee(&mut self, _world: &World, _ground: &Ground) {}
    /// Phase 3: what it did to the ground over the step.
    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit>;
    /// What else it does after the step, once its bucket has told what it did.
    fn rest(&mut self, _world: &mut World) {}
    /// The body the bucket's drives push against; `None` where they push against the world.
    fn holds(&self) -> Option<BodyId>;
    /// Told the bucket's body it carries, and the bucket's drive rows: forces along x, y and z through its centre,
    /// then moments about them.
    fn carry(&mut self, _bucket: BodyId, _drive: [ExternalRowId; 6]) {}
    /// The lip's velocity for the coming step `h` long, `to` short of its target at up to `speed`: for an ideal
    /// carrier, straight there at that speed and arriving within the step, as an ideal drive moves it.
    fn arm(&mut self, to: DVec3, speed: f64, h: f64) -> DVec3 {
        to.normalize_or_zero() * speed.min(to.length() / h)
    }
    /// Moves the bucket itself toward having its lip at `target`, at up to `speed`, on leg `leg` of the pass (0 and 1 to
    /// its start, 2 through the bank, 3 up, 4 over where it tips, [`POURING`] there); false where the bucket's drive
    /// rows are to do it.
    fn work(&mut self, _target: DVec3, _speed: f64, _leg: u32) -> bool {
        false
    }
    /// Whether the bucket is open enough for its soil to fall out, once over where it tips.
    fn open(&self, _world: &World) -> bool {
        true
    }
    /// Whether a person has its levers: the digging cycle then waits, and the bucket lets its soil go by its tilt.
    fn by_hand(&self) -> bool {
        false
    }
    /// How near its target, m, the bucket's lip counts as there: a micrometre on an ideal carrier that stands still,
    /// where the drives put it there exactly.
    fn reach(&self) -> f64 {
        1e-6
    }
    /// How much nearer to itself than the segment's middle it tips, along the trench, and how much farther out than the
    /// spoil line a truck stands to clear it as it slews, m: nought for a carrier that nothing tips over.
    fn places(&self) -> [f64; 2] {
        [0.0; 2]
    }
    /// Adds its tracks that are no bodies to `out`, for a drawing.
    fn show(&self, _world: &World, _out: &mut Moving) {}
    /// The box that stands beside the trench with nothing between it and its bucket, so that a drawing has to give it an
    /// arm.
    fn stands(&self) -> Option<BodyId> {
        None
    }
    /// The pin its bucket hangs on and the ear a link turns it by, in the bucket's frame, where it has them.
    fn ears(&self) -> Option<[DVec3; 2]> {
        None
    }
    /// What it is doing, for a person reading the bench.
    fn describe(&self) -> String {
        String::new()
    }
    /// Its state as bytes ([`Machine::save_state`]).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save_state(&self) -> Result<Vec<u8>, String>;
    /// Reads [`Carrier::save_state`]'s bytes back into a carrier built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a carrier's save.
    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String>;
    /// Adds its controls' state to a hash.
    fn hash(&self, h: &mut Hasher);
}

/// T1's carrier: a 4 m by 1 m by 3 m steel box resting on the ground's columns (`kn_couple_terrain::Rest`), driven
/// along the trench by an ideal row at up to 0.5 m/s.
#[derive(serde::Serialize, serde::Deserialize)]
struct Ideal {
    body: BodyId,
    rest: Rest,
    travel: ExternalRowId,
}

impl Ideal {
    fn new(world: &mut World, line: f64) -> Option<Self> {
        let hull = Shape::cuboid(DVec3::new(4.0, 1.0, 3.0));
        let stand = DVec3::new(STAND, 0.5, line);
        let body = world.add_body(&BodyDesc::dynamic(hull, Material::STEEL, Pose::at(stand))).ok()?;
        let travel = row(world, body, stand, DVec3::X, DVec3::ZERO)?;
        let rest = Rest::new(body, hull, 0.6)?;
        Some(Self { body, rest, travel })
    }
}

/// No carrier: what an excavator's save reads back in its carrier's place, before it is given its own again.
struct Nothing;

/// [`Nothing`], boxed.
fn nothing() -> Box<dyn Carrier> {
    Box::new(Nothing)
}

impl Carrier for Nothing {
    fn prepare(&mut self, _world: &mut World, _ground: &Ground, _x: f64) {}

    fn tell(&mut self, _world: &World, _ground: &Ground) -> Vec<Commit> {
        Vec::new()
    }

    fn holds(&self) -> Option<BodyId> {
        None
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        Ok(Vec::new())
    }

    fn load_state(&mut self, _bytes: &[u8]) -> Result<(), String> {
        Ok(())
    }

    fn hash(&self, _h: &mut Hasher) {}
}

impl Carrier for Ideal {
    fn prepare(&mut self, world: &mut World, ground: &Ground, x: f64) {
        if let Some(pose) = world.pose(self.body) {
            let rate = ((x - pose.position.x) * 2.0).clamp(-0.5, 0.5);
            let point = pose.position;
            let side = [RowSide::Body { body: self.body, force: DVec3::X, point, moment: DVec3::ZERO }];
            let _ = world.set_external_row_sides(self.travel, &side)
                && world.set_external_row(self.travel, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate });
        }
        let _ = self.rest.prepare(world, ground);
    }

    fn tell(&mut self, _world: &World, _ground: &Ground) -> Vec<Commit> {
        Vec::new()
    }

    fn stands(&self) -> Option<BodyId> {
        Some(self.body)
    }

    fn holds(&self) -> Option<BodyId> {
        None
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "an excavator's carrier")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "an excavator's carrier")?;
        Ok(())
    }

    fn hash(&self, _h: &mut Hasher) {}
}

/// An ideal drive's row on `body` through `at`: a force along `force` or a moment about `moment`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}

/// The starting pit behind each trench, to bedrock, and its soil spread along the spoil line beside it.
pub(crate) fn pit(terrain: &mut Terrain, lines: &[f64]) {
    let cell = |m: f64| (0i64..).take(4096).find(|&i| f64_of(i) * 0.125 >= m).unwrap_or(0);
    let mut cuts = Vec::new();
    for (body, line) in (0u32..).zip(lines) {
        let z0 = cell(line + 1.0) - 16;
        for z in z0..z0 + 16 {
            for x in -20..0 {
                let sub = u32::try_from(cuts.len()).unwrap_or(u32::MAX);
                cuts.push(Commit { body, sub, edit: Edit::Cut { cell: CellPos::new(x, z), units: 3 * PER_METER } });
            }
        }
    }
    let _ = terrain.step(cuts, &Weather::default(), kn_units::Seconds::new(1.0 / 240.0));
    let mut drops = Vec::new();
    for (body, mut soil) in terrain.take_cut() {
        let line = lines.get(usize::try_from(body).unwrap_or(usize::MAX)).copied().unwrap_or(0.0);
        let z0 = cell(line + SPOIL - 0.5);
        let cells: Vec<CellPos> = (z0..z0 + 8).flat_map(|z| (-20..0).map(move |x| CellPos::new(x, z))).collect();
        let mut left = u64::try_from(cells.len()).unwrap_or(1);
        for c in cells {
            let share = soil.total() / left.max(1);
            left = left.saturating_sub(1);
            let part = soil.take(share);
            for kind in SoilKind::ALL {
                let ticks = u32::try_from(part.ticks(kind)).unwrap_or(u32::MAX);
                if ticks > 0 {
                    let sub = u32::try_from(drops.len()).unwrap_or(u32::MAX);
                    drops.push(Commit { body, sub, edit: Edit::Deposit { cell: c, kind, ticks } });
                }
            }
        }
    }
    let _ = terrain.step(drops, &Weather::default(), kn_units::Seconds::new(1.0 / 240.0));
}

/// Scene T1 at scale `k`.
#[must_use]
pub fn scene(k: u32) -> Site {
    scene_with(k, |_, _| None)
}

/// Scene T1 at scale `k`, with what `more` puts beside it.
pub(crate) fn scene_with(
    k: u32,
    more: impl FnOnce(&mut World, &MacroMap) -> Option<Vec<Box<dyn super::Machine>>>,
) -> Site {
    let mut world = World::new(Settings::default());
    let lines: Vec<f64> = (0..k.max(1)).map(|j| SPACING * f64::from(j)).collect();
    let mut terrain = Terrain::new(ground());
    pit(&mut terrain, &lines);
    let mut machines: Vec<Box<dyn super::Machine>> = Vec::new();
    for (id, line) in (1u32..).zip(&lines) {
        if let Some(e) = excavator(&mut world, id, *line) {
            machines.push(Box::new(e));
        }
    }
    machines.extend(more(&mut world, &ground()).into_iter().flatten());
    let site = Site::new(world, terrain, Weather::default(), machines);
    site.to_design(design(&lines).filter(|_| k <= 1))
}

/// The trench along the first of `lines`, as it is to be dug: 2 m wide and 100 long, to bedrock.
fn design(lines: &[f64]) -> Option<Design> {
    let half = 0.5 * BUCKET.z * f64::from(LANES);
    let corner = [0.0, lines.first()? - half].map(Meters::new);
    let step = [SEGMENT * f64::from(SEGMENTS), 2.0 * half].map(Meters::new);
    Design::new(corner, step, 2, vec![Meters::new(FLOOR); 4])
}

/// `n` as an `f64` (exact for the small counts here).
fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
