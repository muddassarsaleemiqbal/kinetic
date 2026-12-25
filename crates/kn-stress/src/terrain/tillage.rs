//! Scene T4 (`terrain.md` §7.1): four farm tractors with six-furrow mouldboard ploughs (24 plough bodies on 16 tyres)
//! and two crawler dozers with three-shank rippers (6 shanks on 4 tracks), all at 2.5 m/s across a 100 × 100 m field
//! of compacted loam over clay; `k` such fields side by side at scale `k`.
//!
//! Each machine is a rig with ideal drives, as plan 1.10 has it until the machines of 1e (§137): one rigid body, its
//! implement rigidly mounted on it (a fully mounted plough on a locked three-point hitch, a dozer's rear ripper), on
//! rigid test wheels or track shoes (`kn_couple_terrain::Shoe`) that sink on Bekker's curve, pay their compaction
//! resistance and leave their ruts, and a crane lets it down over its first 2 s (the soil is rigid-plastic, so a
//! dropped body would sink to twice its resting depth, §146). A tractor steers its front wheels to its path by the
//! Stanley rule and a drive pushes it along its heading; its wheels' grip holds it across. A dozer turns on its tracks:
//! a drive pushes it along its heading and turns it at the yaw rate the same rule asks of its heading, as its tracks'
//! speeds would; its shoes' grip holds it across. Its tines (`kn_couple_terrain::Tine`,
//! §148) resist at the plough's or the shank's failure load, break the ground they pass, which forgets its compaction,
//! and lay it back loose, tilled ground once it lies still: turned a furrow over by the ploughs, in place by the
//! rippers.
//!
//! The field is split in six strips, a machine to each. Each works its strip from the middle out, in laps: along one
//! side of the middle with its tines in the ground, round the headland with them raised, back along the other side,
//! and round again a swath further out, so each pass lies beside the last; once at the strip's edges it starts again
//! from the middle, over the ground it broke. The field was pressed by its traffic before the scene, 200 kPa under
//! the whole of it (field traffic carries 100-250 kPa; Soane and van Ouwerkerk, *Soil Compaction in Crop Production*,
//! 1994).

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Burden, ExternalKind, ExternalRowId, Material, Notebook, Notes, Pose, RowSide, Settings, Shape,
    World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, GRAVITY, MacroMap, Strata, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, Radians, Seconds};
use rayon::prelude::*;

use super::halved::{self, Halved};
use super::{Machine, Site, drawn};
use crate::Hasher;
use crate::save::part;
use crate::seen::{Crawling, Moving};
use kn_couple_terrain::{Shoe, Throw, Tine};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// A field, 100 m square, in six strips; the tines work from x = 15 m to 85 m.
pub(crate) const FIELD: f64 = 100.0;
pub(crate) const STRIPS: u32 = 6;
pub(crate) const WORKED: [f64; 2] = [15.0, 85.0];
/// The innermost lap's half width, m.
pub(crate) const INNER: f64 = 2.5;
/// The speed along the path, m/s, the time it takes to reach it and to let the machine down, s.
pub(crate) const SPEED: f64 = 2.5;
pub(crate) const START: f64 = 2.0;
/// How fast the drive takes up a miss in place and in heading, 1/s.
pub(crate) const GAIN: f64 = 2.0;
/// The field's pressing by its traffic before the scene, Pa.
const PRESSED: f64 = 200e3;
/// The Stanley rule's softening speed, m/s (Hoffmann et al. 2007), and a tractor's steering lock, degrees.
pub(crate) const SOFT: f64 = 1.0;
pub(crate) const LOCK: f64 = 50.0;
/// The rows' caps: far above any drive, so the drives are ideal.
const DRIVE: f64 = 1e8;

/// A tine on a rig: its lip's middle in the body's frame, its width, its face's rake (degrees) and its throw.
pub(crate) struct TineAt {
    pub(crate) at: DVec3,
    pub(crate) width: f64,
    pub(crate) rake: f64,
    pub(crate) throw: Throw,
}

/// A rig: its body's size and mass; its wheels (axle in the body's frame, radius and width) or track shoes (middle,
/// length and width); its tines; and its swath, how far apart its passes lie.
pub(crate) struct Kind {
    pub(crate) size: DVec3,
    pub(crate) mass: f64,
    pub(crate) wheels: Vec<(DVec3, [f64; 2])>,
    pub(crate) shoes: Vec<(DVec3, [f64; 2])>,
    pub(crate) tines: Vec<TineAt>,
    pub(crate) swath: f64,
    /// A wheeled machine's rear and steered front axle along its `x`; a tracked one turns on its tracks.
    pub(crate) axles: Option<[f64; 2]>,
}

/// A 10 t farm tractor with a six-furrow mouldboard plough: rear tyres 0.85 m in radius and 0.6 m wide, fronts
/// 0.6 m and 0.4 m, 2.6 m apart along and 1.9 m across; six bodies 0.35 m wide, 0.2 m deep, the share at a 25° rake
/// and the mouldboard turning 40° (`terrain.md` §4.2 D), 0.8 m apart along and stepped a furrow across, the front one
/// on the open furrow's side, each throwing its slice a furrow over.
pub(crate) fn tractor() -> Kind {
    let size = DVec3::new(4.4, 1.6, 2.4);
    let bottom = -0.5 * size.y;
    let (rear, front) = ([0.85, 0.6], [0.6, 0.4]);
    let mut wheels = Vec::new();
    for z in [-0.95, 0.95] {
        wheels.push((DVec3::new(-1.0, bottom, z), rear));
        wheels.push((DVec3::new(1.6, bottom - (rear[0] - front[0]), z), front));
    }
    let tines = plough(bottom - rear[0]);
    Kind { size, mass: 10_000.0, wheels, shoes: Vec::new(), tines, swath: 2.1, axles: Some([-1.0, 1.6]) }
}

/// How long a mouldboard is along the slice it turns: a 0.35 m furrow's, about twice its width.
const BOARD: Meters = Meters::new(0.7);
/// How deep the plough's bodies work, m.
pub(crate) const FURROW: f64 = 0.2;

/// The six-furrow plough on a tractor whose ground lies at `ground` in its frame, as [`tractor`] mounts it.
pub(crate) fn plough(ground: f64) -> Vec<TineAt> {
    (0..6u32)
        .map(|i| TineAt {
            at: DVec3::new(-3.0 - 0.8 * f64::from(i), ground - FURROW, 0.875 - 0.35 * f64::from(i)),
            width: 0.35,
            rake: 25.0,
            throw: Throw::Turned { turn: Radians::new(40f64.to_radians()), side: Meters::new(0.35), board: BOARD },
        })
        .collect()
}

/// A 40 t crawler dozer, as T3's (§143), with a rear ripper of three shanks 0.1 m wide and 1 m apart, 0.6 m deep
/// (`terrain.md` §4.2 C), their faces at a 60° rake, 1.2 m behind its hull.
pub(super) fn dozer() -> Kind {
    let size = DVec3::new(5.0, 1.5, 3.4);
    let bottom = -0.5 * size.y;
    let mut shoes = Vec::new();
    for z in [-1.4, 1.4] {
        for j in 0..7u32 {
            shoes.push((DVec3::new((f64::from(j) - 3.0) * 0.46, bottom, z), [0.46, 0.6]));
        }
    }
    let tines = [-1.0, 0.0, 1.0]
        .into_iter()
        .map(|z| TineAt { at: DVec3::new(-3.7, bottom - 0.6, z), width: 0.1, rake: 60.0, throw: Throw::InPlace })
        .collect();
    Kind { size, mass: 40_000.0, wheels: Vec::new(), shoes, tines, swath: 3.0, axles: None }
}

/// A strip's path: laps about the line `z = middle`, from `WORKED` widened by `reach` (so the last tine leaves the
/// worked ground before the turn), each lap a swath wider, back to the innermost after `laps`.
#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Path {
    /// The innermost lap's half width, m.
    pub(crate) inner: f64,
    pub(crate) middle: f64,
    pub(crate) reach: f64,
    pub(crate) swath: f64,
    pub(crate) laps: u32,
}

impl Path {
    /// The lap `n`'s half width.
    fn half(self, n: u32) -> f64 {
        self.inner + self.swath * f64::from(n % self.laps.max(1))
    }

    /// The lap `n`'s length.
    pub(crate) fn length(self, n: u32) -> f64 {
        let straight = WORKED[1] - WORKED[0] + 2.0 * self.reach;
        let (r, next) = (self.half(n), self.half(n + 1));
        2.0 * straight + core::f64::consts::PI * (r + 0.5 * (r + next))
    }

    /// The point `s` metres into lap `n` (x, z), its heading (forward is `(cos θ, 0, -sin θ)`), the heading's rate
    /// per metre, and whether it is on a straight.
    pub(crate) fn at(self, n: u32, s: f64) -> (f64, f64, f64, f64, bool) {
        let pi = core::f64::consts::PI;
        let (a, b) = (WORKED[0] - self.reach, WORKED[1] + self.reach);
        let (r, next) = (self.half(n), self.half(n + 1));
        let straight = b - a;
        let back = 0.5 * (r + next);
        let m = self.middle;
        if s < straight {
            (a + s, m - r, 0.0, 0.0, true)
        } else if s < straight + pi * r {
            let t = (s - straight) / r;
            (b + r * libm::sin(t), m - r * libm::cos(t), -t, -1.0 / r, false)
        } else if s < 2.0 * straight + pi * r {
            (b - (s - straight - pi * r), m + r, pi, 0.0, true)
        } else {
            let t = (s - 2.0 * straight - pi * r) / back;
            let centre = m + 0.5 * (r - next);
            (a - back * libm::sin(t), centre + back * libm::cos(t), pi - t, -1.0 / back, false)
        }
    }
}

/// One machine.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Rig {
    path: Path,
    body: BodyId,
    mass: f64,
    ground_clearance: f64,
    /// Where the drive acts, in the body's frame.
    drive_at: DVec3,
    contacts: Vec<Shoe>,
    tines: Vec<Tine>,
    /// Velocity rows along x and z, the heading row about y, and the crane holding it up until it is let down.
    drive: [ExternalRowId; 4],
    /// Its lap, how far into it it should be, m, and the time since it set off, s.
    lap: u32,
    s: f64,
    time: f64,
    /// Whether it is on a straight, its tines' draft over the last step, N, and how far it stands below where it
    /// started, m.
    working: bool,
    draft: f64,
    sunk: f64,
    /// A wheeled machine's rear and front axle along its `x`, and its steered wheels: their contacts' places and how
    /// far each stands across the body.
    axles: Option<[f64; 2]>,
    steered: Vec<(usize, f64)>,
    /// Its tines' lips at their work, in the body's frame, and how high they are seen over it, m.
    shares: Vec<DVec3>,
    up: f64,
}

impl Rig {
    /// Sets the drive rows to follow its path, the coming step's point on it moved on at the speed of the moment.
    fn drive(&mut self, world: &mut impl Burden) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        self.sunk = self.ground_clearance - pose.position.y;
        let ease = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / START).min(1.0));
        let speed = SPEED * ease;
        self.s += speed * h;
        while self.s >= self.path.length(self.lap) {
            self.s -= self.path.length(self.lap);
            self.lap = self.lap.wrapping_add(1);
        }
        let (x, z, heading, turn, straight) = self.path.at(self.lap, self.s);
        self.working = straight;
        let f = pose.transform_point(DVec3::X) - pose.position;
        let facing = libm::atan2(-f.z, f.x);
        let crane = (DVec3::Y, DVec3::ZERO, 0.0, self.mass * GRAVITY * (1.0 - ease));
        let rows = if let Some([rear, front]) = self.axles {
            let rate = self.steer(world.world(), [rear, front], speed);
            // Its wheels hold it to its heading and across it; the drive only pushes it along.
            let ahead = level(pose.rotation * DVec3::X);
            [
                (ahead, DVec3::ZERO, rate, DRIVE),
                (DVec3::Z, DVec3::ZERO, 0.0, 0.0),
                (DVec3::ZERO, DVec3::Y, 0.0, 0.0),
                crane,
            ]
        } else {
            // A crawler turns on its tracks: its yaw held at the rate its tracks' speeds would give it, by the same
            // rule turned to a rate, its middle's miss across the path taken up by turning toward it, not by pushing it
            // sideways against its tracks' grip.
            let (sin, cos) = (libm::sin(heading), libm::cos(heading));
            let miss = DVec3::new(x - pose.position.x, 0.0, z - pose.position.z);
            let (along, across) = (miss.dot(DVec3::new(cos, 0.0, -sin)), miss.dot(DVec3::new(-sin, 0.0, -cos)));
            let aim = wrap(heading - facing) + libm::atan(GAIN * across / (speed + SOFT));
            let ahead = level(pose.rotation * DVec3::X);
            [
                (ahead, DVec3::ZERO, speed + GAIN * along, DRIVE),
                (DVec3::Z, DVec3::ZERO, 0.0, 0.0),
                (DVec3::ZERO, DVec3::Y, turn * speed + GAIN * aim, DRIVE),
                crane,
            ]
        };
        // The drive stands for its wheels' and tracks' thrust, so it acts at the height their rows act at (the
        // wheels' axles, the shoes' soles), under the middle: through the body's middle, it and their resistance would
        // make a couple that pitches the body over.
        let feet = pose.transform_point(self.drive_at);
        let mut ok = true;
        for (row, (force, moment, rate, cap)) in self.drive.iter().zip(rows) {
            let point = if moment == DVec3::ZERO && force.y == 0.0 { feet } else { pose.position };
            let side = [RowSide::Body { body: self.body, force, point, moment }];
            ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap, slope: 0.0, rate });
        }
        ok
    }
}

impl Rig {
    /// A wheeled machine's steering, by the Stanley rule (Hoffmann, Tomlin, Montemerlo and Thrun, "Autonomous
    /// automobile trajectory tracking for off-road driving", American Control Conference, 2007): its front axle turned
    /// by its heading's miss from the path's at the front axle's point, plus `atan(k e / (v + v_s))` for the front
    /// axle's miss `e` across the path, plus the path's own turn `atan(L κ)` for wheelbase `L`, within the steering
    /// lock; each front wheel turned about the one centre (Ackermann's geometry, `tan δ_w = L tan δ / (L + z_w tan δ)`
    /// for a wheel `z_w` across). Its drive's rate along its heading takes up its front axle's miss along the path.
    /// The drive's rate.
    fn steer(&mut self, world: &World, [rear, front]: [f64; 2], speed: f64) -> f64 {
        let Some(pose) = world.pose(self.body) else { return speed };
        let base = front - rear;
        // The path's point as far ahead of the middle's as the front axle stands: where the front axle should be.
        let (mut lap, mut s) = (self.lap, self.s + front);
        while s >= self.path.length(lap) {
            s -= self.path.length(lap);
            lap = lap.wrapping_add(1);
        }
        let (x, z, heading, turn, _) = self.path.at(lap, s);
        let (sin, cos) = (libm::sin(heading), libm::cos(heading));
        let axle = pose.transform_point(DVec3::X * front);
        let miss = DVec3::new(x - axle.x, 0.0, z - axle.z);
        let (along, across) = (miss.dot(DVec3::new(cos, 0.0, -sin)), miss.dot(DVec3::new(-sin, 0.0, -cos)));
        let f = pose.transform_point(DVec3::X) - pose.position;
        let facing = libm::atan2(-f.z, f.x);
        let angle = wrap(heading - facing) + libm::atan(GAIN * across / (speed + SOFT)) + libm::atan(base * turn);
        let angle = angle.clamp(-LOCK.to_radians(), LOCK.to_radians());
        let tan = libm::tan(angle);
        for &(n, across) in &self.steered {
            if let Some(wheel) = self.contacts.get_mut(n) {
                wheel.steer(Radians::new(libm::atan(base * tan / (base + across * tan))));
            }
        }
        speed + GAIN * along
    }
}

/// A direction along the ground, level and of unit length.
fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z).normalize_or_zero()
}

/// Whether `tine` is in the ground over the coming step: over its strip's length, of a machine that is `working`.
fn cuts(tine: &Tine, working: bool, world: &World) -> bool {
    let lip = tine.cutter().point(world).map_or(f64::NAN, |p| p.x);
    working && (WORKED[0]..=WORKED[1]).contains(&lip)
}

impl Halved for Rig {
    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        let mut book = Notebook::new(world);
        let _ = self.drive(&mut book);
        self.up = drawn::lifted(self.up, !self.working, world.settings().step.value());
        Shoe::all_foresee(&mut self.contacts, world, ground);
        for contact in &mut self.contacts {
            let _ = contact.prepare(&mut book, ground);
        }
        let working = self.working;
        self.tines.par_iter_mut().filter(|t| cuts(t, working, world)).for_each(|t| t.foresee(world, ground));
        book.close()
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        for tine in &mut self.tines {
            let _ = if cuts(tine, self.working, world) { tine.prepare(world, ground) } else { tine.raise(world) };
        }
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.draft = self.tines.iter().map(|t| t.draft(world).value()).sum();
        let mut out: Vec<Commit> = self.tines.iter_mut().flat_map(|t| t.commits(world, ground)).collect();
        out.extend(Shoe::all_commits(&mut self.contacts, world, ground));
        out
    }
}

impl Machine for Rig {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.tell(world, ground));
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.tines.iter_mut().find(|t| t.id() == id).is_some_and(|t| t.fill(soil))
    }

    fn carried(&self) -> Ledger {
        let mut all = Ledger::default();
        for tine in &self.tines {
            let mut held = *tine.held();
            let _ = all.absorb(&mut held);
        }
        all
    }

    fn describe(&self) -> String {
        let what = if self.axles.is_some() { "tractor with a plough" } else { "dozer with a ripper" };
        let state = if self.working { "at work" } else { "turning" };
        let (lap, sunk, draft) = (self.lap + 1, self.sunk * 100.0, self.draft / 1e3);
        format!("{what}: lap {lap}, {state}, {draft:.1} kN of draught, sunk {sunk:.1} cm")
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a tillage machine")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a tillage machine")?;
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        if self.axles.is_some() {
            out.roll(world, &self.contacts);
        } else {
            out.tracks.extend(Crawling::of(self.body, &self.contacts));
        }
        let Some(body) = world.pose(self.body) else { return };
        out.clad.push(self.body);
        if let Some([rear, front]) = self.axles {
            // Where each axle's wheels have it, in the middle between them.
            let axle = |x: f64| {
                let height = |s: &&Shoe| (s.local().x - x).abs() < 0.1;
                DVec3::new(x, self.contacts.iter().find(height).map_or(0.0, |s| s.local().y), 0.0)
            };
            drawn::tractor(&body, [axle(rear), axle(front)], out);
            drawn::guards(&body, axle(rear), out);
            drawn::plough(&body, &self.shares, (0.35, 40f64.to_radians()), self.up, out);
        } else {
            drawn::dozer(&body, out);
            drawn::ripper(&body, &self.shares, self.up, out);
        }
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.lap));
        h.f64(self.s);
        h.f64(self.time);
    }
}

/// `a` brought into (-π, π].
pub(crate) fn wrap(a: f64) -> f64 {
    let tau = core::f64::consts::TAU;
    let r = libm::remainder(a, tau);
    if r <= -core::f64::consts::PI { r + tau } else { r }
}

/// The machine numbered `id`, of `kind`, on `path`, its wheels or shoes standing on the flat ground.
fn rig(world: &mut World, id: u32, kind: &Kind, path: Path) -> Option<Rig> {
    let (x, z, heading, _, _) = path.at(0, 0.0);
    let lowest = kind.wheels.iter().map(|(a, [r, _])| a.y - r).chain(kind.shoes.iter().map(|(a, _)| a.y));
    let y = -lowest.fold(f64::INFINITY, f64::min);
    let half = 0.5 * heading;
    let rotation = DQuat::from_xyzw(0.0, libm::sin(half), 0.0, libm::cos(half));
    let at = DVec3::new(x, y, z);
    let s = kind.size;
    let material = Material { density: KilogramsPerCubicMeter::new(kind.mass / (s.x * s.y * s.z)), ..Material::STEEL };
    let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(s), material, Pose::new(at, rotation))).ok()?;
    let attached: Vec<f64> = kind.wheels.iter().chain(&kind.shoes).map(|(a, _)| a.y).collect();
    let drive_at = DVec3::Y * attached.iter().sum::<f64>() / f64::from(u32::try_from(attached.len()).ok()?.max(1));
    let mut contacts = Vec::new();
    let front = kind.axles.map_or(f64::INFINITY, |[_, f]| f);
    let steered: Vec<(usize, f64)> =
        kind.wheels.iter().enumerate().filter(|(_, (a, _))| a.x >= front).map(|(n, (a, _))| (n, a.z)).collect();
    for (n, (local, [a, b])) in (1u32..).zip(&kind.wheels) {
        contacts.push(Shoe::wheel(world, (body, id * 100 + n), *local, [Meters::new(*a), Meters::new(*b)]).ok()?);
    }
    for (n, (local, [a, b])) in (1u32..).zip(&kind.shoes) {
        contacts.push(Shoe::new(world, (body, id * 100 + n), *local, [Meters::new(*a), Meters::new(*b)]).ok()?);
    }
    let mut tines = Vec::new();
    for (n, t) in (51u32..).zip(&kind.tines) {
        let half = DVec3::Z * (0.5 * t.width);
        let ends = [t.at - half, t.at + half];
        tines.push(Tine::new(world, (body, id * 100 + n), ends, Radians::new(t.rake.to_radians()), t.throw).ok()?);
    }
    let drive = [
        row(world, body, at, DVec3::X, DVec3::ZERO)?,
        row(world, body, at, DVec3::Z, DVec3::ZERO)?,
        row(world, body, at, DVec3::ZERO, DVec3::Y)?,
        row(world, body, at, DVec3::Y, DVec3::ZERO)?,
    ];
    Some(Rig {
        path,
        body,
        mass: kind.mass,
        ground_clearance: y,
        drive_at,
        contacts,
        tines,
        drive,
        lap: 0,
        s: 0.0,
        time: 0.0,
        working: false,
        draft: 0.0,
        sunk: 0.0,
        axles: kind.axles,
        steered,
        shares: kind.tines.iter().map(|t| t.at).collect(),
        up: drawn::CARRIED,
    })
}

/// An ideal drive's row on `body` through `at`: a force along `force` or a moment about `moment`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}

/// The fields' traffic before the scene: every cell of `fields` fields pressed at `PRESSED`, which it remembers,
/// then the terrain left a few steps to settle.
fn press(terrain: &mut Terrain, fields: u32) {
    let all: Vec<(f64, f64)> = (0..fields).map(|f| (FIELD * f64::from(f), FIELD)).collect();
    press_fields(terrain, &all);
}

/// Each field `(z, width)`, 100 m along x from x = 0 and `width` across from `z`, pressed as [`press`] does.
pub(crate) fn press_fields(terrain: &mut Terrain, fields: &[(f64, f64)]) {
    let grounds: Vec<_> = fields.iter().map(|&(z, width)| ([0.0, FIELD], [z, z + width])).collect();
    press_grounds(terrain, &grounds, PRESSED);
}

/// Presses each ground, its extents along x and z in m, at `pressure` Pa, as machines that went over it before did.
pub(crate) fn press_grounds(terrain: &mut Terrain, grounds: &[([f64; 2], [f64; 2])], pressure: f64) {
    let cells = |metres: f64| CellPos::under(Meters::new(metres), Meters::new(0.0)).x;
    let dt = Seconds::new(1.0 / 240.0);
    for &([x0, x1], [z0, z1]) in grounds {
        let mut commits = Vec::new();
        for z in cells(z0)..cells(z1) {
            for x in cells(x0)..cells(x1) {
                let cell = CellPos::new(x, z);
                let floor = terrain.world().solid_units(cell);
                let edit = Edit::Press { cell, floor, pressure: Pascals::new(pressure), berms: [cell, cell], right: 0 };
                let sub = u32::try_from(commits.len()).unwrap_or(u32::MAX);
                commits.push(Commit { body: 0, sub, edit });
            }
        }
        let _ = terrain.step(commits, &Weather::default(), dt);
    }
    for _ in 0..4 {
        let _ = terrain.step(Vec::new(), &Weather::default(), dt);
    }
}

/// A strip `strip` m wide about `middle` worked by the rig of `kind` numbered `id`, as scene T4 lays its strips.
pub(super) fn strip(world: &mut World, id: u32, kind: &Kind, middle: f64, strip: f64) -> Option<Rig> {
    rig(world, id, kind, path(kind, middle, strip, INNER))
}

/// The laps of a strip `strip` m wide about `middle` for a machine of `kind`, as scene T4 lays them.
pub(crate) fn path(kind: &Kind, middle: f64, strip: f64, inner: f64) -> Path {
    let reach = kind.tines.iter().map(|t| -t.at.x).fold(0.0, f64::max);
    let fits = |n: &u32| inner + kind.swath * (f64::from(*n) + 0.5) <= 0.5 * strip;
    let laps = 1 + (1u32..64).take_while(fits).fold(0, |c, _| c + 1);
    Path { inner, middle, reach, swath: kind.swath, laps }
}

/// The width of one of scene T4's strips, m.
pub(crate) const STRIP: f64 = FIELD / 6.0;

/// Scene T4 at scale `k`.
#[must_use]
pub fn scene(k: u32) -> Site {
    let fields = k.max(1);
    let m = |x: i64| x * PER_METER;
    let map = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, m(3) / 10), (SoilKind::Clay, m(3))]));
    let mut world = World::new(Settings::default());
    // Each machine on the solver that fits it (decision §1467).
    world.set_machine_solver(true);
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let strip = FIELD / f64::from(STRIPS);
    let mut id = 1u32;
    for field in 0..fields {
        for j in 0..STRIPS {
            let kind = if j % 3 == 1 { dozer() } else { tractor() };
            let middle = FIELD * f64::from(field) + strip * (f64::from(j) + 0.5);
            if let Some(r) = self::strip(&mut world, id, &kind, middle, strip) {
                machines.push(Box::new(r));
            }
            id += 1;
        }
    }
    let mut terrain = Terrain::new(map);
    press(&mut terrain, fields);
    Site::new(world, terrain, Weather::default(), machines)
}
