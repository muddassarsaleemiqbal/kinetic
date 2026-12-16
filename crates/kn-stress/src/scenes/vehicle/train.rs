//! The road train: wagons of a chassis plate of 70 × 19 welded steel parts on four wheels of 15 welded parts each,
//! in rows of 72 wagons side by side (one row a unit of scale, so every row stands on the ground), each row drawn by
//! its first wagon. Each rigid group is one body with its parts' mass and composite inertia; each awake group's
//! welds' loads are solved as a frame from the loads on its body (`groups`) on the steps
//! [`kn_structure::SIXTY_HERTZ`] calls for (every fourth, and at once on a sharp load), and every weld that passes
//! steel's ultimate strength at any check is counted. They break nothing yet: a weld past its ultimate is to break
//! (decisions §20), but the wheels' rims pass it in the first steps under a sideways load not yet explained (issue
//! #59), so the scene's stresses are not yet valid. At 2 s a part is deleted from the first wagon (an edit); at 3 s
//! the welds across the eleventh wagon's rear end break, so its last four columns come away as a body of their own.
//! Each re-splits its group, and the body that lost them its mass.

use std::time::Instant;

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, BodyLoad, JointKind, Material, Pose};
use kn_structure::{Common, PointLoad, SIXTY_HERTZ, Verdict, Watch};
use kn_units::Newtons;
use rayon::prelude::*;

use super::groups::{Frames, Group, PartSpec, Ports, Weld, frame_parts, mass_of, node_loads, split};
use super::impact::{Before, before, check_loads, implicit_touches, world_touches};
use crate::rig::{Rig, along, cuboid, cylinder};
use crate::{Part, Stage};

/// Wagons at scale 1, a chassis's columns and rows of parts, the parts' pitch (m) and a wheel's rim parts.
const WAGONS: usize = 72;
const COLUMNS: usize = 70;
const ROWS: usize = 19;
const PITCH: f64 = 0.1;
const RIM: usize = 15;
/// A part: a 0.1 m steel cube, 7.85 kg; its welds 60 mm square.
const PART_MASS: f64 = 7.85;
const WELD_SIDE: f64 = 0.06;
/// The gap between wagons (m), the spacing of the rows (m; a wagon is 2.5 m across its wheels), the wheel's radius
/// and width (m), and the pull on each row's first wagon (N).
const GAP: f64 = 0.5;
const ROW_SPACING: f64 = 4.0;
const WHEEL: (f64, f64) = (0.5, 0.3);
const PULL: f64 = 40_000.0;
/// The collision group of the train's bodies.
const GROUP: u32 = 0x7EA1;
/// Bodies solved together on one frame: eight sides make a 64-byte line of each unknown's values, and the 72
/// chassis at scale 1 make nine batches, about one a core.
const BATCH: usize = 8;

/// Bodies a wagon is made of: its chassis and four wheels.
const PER_WAGON: usize = 5;

/// A body's welds to solve directly: its frame, the loads on it, its turning rate and gravity, body frame.
type Case = (usize, Vec<PointLoad>, DVec3, DVec3);

/// A due body's check: a table case (batched per shared frame) or a direct solve.
enum Due {
    Table(usize, kn_structure::Coefficients, Case),
    Direct(usize, Case),
}

/// A body of the train: its world body, its group, where the body's origin is in its parts' frame, and its frame
/// (an index into `Train::frames`).
struct Body {
    id: BodyId,
    /// Model body index inside `kn_implicit::Solver` (initially `id.index()`, updated on `add_body`).
    implicit_id: usize,
    group: Group,
    origin: DVec3,
    frame: Option<usize>,
    /// Its frame's beams' welds, in the frame's order (indices into `Train::welds`).
    welds: Vec<usize>,
    /// Its welds' last check, and the largest share of steel's ultimate strength a weld took there.
    watch: Watch,
    worst: f64,
    /// Whether it is a chassis, whose loads act at its axles, its drawbar eyes and its centre (the lead's pull).
    chassis: bool,
}

/// The train as a scene part.
pub(crate) struct Train {
    specs: Vec<PartSpec>,
    welds: Vec<Weld>,
    adjacent: Vec<Vec<usize>>,
    bodies: Vec<Body>,
    frames: Frames,
    /// One slot a part, for building frames.
    local: Vec<usize>,
    joints: usize,
    /// Milliseconds: grouping the whole train, the edit's re-split, and the slowest break's re-split.
    times: [f64; 3],
    broken: usize,
    /// Every weld past steel's ultimate strength at any check (indices into `welds`, not broken; see `control`); the
    /// largest share of it a weld took at any check, and at its body's last check.
    past: std::collections::BTreeSet<usize>,
    most: f64,
    worst: f64,
    pieces: usize,
    /// Rows, each drawn by its first wagon: bodies `0`, `WAGONS × PER_WAGON`, and so on.
    leads: usize,
    /// The weld checks' milliseconds and calls, and the checks by table, left to the direct solve as ambiguous, and
    /// solved directly for want of a table.
    checks: (f64, u64),
    by: [u64; 3],
    events: [bool; 2],
    /// The first wagon's chassis part deleted by the edit, and the eleventh wagon's chassis's first part.
    marks: (usize, usize),
    /// Every body's velocity as the step about to run begins, for its impacts' closing speeds (`impact`).
    before: Before,
}

/// `n` as a float.
fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// Whether body `b` is the lead wagon of one of the train's `leads` rows (pieces that came away come after them).
fn is_lead(b: usize, leads: usize) -> bool {
    b.is_multiple_of(WAGONS * PER_WAGON) && b < leads * WAGONS * PER_WAGON
}

/// Adds a weld between parts `a` and `b`.
fn weld(welds: &mut Vec<Weld>, adjacent: &mut [Vec<usize>], a: usize, b: usize) {
    let w = welds.len();
    welds.push(Weld { a, b, side: WELD_SIDE, broken: false });
    for p in [a, b] {
        if let Some(list) = adjacent.get_mut(p) {
            list.push(w);
        }
    }
}

impl Train {
    /// Lays the parts of `wagons` wagons; returns the parts, welds and each part's welds.
    fn lay(wagons: usize) -> (Vec<PartSpec>, Vec<Weld>, Vec<Vec<usize>>) {
        let count = wagons * (COLUMNS * ROWS + 4 * RIM);
        let (mut specs, mut welds, mut adjacent) = (Vec::with_capacity(count), Vec::new(), vec![Vec::new(); count]);
        for _ in 0..wagons {
            let base = specs.len();
            for c in 0..COLUMNS {
                for r in 0..ROWS {
                    let x = (real(c) - real(COLUMNS - 1) / 2.0) * PITCH;
                    let z = (real(r) - real(ROWS - 1) / 2.0) * PITCH;
                    specs.push(PartSpec { at: DVec3::new(x, 0.0, z), mass: PART_MASS });
                    let me = base + c * ROWS + r;
                    if c > 0 {
                        weld(&mut welds, &mut adjacent, me - ROWS, me);
                    }
                    if r > 0 {
                        weld(&mut welds, &mut adjacent, me - 1, me);
                    }
                }
            }
            for _ in 0..4 {
                let base = specs.len();
                let radius = WHEEL.0 - PITCH / 2.0;
                for k in 0..RIM {
                    let a = core::f64::consts::TAU * real(k) / real(RIM);
                    // The wheel's body frame has x along the axle.
                    specs.push(PartSpec {
                        at: DVec3::new(0.0, radius * libm::cos(a), radius * libm::sin(a)),
                        mass: PART_MASS,
                    });
                    if k > 0 {
                        weld(&mut welds, &mut adjacent, base + k - 1, base + k);
                    }
                }
                weld(&mut welds, &mut adjacent, base + RIM - 1, base);
            }
        }
        (specs, welds, adjacent)
    }

    /// Builds a train of `k` rows of 72 wagons into `stage`, the first row's lead wagon at `origin` and the rest
    /// behind it along −x, each further row `ROW_SPACING` along −z. (One row of `k` × 72 wagons ran 1,080 m at
    /// `k` = 2, past the 2 km ground's edge, and its last wagons hung off it.)
    pub(crate) fn add(stage: &mut Stage, k: u32, origin: DVec3) -> Option<Self> {
        let wagons = WAGONS * usize::try_from(k.max(1)).unwrap_or(1);
        let (specs, welds, adjacent) = Self::lay(wagons);
        let started = Instant::now();
        let every: Vec<usize> = (0..specs.len()).collect();
        let groups = split(&every, &specs, &welds, &adjacent);
        let grouped = started.elapsed().as_secs_f64() * 1e3;
        let mut rig = Rig::new(&mut stage.world, GROUP);
        let mut ids = Vec::with_capacity(groups.len());
        let mut previous: Option<(BodyId, f64)> = None;
        let length = real(COLUMNS) * PITCH;
        for w in 0..wagons {
            let (row, place) = (w / WAGONS, w % WAGONS);
            if place == 0 {
                previous = None;
            }
            let x0 = origin.x - real(place) * (length + GAP);
            let z = origin.z - real(row) * ROW_SPACING;
            let at = DVec3::new(x0, origin.y + WHEEL.0 * 2.0, z);
            let chassis = rig.part(cuboid(length, PITCH, real(ROWS) * PITCH), Material::STEEL, at, along(DVec3::X))?;
            ids.push(chassis);
            for (dx, dz) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                let centre = DVec3::new(x0 + dx * (length / 2.0 - 0.7), origin.y + WHEEL.0, z + dz * 1.1);
                let id = rig.part(cylinder(WHEEL.0, WHEEL.1), Material::STEEL, centre, along(DVec3::Z))?;
                rig.joint(JointKind::Hinge { limits: None }, chassis, id, centre, DVec3::Z)?;
                ids.push(id);
            }
            if let Some((front, front_x)) = previous {
                let hitch = DVec3::new(front_x - length / 2.0 - GAP / 2.0, at.y, at.z);
                rig.joint(JointKind::Ball, front, chassis, hitch, DVec3::X)?;
            }
            previous = Some((chassis, x0));
        }
        let joints = rig.joints;
        let per_wagon = COLUMNS * ROWS + 4 * RIM;
        let mut train = Self {
            local: vec![usize::MAX; specs.len()],
            specs,
            welds,
            adjacent,
            bodies: Vec::with_capacity(groups.len()),
            leads: wagons / WAGONS,
            frames: Frames::default(),
            joints,
            times: [grouped, 0.0, 0.0],
            broken: 0,
            past: std::collections::BTreeSet::new(),
            most: 0.0,
            worst: 0.0,
            pieces: 0,
            events: [false; 2],
            marks: (5 * ROWS + 9, 10 * per_wagon),
            before: Before::new(),
            checks: (0.0, 0),
            by: [0; 3],
        };
        // Each group's body is centred on its parts' centre of mass, so its origin in their frame is the origin.
        for (k, (group, id)) in groups.into_iter().zip(ids).enumerate() {
            stage.world.set_mass(id, mass_of(&group, &train.specs, PITCH));
            let body = train.body(id, group, DVec3::ZERO, None, k % PER_WAGON == 0);
            train.bodies.push(body);
        }
        Some(train)
    }

    /// A body of the train for world body `id` holding `group`, its origin at `origin` in the parts' frame, with its
    /// frame (and a chassis's table) built or shared.
    fn body(&mut self, id: BodyId, group: Group, origin: DVec3, now: Option<u64>, chassis: bool) -> Body {
        let tables = (self.specs.as_slice(), self.welds.as_slice(), self.adjacent.as_slice());
        let (nodes, beams, key, welds) = frame_parts(&group, tables, (origin, PITCH), &mut self.local);
        let ports = chassis.then(|| chassis_ports(origin, group.mass));
        let frame = self.frames.get(key, (nodes, beams), ports, now);
        Body { id, implicit_id: id.index(), group, origin, frame, welds, watch: Watch::default(), worst: 0.0, chassis }
    }

    /// Re-splits body `b`'s group after welds broke or a part went; any piece that comes away becomes a body with
    /// its parts' mass, and the body keeps the rest's mass (its origin stays where it was: the parts that left move
    /// its centre of mass by a fraction of a part here). Returns the milliseconds taken.
    fn resplit(&mut self, stage: &mut Stage, b: usize, now: u64) -> f64 {
        let started = Instant::now();
        let Some(body) = self.bodies.get(b) else { return 0.0 };
        let (id, origin, chassis) = (body.id, body.origin, body.chassis);
        let mut groups = split(&body.group.parts, &self.specs, &self.welds, &self.adjacent).into_iter();
        let (Some(main), Some(pose), Some((v, w))) = (groups.next(), stage.world.pose(id), stage.world.velocity(id))
        else {
            return 0.0;
        };
        stage.world.set_mass(id, mass_of(&main, &self.specs, PITCH));
        let rebuilt = self.body(id, main, origin, Some(now), chassis);
        if let Some(body) = self.bodies.get_mut(b) {
            *body = rebuilt;
        }
        for piece in groups {
            // The piece's box: the extent of its parts in the old body's frame.
            let (lo, hi) = piece
                .parts
                .iter()
                .filter_map(|&p| self.specs.get(p))
                .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), s| {
                    (lo.min(s.at), hi.max(s.at))
                });
            let size = (hi - lo) + DVec3::splat(PITCH);
            let centre = pose.transform_point(piece.centre - origin);
            let r = centre - pose.position;
            let mut desc =
                BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::new(centre, pose.rotation))
                    .with_mass(mass_of(&piece, &self.specs, PITCH));
            desc.velocity = v + w.cross(r);
            desc.angular_velocity = w;
            // A piece the core refuses (outside `kn_physics::limits`) is left out.
            let Ok(id) = stage.world.add_body(&desc) else { continue };
            let at = piece.centre;
            let body = self.body(id, piece, at, Some(now), false);
            self.bodies.push(body);
            self.pieces += 1;
        }
        started.elapsed().as_secs_f64() * 1e3
    }

    /// Re-splits body `b`'s group on `kn_implicit::Solver`, updating its mass and spawning detached pieces as loose
    /// bodies. Returns the milliseconds taken.
    fn resplit_implicit(
        &mut self,
        solver: &mut kn_implicit::Solver,
        shapes: &mut Vec<(kn_physics::Shape, Material)>,
        b: usize,
        now: u64,
    ) -> f64 {
        let started = Instant::now();
        let Some(body) = self.bodies.get(b) else { return 0.0 };
        let (id, implicit_id, origin, chassis) = (body.id, body.implicit_id, body.origin, body.chassis);
        let mut groups = split(&body.group.parts, &self.specs, &self.welds, &self.adjacent).into_iter();
        let Some(main) = groups.next() else { return 0.0 };
        let (pos, rot) = solver.body_pose(implicit_id);
        let pose = Pose::new(pos, rot);
        let (v, w) = solver.body_velocity(implicit_id);
        let mp = mass_of(&main, &self.specs, PITCH);
        let inertia = DVec3::new(mp.inertia[0].value(), mp.inertia[1].value(), mp.inertia[2].value());
        solver.set_mass(implicit_id, mp.mass.value(), inertia);
        let mut rebuilt = self.body(id, main, origin, Some(now), chassis);
        rebuilt.implicit_id = implicit_id;
        if let Some(body) = self.bodies.get_mut(b) {
            *body = rebuilt;
        }
        for piece in groups {
            let (lo, hi) = piece
                .parts
                .iter()
                .filter_map(|&p| self.specs.get(p))
                .fold((DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)), |(lo, hi), s| {
                    (lo.min(s.at), hi.max(s.at))
                });
            let size = (hi - lo) + DVec3::splat(PITCH);
            let centre = pose.transform_point(piece.centre - origin);
            let r = centre - pose.position;
            let shape = cuboid(size.x, size.y, size.z);
            let mp = mass_of(&piece, &self.specs, PITCH);
            let desc = kn_implicit::BodyDesc {
                mass: mp.mass.value().max(1e-3),
                inertia: DVec3::new(mp.inertia[0].value(), mp.inertia[1].value(), mp.inertia[2].value())
                    .max(DVec3::splat(1e-6)),
                position: centre,
                rotation: pose.rotation,
                velocity: v + w.cross(r),
                angular_velocity: w,
                shape,
                friction: Material::STEEL.friction,
                group: 0,
                fixed: false,
                collides: true,
            };
            let new_idx = solver.add_body(&desc);
            shapes.push((shape, Material::STEEL));
            let at = piece.centre;
            let mut body = self.body(id, piece, at, Some(now), false);
            body.implicit_id = new_idx;
            self.bodies.push(body);
            self.pieces += 1;
        }
        started.elapsed().as_secs_f64() * 1e3
    }

    /// Runs `Train`'s weld checks, 2 s edit, 3 s weld break, and lead pull directly against `kn_implicit::Solver`.
    pub(crate) fn control_implicit(
        &mut self,
        solver: &mut kn_implicit::Solver,
        shapes: &mut Vec<(kn_physics::Shape, Material)>,
        t: f64,
        step: u64,
    ) -> bool {
        self.frames.take_up(step);
        let pull = DVec3::new(PULL * kn_math::det::min(t / 2.0, 1.0), 0.0, 0.0);
        let past = self.weld_loads_implicit(solver, pull, step);
        self.past.extend(past.into_iter().flat_map(|(_, welds)| welds));
        if !self.events[0] && t >= 2.0 {
            self.events[0] = true;
            let gone = self.marks.0;
            for &wi in self.adjacent.get(gone).into_iter().flatten() {
                if let Some(w) = self.welds.get_mut(wi) {
                    w.broken = true;
                }
            }
            if let Some(b) = self.bodies.first_mut() {
                b.group.parts.retain(|&p| p != gone);
            }
            self.times[1] = self.resplit_implicit(solver, shapes, 0, step);
        }
        if !self.events[1] && t >= 3.0 {
            self.events[1] = true;
            let mut hit = std::collections::BTreeSet::new();
            let first = self.marks.1;
            for r in 0..ROWS {
                let part = first + (COLUMNS - 4) * ROWS + r;
                let across = self.adjacent.get(part).into_iter().flatten().copied().collect::<Vec<_>>();
                for wi in across {
                    if let Some(w) = self.welds.get_mut(wi)
                        && w.b == part
                        && w.a + ROWS == part
                    {
                        w.broken = true;
                        self.broken += 1;
                        hit.insert(w.a);
                    }
                }
            }
            let touched: Vec<usize> = (0..self.bodies.len())
                .filter(|&b| self.bodies.get(b).is_some_and(|body| body.group.parts.iter().any(|p| hit.contains(p))))
                .collect();
            for b in touched {
                let ms = self.resplit_implicit(solver, shapes, b, step);
                self.times[2] = kn_math::det::max(self.times[2], ms);
            }
        }
        for row in 0..self.leads {
            if let Some(lead) = self.bodies.get(row * WAGONS * PER_WAGON).map(|b| b.implicit_id) {
                let (pos, _) = solver.body_pose(lead);
                solver.apply_force(lead, pull, pos);
            }
        }
        false
    }

    /// Weld load checks backed by `kn_implicit::Solver`'s reaction index.
    fn weld_loads_implicit(
        &mut self,
        solver: &kn_implicit::Solver,
        pull: DVec3,
        step: u64,
    ) -> Vec<(usize, Vec<usize>)> {
        let started = Instant::now();
        let g = solver.gravity();
        let (frames, leads) = (&self.frames, self.leads);
        let side = kn_units::Meters::new(WELD_SIDE);
        let section = kn_physics::Section::Rectangle { y: side, z: side };
        let index = solver.reaction_index();
        let due: Vec<(usize, Newtons, Due)> = self
            .bodies
            .par_iter()
            .enumerate()
            .map_init(
                || (Vec::new(), Vec::new(), Vec::new(), kn_structure::Scratch::default()),
                |(raw, read, touched, scratch), (k, b)| {
                    let f = b.frame?;
                    if solver.is_asleep(b.implicit_id) {
                        return None;
                    }
                    let (pos, rot) = solver.body_pose(b.implicit_id);
                    let pose = Pose::new(pos, rot);
                    let (_, w) = solver.body_velocity(b.implicit_id);
                    solver.indexed_loads(&index, b.implicit_id, raw);
                    read.clear();
                    read.extend(raw.iter().map(|l| BodyLoad { at: l.at, force: l.force, moment: l.moment }));
                    let touches = implicit_touches(solver, &index, b.implicit_id, touched);
                    let pulled =
                        is_lead(k, leads).then_some(BodyLoad { at: pose.position, force: pull, moment: DVec3::ZERO });
                    let (frame, table) = frames.frame(f)?;
                    let loads = check_loads(frame, pose, (read, &touches), pulled, scratch);
                    let peak = Newtons::new(loads.iter().map(|l| l.force.length()).fold(0.0, kn_math::det::max));
                    if !SIXTY_HERTZ.due(&b.watch, step, peak) {
                        return None;
                    }
                    let turn = pose.rotation.inverse();
                    let Some(table) = table else {
                        return Some((k, peak, Due::Direct(1, (f, loads, turn * w, turn * g))));
                    };
                    let loads = table.at_ports(&loads);
                    match table.coefficients(&loads, turn * w) {
                        Some(c) => Some((k, peak, Due::Table(f, c, (f, loads, turn * w, turn * g)))),
                        None => Some((k, peak, Due::Direct(1, (f, loads, turn * w, turn * g)))),
                    }
                },
            )
            .flatten()
            .collect();
        self.finish_weld_loads(due, section, step, started)
    }

    /// Runs batched table screening and direct solves for `due` bodies and updates train peak stress metrics.
    fn finish_weld_loads(
        &mut self,
        due: Vec<(usize, Newtons, Due)>,
        section: kn_physics::Section,
        step: u64,
        started: Instant,
    ) -> Vec<(usize, Vec<usize>)> {
        let frames = &self.frames;
        let mut table_work: Vec<TableWork<'_>> = Vec::new();
        let mut work: Vec<(usize, &Case)> = Vec::new();
        let mut found: Vec<(usize, Vec<usize>, f64)> = Vec::new();
        for (k, _, d) in &due {
            match d {
                Due::Table(f, c, case) => table_work.push((*k, *f, c, case)),
                Due::Direct(why, case) => {
                    work.push((*k, case));
                    if let Some(n) = self.by.get_mut(1 + why) {
                        *n += 1;
                    }
                }
            }
        }
        let screened = screen_tables(frames, table_work);
        for (k, v, case) in screened {
            match v {
                Verdict::Screened(c) => found.push((k, c.past, c.peak)),
                Verdict::Ambiguous => {
                    work.push((k, case));
                    if let Some(n) = self.by.get_mut(1) {
                        *n += 1;
                    }
                }
            }
        }
        if let Some(n) = self.by.first_mut() {
            *n += u64::try_from(found.len()).unwrap_or(u64::MAX);
        }
        found.extend(solve_direct(frames, work, section));
        found.sort_by_key(|f| f.0);
        for (k, peak, _) in &due {
            if let Some(b) = self.bodies.get_mut(*k) {
                b.watch.checked(step, *peak);
            }
        }
        let mut past = Vec::new();
        for (k, beams, worst) in found {
            let Some(b) = self.bodies.get_mut(k) else { continue };
            b.worst = worst;
            self.most = kn_math::det::max(self.most, worst);
            if !beams.is_empty() {
                past.push((k, beams.iter().filter_map(|&i| b.welds.get(i).copied()).collect()));
            }
        }
        self.worst = self.bodies.iter().fold(0.0, |w, b| kn_math::det::max(w, b.worst));
        self.checks.0 += started.elapsed().as_secs_f64() * 1e3;
        self.checks.1 += 1;
        past
    }

    /// Status summary string (independent of `Stage`).
    pub(crate) fn status_str(&self) -> String {
        let [grouped, edit, split] = self.times;
        let [table, ambiguous, direct] = self.by;
        format!(
            "train: {} parts in {} groups (grouped in {grouped:.1} ms, {} frames), edit re-split {edit:.2} ms, worst \
             break re-split {split:.2} ms, {} welds broken, {} pieces off, {} welds past ultimate at some check \
             (not broken), worst weld {:.3} of ultimate at any check and {:.3} at the last; weld checks {:.3} ms a \
             step, {} by table, {} ambiguous, {} without a table",
            self.specs.len(),
            self.bodies.len(),
            self.frames.frames.len(),
            self.broken,
            self.pieces,
            self.past.len(),
            self.most,
            self.worst,
            self.checks.0 / f64::from(u32::try_from(self.checks.1.max(1)).unwrap_or(u32::MAX)),
            table,
            ambiguous,
            direct,
        )
    }

    /// Every awake body's welds' loads, solved as frames from the loads on the bodies on the steps its watch calls
    /// for ([`SIXTY_HERTZ`]), and steel's ultimate strength's share each takes: the largest over every body's last
    /// check. Returns the welds past it (indices into `welds`), body by body. `pull` is the force on each row's lead
    /// wagon.
    fn weld_loads(&mut self, stage: &Stage, pull: DVec3, step: u64) -> Vec<(usize, Vec<usize>)> {
        let started = Instant::now();
        let world = &stage.world;
        let g = world.settings().gravity;
        let (frames, leads, before) = (&self.frames, self.leads, &self.before);
        let side = kn_units::Meters::new(WELD_SIDE);
        let section = kn_physics::Section::Rectangle { y: side, z: side };
        // Each body's joints and contact pairs found once, not by a pass over the world's for each body.
        let index = world.load_index();
        // Each due body checked by its frame's table where it has one and its loads act at its ports, else kept for
        // the direct solve: its loads moved to their ports as the table takes them, so both answer the same loads.
        let due: Vec<(usize, Newtons, Due)> = self
            .bodies
            .par_iter()
            .enumerate()
            .map_init(
                || (Vec::new(), Vec::new(), kn_structure::Scratch::default()),
                |(read, touched, scratch), (k, b)| {
                    let (Some(f), Some(pose), Some((_, w))) = (b.frame, world.pose(b.id), world.velocity(b.id)) else {
                        return None;
                    };
                    if world.is_asleep(b.id) {
                        return None;
                    }
                    world.indexed_loads(&index, b.id, read);
                    let touches = world_touches(world, before, b.id, touched);
                    let pulled =
                        is_lead(k, leads).then_some(BodyLoad { at: pose.position, force: pull, moment: DVec3::ZERO });
                    let (frame, table) = frames.frame(f)?;
                    let loads = check_loads(frame, pose, (read, &touches), pulled, scratch);
                    let peak = Newtons::new(loads.iter().map(|l| l.force.length()).fold(0.0, kn_math::det::max));
                    if !SIXTY_HERTZ.due(&b.watch, step, peak) {
                        return None;
                    }
                    let turn = pose.rotation.inverse();
                    let Some(table) = table else {
                        return Some((k, peak, Due::Direct(1, (f, loads, turn * w, turn * g))));
                    };
                    let loads = table.at_ports(&loads);
                    match table.coefficients(&loads, turn * w) {
                        Some(c) => Some((k, peak, Due::Table(f, c, (f, loads, turn * w, turn * g)))),
                        None => Some((k, peak, Due::Direct(1, (f, loads, turn * w, turn * g)))),
                    }
                },
            )
            .flatten()
            .collect();
        self.finish_weld_loads(due, section, step, started)
    }
}

/// A due body's table check: its body, its frame, its coefficients and its case for the direct solve.
type TableWork<'a> = (usize, usize, &'a kn_structure::Coefficients, &'a Case);

/// The table checks, bodies that share a frame screened together in batches of `BATCH` (`Influence::check_many`),
/// so the table's tiles are read once a batch: each body's verdict and its case.
fn screen_tables<'a>(frames: &Frames, mut table_work: Vec<TableWork<'a>>) -> Vec<(usize, Verdict, &'a Case)> {
    table_work.sort_by_key(|t| (t.1, t.0));
    let mut batches: Vec<&[TableWork<'a>]> = Vec::new();
    for same in table_work.chunk_by(|x, y| x.1 == y.1) {
        batches.extend(same.chunks(BATCH));
    }
    batches
        .par_iter()
        .with_max_len(1)
        .flat_map(|batch| {
            let Some((_, Some(table))) = batch.first().and_then(|t| frames.frame(t.1)) else { return Vec::new() };
            let coeffs: Vec<kn_structure::Coefficients> = batch.iter().map(|t| t.2.clone()).collect();
            let verdicts = table.check_many(&coeffs);
            batch.iter().zip(verdicts).map(|(t, v)| (t.0, v, t.3)).collect()
        })
        .collect()
}

/// The cases left to the direct solve, bodies that share a frame solved together, a batch at a time, so its factors
/// are read once a batch: each body's welds past ultimate (indices into its frame's beams) and its largest
/// utilisation.
fn solve_direct(
    frames: &Frames,
    mut work: Vec<(usize, &Case)>,
    section: kn_physics::Section,
) -> Vec<(usize, Vec<usize>, f64)> {
    work.sort_by_key(|w| (w.1.0, w.0));
    let mut batches: Vec<&[(usize, &Case)]> = Vec::new();
    for same in work.chunk_by(|x, y| x.1.0 == y.1.0) {
        batches.extend(same.chunks(BATCH));
    }
    batches
        .par_iter()
        .map_init(kn_structure::Scratch::default, |scratch, batch| {
            let Some((frame, _)) = batch.first().and_then(|w| frames.frame(w.1.0)) else { return Vec::new() };
            let spread: Vec<_> = batch.iter().map(|(_, (_, loads, _, _))| node_loads(frame, loads)).collect();
            let cases: Vec<(&[kn_structure::Load], DVec3, DVec3)> = batch
                .iter()
                .zip(&spread)
                .map(|((_, (_, _, omega, g)), loads)| (loads.as_slice(), *omega, *g))
                .collect();
            let solved = frame.member_loads_many(&cases, scratch);
            batch
                .iter()
                .zip(solved)
                .map(|((k, _), (members, _))| {
                    let shares: Vec<f64> =
                        members.iter().map(|m| section.stress(m, &Material::STEEL).utilisation).collect();
                    let past = shares.iter().enumerate().filter(|&(_, &u)| u >= 1.0).map(|(i, _)| i).collect();
                    (*k, past, shares.iter().copied().fold(0.0, kn_math::det::max))
                })
                .collect()
        })
        .flatten()
        .collect()
}

/// A chassis's ports in its frame (its origin at `origin` in the parts' frame): its four axles, below its corners
/// (`Train::add` hinges its wheels there), its two drawbar eyes, half the gap beyond its ends, and its centre, where
/// a lead wagon is pulled; its axles share its weight (`mass`, kg), which orders its table's beams.
fn chassis_ports(origin: DVec3, mass: f64) -> Ports {
    let half = real(COLUMNS) * PITCH / 2.0;
    let mut at: Vec<DVec3> = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
        .iter()
        .map(|&(dx, dz)| DVec3::new(dx * (half - 0.7), -WHEEL.0, dz * 1.1))
        .collect();
    at.extend([DVec3::X * (half + GAP / 2.0), DVec3::NEG_X * (half + GAP / 2.0), DVec3::ZERO]);
    let at: Vec<DVec3> = at.into_iter().map(|p| p - origin).collect();
    let share = mass * 9.806_65 / 4.0;
    let reference =
        at.iter().take(4).map(|&p| PointLoad { at: p, force: DVec3::Y * share, moment: DVec3::ZERO }).collect();
    Ports { at, common: vec![Common::same(1, vec![0, 1, 2, 3]), Common::opposed(0, 4, 5)], reference }
}

#[cfg(test)]
mod tests;

impl Part for Train {
    fn control(&mut self, stage: &mut Stage, t: f64, step: u64) -> bool {
        self.frames.take_up(step);
        // The welds' loads are solved on the steps their watches call for, and those past steel's ultimate strength
        // counted. They break nothing yet: the wheels' rims pass it under a sideways load not yet explained (#59).
        let pull = DVec3::new(PULL * kn_math::det::min(t / 2.0, 1.0), 0.0, 0.0);
        let past = self.weld_loads(stage, pull, step);
        self.past.extend(past.into_iter().flat_map(|(_, welds)| welds));
        let mut hit = std::collections::BTreeSet::new();
        if !self.events[0] && t >= 2.0 {
            self.events[0] = true;
            let gone = self.marks.0;
            for &wi in self.adjacent.get(gone).into_iter().flatten() {
                if let Some(w) = self.welds.get_mut(wi) {
                    w.broken = true;
                }
            }
            if let Some(b) = self.bodies.first_mut() {
                b.group.parts.retain(|&p| p != gone);
            }
            self.times[1] = self.resplit(stage, 0, step);
        }
        if !self.events[1] && t >= 3.0 {
            self.events[1] = true;
            let first = self.marks.1;
            for r in 0..ROWS {
                let part = first + (COLUMNS - 4) * ROWS + r;
                let across = self.adjacent.get(part).into_iter().flatten().copied().collect::<Vec<_>>();
                for wi in across {
                    if let Some(w) = self.welds.get_mut(wi)
                        && w.b == part
                        && w.a + ROWS == part
                    {
                        w.broken = true;
                        self.broken += 1;
                        hit.insert(w.a);
                    }
                }
            }
        }
        let touched: Vec<usize> = (0..self.bodies.len())
            .filter(|&b| self.bodies.get(b).is_some_and(|body| body.group.parts.iter().any(|p| hit.contains(p))))
            .collect();
        for b in touched {
            let ms = self.resplit(stage, b, step);
            self.times[2] = kn_math::det::max(self.times[2], ms);
        }
        for row in 0..self.leads {
            if let Some(lead) = self.bodies.get(row * WAGONS * PER_WAGON).map(|b| b.id)
                && let Some(p) = stage.world.pose(lead)
            {
                stage.world.apply_force(lead, pull, p.position);
            }
        }
        self.before = before(&stage.world, stage.world.bodies());
        false
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        (self.bodies.len(), self.joints, 0, 0)
    }

    fn status(&self, _: &Stage) -> String {
        self.status_str()
    }
}

impl crate::archipelago::Movable for Train {
    fn renumber(&mut self, _: usize, _: usize, ids: &kn_physics::Absorbed) {
        for b in &mut self.bodies {
            b.id = ids.body(b.id);
        }
    }
}
