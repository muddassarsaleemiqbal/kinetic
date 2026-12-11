//! The road train: wagons of a chassis plate of 70 × 19 welded steel parts on four wheels of 15 welded parts each,
//! drawn by its first wagon. Each rigid group is one body; every step each group's tree welds' loads are recovered
//! from its motion (`groups`), for their cost: they break nothing yet (see `Train::control`). At 2 s a part is
//! deleted from the first wagon (an edit); at 3 s the welds across the eleventh wagon's rear end break, so its last
//! four columns come away as a body of their own. Each re-splits its group.

use std::time::Instant;

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointKind, Material, Pose};
use kn_units::KilogramsPerCubicMeter;

use super::groups::{Group, Motion, PartSpec, Weld, ratios, split};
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
/// The gap between wagons (m), the wheel's radius and width (m), and the pull on the first wagon (N).
const GAP: f64 = 0.5;
const WHEEL: (f64, f64) = (0.5, 0.3);
const PULL: f64 = 40_000.0;
/// The collision group of the train's bodies.
const GROUP: u32 = 0x7EA1;

/// A body of the train: its world body, its group, and its velocity at the last step.
struct Body {
    id: BodyId,
    group: Group,
    last: (DVec3, DVec3),
}

/// The train as a scene part.
pub(crate) struct Train {
    specs: Vec<PartSpec>,
    welds: Vec<Weld>,
    adjacent: Vec<Vec<usize>>,
    bodies: Vec<Body>,
    joints: usize,
    dt: f64,
    /// Milliseconds: grouping the whole train, the edit's re-split, and the slowest break's re-split.
    times: [f64; 3],
    broken: usize,
    /// Tree welds whose computed load passed steel's ultimate strength at the last step (not broken; see `control`).
    over: usize,
    pieces: usize,
    events: [bool; 2],
    /// The first wagon's chassis part deleted by the edit, and the eleventh wagon's chassis's first part.
    marks: (usize, usize),
}

/// `n` as a float.
fn real(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// Adds a weld between parts `a` and `b`.
fn weld(welds: &mut Vec<Weld>, adjacent: &mut [Vec<usize>], a: usize, b: usize, axis: DVec3) {
    let w = welds.len();
    welds.push(Weld { a, b, axis, side: WELD_SIDE, broken: false });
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
                        weld(&mut welds, &mut adjacent, me - ROWS, me, DVec3::X);
                    }
                    if r > 0 {
                        weld(&mut welds, &mut adjacent, me - 1, me, DVec3::Z);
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
                        let tangent = DVec3::new(0.0, -libm::sin(a), libm::cos(a));
                        weld(&mut welds, &mut adjacent, base + k - 1, base + k, tangent);
                    }
                }
                weld(&mut welds, &mut adjacent, base + RIM - 1, base, DVec3::Z);
            }
        }
        (specs, welds, adjacent)
    }

    /// Builds a train of `k` × 72 wagons at `origin` into `stage`.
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
            let x0 = origin.x - real(w) * (length + GAP);
            let at = DVec3::new(x0, origin.y + WHEEL.0 * 2.0, origin.z);
            let chassis = rig.part(cuboid(length, PITCH, real(ROWS) * PITCH), Material::STEEL, at, along(DVec3::X));
            ids.push(chassis);
            let wheel_volume = core::f64::consts::PI * WHEEL.0 * WHEEL.0 * WHEEL.1;
            let wheel = Material {
                density: KilogramsPerCubicMeter::new(real(RIM) * PART_MASS / wheel_volume),
                ..Material::STEEL
            };
            for (dx, dz) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                let centre = DVec3::new(x0 + dx * (length / 2.0 - 0.7), origin.y + WHEEL.0, origin.z + dz * 1.1);
                let id = rig.part(cylinder(WHEEL.0, WHEEL.1), wheel, centre, along(DVec3::Z));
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
        let bodies =
            groups.into_iter().zip(ids).map(|(group, id)| Body { id, group, last: (DVec3::ZERO, DVec3::ZERO) });
        let per_wagon = COLUMNS * ROWS + 4 * RIM;
        Some(Self {
            specs,
            welds,
            adjacent,
            bodies: bodies.collect(),
            joints,
            dt: stage.dt,
            times: [grouped, 0.0, 0.0],
            broken: 0,
            over: 0,
            pieces: 0,
            events: [false; 2],
            marks: (5 * ROWS + 9, 10 * per_wagon),
        })
    }

    /// Re-splits body `b`'s group after welds broke or a part went; any piece that comes away becomes a body.
    /// Returns the milliseconds taken.
    fn resplit(&mut self, stage: &mut Stage, b: usize) -> f64 {
        let started = Instant::now();
        let Some(body) = self.bodies.get(b) else { return 0.0 };
        let (id, last) = (body.id, body.last);
        let mut groups = split(&body.group.parts, &self.specs, &self.welds, &self.adjacent).into_iter();
        let (Some(main), Some(pose)) = (groups.next(), stage.world.pose(id)) else { return 0.0 };
        if let Some(body) = self.bodies.get_mut(b) {
            body.group = main;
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
            let density = piece.mass / (size.x * size.y * size.z);
            let centre = pose.transform_point(piece.centre);
            let r = centre - pose.position;
            let mut desc = BodyDesc::dynamic(
                cuboid(size.x, size.y, size.z),
                Material { density: KilogramsPerCubicMeter::new(density), ..Material::STEEL },
                Pose::new(centre, pose.rotation),
            );
            desc.velocity = last.0 + last.1.cross(r);
            desc.angular_velocity = last.1;
            let id = stage.world.add_body(&desc);
            self.bodies.push(Body { id, group: piece, last });
            self.pieces += 1;
        }
        started.elapsed().as_secs_f64() * 1e3
    }
}

impl Part for Train {
    fn control(&mut self, stage: &mut Stage, t: f64, _: u64) -> bool {
        let g = stage.world.settings().gravity;
        let motions: Vec<Motion> = self
            .bodies
            .iter_mut()
            .map(|b| {
                let (v, w) = stage.world.velocity(b.id).unwrap_or_default();
                let rotation = stage.world.pose(b.id).map_or(kn_math::DQuat::IDENTITY, |p| p.rotation);
                let (accel, alpha) = ((v - b.last.0) / self.dt, (w - b.last.1) / self.dt);
                b.last = (v, w);
                Motion { rotation, accel, omega: w, alpha }
            })
            .collect();
        let groups: Vec<Group> = self.bodies.iter().map(|b| b.group.clone()).collect();
        // The tree's loads are computed every step for their cost, but they break nothing: without the supports'
        // reactions a group's tree root carries its whole weight, and the first run broke the train into 5,933
        // pieces in two steps (issue to follow: member stress in rigid groups needs the core).
        self.over = ratios(&groups, &motions, &self.specs, &self.welds, g).iter().filter(|r| r.1 >= 1.0).count();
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
            self.times[1] = self.resplit(stage, 0);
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
            let ms = self.resplit(stage, b);
            self.times[2] = kn_math::det::max(self.times[2], ms);
        }
        if let Some(lead) = self.bodies.first().map(|b| b.id)
            && let Some(p) = stage.world.pose(lead)
        {
            let pull = PULL * kn_math::det::min(t / 2.0, 1.0);
            stage.world.apply_force(lead, DVec3::new(pull, 0.0, 0.0), p.position);
        }
        false
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        (self.bodies.len(), self.joints, 0, 0)
    }

    fn status(&self, _: &Stage) -> String {
        let [grouped, edit, split] = self.times;
        format!(
            "train: {} parts in {} groups (grouped in {grouped:.1} ms), edit re-split {edit:.2} ms, worst break \
             re-split {split:.2} ms, {} welds broken, {} pieces off, {} tree welds past ultimate (not broken)",
            self.specs.len(),
            self.bodies.len(),
            self.broken,
            self.pieces,
            self.over
        )
    }
}
