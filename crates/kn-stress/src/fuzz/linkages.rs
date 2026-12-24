//! The fuzzer's linkages: a frame's members on hinges and slides that rub, with stops, and on their joints and between them what a machine's builder hangs there as external rows, springs, stops of any stiffness, dampers and
//! gears. Nothing in one gives energy but what its springs hold, so its energy and theirs never grow.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, CouplingDesc, ExternalKind, ExternalRowId, JointDesc, JointFriction, JointId, JointKind,
    JointMotion, Material, Pose, RowSide, World,
};
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use super::Trial;
use super::physics::{WorldTrial, built, grounded, off};
use crate::hash::Hasher;
use crate::rig::cuboid;
use crate::rng::Rng;

/// A member and its far end.
type Member = (BodyId, DVec3);
/// A joint, the member it carries and how much of its turning that feels.
pub(super) type Turns = (JointId, BodyId, f64);

/// The share of its energy a linkage may gain: its rows and its joints only take. The substep's own error is in it: a few
/// in a thousand gain 5 to 10 % over tens of steps, turning fast on springs with no damper (decisions §865). One that is
/// flung gains many times what it had.
const GAIN: f64 = 0.15;

/// Where a row's length is read.
#[derive(Clone, Copy, Debug)]
enum On {
    /// A joint's angle or travel.
    Joint(JointId),
    /// The way between two bodies' points, each in its body's own axes.
    Between([(BodyId, DVec3); 2]),
}

/// A spring, a stop or a damper: `F = −k (x − rest) − c ẋ` within its bounds.
#[derive(Clone, Copy, Debug)]
pub(super) struct Part {
    on: On,
    stiffness: f64,
    damping: f64,
    rest: f64,
    /// Whether it pulls and whether it pushes: a stop does one.
    ways: [bool; 2],
}

/// A linkage under test.
pub(super) struct Linkage {
    of: WorldTrial,
    parts: Vec<(Part, ExternalRowId)>,
    joints: Vec<JointId>,
    most: f64,
    scale: f64,
    made: String,
}

/// The way from the first point to the second and its length.
fn way(world: &World, ends: [(BodyId, DVec3); 2]) -> Option<(DVec3, f64, [DVec3; 2])> {
    let [a, b] = ends.map(|(body, point)| world.pose(body).map(|p| p.transform_point(point)));
    let (a, b) = (a?, b?);
    let length = (b - a).length();
    (length > 1e-6).then(|| ((b - a) / length, length, [a, b]))
}

impl Part {
    /// How long it is, and its row's sides.
    fn read(&self, world: &World) -> Option<(f64, Vec<RowSide>)> {
        match self.on {
            On::Joint(joint) => {
                let at = match world.joint_motion(joint)? {
                    JointMotion::Turning { angle, .. } => angle.value(),
                    JointMotion::Sliding { travel, .. } => travel.value(),
                };
                Some((at, vec![RowSide::Joint { joint, j: DVec3::X }]))
            }
            On::Between(ends) => {
                let (dir, length, [a, b]) = way(world, ends)?;
                let side = |body, force, point| RowSide::Body { body, force, point, moment: DVec3::ZERO };
                Some((length, vec![side(ends[0].0, -dir, a), side(ends[1].0, dir, b)]))
            }
        }
    }

    /// Its force's kind where it is `past` its rest.
    fn kind(&self, past: f64) -> ExternalKind {
        let [pulls, pushes] = self.ways;
        ExternalKind::Compliant {
            stiffness: self.stiffness,
            damping: self.damping,
            position: past,
            least: if pulls { f64::NEG_INFINITY } else { 0.0 },
            most: if pushes { f64::INFINITY } else { 0.0 },
        }
    }

    /// Sets its row for a step.
    fn set(&self, row: ExternalRowId, world: &mut World) {
        if let Some((at, sides)) = self.read(world) {
            world.set_external_row_sides(row, &sides);
            world.set_external_row(row, self.kind(at - self.rest));
        }
    }

    /// What it holds, J.
    fn holds(&self, world: &World) -> f64 {
        let past = self.read(world).map_or(0.0, |(at, _)| at - self.rest);
        let [pulls, pushes] = self.ways;
        if past > 0.0 && pulls || past < 0.0 && pushes { 0.5 * self.stiffness * past * past } else { 0.0 }
    }
}

/// A member of any real size and its joint to `onto`, at `at`.
fn member(
    rng: &mut Rng,
    world: &mut World,
    (onto, at): (BodyId, DVec3),
) -> Result<(BodyId, JointId, DVec3, f64, String), String> {
    let kg = rng.log_range(0.5, 2e3);
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    let axis = rng.one(DVec3::Z, &axes);
    let slides = rng.chance(0.4);
    let long = rng.log_range(0.1, 2.0);
    let side = (kg / Material::STEEL.density.value() / long).sqrt().max(5e-3);
    let along = rng.one(DVec3::X, &[-DVec3::Y, DVec3::Z, -DVec3::X]);
    let size = along.abs() * long + (DVec3::ONE - along.abs()) * side;
    let centre = at + along * (0.5 * long * if slides { rng.range(0.0, 1.0) } else { 1.0 });
    let spin = if slides { DVec3::ZERO } else { axis * rng.range(-10.0, 10.0) };
    let still = rng.chance(0.4);
    let body = BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::at(centre));
    let own = if slides { axis * rng.range(-10.0, 10.0) } else { spin.cross(centre - at) };
    let carried = world
        .velocity(onto)
        .map_or(DVec3::ZERO, |(v, w)| v + w.cross(centre - world.pose(onto).map_or(DVec3::ZERO, |p| p.position)));
    let turned = world.velocity(onto).map_or(DVec3::ZERO, |(_, w)| w);
    let times = if still { 0.0 } else { 1.0 };
    let body = BodyDesc { velocity: carried + own * times, angular_velocity: turned + spin * times, ..body };
    let body = built(world, &body)?;
    let from = world.pose(onto).map_or(at, |p| p.inverse().transform_point(at));
    let stops = rng.chance(0.4) && !off("LIMITS");
    let far = rng.log_range(0.05, 1.5);
    let kind = if slides {
        JointKind::Slider { limits: stops.then(|| [-far, far].map(Meters::new)) }
    } else {
        JointKind::Hinge { limits: stops.then(|| [-far, far].map(Radians::new)) }
    };
    let joint = world
        .add_joint(onto, body, &JointDesc::new(kind, from, at - centre, axis))
        .map_err(|e| format!("no joint: {e:?}"))?;
    let mut rubs = 0.0;
    let (rubbing, share) = (rng.chance(0.6), rng.log_range(0.01, 5.0));
    if rubbing && !off("RUBS") {
        rubs = kg * 9.81 * share;
        let friction = JointFriction { force: Newtons::new(rubs), torque: NewtonMeters::new(rubs * long * 0.1) };
        world.set_joint_friction(joint, friction);
    }
    let what = if slides { "slides" } else { "turns" };
    let end = at + along * long;
    Ok((
        body,
        joint,
        end,
        felt(world, body, (at, axis, slides)),
        format!("{kg:.1} kg {long:.2} m {what} on {axis:.0}, stops {stops} {far:.2}, rubs {rubs:.0}"),
    ))
}

/// What a member weighs on its own joint, kg or, about the hinge's axis through it, kg·m².
fn felt(world: &World, body: BodyId, (at, axis, slides): (DVec3, DVec3, bool)) -> f64 {
    let (Some(m), Some(p)) = (world.mass(body), world.pose(body)) else { return 1.0 };
    if slides {
        return m.mass.value();
    }
    let [x, y, z] = m.inertia.map(|i| i.value());
    let arm = p.position - at;
    (axis * axis).dot(DVec3::new(x, y, z)) + m.mass.value() * (arm - axis * arm.dot(axis)).length_squared()
}

/// The most two geared joints' own inertias may differ by, each felt through the gear: a gear on parts a million apart is to
/// the solve the same row as whatever else stands on the light one (`kn-constraint` `dense.rs`, `DEPENDENT`).
const GEARED: f64 = 1e5;

/// How far the way that a row between two bodies acts along may turn a step, rad: the row stands along the one it had at
/// the step's start.
const TURNS: f64 = 0.1;

/// What a joint's coordinate feels a member's weight as, kg or kg·m².
fn weighs(world: &World, body: BodyId, joint: JointId) -> f64 {
    let Some(m) = world.mass(body) else { return 1.0 };
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { .. }) => m.inertia.iter().map(|i| i.value()).fold(1e-6, kn_math::det::max),
        _ => m.mass.value(),
    }
}

/// A random linkage.
pub(super) fn linkage(rng: &mut Rng) -> Result<Linkage, String> {
    let mut world = grounded(rng)?;
    let high = DVec3::Y * rng.range(8.0, 12.0);
    let frame = built(&mut world, &BodyDesc::fixed(cuboid(0.1, 0.1, 0.1), Material::STEEL, Pose::at(high)))?;
    let mut members: Vec<(BodyId, DVec3)> = vec![(frame, high)];
    let (mut bodies, mut joints, mut made) = (Vec::new(), Vec::new(), String::new());
    for _ in 0..=rng.below(6) {
        let onto = members.get(rng.below(members.len())).copied().unwrap_or((frame, high));
        let (body, joint, end, feels, what) = member(rng, &mut world, onto)?;
        // Members pass one another, as a linkage's bars lie side by side.
        for &(other, _) in &members {
            world.ignore_contacts(other, body);
        }
        made += &format!("\n  {what} from {}", members.iter().position(|m| m.0 == onto.0).unwrap_or(0));
        members.push((body, end));
        bodies.push(body);
        joints.push((joint, body, feels));
    }
    let parts = hung(rng, &mut world, (&members, &joints), &mut made)?;
    geared(rng, &mut world, &joints, &mut made);
    Ok(finished(world, bodies, joints, parts, made))
}

/// Springs, stops and dampers on some of its joints and between some of its members, let go near where they rest; what
/// each is goes into `made`.
pub(super) fn hung(
    rng: &mut Rng,
    world: &mut World,
    (members, joints): (&[Member], &[Turns]),
    made: &mut String,
) -> Result<Vec<(Part, ExternalRowId)>, String> {
    let step = world.settings().step.value();
    let first = members.first().copied().ok_or("no member")?;
    let mut parts = Vec::new();
    for drawn in 0..=rng.below(5) {
        let (joint, body, _) = joints.get(rng.below(joints.len())).copied().ok_or("no member")?;
        let (on, weight) = if rng.chance(0.65) || members.len() < 3 || off("BETWEEN") {
            (On::Joint(joint), weighs(world, body, joint))
        } else {
            let two = [(); 2].map(|()| members.get(rng.below(members.len())).copied().unwrap_or(first));
            if two[0].0 == two[1].0 {
                continue;
            }
            let ends = two.map(|(b, end)| (b, world.pose(b).map_or(DVec3::ZERO, |p| p.inverse().transform_point(end))));
            if way(world, ends).is_none_or(|(_, length, _)| length < 0.05) {
                continue;
            }
            // The lighter of the two says how fast it beats.
            let kg = two.iter().filter_map(|&(b, _)| world.mass(b)).map(|m| m.mass.value()).filter(|&m| m > 0.0);
            (On::Between(ends), kg.fold(f64::INFINITY, kn_math::det::min))
        };
        // From a soft spring to a stop that a step meets a thousand times over; between two bodies no stiffer than a step follows, as
        // its row stands along the way it had at the step's start.
        let most = if matches!(on, On::Between(_)) { 0.5 } else { 1e3 };
        let beats = rng.log_range(0.02, most);
        let stiffness = weight * (beats / step) * (beats / step);
        let damping = if rng.chance(0.5) { 0.0 } else { 2.0 * rng.range(0.0, 1.0) * (stiffness * weight).sqrt() };
        let ways = rng.one([true, true], &[[true, false], [false, true]]);
        let part = Part { on, stiffness, damping, rest: 0.0, ways };
        let Some((at, sides)) = part.read(world) else { continue };
        // A stop stands off a little; a spring is let go up to a few millimetres from its rest, and the stiffer the less.
        let stretch = 0.02 / beats.max(1.0);
        let gap = if ways == [true, true] { rng.range(-stretch, stretch) } else { rng.range(0.0, 0.1) };
        let rest = at + if ways[1] { -gap } else { gap };
        let part = Part { rest, ..part };
        // A spring that beats faster than the step and is asked for no damping rings on, as it says it will.
        let mean = rng.chance(0.2) && (beats < 2.0 || ways != [true, true]);
        if off("ROWS") || off(&format!("DROP{drawn}")) {
            continue;
        }
        let row = world.add_external_row(&sides, part.kind(at - rest)).map_err(|e| format!("no row: {e:?}"))?;
        world.average_external_row(row, mean);
        if matches!(on, On::Between(_)) && !off("LINE") {
            world.follow_external_row(row, true);
        }
        *made += &format!(
            "\n  row {on:?}: k {stiffness:.2e} ({beats:.2} rad a step), c {damping:.2e}, {ways:?}, mean {mean}, off by {:.4}",
            at - rest
        );
        parts.push((part, row));
    }
    Ok(parts)
}

/// Gears two of its joints together, sometimes.
pub(super) fn geared(rng: &mut Rng, world: &mut World, joints: &[Turns], made: &mut String) {
    if joints.len() > 1 && rng.chance(0.3) && !off("GEARS") {
        let (a, b) = (rng.below(joints.len()), rng.below(joints.len()));
        if let (true, Some(&(a, _, light)), Some(&(b, _, heavy))) = (a != b, joints.get(a), joints.get(b)) {
            let ratio = rng.log_range(0.1, 10.0);
            let apart = light * ratio * ratio / heavy;
            if apart < GEARED
                && apart * GEARED > 1.0
                && world.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (b, ratio)] }).is_ok()
            {
                *made += &format!("\n  gear {ratio:.2}");
            }
        }
    }
}

/// The linkage ready to run, from where it stands.
pub(super) fn finished(
    world: World,
    bodies: Vec<BodyId>,
    joints: Vec<Turns>,
    parts: Vec<(Part, ExternalRowId)>,
    made: String,
) -> Linkage {
    let mut of = WorldTrial::new(world, bodies);
    of.driven = true;
    of.any_speed();
    let joints = joints.into_iter().map(|(j, ..)| j).collect();
    let mut l = Linkage { of, parts, joints, most: 0.0, scale: 0.0, made };
    l.most = l.has();
    l.scale = l.of.scale() + l.holds();
    l
}

impl Linkage {
    fn holds(&self) -> f64 {
        self.parts.iter().map(|(p, _)| p.holds(&self.of.world)).sum()
    }

    /// Whether the way that a row between two bodies acts along turns over [`TURNS`] a step.
    fn whirls(&self) -> bool {
        let world = &self.of.world;
        let step = world.settings().step.value();
        let goes = |(b, at): (BodyId, DVec3)| {
            let (Some(p), Some((v, w))) = (world.pose(b), world.velocity(b)) else { return DVec3::ZERO };
            v + w.cross(p.rotation * at)
        };
        let turns = |ends: [(BodyId, DVec3); 2]| {
            let Some((along, length, _)) = way(world, ends) else { return true };
            (goes(ends[1]) - goes(ends[0])).cross(along).length() * step > TURNS * length
        };
        self.parts.iter().any(|(p, _)| matches!(p.on, On::Between(ends) if turns(ends)))
    }

    /// Its energy and its springs', J.
    fn has(&self) -> f64 {
        self.of.energy() + self.holds()
    }
}

impl Trial for Linkage {
    fn step(&mut self, step: u32) -> Result<(), String> {
        if off("SAY") && step == 0 {
            let at: Vec<_> = self.joints.iter().map(|&j| self.of.world.joint_motion(j)).collect();
            println!("start: {:.2} J, {at:.4?}", self.most);
        }
        for &(part, row) in &self.parts {
            part.set(row, &mut self.of.world);
        }
        self.of.world.step();
        let has = self.has();
        if off("SAY") {
            let at: Vec<_> = self.joints.iter().map(|&j| self.of.world.joint_motion(j)).collect();
            let force: Vec<_> = self.parts.iter().map(|&(_, row)| self.of.world.external_row_force(row)).collect();
            println!("{step}: {has:.2} of {:.2} J, {at:.4?} {force:.1?}", self.most);
        }
        // A gear made while its joints run takes what brings them together in the first step.
        self.of.check().map_err(|e| format!("{e}; {}", self.made))?;
        // What a row off its way gave is no fault of the solve: weighed anew from where it stands.
        if self.whirls() {
            self.most = has;
            return Ok(());
        }
        if has > self.most + GAIN * kn_math::det::max(self.scale, self.most) {
            return Err(format!(
                "{has:.3} J, where it had {:.3}, of a scale of {:.3}; {}",
                self.most, self.scale, self.made
            ));
        }
        self.most = kn_math::det::min(self.most, has);
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        self.of.hash(h);
    }
}
