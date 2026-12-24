//! A reduced tree worked out from a vehicle's own bodies and joints ([`ReducedTree::of`]).

use std::collections::BTreeMap;

use kn_math::{DVec3, UnionFind};
use kn_physics::{BodyId, Export, JointDesc, JointExport, JointId, JointKind, Pose, World};

use super::{Group, Path, ReduceError, ReducedTree, Stand, Steer, Strut, Table, Tie, Vehicle, Wheel};
use crate::linkage::{Hub, Linkage, Part, Pin, Twist};

/// How far apart a travel's force is read, m, and how far from where the vehicle stands at most.
const APART: f64 = 0.01;
const FARTHEST: f64 = 0.5;
/// The travel a stiffness is read over, m.
const NUDGE: f64 = 1e-4;
/// The stiffness between two wheels below which neither feels the other, as a share of their own.
const TIED: f64 = 1e-4;

/// The vehicle's parts sorted: which are one with its frame, and each hub's carrier.
struct Sorted {
    /// Each body that hangs from the frame but for its wheels, and whether it is one with it.
    on: BTreeMap<usize, bool>,
    /// Each hub.
    hubs: Vec<OnCarrier>,
}

/// A hub on the body that carries it: its joint, and its hinge's place and axis on that body, with how far under it its
/// wheel stands, m.
#[derive(Clone, Copy)]
struct OnCarrier {
    joint: JointId,
    carrier: usize,
    point: DVec3,
    axle: DVec3,
    radius: f64,
    /// 1 where the hinge's load is the one on this body, −1 where it is the one on the wheel.
    sign: f64,
}

impl Vehicle {
    fn has_hub(&self, id: &JointId) -> bool {
        self.wheels.iter().any(|w| w.hub == *id)
    }
}

impl ReducedTree {
    /// The reduced tree of `vehicle` as it stands in `world`, its springs' stiffness and its parts' share of each
    /// travel taken there: on its wheels, at rest or near it.
    ///
    /// # Errors
    ///
    /// [`ReduceError::NotAHub`] and [`ReduceError::NoTravel`].
    pub fn of(world: &World, vehicle: &Vehicle) -> Result<Self, ReduceError> {
        let model = world.export();
        let ids: BTreeMap<usize, BodyId> = world.bodies().map(|b| (b.index(), b)).collect();
        let sorted = Sorted::of(&model, vehicle)?;
        let frame = pose(&model, vehicle.frame.index());
        let gravity = frame.rotation.inverse() * world.settings().gravity;
        let up = if gravity.length() > 0.0 { -gravity.normalize() } else { DVec3::Y };
        let mut out =
            Self { frame: vehicle.frame, groups: Vec::new(), struts: Vec::new(), ties: Vec::new(), out: None };
        for bodies in groups(&model, vehicle, &sorted) {
            let mut linkage = linkage(&model, vehicle, &sorted, &bodies);
            let mut hubs = Vec::new();
            for h in &sorted.hubs {
                if let Some(part) = bodies.iter().position(|&b| b == h.carrier) {
                    linkage.hubs.push(Hub { part, point: h.point, axis: up });
                    hubs.push(*h);
                }
            }
            // A linkage that is its wheels' carriers alone has nothing to be done without.
            if hubs.is_empty() || bodies.len() == hubs.len() {
                continue;
            }
            let indices = bodies;
            let bodies: Vec<BodyId> = indices.iter().filter_map(|b| ids.get(b).copied()).collect();
            let steers = steers(&model, vehicle, &sorted, &indices);
            out.add((linkage, steers), &bodies, &hubs)?;
        }
        Ok(out)
    }

    /// Adds one linkage with its hubs' struts and what ties them.
    fn add(
        &mut self,
        (mut linkage, steers): (Linkage, Vec<Steer>),
        bodies: &[BodyId],
        hubs: &[OnCarrier],
    ) -> Result<(), ReduceError> {
        let stands = linkage.read();
        let first = hubs.first().map(|h| h.joint).ok_or(ReduceError::Not)?;
        // Each wheel's travel is along the way it goes from here, not straight up.
        let motions = linkage.motions(&stands).ok_or(ReduceError::NoTravel(first))?;
        let mut ways = Vec::new();
        for ((hub, v), h) in linkage.hubs.iter_mut().zip(&motions).zip(hubs) {
            let (up, way) = (hub.axis, h.way(hub, &stands, v));
            if (way.dot(up) - 1.0).abs() > 1e-6 {
                return Err(ReduceError::NoTravel(h.joint));
            }
            hub.axis = up * way.length();
            ways.push(way.normalize());
        }
        let motions = linkage.motions(&stands).ok_or(ReduceError::NoTravel(first))?;
        let travels = linkage.travels(&stands);
        let damping = linkage.damping(&stands, &motions);
        let base = self.struts.len();
        // How the forces change with each hub's travel, by its difference about where it stands.
        let mut slopes = Vec::new();
        for (h, on) in hubs.iter().enumerate() {
            let at =
                |d: f64| push_at(&linkage, &stands, &nudged(&travels, h, d)).ok_or(ReduceError::NoTravel(on.joint));
            let (above, below) = (at(NUDGE)?, at(-NUDGE)?);
            slopes.push(above.iter().zip(&below).map(|(a, b)| (b - a) / (2.0 * NUDGE)).collect::<Vec<f64>>());
        }
        let of = |m: &[Vec<f64>], i: usize, j: usize| m.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
        for (h, ((hub, on), &axis)) in linkage.hubs.iter().zip(hubs).zip(&ways).enumerate() {
            let (push, path) = swept(&linkage, &stands, &travels, h, axis);
            let travel = travels.get(h).copied().unwrap_or(0.0);
            let stiffness = kn_math::det::max(of(&slopes, h, h), 0.0);
            let free = if stiffness > 0.0 { travel + push.at(travel) / stiffness } else { travel };
            let (load, lean) = share(&linkage, &motions, h, axis);
            let carrier = bodies.get(hub.part).copied().ok_or(ReduceError::NoTravel(on.joint))?;
            self.struts.push(Strut {
                hub: on.joint,
                carrier,
                sign: on.sign,
                point: hub.point,
                axis,
                reads: hub.axis,
                free,
                stiffness,
                damping: of(&damping, h, h),
                push,
                path,
                lean,
                load,
            });
        }
        for i in 0..hubs.len() {
            for j in (0..hubs.len()).filter(|&j| j != i) {
                // The force on `i` as `j` travels: `slopes` holds, for each nudged hub, every hub's change.
                let (stiffness, damping) = (of(&slopes, j, i), of(&damping, i, j));
                let own = |m: &[Vec<f64>]| kn_math::det::max(of(m, i, i), of(m, j, j));
                if stiffness.abs() > TIED * own(&slopes) || damping.abs() > TIED * own(&self.dampings(base)) {
                    let from = travels.get(j).copied().unwrap_or(0.0);
                    self.ties.push(Tie { on: base + i, by: base + j, from, stiffness, damping });
                }
            }
        }
        let struts = (base..self.struts.len()).collect();
        self.groups.push(Group { linkage, bodies: bodies.to_vec(), struts, steers });
        Ok(())
    }

    /// The struts' own damping from the `base`th on, as a diagonal.
    fn dampings(&self, base: usize) -> Vec<Vec<f64>> {
        let own: Vec<f64> = self.struts.iter().skip(base).map(|s| s.damping).collect();
        own.iter().enumerate().map(|(i, &c)| (0..own.len()).map(|j| if i == j { c } else { 0.0 }).collect()).collect()
    }
}

impl Sorted {
    fn of(model: &Export, vehicle: &Vehicle) -> Result<Self, ReduceError> {
        let n = model.bodies.len();
        let still = |id: &JointId, j: &JointExport| vehicle.held.contains(id) || j.desc.kind == JointKind::Fixed;
        let (mut hangs, mut one) = (UnionFind::new(n), UnionFind::new(n));
        for (id, j) in model.joints.iter().filter(|(id, _)| !vehicle.has_hub(id)) {
            // A static body joins nothing through itself.
            if model.bodies.get(j.parent).is_none_or(|b| b.fixed) || model.bodies.get(j.child).is_none_or(|b| b.fixed) {
                continue;
            }
            hangs.join(j.parent, j.child);
            if still(id, j) {
                one.join(j.parent, j.child);
            }
        }
        let frame = vehicle.frame.index();
        let (root, whole) = (hangs.find(frame), one.find(frame));
        let on: BTreeMap<usize, bool> =
            (0..n).filter(|&b| hangs.find(b) == root).map(|b| (b, one.find(b) == whole)).collect();
        let mut hubs = Vec::new();
        for &Wheel { hub: id, radius } in &vehicle.wheels {
            let j = model.joints.iter().find(|(k, _)| *k == id).map(|(_, j)| j).ok_or(ReduceError::NotAHub(id))?;
            let d = &j.desc;
            let (carrier, point, turn, sign) = match (on.contains_key(&j.parent), on.contains_key(&j.child)) {
                (true, false) => (j.parent, d.anchor_parent, d.frame_parent, -1.0),
                (false, true) => (j.child, d.anchor_child, d.frame_child, 1.0),
                _ => return Err(ReduceError::NotAHub(id)),
            };
            hubs.push(OnCarrier { joint: id, carrier, point, axle: turn * DVec3::X, radius: radius.value(), sign });
        }
        Ok(Self { on, hubs })
    }
}

/// The bodies between the frame and the wheels, each linkage's by itself: joined without going through the frame.
fn groups(model: &Export, vehicle: &Vehicle, sorted: &Sorted) -> Vec<Vec<usize>> {
    let loose = |b: usize| sorted.on.get(&b) == Some(&false);
    let mut sets = UnionFind::new(model.bodies.len());
    for (_, j) in model.joints.iter().filter(|(id, j)| !vehicle.has_hub(id) && loose(j.parent) && loose(j.child)) {
        sets.join(j.parent, j.child);
    }
    let mut out: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for b in sorted.on.keys().copied().filter(|&b| loose(b)) {
        out.entry(sets.find(b)).or_default().push(b);
    }
    out.into_values().collect()
}

/// The linkage of `bodies`, in the frame's axes as it stands now; a joint held still is a weld there.
fn linkage(model: &Export, vehicle: &Vehicle, sorted: &Sorted, bodies: &[usize]) -> Linkage {
    let from = pose(model, vehicle.frame.index()).inverse();
    let mut out = Linkage::default();
    for b in bodies.iter().filter_map(|&b| model.bodies.get(b)) {
        out.parts.push(Part { mass: b.mass, inertia: b.inertia, pose: from.compose(&b.pose) });
    }
    let part = |b: usize| bodies.iter().position(|&x| x == b);
    for (id, j) in pinned(model, vehicle, sorted, bodies) {
        let (parent, child) = (part(j.parent), part(j.child));
        let mut desc = j.desc;
        let (a, b) = (pose(model, j.parent), pose(model, j.child));
        let meet = a.inverse().compose(&b).compose(&Pose::new(desc.anchor_child, desc.frame_child));
        if vehicle.held.contains(id) {
            let (anchor_parent, frame_parent) = (meet.position, meet.rotation);
            desc = JointDesc { kind: JointKind::Fixed, anchor_parent, frame_parent, ..desc };
        } else if matches!(desc.kind, JointKind::Bushing(_)) {
            // It turns about where its rubber holds it now.
            desc.anchor_parent = meet.position;
        }
        // A side on the frame: from its body's own axes to the frame's.
        if parent.is_none() {
            let on = from.compose(&a).compose(&Pose::new(desc.anchor_parent, desc.frame_parent));
            (desc.anchor_parent, desc.frame_parent) = (on.position, on.rotation);
        }
        if child.is_none() {
            let on = from.compose(&b).compose(&Pose::new(desc.anchor_child, desc.frame_child));
            (desc.anchor_child, desc.frame_child) = (on.position, on.rotation);
        }
        out.pins.push(Pin { parent, child, desc });
    }
    out
}

/// The joints of the linkage of `bodies`, in the order of its pins: each with a body of it, and the vehicle's.
fn pinned<'a>(
    model: &'a Export,
    vehicle: &'a Vehicle,
    sorted: &'a Sorted,
    bodies: &'a [usize],
) -> impl Iterator<Item = &'a (JointId, JointExport)> {
    let ours = |j: &JointExport| bodies.contains(&j.parent) || bodies.contains(&j.child);
    let whole = |j: &JointExport| sorted.on.contains_key(&j.parent) && sorted.on.contains_key(&j.child);
    model.joints.iter().filter(move |(id, j)| !vehicle.has_hub(id) && ours(j) && whole(j))
}

/// The held slides and hinges that carry an end of the linkage of `bodies`: each between the frame and a body that some
/// of its joints hold to.
fn steers(model: &Export, vehicle: &Vehicle, sorted: &Sorted, bodies: &[usize]) -> Vec<Steer> {
    let from = pose(model, vehicle.frame.index()).inverse();
    let mut out = Vec::new();
    for (id, j) in model.joints.iter().filter(|(id, _)| vehicle.held.contains(id)) {
        // The side that moves, and which way it goes as the joint does.
        let (moves, still, way) = if j.child == vehicle.frame.index() {
            (j.parent, Pose::new(j.desc.anchor_child, j.desc.frame_child), -1.0)
        } else {
            (j.child, Pose::new(j.desc.anchor_parent, j.desc.frame_parent), 1.0)
        };
        let base = if way > 0.0 { j.parent } else { j.child };
        let at = from.compose(&pose(model, base)).compose(&still);
        let about = match j.desc.kind {
            JointKind::Slider { .. } => None,
            JointKind::Hinge { .. } => Some(at.position),
            _ => continue,
        };
        let pins: Vec<(usize, bool)> = pinned(model, vehicle, sorted, bodies)
            .enumerate()
            .filter(|(_, (_, p))| (p.parent == moves) != (p.child == moves))
            .map(|(k, (_, p))| (k, p.parent == moves))
            .collect();
        if !pins.is_empty() {
            let read = position(model, j);
            out.push(Steer {
                joint: *id,
                read,
                set: read,
                axis: at.rotation * DVec3::X * way,
                about,
                pins,
                arms: Vec::new(),
                felt: None,
            });
        }
    }
    out
}

/// How far along or round its axis a slide or a hinge stands.
fn position(model: &Export, j: &JointExport) -> f64 {
    let parent = pose(model, j.parent).compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
    let child = pose(model, j.child).compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
    if matches!(j.desc.kind, JointKind::Slider { .. }) {
        (child.position - parent.position).dot(parent.rotation * DVec3::X)
    } else {
        kn_math::angle_about(parent.rotation.inverse() * child.rotation, DVec3::X)
    }
}

/// The mass hub `h`'s travel moves past its carrier's own, by the linkage's kinetic energy, each other hub's share of
/// it lumped in (less than none for a carrier that turns on a hinge of the frame's); and what the parts weigh in it
/// past that (module documentation).
fn share(linkage: &Linkage, motions: &[Vec<Twist>], h: usize, axis: DVec3) -> (f64, DVec3) {
    let Some((own, hub)) = motions.get(h).zip(linkage.hubs.get(h)) else { return (0.0, DVec3::ZERO) };
    let (mut mass, mut weight) = (0.0, DVec3::ZERO);
    for (p, (part, v)) in linkage.parts.iter().zip(own).enumerate() {
        for other in motions.iter().filter_map(|m| m.get(p)) {
            let r = part.pose.rotation.inverse();
            mass += part.mass * v.carry.dot(other.carry) + (r * v.turn).dot(part.inertia * (r * other.turn));
        }
        weight += v.carry * part.mass;
    }
    let carrier = linkage.parts.get(hub.part).map_or(0.0, |p| p.mass);
    (mass - carrier, weight - axis * mass)
}

/// The travels with hub `h`'s moved by `d`.
fn nudged(travels: &[f64], h: usize, d: f64) -> Vec<f64> {
    travels.iter().enumerate().map(|(i, t)| if i == h { t + d } else { *t }).collect()
}

/// The linkage's push on each hub with the hubs at `travels`.
fn push_at(linkage: &Linkage, from: &[Pose], travels: &[f64]) -> Option<Vec<f64>> {
    let poses = linkage.at(from, travels)?;
    Some(linkage.push(&poses, &linkage.motions(&poses)?))
}

/// At every travel its joints' limits let hub `h` have, the other hubs where they stand: the linkage's push on it, and
/// how its carrier goes there past a slide along `axis`.
fn swept(linkage: &Linkage, stands: &[Pose], travels: &[f64], h: usize, axis: DVec3) -> (Table, Path) {
    let from = travels.get(h).copied().unwrap_or(0.0);
    let read = |poses: &[Pose]| {
        let motions = linkage.motions(poses)?;
        let hub = linkage.hubs.get(h)?;
        let (stood, now, v) = (stands.get(hub.part)?, poses.get(hub.part)?, motions.get(h)?.get(hub.part)?);
        let (was, at) = (stood.transform_point(hub.point), now.transform_point(hub.point));
        let stand = Stand {
            lean: kn_math::rotation_vector(now.rotation * stood.rotation.inverse()),
            aside: at - was - axis * (at.dot(hub.axis) - from),
            spin: v.turn,
            strays: v.at(now.rotation * hub.point) - axis,
        };
        Some((linkage.push(poses, &motions).get(h).copied()?, stand))
    };
    let go = |way: f64| {
        let mut poses = stands.to_vec();
        let mut out = Vec::new();
        let mut far = 0.0;
        while far < FARTHEST {
            far += APART;
            let aim = nudged(travels, h, way * far);
            let Some(next) = linkage.at(&poses, &aim).filter(|p| linkage.within(p)) else { break };
            let Some(now) = read(&next) else { break };
            out.push(now);
            poses = next;
        }
        out
    };
    let mut values = go(-1.0);
    let first = from - values.iter().fold(0.0, |sum, _| sum + APART);
    values.reverse();
    values.extend(read(stands));
    values.extend(go(1.0));
    let (push, at) = values.into_iter().unzip();
    (Table { first, step: APART, values: push }, Path { first, step: APART, at })
}

impl OnCarrier {
    /// The way across the vehicle at its hub, along its axle where the vehicle stands at `stands`, and the way up.
    fn across(&self, hub: &Hub, stands: &[Pose]) -> (DVec3, DVec3) {
        let up = hub.axis.normalize_or_zero();
        let axle = stands.get(hub.part).map_or(DVec3::ZERO, |p| p.rotation * self.axle);
        ((axle - up * axle.dot(up)).normalize_or_zero(), up)
    }

    /// The way its wheel goes in the motion `v`: as its hinge does, but across the vehicle, along its axle, as the
    /// point it stands on.
    fn way(&self, hub: &Hub, stands: &[Pose], v: &[Twist]) -> DVec3 {
        let (Some(pose), Some(v)) = (stands.get(hub.part), v.get(hub.part)) else { return DVec3::ZERO };
        let (across, up) = self.across(hub, stands);
        v.at(pose.rotation * hub.point) + across * v.turn.cross(up * -self.radius).dot(across)
    }
}

/// Body `b`'s pose.
fn pose(model: &Export, b: usize) -> Pose {
    model.bodies.get(b).map_or(Pose::IDENTITY, |b| b.pose)
}
