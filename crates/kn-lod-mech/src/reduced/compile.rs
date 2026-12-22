//! A reduced tree worked out from a vehicle's own bodies and joints ([`ReducedTree::of`]).

use std::collections::BTreeMap;

use kn_math::{DVec3, UnionFind};
use kn_physics::{BodyId, Export, JointDesc, JointExport, JointId, JointKind, Pose, World};

use super::{Group, ReduceError, ReducedTree, Strut, Table, Tie, Vehicle, Wheel};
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
    /// How far aside its load comes in for each radian it leans, m.
    crown: f64,
    /// 1 where the hinge's load is the one on this body, −1 where it is the one on the wheel.
    sign: f64,
}

impl Vehicle {
    fn has_hub(&self, id: &JointId) -> bool {
        self.wheels.iter().any(|w| w.hub == *id)
    }
}

impl ReducedTree {
    /// The reduced tree of `vehicle` as it stands in `world`, its springs' stiffness and its parts' share of each travel
    /// taken there: on its wheels, at rest or near it.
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
            let bodies: Vec<BodyId> = bodies.iter().filter_map(|b| ids.get(b).copied()).collect();
            out.add(linkage, &bodies, &hubs)?;
        }
        Ok(out)
    }

    /// Adds one linkage with its hubs' struts and what ties them.
    fn add(&mut self, mut linkage: Linkage, bodies: &[BodyId], hubs: &[OnCarrier]) -> Result<(), ReduceError> {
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
            let [push, bend, rolls] = swept(&linkage, &stands, &travels, (h, on));
            let travel = travels.get(h).copied().unwrap_or(0.0);
            let stiffness = kn_math::det::max(of(&slopes, h, h), 0.0);
            let free = if stiffness > 0.0 { travel + push.at(travel) / stiffness } else { travel };
            let (load, lean) = share(&linkage, &motions, h, axis);
            let carrier = bodies.get(hub.part).copied().ok_or(ReduceError::NoTravel(on.joint))?;
            self.struts.push(Strut {
                hub: on.joint,
                carrier,
                point: hub.point,
                axis,
                reads: hub.axis,
                free,
                stiffness,
                damping: of(&damping, h, h),
                push,
                across: on.across(hub, &stands).0 * on.sign,
                bend,
                above: on.across(hub, &stands).1 * on.sign,
                rolls,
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
        self.groups.push(Group { linkage, bodies: bodies.to_vec(), struts });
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
        for &Wheel { hub: id, radius, crown } in &vehicle.wheels {
            let j = model.joints.iter().find(|(k, _)| *k == id).map(|(_, j)| j).ok_or(ReduceError::NotAHub(id))?;
            let d = &j.desc;
            let (carrier, point, turn, sign) = match (on.contains_key(&j.parent), on.contains_key(&j.child)) {
                (true, false) => (j.parent, d.anchor_parent, d.frame_parent, -1.0),
                (false, true) => (j.child, d.anchor_child, d.frame_child, 1.0),
                _ => return Err(ReduceError::NotAHub(id)),
            };
            let (radius, crown) = (radius.value(), crown.value());
            hubs.push(OnCarrier { joint: id, carrier, point, axle: turn * DVec3::X, radius, crown, sign });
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
    for (id, j) in model.joints.iter().filter(|(id, _)| !vehicle.has_hub(id)) {
        let (parent, child) = (part(j.parent), part(j.child));
        if (parent.is_none() && child.is_none())
            || !sorted.on.contains_key(&j.parent)
            || !sorted.on.contains_key(&j.child)
        {
            continue;
        }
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

/// The mass hub `h`'s travel moves past its carrier's own, by the linkage's kinetic energy, each other hub's share of it
/// lumped in (less than none for a carrier that turns on a hinge of the frame's); and what the parts weigh in it past
/// that (module documentation).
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
/// how much more its wheel goes across the vehicle there, for each metre of travel, than where it stands, and how much its load
/// goes up by coming in to the side of it.
fn swept(linkage: &Linkage, stands: &[Pose], travels: &[f64], (h, on): (usize, &OnCarrier)) -> [Table; 3] {
    let read = |poses: &[Pose]| {
        let motions = linkage.motions(poses)?;
        let (hub, v) = linkage.hubs.get(h).zip(motions.get(h))?;
        let across = on.way(hub, poses, v).dot(on.across(hub, stands).0);
        Some([linkage.push(poses, &motions).get(h).copied()?, across, on.rolled(hub, (stands, poses), v)])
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
    let first = travels.get(h).copied().unwrap_or(0.0) - values.iter().fold(0.0, |sum, _| sum + APART);
    values.reverse();
    let here = read(stands);
    values.extend(here);
    values.extend(go(1.0));
    let from = here.map_or(0.0, |[_, across, _]| across);
    let table = |of: fn(&[f64; 3], f64) -> f64| Table {
        first,
        step: APART,
        values: values.iter().map(|v| of(v, from)).collect(),
    };
    [table(|v, _| v[0]), table(|v, from| v[1] - from), table(|v, _| v[2])]
}

impl OnCarrier {
    /// The way across the vehicle at its hub, along its axle where the vehicle stands at `stands`, and the way up.
    fn across(&self, hub: &Hub, stands: &[Pose]) -> (DVec3, DVec3) {
        let up = hub.axis.normalize_or_zero();
        let axle = stands.get(hub.part).map_or(DVec3::ZERO, |p| p.rotation * self.axle);
        ((axle - up * axle.dot(up)).normalize_or_zero(), up)
    }

    /// How far its load goes up, for each metre of the motion `v` with its linkage at the second of `poses`, by coming in to the
    /// side of its wheel that it leans to there: the lean times the way that side goes up as it leans on.
    fn rolled(&self, hub: &Hub, (stands, poses): (&[Pose], &[Pose]), v: &[Twist]) -> f64 {
        let (Some(pose), Some(v)) = (poses.get(hub.part), v.get(hub.part)) else { return 0.0 };
        let (across, up) = self.across(hub, stands);
        let lean = -(pose.rotation * self.axle).dot(up);
        self.crown * lean * v.turn.cross(across).dot(up)
    }

    /// The way its wheel goes in the motion `v`: as its hinge does, but across the vehicle, along its axle, as the point
    /// it stands on.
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
