//! Parts welded into rigid groups: the groups found by union-find over the unbroken welds, each group's spanning
//! tree of welds, and every weld's load recovered from its group's rigid motion by statics.
//!
//! A group moves as one rigid body, so each part's acceleration is the body's at the part,
//! `a_i = a + α × r + ω × (ω × r)`, and the weld nearest the group's root on the tree carries all the parts beyond
//! it: `F = Σ m_i (a_i − g)` and their moment about the weld (Newton's second law for the cut-off subtree; Meriam &
//! Kraige, *Engineering Mechanics: Dynamics*, 8th ed., section 4.2). A weld closing a cycle in the group carries
//! nothing in this model: the tree makes each group statically determinate, an upper bound on the tree welds'
//! loads.

use kn_math::{DQuat, DVec3};
use kn_physics::{JointLoad, Material, Section};
use kn_units::Meters;
use rayon::prelude::*;

/// A part: its centre in its group's body frame (m) and its mass (kg).
#[derive(Clone, Copy, Debug)]
pub(super) struct PartSpec {
    pub(super) at: DVec3,
    pub(super) mass: f64,
}

/// A weld between two parts: its axis in the body frame, its square section's side (m), and whether it is broken.
#[derive(Clone, Copy, Debug)]
pub(super) struct Weld {
    pub(super) a: usize,
    pub(super) b: usize,
    pub(super) axis: DVec3,
    pub(super) side: f64,
    pub(super) broken: bool,
}

/// One rigid group: its parts in breadth-first order from its first part, each part's parent (its index in
/// `parts`) and the weld to it (`None` for the root), its mass and its centre of mass in the body frame.
#[derive(Clone, Debug, Default)]
pub(super) struct Group {
    pub(super) parts: Vec<usize>,
    pub(super) up: Vec<Option<(usize, usize)>>,
    pub(super) mass: f64,
    pub(super) centre: DVec3,
}

/// The root of `i`'s set, halving the path (Tarjan & van Leeuwen, J. ACM 31(2), 1984).
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while let Some(&p) = parent.get(i) {
        if p == i {
            break;
        }
        let grand = parent.get(p).copied().unwrap_or(p);
        if let Some(slot) = parent.get_mut(i) {
            *slot = grand;
        }
        i = grand;
    }
    i
}

/// The groups of `parts` (indices into `specs`) joined by the unbroken welds among `welds`, each group's parts in
/// breadth-first order over the welds from its lowest part. `adjacent` lists each part's welds.
pub(super) fn split(parts: &[usize], specs: &[PartSpec], welds: &[Weld], adjacent: &[Vec<usize>]) -> Vec<Group> {
    let n = specs.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let mut member = vec![false; n];
    for &p in parts {
        if let Some(m) = member.get_mut(p) {
            *m = true;
        }
    }
    let inside = |p: usize| member.get(p).copied().unwrap_or(false);
    for &p in parts {
        for w in adjacent.get(p).into_iter().flatten().filter_map(|&w| welds.get(w)) {
            if !w.broken && inside(w.a) && inside(w.b) {
                let (ra, rb) = (root(&mut parent, w.a), root(&mut parent, w.b));
                if ra != rb {
                    let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
                    if let Some(slot) = parent.get_mut(hi) {
                        *slot = lo;
                    }
                }
            }
        }
    }
    let mut sorted: Vec<usize> = parts.to_vec();
    sorted.sort_unstable();
    let mut seen = vec![false; n];
    let mut groups = Vec::new();
    for &start in &sorted {
        if seen.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut g = Group::default();
        if let Some(s) = seen.get_mut(start) {
            *s = true;
        }
        g.parts.push(start);
        g.up.push(None);
        let mut next = 0;
        while let Some(&p) = g.parts.get(next) {
            let here = next;
            next += 1;
            for &wi in adjacent.get(p).into_iter().flatten() {
                let Some(w) = welds.get(wi) else { continue };
                let other = if w.a == p { w.b } else { w.a };
                if w.broken || !inside(other) || seen.get(other).copied().unwrap_or(true) {
                    continue;
                }
                if let Some(s) = seen.get_mut(other) {
                    *s = true;
                }
                g.parts.push(other);
                g.up.push(Some((here, wi)));
            }
        }
        let (mass, moment) = g
            .parts
            .iter()
            .filter_map(|&p| specs.get(p))
            .fold((0.0, DVec3::ZERO), |(m, s), part| (m + part.mass, s + part.at * part.mass));
        g.mass = mass;
        g.centre = if mass > 0.0 { moment / mass } else { DVec3::ZERO };
        groups.push(g);
    }
    groups
}

/// A group body's motion: its orientation, acceleration and angular velocity and acceleration (world frame).
#[derive(Clone, Copy, Debug)]
pub(super) struct Motion {
    pub(super) rotation: DQuat,
    pub(super) accel: DVec3,
    pub(super) omega: DVec3,
    pub(super) alpha: DVec3,
}

/// Each tree weld's ratio of von Mises stress to steel's ultimate strength in `group` under `motion` and gravity
/// `g`, written into `ratios` by weld index. `scratch` holds each part's subtree force and moment.
fn group_ratios(
    group: &Group,
    specs: &[PartSpec],
    welds: &[Weld],
    (motion, g): (Motion, DVec3),
    scratch: &mut Vec<(DVec3, DVec3)>,
) -> Vec<(usize, f64)> {
    let local = |p: usize| specs.get(p).map_or(DVec3::ZERO, |s| motion.rotation * (s.at - group.centre));
    scratch.clear();
    scratch.resize(group.parts.len(), (DVec3::ZERO, DVec3::ZERO));
    let mut out = Vec::with_capacity(group.parts.len());
    for k in (0..group.parts.len()).rev() {
        let (Some(&p), Some(&up)) = (group.parts.get(k), group.up.get(k)) else { continue };
        let r = local(p);
        let a = motion.accel + motion.alpha.cross(r) + motion.omega.cross(motion.omega.cross(r));
        let mass = specs.get(p).map_or(0.0, |s| s.mass);
        let (mut f, m) = scratch.get(k).copied().unwrap_or_default();
        f += (a - g) * mass;
        let Some((above, wi)) = up else { continue };
        let (Some(w), Some(&above_part)) = (welds.get(wi), group.parts.get(above)) else { continue };
        let r_up = local(above_part);
        let at = (r + r_up) * 0.5;
        // The load the weld carries into the subtree, about the weld's centre, in its own frame (x along it).
        let about = m + (r - at).cross(f);
        let frame = motion.rotation * DQuat::from_rotation_arc(DVec3::X, w.axis);
        let load = JointLoad { force: frame.inverse() * f, moment: frame.inverse() * about };
        let section = Section::Rectangle { y: Meters::new(w.side), z: Meters::new(w.side) };
        out.push((wi, section.stress(&load, &Material::STEEL).utilisation));
        if let Some(slot) = scratch.get_mut(above) {
            slot.0 += f;
            slot.1 += about + (at - r_up).cross(f);
        }
    }
    out
}

/// Every group's tree welds' stress ratios, side by side over the groups.
pub(super) fn ratios(
    groups: &[Group],
    motions: &[Motion],
    specs: &[PartSpec],
    welds: &[Weld],
    g: DVec3,
) -> Vec<(usize, f64)> {
    groups
        .par_iter()
        .zip(motions)
        .map_init(Vec::new, |scratch, (group, &motion)| group_ratios(group, specs, welds, (motion, g), scratch))
        .flatten()
        .collect()
}
