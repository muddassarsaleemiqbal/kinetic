//! Parts welded into rigid groups: the groups found by union-find over the unbroken welds, each group's mass and
//! composite inertia, and its welds as a space frame (`kn-structure`) whose members' loads follow from the loads
//! on the group's body, the supports' reactions where they act.
//!
//! A group's frame is solved with every unbroken weld inside it, so where the welds close loops the share each takes
//! follows their stiffnesses (a spanning tree of the welds put a whole wagon's weight on its root weld, issue #56).
//! Groups of the same parts and welds in the same places share one factorised frame, and a body whose loads act at
//! fixed places its influence table (`kn_structure::Influence`).

use std::collections::BTreeMap;

use kn_math::DVec3;
use kn_physics::{BodyLoad, MassProperties, Material, Member, Pose, Section};
use kn_structure::{Beam, Common, Frame, Influence, Load, Mode, Node, PointLoad, Scratch};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

/// A part: its centre in its group's body frame (m) and its mass (kg).
#[derive(Clone, Copy, Debug)]
pub(super) struct PartSpec {
    pub(super) at: DVec3,
    pub(super) mass: f64,
}

/// A weld between two parts: its square section's side (m), and whether it is broken.
#[derive(Clone, Copy, Debug)]
pub(super) struct Weld {
    pub(super) a: usize,
    pub(super) b: usize,
    pub(super) side: f64,
    pub(super) broken: bool,
}

/// One rigid group: its parts (indices into the specs) in breadth-first order from its lowest part, its mass and
/// its centre of mass in the parts' frame.
#[derive(Clone, Debug, Default)]
pub(super) struct Group {
    pub(super) parts: Vec<usize>,
    pub(super) mass: f64,
    pub(super) centre: DVec3,
}

/// The groups of `parts` (indices into `specs`) joined by the unbroken welds among `welds`, each group's parts in
/// breadth-first order over the welds from its lowest part. `adjacent` lists each part's welds.
pub(super) fn split(parts: &[usize], specs: &[PartSpec], welds: &[Weld], adjacent: &[Vec<usize>]) -> Vec<Group> {
    let n = specs.len();
    let mut sets = kn_math::UnionFind::new(n);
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
                sets.join(w.a, w.b);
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
        let mut next = 0;
        while let Some(&p) = g.parts.get(next) {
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

/// A part's own principal inertia: a solid cube of side `pitch`, `m s² / 6` about each axis (Meriam & Kraige,
/// *Engineering Mechanics: Dynamics*, appendix D).
fn own(mass: f64, pitch: f64) -> f64 {
    mass * pitch * pitch / 6.0
}

/// A group's mass and inertia about its centre of mass along the body's axes: its parts' own inertias moved there
/// by the parallel-axis theorem (Meriam & Kraige, section 7/8). The products of inertia are left out: they are zero
/// for the symmetric chassis and wheels, and small for the pieces that break off them.
pub(super) fn mass_of(group: &Group, specs: &[PartSpec], pitch: f64) -> MassProperties {
    let mut i = DVec3::ZERO;
    for s in group.parts.iter().filter_map(|&p| specs.get(p)) {
        let r = s.at - group.centre;
        i += DVec3::splat(own(s.mass, pitch))
            + DVec3::new(r.y * r.y + r.z * r.z, r.x * r.x + r.z * r.z, r.x * r.x + r.y * r.y) * s.mass;
    }
    let volume = pitch * pitch * pitch * f64::from(u32::try_from(group.parts.len()).unwrap_or(u32::MAX));
    MassProperties {
        mass: Kilograms::new(group.mass),
        inertia: [i.x, i.y, i.z].map(KilogramMetersSquared::new),
        volume: CubicMeters::new(volume),
    }
}

/// A group's welds as a frame, in the body frame whose origin is `origin` in the parts' frame: its nodes, its
/// beams, the frame's key (identical keys, identical frames), and each beam's weld (an index into `welds`). `local`
/// is scratch, one slot a part, left all `usize::MAX`.
pub(super) fn frame_parts(
    group: &Group,
    (specs, welds, adjacent): (&[PartSpec], &[Weld], &[Vec<usize>]),
    (origin, pitch): (DVec3, f64),
    local: &mut [usize],
) -> (Vec<Node>, Vec<Beam>, Vec<u64>, Vec<usize>) {
    for (k, &p) in group.parts.iter().enumerate() {
        if let Some(slot) = local.get_mut(p) {
            *slot = k;
        }
    }
    let mut key = Vec::with_capacity(4 * group.parts.len());
    let nodes: Vec<Node> = group
        .parts
        .iter()
        .filter_map(|&p| specs.get(p))
        .map(|s| {
            let at = s.at - origin;
            key.extend([at.x.to_bits(), at.y.to_bits(), at.z.to_bits(), s.mass.to_bits()]);
            let i = KilogramMetersSquared::new(own(s.mass, pitch));
            Node { at, mass: Kilograms::new(s.mass), inertia: [i; 3] }
        })
        .collect();
    let (mut beams, mut of) = (Vec::new(), Vec::new());
    for &p in &group.parts {
        for &wi in adjacent.get(p).into_iter().flatten() {
            let Some(w) = welds.get(wi) else { continue };
            // Each weld once, from its first part.
            if w.broken || w.a != p {
                continue;
            }
            let (Some(&a), Some(&b)) = (local.get(w.a), local.get(w.b)) else { continue };
            if a == usize::MAX || b == usize::MAX {
                continue;
            }
            let side = Meters::new(w.side);
            let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL };
            key.extend([a, b].map(|i| u64::try_from(i).unwrap_or(u64::MAX)));
            key.push(w.side.to_bits());
            beams.push(Beam { a, b, member });
            of.push(wi);
        }
    }
    for &p in &group.parts {
        if let Some(slot) = local.get_mut(p) {
            *slot = usize::MAX;
        }
    }
    (nodes, beams, key, of)
}

/// Steps after a group's re-split before its new frame is used: its factorisation runs on a thread of its own over
/// the world's step, and the frame is taken up at the next step's checks, waited for if still unfinished, so the
/// results do not depend on how fast it was built. It was 480 steps (2 s), when a chassis's frame took 1.2 s to
/// build; the body's welds went unchecked meanwhile, right after a break, when a cascade is likeliest (#93). A
/// chassis's frame now takes 0.13 s and its table 0.04 s on a 4-core cloud machine: the step after a break waits for
/// that (decisions §99; an exact check from the intact frame's factors is the way to win it back).
const FRAME_DELAY: u64 = 1;

/// A frame; for a body whose loads act at fixed places (a chassis's axles and drawbar eyes), its influence table
/// ([`Influence`]), so its checks need no solve; and its lowest elastic modes, which the table carries too.
pub(super) type Built = (Frame, Option<Influence>, Vec<Mode>);

/// The elastic modes a frame's checks follow: the design's one to three (`damage-wear-structure.md` §7.2 (2)).
const MODES: usize = 3;

/// The places a body's loads act at, frame coordinates, and the modes they share ([`Influence::new`]), with the
/// loads that order the table's beams.
#[derive(Clone, Debug)]
pub(super) struct Ports {
    pub(super) at: Vec<DVec3>,
    pub(super) common: Vec<Common>,
    pub(super) reference: Vec<PointLoad>,
}

/// The frame of `nodes` and `beams`, and its table at `ports` if given (one the table refuses is left without).
fn build(nodes: Vec<Node>, beams: &[Beam], ports: Option<Ports>) -> Option<Built> {
    let frame = Frame::new(nodes, beams).ok()?;
    let modes = frame.modes(MODES, &mut Scratch::default());
    let mut table = ports.and_then(|p| Influence::new(&frame, &p.at, p.common, &p.reference).ok());
    if let Some(t) = &mut table {
        t.vibrate(&frame, &modes);
    }
    Some((frame, table, modes))
}

/// The frames built so far, by key: groups of the same parts and welds, with the same ports, share one. A slot is
/// empty while its frame is being built.
#[derive(Default)]
pub(super) struct Frames {
    pub(super) frames: Vec<Option<Built>>,
    keys: BTreeMap<Vec<u64>, usize>,
    /// Frames being built: their slot, the step they are taken up at, and their thread.
    pending: Vec<(usize, u64, std::thread::JoinHandle<Option<Built>>)>,
}

impl Frames {
    /// The slot of the frame for `nodes` and `beams` with `key` and its table at `ports`, unless one with that key
    /// exists already. At load (`now` is `None`) it is built at once; at step `now` it is built on a thread and taken
    /// up `FRAME_DELAY` steps later ([`Frames::take_up`]).
    pub(super) fn get(
        &mut self,
        mut key: Vec<u64>,
        (nodes, beams): (Vec<Node>, Vec<Beam>),
        ports: Option<Ports>,
        now: Option<u64>,
    ) -> Option<usize> {
        for p in ports.iter().flat_map(|p| &p.at) {
            key.extend(p.to_array().map(f64::to_bits));
        }
        if let Some(&i) = self.keys.get(&key) {
            return Some(i);
        }
        let i = self.frames.len();
        match now {
            None => self.frames.push(Some(build(nodes, &beams, ports)?)),
            Some(step) => {
                let job = std::thread::spawn(move || build(nodes, &beams, ports));
                self.pending.push((i, step + FRAME_DELAY, job));
                self.frames.push(None);
            }
        }
        self.keys.insert(key, i);
        Some(i)
    }

    /// Takes up every frame due by step `now`, waiting for any still being built.
    pub(super) fn take_up(&mut self, now: u64) {
        let (due, waiting): (Vec<_>, Vec<_>) = core::mem::take(&mut self.pending).into_iter().partition(|p| p.1 <= now);
        self.pending = waiting;
        for (slot, _, job) in due {
            if let (Some(place), Ok(built)) = (self.frames.get_mut(slot), job.join()) {
                *place = built;
            }
        }
    }

    /// The step the frame in slot `i` is taken up at, if it is still being built.
    pub(super) fn due(&self, i: usize) -> Option<u64> {
        self.pending.iter().find(|p| p.0 == i).map(|p| p.1)
    }

    /// The frame in slot `i` and its table, if it is built and taken up.
    pub(super) fn frame(&self, i: usize) -> Option<(&Frame, Option<&Influence>)> {
        self.frames.get(i).and_then(Option::as_ref).map(|(f, t, _)| (f, t.as_ref()))
    }

    /// The elastic modes of the frame in slot `i`, none if it is not built and taken up.
    pub(super) fn modes(&self, i: usize) -> &[Mode] {
        self.frames.get(i).and_then(Option::as_ref).map_or(&[], |(_, _, m)| m.as_slice())
    }
}

/// The loads on a body from the world, in its frame's coordinates.
pub(super) fn local_loads(pose: Pose, loads: &[BodyLoad]) -> Vec<PointLoad> {
    let turn = pose.rotation.inverse();
    loads
        .iter()
        .map(|l| PointLoad { at: turn * (l.at - pose.position), force: turn * l.force, moment: turn * l.moment })
        .collect()
}

/// Loads in a body's frame coordinates, each spread over its frame's nodes around where it acts ([`Frame::spread`]).
pub(super) fn node_loads(frame: &Frame, loads: &[PointLoad]) -> Vec<Load> {
    let mut out = Vec::with_capacity(8 * loads.len());
    for l in loads {
        frame.spread(l.at, l.force, l.moment, &mut out);
    }
    out
}
