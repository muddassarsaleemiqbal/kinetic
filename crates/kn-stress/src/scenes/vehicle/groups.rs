//! Parts welded into rigid groups: the groups found by union-find over the unbroken welds, each group's mass and
//! composite inertia, and its welds as a space frame (`kn-structure`) whose members' loads follow from the loads
//! on the group's body, the supports' reactions where they act.
//!
//! A group's frame is solved with every unbroken weld inside it, so where the welds close loops the share each takes
//! follows their stiffnesses (a spanning tree of the welds put a whole wagon's weight on its root weld, issue #56).
//! Groups of the same parts and welds in the same places share one factorised frame, and a body whose loads act at
//! fixed places its influence table (`kn_structure::Influence`).

use std::collections::BTreeMap;
use std::sync::Arc;
use std::thread::JoinHandle;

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
/// build; the body's welds went unchecked meanwhile, right after a break, when a cascade is likeliest (#93).
const FRAME_DELAY: u64 = 1;

/// Steps after a re-split before the new frame's modes and table are used, found on the same thread after it: two frames
/// at four steps each. Until then its welds are solved for directly, the same answers without the table's screen, and
/// its motion is its static response: it starts at rest under its loads whenever its modes come. Waited for with the
/// frame, they were four fifths of what the step after a break waited (decisions §1352).
const MODES_DELAY: u64 = 8;

/// A frame; for a body whose loads act at fixed places (a chassis's axles and drawbar eyes), its influence table
/// ([`Influence`]), so its checks need no solve; and its lowest elastic modes, which the table carries too.
#[derive(Clone)]
pub(super) struct Built {
    frame: Arc<Frame>,
    more: More,
}

/// What a frame's checks go without for a while after a re-split: its table and its modes.
type More = (Option<Influence>, Vec<Mode>);

/// A frame being built: its slot, the step its group was split at, and the thread it is on.
struct Pending {
    slot: usize,
    asked: u64,
    job: Job,
}

/// The thread a frame being built is on.
enum Job {
    /// The frame's own factorisation; it goes on to the table and the modes on a second one.
    Frame(JoinHandle<Option<(Arc<Frame>, JoinHandle<More>)>>),
    /// The table and the modes of a frame taken up.
    More(JoinHandle<More>),
}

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

/// The table of `frame` at `ports` if given (one the table refuses is left without), and its modes.
///
/// On threads of their own, not the pool's: a worker of the pool that waited here would take up other work meanwhile, and
/// that can be the step that waits for these.
fn more(frame: &Frame, ports: Option<Ports>) -> More {
    let (modes, mut table) = std::thread::scope(|threads| {
        let modes = threads.spawn(|| frame.modes(MODES, &mut Scratch::default()));
        let table = ports.and_then(|p| Influence::new(frame, &p.at, p.common, &p.reference).ok());
        (modes.join().unwrap_or_default(), table)
    });
    if let Some(t) = &mut table {
        t.vibrate(frame, &modes);
    }
    (table, modes)
}

/// The frames built so far, by key: groups of the same parts and welds, with the same ports, share one. A slot is
/// empty while its frame is being built.
#[derive(Default)]
pub(super) struct Frames {
    pub(super) frames: Vec<Option<Built>>,
    keys: BTreeMap<Vec<u64>, usize>,
    pending: Vec<Pending>,
}

impl Frames {
    /// The slot of the frame for `nodes` and `beams` with `key` and its table at `ports`, unless one with that key
    /// exists already. At load (`now` is `None`) it is built at once; at step `now` it is built on a thread and taken
    /// up `FRAME_DELAY` steps later, its table and modes `MODES_DELAY` steps later ([`Frames::take_up`]).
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
            None => {
                let frame = Arc::new(Frame::new(nodes, &beams).ok()?);
                let more = more(&frame, ports);
                self.frames.push(Some(Built { frame, more }));
            }
            Some(asked) => {
                let job = std::thread::spawn(move || {
                    let frame = Arc::new(Frame::new(nodes, &beams).ok()?);
                    let its = frame.clone();
                    Some((frame, std::thread::spawn(move || more(&its, ports))))
                });
                self.pending.push(Pending { slot: i, asked, job: Job::Frame(job) });
                self.frames.push(None);
            }
        }
        self.keys.insert(key, i);
        Some(i)
    }

    /// Takes up every frame, and every frame's table and modes, due by step `now`, waiting for any still being built.
    pub(super) fn take_up(&mut self, now: u64) {
        for mut p in core::mem::take(&mut self.pending) {
            let Some(place) = self.frames.get_mut(p.slot) else { continue };
            if let Job::Frame(job) = p.job {
                if p.asked + FRAME_DELAY > now {
                    self.pending.push(Pending { job: Job::Frame(job), ..p });
                    continue;
                }
                // One that could not be built leaves its slot empty: its body's welds are not checked.
                let Some((frame, more)) = job.join().ok().flatten() else { continue };
                *place = Some(Built { frame, more: More::default() });
                p.job = Job::More(more);
            }
            let Job::More(job) = p.job else { continue };
            if p.asked + MODES_DELAY > now {
                self.pending.push(Pending { job: Job::More(job), ..p });
            } else if let (Some(place), Ok(more)) = (place, job.join()) {
                place.more = more;
            }
        }
    }

    /// The step the frame in slot `i` is taken up at, if it or its table or modes are still being built.
    pub(super) fn due(&self, i: usize) -> Option<u64> {
        self.pending.iter().find(|p| p.slot == i).map(|p| p.asked + FRAME_DELAY)
    }

    /// The frame in slot `i` and its table, if it is built and taken up.
    pub(super) fn frame(&self, i: usize) -> Option<(&Frame, Option<&Influence>)> {
        self.frames.get(i).and_then(Option::as_ref).map(|b| (&*b.frame, b.more.0.as_ref()))
    }

    /// The elastic modes of the frame in slot `i`, none if they are not found and taken up.
    pub(super) fn modes(&self, i: usize) -> &[Mode] {
        self.frames.get(i).and_then(Option::as_ref).map_or(&[], |b| b.more.1.as_slice())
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
