//! The fuzzer's mechanical cases: random chains, piles and a coupled actuator, and their checks.

use kn_math::{DQuat, DVec3};
use kn_physics::limits::{DENSEST_DENSITY, LARGEST_MASS_RATIO, LIGHTEST_DENSITY, SMALLEST_PART, ratio_allowed};
use kn_physics::{
    BodyDesc, BodyId, Compliance, JointDesc, JointKind, MassProperties, Material, Member, Pose, Section, Settings,
    Shape, World,
};
use kn_units::{KilogramsPerCubicMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Radians, Seconds};

use super::Trial;
use crate::hash::Hasher;
use crate::rig::{along, capsule, cuboid, cylinder};
use crate::rng::Rng;

/// The fastest any body may go: this many times the fastest at the start, and at least `FLOOR` m/s (but see [`bounded`]).
const SPEED_FACTOR: f64 = 10.0;
const FLOOR: f64 = 200.0;
/// How far above the ground a chain's lowest link starts, m.
const CLEARANCE: f64 = 0.01;
/// The share of a case's energy scale it may gain.
const GAIN: f64 = 0.05;

/// A world under test: its bodies, its energy baseline and scale, and its mid-run changes.
pub(crate) struct WorldTrial {
    pub(crate) world: World,
    bodies: Vec<BodyId>,
    e0: f64,
    scale: f64,
    fastest: f64,
    /// Whether energy may enter (drives): then only finiteness and speed are checked.
    pub(crate) driven: bool,
    /// At this step, graft a body onto this one.
    graft: Option<(u32, BodyId)>,
}

/// A body's mass, kg.
fn mass(world: &World, b: BodyId) -> f64 {
    match (world.shape(b), world.material(b)) {
        (Some(s), Some(m)) => MassProperties::of(&s, &m).mass.value(),
        _ => 0.0,
    }
}

/// A material of density `density`, kg/m³.
fn of_density(density: f64) -> Material {
    Material { density: KilogramsPerCubicMeter::new(density), ..Material::STEEL }
}

/// A real material's density, kg/m³: foam to osmium (`kn_physics::limits`), evenly on a log scale.
pub(crate) fn real_density(rng: &mut Rng) -> f64 {
    let (lo, hi) = (LIGHTEST_DENSITY.value(), DENSEST_DENSITY.value());
    rng.log_range(lo, hi).clamp(lo, hi)
}

/// A real dimension from the smallest part to `hi`, m, evenly on a log scale.
pub(crate) fn real_size(rng: &mut Rng, hi: f64) -> f64 {
    let lo = SMALLEST_PART.value();
    rng.log_range(lo, hi).clamp(lo, hi)
}

/// A body built or the core's reason for refusing it, as a case's failure: the fuzzer draws only real values, so
/// a refusal is the fuzzer's own fault.
pub(crate) fn built(world: &mut World, desc: &BodyDesc) -> Result<BodyId, String> {
    world.add_body(desc).map_err(|e| format!("built a body the core refuses: {e}"))
}

impl WorldTrial {
    pub(crate) fn new(world: World, bodies: Vec<BodyId>) -> Self {
        let mut t = Self { world, bodies, e0: 0.0, scale: 1.0, fastest: 0.0, driven: false, graft: None };
        t.rebase();
        t
    }

    /// Kinetic energy and potential energy over the dynamic bodies, J.
    pub(crate) fn energy(&self) -> f64 {
        let g = self.world.settings().g().value();
        let pe: f64 =
            self.bodies.iter().filter_map(|&b| Some(mass(&self.world, b) * g * self.world.pose(b)?.position.y)).sum();
        self.world.kinetic_energy().value() + pe
    }

    /// Lets its bodies go as fast as they will: a trial that weighs its energy itself (a slide with no stops on a turning
    /// arm runs out to 200 m/s on what the others give up).
    pub(super) fn any_speed(&mut self) {
        self.fastest = f64::INFINITY;
    }

    /// Its bodies' fastest points, m/s, for a report.
    pub(crate) fn speeds(&self) -> String {
        let all: Vec<f64> = self.bodies.iter().map(|&b| point_speed(&self.world, b)).collect();
        format!("{all:.2?} m/s")
    }

    /// Its energy's scale, J: what moves and how high it all stands.
    pub(crate) const fn scale(&self) -> f64 {
        self.scale
    }

    /// Takes the present state as the baseline: energy, its scale and the fastest body.
    fn rebase(&mut self) {
        let height: f64 = self.bodies.iter().map(|&b| self.height(b)).sum();
        self.e0 = self.energy();
        self.scale = self.world.kinetic_energy().value() + height + 1.0;
        self.fastest = self.bodies.iter().map(|&b| point_speed(&self.world, b)).fold(0.0, kn_math::det::max);
    }

    /// `body`'s weight times its height off the ground either way, J: its share of the energy scale.
    fn height(&self, body: BodyId) -> f64 {
        let g = self.world.settings().g().value();
        self.world.pose(body).map_or(0.0, |p| mass(&self.world, body) * g * p.position.y.abs())
    }

    /// The invariants after a step.
    pub(crate) fn check(&self) -> Result<(), String> {
        bounded(&self.world, &self.bodies, self.fastest, GAIN * self.scale)?;
        let gained = self.energy() - self.e0;
        if !self.driven && gained > GAIN * self.scale {
            return Err(format!("gained {gained:.3e} J of a scale {:.3e} J", self.scale));
        }
        Ok(())
    }
}

impl Trial for WorldTrial {
    fn step(&mut self, step: u32) -> Result<(), String> {
        if let Some((at, onto)) = self.graft.filter(|&(at, _)| at == step) {
            let before = self.energy();
            if let Some(b) = grafted(&mut self.world, onto)? {
                self.bodies.push(b);
                // The scale counts the body grafted on, as it counts those there from the start: a 63 kg cube is
                // weighed against its own energy, not a 0.4 kg link's (decision 178).
                self.scale += self.height(b);
            }
            self.e0 += self.energy() - before;
            let _ = at;
        }
        self.world.step();
        self.check()
    }

    fn hash(&self, h: &mut Hasher) {
        h.world(&self.world);
    }
}

/// A 20 cm steel cube grafted onto `onto` mid-run by a ball joint at the point of `onto`'s bounds nearest 30 cm above
/// its centre, the cube standing on that point with the joint at the middle of its underside: a joint where both
/// parts are. It was anchored 10 cm up in `onto`'s own frame and 10 cm under the cube, so on a turned link the two
/// anchors began up to 20 cm apart, and the joint's pull closing them threw a 0.4 kg link and its 63 kg cube about
/// with 42 J (seed 100692; decision 178, #43). `None` when `onto` is gone.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
pub(crate) fn grafted(world: &mut World, onto: BodyId) -> Result<Option<BodyId>, String> {
    let (Some(p), Some(shape)) = (world.pose(onto), world.shape(onto)) else { return Ok(None) };
    let e = shape.local_half_extents();
    let q = p.transform_point(p.inverse().transform_point(p.position + DVec3::Y * 0.3).clamp(-e, e));
    let cube = BodyDesc::dynamic(cuboid(0.2, 0.2, 0.2), Material::STEEL, Pose::at(q + DVec3::Y * 0.1));
    let b = built(world, &cube)?;
    let desc = JointDesc::new(JointKind::Ball, p.inverse().transform_point(q), DVec3::NEG_Y * 0.1, DVec3::X);
    // A refused joint leaves the body loose: still a topology change.
    let _ = world.add_joint(onto, b, &desc);
    Ok(Some(b))
}

/// Every body finite and no faster than ten times `fastest` at the start (and 200 m/s), or than `energy` J would drive its
/// ends, turning end over end (`½ I ω²` of a rod is `m v² / 6` of its ends' speed), and what it has fallen below the ground on
/// top; no tree fault.
///
/// A chain cracks like a whip: a load that jerks its links straight can leave a fair part of its energy in a few grams of
/// them, at any speed. Seed 200596, 2.5 kJ on links of 5 g, passes 225 m/s at four times its substeps, where it gains no
/// energy to a part in 1e7; a limit of 200 m/s called that a fault (decisions §639). What a solver's error may put into one
/// part is what the energy check lets the whole gain, so a part that light is held to that energy instead.
pub(crate) fn bounded(world: &World, bodies: &[BodyId], fastest: f64, energy: f64) -> Result<(), String> {
    let limit = kn_math::det::max(SPEED_FACTOR * fastest, FLOOR);
    for &b in bodies {
        let (Some(p), Some((v, w))) = (world.pose(b), world.velocity(b)) else { continue };
        let finite = p.position.is_finite() && p.rotation.is_finite() && v.is_finite() && w.is_finite();
        if !finite {
            return Err(format!("body {b:?} not finite: {p:?} {v} {w}"));
        }
        let limit = kn_math::det::max(limit, (6.0 * energy / mass(world, b)).sqrt());
        // What rolled off the ground's edge falls for good, and has the speed its fall gives it on top, whichever way it
        // turns: a chain ten minutes down at 4,003 m/s, its ends turning at 29, was past the root of the two squares' sum
        // (seed 2400016; decisions §1448).
        let fallen = kn_math::det::max(-p.position.y, 0.0);
        let limit = limit + (2.0 * world.settings().g().value() * fallen).sqrt();
        if point_speed(world, b) > limit {
            let (at, y) = (point_speed(world, b), p.position.y);
            return Err(format!("body {b:?}'s fastest point at {at:.1} m/s, past {limit:.1}, {y:.1} m up"));
        }
    }
    if world.faults() > 0 {
        return Err(format!("{} tree faults", world.faults()));
    }
    Ok(())
}

/// A bound on the speed of a body's fastest point, `|v| + max |ω × c|` over its bounds' corners `c` (in its own axes;
/// `|ω × c|²` is convex in `c`, so its largest over the box is at a corner): a rotor spinning on its own axis has no
/// speed of its centre, and one that rang to 1e8 rad/s passed a check of `|v|` alone (the round 11 review, finding 5).
/// `|ω|` times the half-diagonal instead read a rod rolling on its side at 30 m/s, 1,800 rad/s about its own axis, as
/// a point at 560 m/s, where its rim moves at 60 (#43).
pub(crate) fn point_speed(world: &World, b: BodyId) -> f64 {
    let (Some(shape), Some(pose), Some((v, w))) = (world.shape(b), world.pose(b), world.velocity(b)) else {
        return 0.0;
    };
    let e = shape.local_half_extents();
    let own = pose.rotation.inverse() * w;
    let turn = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
        .into_iter()
        .map(|(y, z)| own.cross(DVec3::new(e.x, e.y * y, e.z * z)).length())
        .fold(0.0, kn_math::det::max);
    v.length() + turn
}

/// Whether a feature is switched off for diagnosis (`KN_FZ_<NAME>`).
pub(crate) fn off(name: &str) -> bool {
    std::env::var_os(format!("KN_FZ_{name}")).is_some()
}

/// A random world's settings: 240 Hz with one substep, or 60 Hz with four.
fn settings(rng: &mut Rng) -> Settings {
    if rng.chance(0.5) {
        Settings { step: Seconds::new(1.0 / 240.0), substeps: 1, ..Settings::default() }
    } else {
        Settings { step: Seconds::new(1.0 / 60.0), substeps: 4, ..Settings::default() }
    }
}

/// A world with its ground.
pub(crate) fn grounded(rng: &mut Rng) -> Result<World, String> {
    let mut w = World::new(settings(rng));
    built(
        &mut w,
        &BodyDesc::fixed(cuboid(200.0, 1.0, 200.0), Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0))),
    )?;
    Ok(w)
}

/// A random link shape and its length along its x axis, every dimension from the smallest real part (5 mm) up:
/// capsules (some of zero length), boxes, cylinders.
fn link_shape(rng: &mut Rng) -> (Shape, f64) {
    match rng.below(3) {
        0 => {
            let r = real_size(rng, 0.4) / 2.0;
            let half = if rng.chance(0.15) { 0.0 } else { rng.log_range(1e-3, 0.8) };
            (capsule(r, 2.0 * half), 2.0 * (half + r))
        }
        1 => {
            let x = real_size(rng, 1.5);
            (cuboid(x, real_size(rng, 0.5), real_size(rng, 0.5)), x)
        }
        _ => {
            let l = real_size(rng, 1.5);
            (cylinder(real_size(rng, 0.6) / 2.0, l), l)
        }
    }
}

/// A random link: its shape, length and mass (kg), of a real material and at most `LARGEST_MASS_RATIO` times
/// heavier or lighter than `previous` (the link it joins), redrawn until it is; after 16 draws, `previous`'s own.
fn link(rng: &mut Rng, previous: Option<(Shape, f64, f64)>) -> (Shape, f64, f64) {
    for _ in 0..16 {
        let (shape, len) = link_shape(rng);
        let kg = shape.volume().value() * real_density(rng);
        let fits = previous.is_none_or(|(_, _, m)| {
            kn_math::det::max(kg, m) <= LARGEST_MASS_RATIO * kn_math::det::min(kg, m) * (1.0 - 1e-9)
        });
        if fits {
            return (shape, len, kg);
        }
    }
    previous.unwrap_or_else(|| (capsule(0.03, 0.2), 0.26, 4.4))
}

/// A random joint kind between links: balls (some sprung, from 1 to 1e9 N·m/rad), hinges and sliders (some with
/// limits they start at), welds (some on members weak enough to break), as a description at `at` along `axis`.
fn link_joint(
    rng: &mut Rng,
    world: &World,
    parent: BodyId,
    child: BodyId,
    at: DVec3,
    axis: DVec3,
) -> Option<JointDesc> {
    let kind = match rng.below(4) {
        0 => JointKind::Ball,
        1 => {
            JointKind::Hinge { limits: rng.chance(0.5).then(|| [Radians::new(0.0), Radians::new(rng.range(0.0, 2.0))]) }
        }
        2 => JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(rng.range(0.0, 0.5))]) },
        _ => JointKind::Fixed,
    };
    let (pp, pc) = (world.pose(parent)?, world.pose(child)?);
    let frame = along(axis);
    let mut d = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    d.anchor_parent = pp.inverse().transform_point(at);
    d.frame_parent = pp.rotation.inverse() * frame;
    d.anchor_child = pc.inverse().transform_point(at);
    d.frame_child = pc.rotation.inverse() * frame;
    let kind = if off("KIND") { JointKind::Ball } else { kind };
    d.kind = kind;
    // A switch turned off for diagnosis still takes its draws, so the rest of the case is drawn as before.
    if rng.chance(0.3) {
        let k = rng.log_range(1.0, 1e9);
        let damping = rng.log_range(1e-3, 1e6);
        if !off("SPRING") {
            d = d.with_compliance(Compliance {
                angular_stiffness: NewtonMetersPerRadian::new(k),
                angular_damping: NewtonMeterSecondsPerRadian::new(damping),
                ..Compliance::default()
            });
        }
    }
    if matches!(kind, JointKind::Fixed) && rng.chance(0.3) {
        let side = Meters::new(real_size(rng, 0.05));
        if !off("MEMBER") {
            d = d.with_member(Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL });
        }
    }
    Some(d)
}

/// Whether `b`, the newest link, lies clear of every link of `links` but the last (the one it hangs on): inside none
/// by more than the stress scenes' 1 mm (`World::overlaps_among`, as a built machine is checked).
fn clear_of(world: &mut World, links: &[BodyId], b: BodyId) -> bool {
    let mut others: Vec<BodyId> = links.iter().rev().skip(1).copied().collect();
    others.push(b);
    !world.overlaps_among(&others, Meters::new(1e-3)).iter().any(|&(x, y, _)| x == b || y == b)
}

/// Each link's direction from the end of the one before, drawn at random and drawn again, up to [`TRIES`] times, while
/// the link would lie inside one before it or inside the chain's anchor (`anchor`, the block it hangs from, if any): a
/// part no one could build (decisions §46, §69). The chain ends at a link no draw clears is left out, and so is one
/// past the mass ratio to the link it would then follow ([`LARGEST_MASS_RATIO`]). Laid out in a world of its own,
/// from the origin, on the chain's own shapes.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
fn laid_out(
    rng: &mut Rng,
    links: Vec<(Shape, f64, f64)>,
    anchor: Option<&BodyDesc>,
) -> Result<Vec<(DVec3, Shape, f64, f64)>, String> {
    let mut scratch = World::new(Settings::default());
    let (mut placed, mut out, mut at) = (Vec::new(), Vec::new(), DVec3::ZERO);
    // The anchor stands where the chain starts: the first link hangs on it, so only the links after it are checked
    // against it (`clear_of` skips the body a link hangs on).
    if let Some(desc) = anchor {
        placed.push(built(&mut scratch, &BodyDesc { pose: Pose::at(DVec3::ZERO), ..*desc })?);
    }
    for (shape, len, kg) in links {
        let mut kept = None;
        for _ in 0..TRIES {
            let dir =
                DVec3::new(rng.range(-1.0, 1.0), rng.range(-1.0, 0.3), rng.range(-1.0, 1.0)).normalize_or(DVec3::X);
            let pose = Pose::new(at + dir * (len / 2.0), along(dir));
            let b = built(&mut scratch, &BodyDesc::dynamic(shape, Material::STEEL, pose))?;
            if clear_of(&mut scratch, &placed, b) {
                kept = Some((dir, b));
                break;
            }
            scratch.remove_body(b);
        }
        let Some((dir, b)) = kept else { continue };
        let heavier =
            |a: f64, b: f64| kn_math::det::max(a, b) <= LARGEST_MASS_RATIO * kn_math::det::min(a, b) * (1.0 - 1e-9);
        if !out.last().is_none_or(|&(_, _, _, m): &(DVec3, Shape, f64, f64)| heavier(m, kg)) {
            scratch.remove_body(b);
            continue;
        }
        placed.push(b);
        out.push((dir, shape, len, kg));
        at += dir * len;
    }
    Ok(out)
}

/// Whether the world point `p` lies within `b`'s bounds grown by the smallest real part ([`SMALLEST_PART`]): where a
/// joint could be fixed to it. A loop the fuzzer closed at one link's centre from another far from it hung its anchor
/// in the air: 8.5 cm off a 3 mm rod's axis (seed 100756), 0.9 m off a 9 mm one (100484). Such an anchor is a lever
/// of nothing on the rod's own spin, whose inertia about its axis (`m r² / 2`, 2.3e-10 kg·m² for the first) then
/// carries a load's moment at that lever: the loop drove the rod to 47,000 rad/s in a step. An anchor on the part
/// itself is no further off its axis than its own section, so its spin is loaded no harder than its mass (decision
/// 163, #43).
fn reaches(world: &World, b: BodyId, p: DVec3) -> bool {
    let (Some(shape), Some(pose)) = (world.shape(b), world.pose(b)) else { return false };
    let local = pose.inverse().transform_point(p).abs();
    local.cmple(shape.local_half_extents() + DVec3::splat(SMALLEST_PART.value())).all()
}

/// A loop closed between a link of the chain's first half and one of its second (`n` links drawn), a ball joint at
/// the second's centre: straight from the first where it reaches that centre (`reaches`), else through a bar from it
/// (`closing_bar`), as a linkage is built; a loop's anchor out in the air past a link is no part anyone could build.
/// The second link is the one drawn, or the next on from it (round the second half) that either way can join. The
/// bar, if one is built, with the two links it joins.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
fn close_loop(
    rng: &mut Rng,
    world: &mut World,
    links: &[BodyId],
    n: usize,
) -> Result<Option<(BodyId, BodyId, BodyId)>, String> {
    let (i, k) = (rng.below(n / 2), rng.below(n / 2));
    let j = n / 2 + k;
    let (Some(&a), Some(&b)) = (links.get(i), links.get(j)) else { return Ok(None) };
    let p = world.pose(b).map_or(DVec3::ZERO, |p| p.position);
    let Some(mut d) = link_joint(rng, world, a, b, p, DVec3::X) else { return Ok(None) };
    if off("LOOP") {
        return Ok(None);
    }
    d.kind = JointKind::Ball;
    let half = links.get(n / 2..).unwrap_or_default();
    let order = half.iter().skip(k).chain(half.iter().take(k));
    for &c in order {
        let p = world.pose(c).map_or(DVec3::ZERO, |p| p.position);
        if reaches(world, a, p) {
            join(world, a, c, joined_at(d, world, a, c, p));
            return Ok(None);
        }
        if let Some(bar) = closing_bar(world, links, a, c)? {
            join(world, bar, c, joined_at(d, world, bar, c, p));
            return Ok(Some((bar, a, c)));
        }
    }
    Ok(None)
}

/// Joins `a` to `b` by `d`, or by the plain joint without its spring where the loop it closes has no plain one the solver
/// can hold by rows in its place (`kn_physics::JointError::LoopKindUnsupported`).
fn join(world: &mut World, a: BodyId, b: BodyId, d: JointDesc) {
    if world.add_joint(a, b, &d).is_err() {
        let _ = world.add_joint(a, b, &JointDesc { compliance: kn_physics::Compliance::default(), ..d });
    }
}

/// `d` anchored at the world point `p` on `parent` and `child`, its frame the world's axes.
fn joined_at(mut d: JointDesc, world: &World, parent: BodyId, child: BodyId, p: DVec3) -> JointDesc {
    let (pp, pc) = (world.pose(parent).unwrap_or_default(), world.pose(child).unwrap_or_default());
    let frame = along(DVec3::X);
    d.anchor_parent = pp.inverse().transform_point(p);
    d.frame_parent = pp.rotation.inverse() * frame;
    d.anchor_child = pc.inverse().transform_point(p);
    d.frame_child = pc.rotation.inverse() * frame;
    d
}

/// A bar closing a loop from link `a` to link `b`'s centre, as a linkage is built: from the point of `a`'s bounds
/// nearest that centre, 1 cm across, its mass the geometric mean of theirs (within real densities and mass ratios), and
/// ball-jointed to `a`. `None`, and no bar, where it would lie inside another link, reach below the ground, or be
/// shorter than the smallest part. Built with no draw, so the rest of the case is drawn as before.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
fn closing_bar(world: &mut World, links: &[BodyId], a: BodyId, b: BodyId) -> Result<Option<BodyId>, String> {
    let (Some(pa), Some(pb), Some(shape)) = (world.pose(a), world.pose(b), world.shape(a)) else { return Ok(None) };
    let e = shape.local_half_extents();
    let from = pa.transform_point(pa.inverse().transform_point(pb.position).clamp(-e, e));
    let (span, r) = (pb.position - from, SMALLEST_PART.value());
    let lowest = kn_math::det::min(from.y, pb.position.y) - r;
    if span.length() < SMALLEST_PART.value() || lowest < CLEARANCE {
        return Ok(None);
    }
    let shape = capsule(r, span.length());
    let kg = (mass(world, a) * mass(world, b)).sqrt();
    let (lo, hi) = (LIGHTEST_DENSITY.value(), DENSEST_DENSITY.value());
    let density = (kg / shape.volume().value()).clamp(lo, hi);
    let kg = density * shape.volume().value();
    if !(ratio_allowed(kg, mass(world, a)) && ratio_allowed(kg, mass(world, b))) {
        return Ok(None);
    }
    let pose = Pose::new(from + span / 2.0, along(span));
    let bar = built(world, &BodyDesc::dynamic(shape, of_density(density), pose))?;
    let mut others: Vec<BodyId> = links.iter().copied().filter(|&l| l != a && l != b).collect();
    others.push(bar);
    let clear = !world.overlaps_among(&others, Meters::new(1e-3)).iter().any(|&(x, y, _)| x == bar || y == bar);
    let at_a = pa.inverse().transform_point(from);
    let joint = JointDesc::new(JointKind::Ball, at_a, pose.inverse().transform_point(from), DVec3::X);
    if !(clear && world.add_joint(a, bar, &joint).is_ok()) {
        world.remove_body(bar);
        return Ok(None);
    }
    Ok(Some(bar))
}

/// How many directions a link is drawn in before its chain ends there (`laid_out`).
const TRIES: usize = 16;

/// A chain of 2 to 61 random links of real sizes, materials and mass ratios (`kn_physics::limits`), held at one end
/// or free, with no link drawn inside another (a part no one could build), sometimes closed by a loop where its links
/// reach each other, some links flung at up to 100 m/s, and a body grafted on mid-run. It starts clear of the ground: a
/// link begun inside it is pushed out, and that work is the contact's, not an energy the solver made.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
pub(crate) fn chain(rng: &mut Rng) -> Result<WorldTrial, String> {
    let mut world = grounded(rng)?;
    let n = 2 + rng.below(60);
    let anchored = rng.chance(0.6);
    let mut at = DVec3::new(0.0, rng.range(0.5, 20.0), 0.0);
    let mut previous = None;
    let links: Vec<(Shape, f64, f64)> = (0..n)
        .map(|_| {
            let drawn = link(rng, previous);
            previous = Some(drawn);
            let (shape, len, kg) = drawn;
            let (shape, len, kg) = if off("SHAPE") { (capsule(0.03, 0.2), 0.26, kg) } else { (shape, len, kg) };
            let kg = if off("MASS") { shape.volume().value() * 1_000.0 } else { kg };
            (shape, len, kg)
        })
        .collect();
    let block = BodyDesc::fixed(cuboid(0.1, 0.1, 0.1), Material::STEEL, Pose::at(DVec3::ZERO));
    let drawn = laid_out(rng, links, anchored.then_some(&block))?;
    // The lowest any link reaches, from the chain's start: each link's centre less its bounding radius.
    let (mut lowest, mut y) = (0.0_f64, 0.0);
    for (dir, shape, len, _) in &drawn {
        lowest = kn_math::det::min(lowest, y + dir.y * len / 2.0 - shape.local_half_extents().length());
        y += dir.y * len;
    }
    at.y = kn_math::det::max(at.y, CLEARANCE - lowest);
    let mut prev = if anchored { Some(built(&mut world, &BodyDesc { pose: Pose::at(at), ..block })?) } else { None };
    let mut links = Vec::new();
    for (dir, shape, len, kg) in drawn {
        let material = of_density(kg / shape.volume().value());
        let b = built(&mut world, &BodyDesc::dynamic(shape, material, Pose::new(at + dir * (len / 2.0), along(dir))))?;
        if let Some(p) = prev
            && let Some(d) = link_joint(rng, &world, p, b, at, dir)
        {
            let _ = world.add_joint(p, b, &d);
        }
        links.push(b);
        prev = Some(b);
        at += dir * len;
    }
    let mut bars = Vec::new();
    if n > 3 && rng.chance(0.3) {
        bars.extend(close_loop(rng, &mut world, &links, n)?);
    }
    if !anchored
        && rng.chance(0.3)
        && let Some(&first) = links.first()
        && let Some(p) = world.pose(first)
    {
        let v =
            DVec3::new(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)) * rng.log_range(10.0, 100.0);
        if !off("FLING") {
            let _ = world.teleport(first, p, v, DVec3::ZERO);
        }
    }
    let graft = rng
        .chance(0.3)
        .then(|| links.get(rng.below(links.len())).copied())
        .flatten()
        .filter(|_| !off("GRAFT"))
        .map(|b| (super::STEPS / 2, b));
    let (mut links, graft) = kept(&mut world, links, graft);
    // A closing bar is checked with the links while both its ends are kept (`kept`), and goes with either.
    for (bar, a, b) in bars {
        if world.pose(a).is_some() && world.pose(b).is_some() {
            links.push(bar);
        } else {
            world.remove_body(bar);
        }
    }
    let mut t = WorldTrial::new(world, links);
    t.graft = graft;
    Ok(t)
}

/// For diagnosis, `KN_FZ_KEEP=<k>` keeps a chain's first `k` links and `KN_FZ_FROM=<f>` drops its first `f`, once
/// every draw is made, so the links kept are built and joined as in the whole chain.
fn kept(
    world: &mut World,
    mut links: Vec<BodyId>,
    graft: Option<(u32, BodyId)>,
) -> (Vec<BodyId>, Option<(u32, BodyId)>) {
    let read = |name: &str| std::env::var(name).ok().and_then(|v| v.parse::<usize>().ok());
    let (keep, from) = (read("KN_FZ_KEEP"), read("KN_FZ_FROM"));
    if keep.is_none() && from.is_none() {
        return (links, graft);
    }
    for b in links.split_off(keep.unwrap_or(usize::MAX).min(links.len())) {
        world.remove_body(b);
    }
    for b in links.drain(..from.unwrap_or(0).min(links.len())) {
        world.remove_body(b);
    }
    let graft = graft.filter(|&(_, b)| links.contains(&b));
    (links, graft)
}

/// A pile of 5 to 125 boxes from 5 cm to 2 m of real materials (foam to osmium: 0.04 g to 180 t), in columns with
/// small offsets, some flung sideways at up to 100 m/s.
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
pub(crate) fn pile(rng: &mut Rng) -> Result<WorldTrial, String> {
    let mut world = grounded(rng)?;
    let n = 5 + rng.below(121);
    let mut boxes = Vec::new();
    let mut heights = [0.0_f64; 9];
    for _ in 0..n {
        let col = rng.below(9);
        let s = rng.log_range(0.05, 2.0);
        let shape = cuboid(s, s * rng.range(0.3, 1.0), s);
        let material = of_density(real_density(rng));
        let base = heights.get(col).copied().unwrap_or(0.0);
        let x = f64::from(u32::try_from(col % 3).unwrap_or(0)) * 2.5 + rng.range(-0.2, 0.2);
        let z = f64::from(u32::try_from(col / 3).unwrap_or(0)) * 2.5 + rng.range(-0.2, 0.2);
        let b = built(
            &mut world,
            &BodyDesc::dynamic(shape, material, Pose::new(DVec3::new(x, base + s / 2.0 + 0.01, z), DQuat::IDENTITY)),
        )?;
        if let Some(h) = heights.get_mut(col) {
            *h = base + s + 0.02;
        }
        if rng.chance(0.05)
            && let Some(p) = world.pose(b)
        {
            let _ = world.teleport(b, p, DVec3::new(rng.log_range(10.0, 100.0), 0.0, 0.0), DVec3::ZERO);
        }
        boxes.push(b);
    }
    Ok(WorldTrial::new(world, boxes))
}

/// A coupled actuator: see `circuits.rs` (it builds the network and the joint together).
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
pub(crate) fn coupled(rng: &mut Rng) -> Result<super::circuits::CoupledTrial, String> {
    let world = slab(rng)?;
    super::circuits::coupled(rng, world)
}

/// A random hydraulic machine (`oil.rs`).
///
/// # Errors
///
/// A body the core refuses (the fuzzer's fault).
pub(super) fn oil(rng: &mut Rng) -> Result<super::oil::Oil, String> {
    let world = slab(rng)?;
    super::oil::oil(rng, world)
}

/// A coupled rig's world and its floor.
fn slab(rng: &mut Rng) -> Result<World, String> {
    // A coupled rig steps at the networks' 1/240 s (`docs/decisions.md`, entry 4), in one substep or four.
    let substeps = if rng.chance(0.5) { 1 } else { 4 };
    let mut world = World::new(Settings { step: Seconds::new(crate::DT_COUPLED), substeps, ..Settings::default() });
    built(
        &mut world,
        &BodyDesc::fixed(cuboid(200.0, 1.0, 200.0), Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0))),
    )?;
    Ok(world)
}
