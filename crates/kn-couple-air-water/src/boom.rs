//! The wind on a lattice boom of welded members, each a body of its own (`air-water-aero.md` §1.1): the boom is cut into
//! a few lengths, each loaded as one by the crane codes' method (`kn_aero_surface::Lattice`), and each length's load is
//! put on its members, so the boom sways as a whole and its welds feel the wind.
//!
//! - **Cut up** as it stands when it is made, a member that runs through several lengths cut with them, so a chord may be
//!   one body from end to end, or the whole boom one body. A member lying in the plane of a face, both its ends on it,
//!   shows its steel there: its length across the sight line times its breadth.
//!   A chord lies in two faces and shows in both. A face's steel is the mean of the two of its pair, which on a boom
//!   built alike on both sides are the same.
//! - **Each step** a length stands where its members are: its centre their mean by the steel they show, its axes turned
//!   with its first member, and the air past it the wind there less that centre's own velocity.
//! - **Shared out** by the steel each member shows the wind, the leeward face's by the shielding less, as the code
//!   has the two faces share the load. A force at each member's middle.
//!
//! - **Iced** over ([`LatticeBoom::glaze`]), every member is wider by twice the ice's thickness, which fills the faces and catches more wind, and
//!   weighs the more by a ring of glaze round it, put on its middle as a force; the ice's own inertia is left out.
//!
//! The boom is told again ([`LatticeBoom::new`]) when a member is lost or bent out of its face; members the world no
//! longer has are left out. The load is explicit: a boom's drag holds back a few hundredths of its speed a second.

use kn_aero_surface::panel::lattice::{Lattice, Steel};
use kn_aero_surface::{Flow, Wrench};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, Burden, World};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, PascalSeconds, SquareMeters};

/// How far off a face's plane, over the boom's width, a member's end may lie and be on it.
const ON_FACE: f64 = 0.05;
/// Glaze's density, kg/m³ (Jones 1998).
const GLAZE: f64 = 900.0;

/// A member: its body, its two ends in the body's axes, and its breadth, round or flat-sided.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Member {
    /// Its body.
    pub body: BodyId,
    /// Its ends, body axes.
    pub ends: [DVec3; 2],
    /// Its outside diameter, or a flat-sided member's breadth across the wind.
    pub breadth: Meters,
    /// Whether it is round.
    pub round: bool,
}

/// Which way a boom runs and the normal of its first pair of faces, world axes, and how many lengths it is cut into.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cut {
    /// Along the boom.
    pub axis: DVec3,
    /// Across it, square on to a face.
    pub face: DVec3,
    /// How many lengths (`air-water-aero.md` §1.1: at most 12 a boom).
    pub lengths: usize,
}

/// A member's part in its length: its middle in its body's axes, and what steel it shows on the faces towards `+face`,
/// `−face`, `+side` and `−side`, m².
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Part {
    body: BodyId,
    middle: DVec3,
    shows: [f64; 4],
    /// How long the piece is and how broad, m.
    long: f64,
    broad: f64,
}

impl Part {
    /// How many times as broad `ice` metres of glaze make it.
    fn grown(&self, ice: f64) -> f64 {
        1.0 + 2.0 * ice / det::max(self.broad, 1e-3)
    }

    /// What that glaze weighs on it, kg.
    fn iced(&self, ice: f64) -> f64 {
        core::f64::consts::PI * ice * (self.broad + ice) * GLAZE * self.long
    }
}

/// A part as it stands this step: its middle, how fast that moves (world) and the steel it shows on all faces, m².
struct Seen<'a> {
    part: &'a Part,
    at: DVec3,
    velocity: DVec3,
    steel: f64,
}

/// One length: its lattice in its first member's axes, and its parts.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Length {
    lattice: Lattice,
    parts: Vec<Part>,
    /// The flat-sided members' mean breadth, the area they show over their length, m.
    flat: f64,
}

/// A lattice boom in the wind.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LatticeBoom {
    lengths: Vec<Length>,
    /// The glaze round every member, its radial thickness.
    pub glaze: Meters,
}

/// A member as it stands, or the piece of it in one length, world axes.
#[derive(Clone, Copy)]
struct Standing<'a> {
    member: &'a Member,
    ends: [DVec3; 2],
}

impl Standing<'_> {
    /// The piece of it between `from` and `to` along `axis`: whole where it lies across the axis at `from` or short of
    /// `to`.
    fn between(&self, axis: DVec3, from: f64, to: f64) -> Option<Self> {
        let [a, b] = self.ends;
        let (x, run) = (a.dot(axis), (b - a).dot(axis));
        if run.abs() <= 1e-9 * (b - a).length() {
            return (x >= from && x < to).then_some(*self);
        }
        let cut = |at: f64| det::clamp((at - x) / run, 0.0, 1.0);
        let (s, t) = (cut(from), cut(to));
        (s != t).then(|| Self { ends: [a + (b - a) * det::min(s, t), a + (b - a) * det::max(s, t)], ..*self })
    }
}

/// The box round the boom: its axes, and its least and greatest reach along each of them.
struct Extent {
    axes: [DVec3; 3],
    reach: [(f64, f64); 3],
}

impl Extent {
    fn new(standing: &[Standing<'_>], axes: [DVec3; 3]) -> Self {
        let reach = axes.map(|a| {
            standing
                .iter()
                .flat_map(|s| s.ends)
                .map(|p| p.dot(a))
                .fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)))
        });
        Self { axes, reach }
    }

    fn width(&self, k: usize) -> f64 {
        self.reach.get(k).map_or(0.0, |(lo, hi)| det::max(hi - lo, 0.0))
    }

    /// The steel `s` shows on each of the four long faces.
    fn shows(&self, s: &Standing<'_>) -> [f64; 4] {
        let [a, b] = s.ends;
        let mut out = [0.0; 4];
        for (k, pair) in out.chunks_mut(2).enumerate() {
            let (Some(axis), Some(&(lo, hi))) = (self.axes.get(k + 1), self.reach.get(k + 1)) else { continue };
            let near = ON_FACE * det::max(hi - lo, 1e-9);
            let seen = b - a - *axis * (b - a).dot(*axis);
            for (area, plane) in pair.iter_mut().zip([hi, lo]) {
                if (a.dot(*axis) - plane).abs() <= near && (b.dot(*axis) - plane).abs() <= near {
                    *area = seen.length() * s.member.breadth.value();
                }
            }
        }
        out
    }
}

impl LatticeBoom {
    /// The boom of `members` as they stand in `world`, cut as `cut` says. `None` with no members in the world, no way
    /// for it to run, or no width.
    #[must_use]
    pub fn new(world: &World, members: &[Member], cut: &Cut) -> Option<Self> {
        let axis = cut.axis.try_normalize()?;
        let face = (cut.face - axis * cut.face.dot(axis)).try_normalize()?;
        let axes = [axis, face, axis.cross(face)];
        let standing: Vec<Standing<'_>> = members
            .iter()
            .filter_map(|member| {
                let pose = world.pose(member.body)?;
                Some(Standing { member, ends: member.ends.map(|p| pose.transform_point(p)) })
            })
            .collect();
        let extent = Extent::new(&standing, axes);
        let (&(from, _), long) = (extent.reach.first()?, extent.width(0));
        if standing.is_empty() || long <= 0.0 || extent.width(1) <= 0.0 || extent.width(2) <= 0.0 {
            return None;
        }
        let count = cut.lengths.max(1);
        let each = long / f64::from(u32::try_from(count).ok()?);
        let mut lengths = Vec::with_capacity(count);
        let mut at = from;
        for k in 0..count {
            let last = k + 1 == count;
            // The ends take in what stands on them.
            let to = if last { f64::MAX } else { at + each };
            let start = if k == 0 { f64::MIN } else { at };
            let here: Vec<Standing<'_>> = standing.iter().filter_map(|s| s.between(axis, start, to)).collect();
            lengths.extend(Length::new(world, &extent, &here, each));
            at += each;
        }
        Some(Self { lengths, glaze: Meters::ZERO })
    }

    /// How many lengths carry steel.
    #[must_use]
    pub fn lengths(&self) -> usize {
        self.lengths.len()
    }

    /// The solidity of each length's first pair of faces, ice and all.
    pub fn solidities(&self) -> impl Iterator<Item = f64> + '_ {
        self.lengths.iter().map(|l| l.iced(self.glaze.value()).solidity(0))
    }

    /// What the glaze on it weighs.
    #[must_use]
    pub fn ice(&self) -> Kilograms {
        let parts = self.lengths.iter().flat_map(|l| &l.parts);
        Kilograms::new(parts.map(|p| p.iced(self.glaze.value())).sum())
    }

    /// Loads the members with the wind for the coming step, `wind` its velocity at a point of the world, in air of
    /// `density` and `viscosity`, and with the weight of its glaze. Returns the whole load, about the world's origin.
    pub fn load(
        &self,
        world: &mut impl Burden,
        wind: &dyn Fn(DVec3) -> DVec3,
        (density, viscosity): (KilogramsPerCubicMeter, PascalSeconds),
    ) -> Wrench {
        let mut total = Wrench::default();
        for length in &self.lengths {
            let still = Flow { air: DVec3::ZERO, spin: DVec3::ZERO, density, viscosity };
            for load in [length.load(world, wind, &still, self.glaze.value()), length.weigh(world, self.glaze.value())]
            {
                total.force += load.force;
                total.moment += load.moment;
            }
        }
        total
    }
}

impl Length {
    /// The length `each` long of the members `here`: `None` where they show no steel.
    fn new(world: &World, extent: &Extent, here: &[Standing<'_>], each: f64) -> Option<Self> {
        let parts: Vec<(Part, &Member)> = here
            .iter()
            .filter_map(|s| {
                let [a, b] = s.ends;
                let middle = world.pose(s.member.body)?.inverse().transform_point((a + b) * 0.5);
                let (long, broad) = ((b - a).length(), s.member.breadth.value());
                Some((Part { body: s.member.body, middle, shows: extent.shows(s), long, broad }, s.member))
            })
            .collect();
        let pose = world.pose(parts.first()?.0.body)?;
        let steel = [0, 2].map(|k: usize| {
            let shown: Vec<(f64, &Member)> =
                parts.iter().map(|(p, m)| (0.5 * p.shows.iter().skip(k).take(2).sum::<f64>(), *m)).collect();
            steel(&shown)
        });
        if steel.iter().all(|s| s.area().value() <= 0.0) {
            return None;
        }
        let back = pose.rotation.inverse();
        let [axis, face, _] = extent.axes;
        let lattice = Lattice {
            centre: DVec3::ZERO,
            axis: back * axis,
            face: back * face,
            length: Meters::new(each),
            width: [1, 2].map(|k| Meters::new(extent.width(k))),
            steel,
        };
        let (area, long) = parts.iter().filter(|(_, m)| !m.round).fold((0.0, 0.0), |(area, long), (p, _)| {
            let shows: f64 = p.shows.iter().sum();
            (area + shows, long + shows / det::max(p.broad, 1e-3))
        });
        let flat = if long > 0.0 { area / long } else { 0.0 };
        Some(Self { lattice, parts: parts.into_iter().map(|(p, _)| p).collect(), flat })
    }

    /// Its lattice with `ice` metres of glaze round every member.
    fn iced(&self, ice: f64) -> Lattice {
        if ice <= 0.0 {
            return self.lattice;
        }
        let grown = |broad: f64| if broad > 0.0 { 1.0 + 2.0 * ice / broad } else { 1.0 };
        let steel = self.lattice.steel.map(|s| Steel {
            flat: s.flat * grown(self.flat),
            round: s.round.map(|(area, d)| (area * grown(d.value()), d * grown(d.value()))),
        });
        Lattice { steel, ..self.lattice }
    }

    /// Hangs the weight of `ice` metres of glaze on its members.
    fn weigh(&self, world: &mut impl Burden, ice: f64) -> Wrench {
        let mut total = Wrench::default();
        if ice <= 0.0 {
            return total;
        }
        let down = world.settings().gravity;
        for part in &self.parts {
            let Some(pose) = world.pose(part.body) else { continue };
            let (at, weight) = (pose.transform_point(part.middle), down * part.iced(ice));
            world.apply_force(part.body, weight, at);
            total.force += weight;
            total.moment += at.cross(weight);
        }
        total
    }

    /// Loads its members for the coming step.
    fn load(&self, world: &mut impl Burden, wind: &dyn Fn(DVec3) -> DVec3, still: &Flow, ice: f64) -> Wrench {
        let lattice = self.iced(ice);
        let standing: Vec<Seen<'_>> = self
            .parts
            .iter()
            .filter_map(|part| {
                let (pose, (v, w)) = (world.pose(part.body)?, world.velocity(part.body)?);
                let at = pose.transform_point(part.middle);
                Some(Seen {
                    part,
                    at,
                    velocity: v + w.cross(at - pose.position),
                    steel: part.shows.iter().sum::<f64>() * part.grown(ice),
                })
            })
            .collect();
        let shown: f64 = standing.iter().map(|s| s.steel).sum();
        let turn = standing.first().and_then(|s| world.pose(s.part.body)).map(|p| p.rotation);
        let (Some(turn), true) = (turn, shown > 0.0) else { return Wrench::default() };
        let (centre, velocity) = standing.iter().fold((DVec3::ZERO, DVec3::ZERO), |(at, v), s| {
            let share = s.steel / shown;
            (at + s.at * share, v + s.velocity * share)
        });
        let air = wind(centre) - velocity;
        let force = turn * lattice.loads(&Flow { air: turn.inverse() * air, ..*still }).force;
        // Each face's share of the wind: square on or not, and shielded or not.
        let across = air - (turn * self.lattice.axis) * air.dot(turn * self.lattice.axis);
        let Some(way) = across.try_normalize() else { return Wrench::default() };
        let face = turn * self.lattice.face;
        let sides = [face, (turn * self.lattice.axis).cross(face)];
        let mut faces = [0.0; 4];
        for (k, (pair, side)) in faces.chunks_mut(2).zip(sides).enumerate() {
            let square = way.dot(side);
            for (share, towards) in pair.iter_mut().zip([1.0, -1.0]) {
                // The face towards `side` meets a wind that blows against it.
                let shield = if square * towards < 0.0 { 1.0 } else { lattice.shielded(k) };
                *share = square * square * shield;
            }
        }
        let weight = |p: &Part| p.grown(ice) * p.shows.iter().zip(&faces).map(|(a, f)| a * f).sum::<f64>();
        let all: f64 = standing.iter().map(|s| weight(s.part)).sum();
        let mut total = Wrench::default();
        if all > 0.0 {
            for Seen { part, at, .. } in &standing {
                let share = force * (weight(part) / all);
                if share != DVec3::ZERO {
                    world.apply_force(part.body, share, *at);
                    total.force += share;
                    total.moment += at.cross(share);
                }
            }
        }
        total
    }
}

/// The steel of one face: what each member shows on it, flat-sided or round, the round ones by their diameters, the
/// widest members (the chords) apart from the rest at their mean.
fn steel(shown: &[(f64, &Member)]) -> Steel {
    let widest = shown.iter().filter(|(a, m)| m.round && *a > 0.0).map(|(_, m)| m.breadth.value()).fold(0.0, det::max);
    let mut out = Steel::default();
    let (mut flat, mut chords, mut lacing, mut widths) = (0.0, 0.0, 0.0, 0.0);
    for (area, m) in shown {
        let breadth = m.breadth.value();
        if !m.round {
            flat += area;
        } else if breadth >= widest {
            chords += area;
        } else {
            lacing += area;
            widths += area * breadth;
        }
    }
    let slim = if lacing > 0.0 { widths / lacing } else { 0.0 };
    out.flat = SquareMeters::new(flat);
    out.round = [(SquareMeters::new(chords), Meters::new(widest)), (SquareMeters::new(lacing), Meters::new(slim))];
    out
}

#[cfg(test)]
mod tests;
