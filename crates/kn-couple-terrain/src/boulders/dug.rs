//! The stones of a stretch of ground, and those dug up.
//!
//! A stone lies latent until a tool's lip has lowered the ground over it to its top. Then it is a rigid body where it
//! lay, and the bank under its foot, to its bottom, comes out from round it: a stone in a pit its own size, which the
//! bucket now meets, and must lift or drag out over the lip of it. Loose soil parts round a stone and bears none of it.
//! Shoved, it is held back by the passive pressure of the ground ahead and no more, and ploughs through it.
//!
//! The bank's columns had soil where the stone was. That much of what came out, the stone's volume at the bank's own
//! density, was never there and stays in [`Boulders::never`], so that the world's ledger still balances to the tick;
//! the rest, dug loose from round it, is laid back on the cells about it. The stone itself weighs its own rock.

use std::collections::BTreeSet;

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_terrain::{Commit, Edit, dug};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters};

use super::latent::{Stone, StoneKey, Stones};
use super::paving::Slab;
use crate::Rest;
use crate::cutter::{centre, f64_of, share, whole};

/// Rock: granite's 2,650 kg/m³ and steel's friction on it (Barton, "The shear strength of rock and rock joints", 1976:
/// a basic friction angle of 30 to 35° for most rocks, `tan 31° = 0.6`).
pub(crate) const ROCK: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(2_650.0);
const FRICTION: f64 = 0.6;
/// The soil left over a stone at the least, m: less, and it would stand out of ground nobody dug.
const COVER: f64 = 0.05;
/// What a stone shoved along leaves under it, m: it scrapes the ground flat, and does not dig itself in.
const SKIN: f64 = 0.01;
/// What bedrock bears, N: more than anything pushes.
const ROCK_WALL: f64 = 1e9;

/// One dug up.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Dug {
    pub(super) body: BodyId,
    pub(super) rest: Rest,
    pub(super) half: DVec3,
    /// The bottom of the pit it lay in, m: where it is shoved through the ground, it digs no deeper.
    pub(super) floor: f64,
    /// What blows have put into it since it was last whole, J (`super::broken`).
    #[serde(default)]
    pub(super) struck: f64,
    /// What it is where it is no stone but paving (`super::paving`).
    #[serde(default)]
    pub(super) slab: Option<Slab>,
}

/// What a stone is made of.
pub(super) fn rock() -> Material {
    Material { density: ROCK, friction: FRICTION, ..Material::CONCRETE }
}

impl Dug {
    /// What it is made of.
    pub(super) fn material(&self) -> Material {
        if self.slab.is_some() { Slab::material() } else { rock() }
    }

    /// Its size: the side of the cube it would make, m.
    pub(super) fn size(&self) -> f64 {
        2.0 * libm::cbrt(self.half.x * self.half.y * self.half.z)
    }

    /// It as it lies now, squared up about the vertical: the box its corners reach, for its footprint and its span.
    fn lying(&self, world: &World) -> Option<Stone> {
        let pose = world.pose(self.body)?;
        let turned = |a: DVec3| pose.rotation * a;
        let sides = [DVec3::X * self.half.x, DVec3::Y * self.half.y, DVec3::Z * self.half.z].map(turned);
        // Its longest level side sets the way the box lies.
        let level = |v: DVec3| DVec3::new(v.x, 0.0, v.z);
        let along = sides
            .iter()
            .map(|&v| level(v))
            .fold(DVec3::X * 1e-9, |a, b| if b.length_squared() > a.length_squared() { b } else { a });
        let along = along.normalize_or(DVec3::X);
        let across = along.cross(DVec3::Y);
        let reach = |axis: DVec3| sides.iter().map(|v| v.dot(axis).abs()).fold(0.0, |a, b| a + b);
        let half = DVec3::new(reach(along), reach(DVec3::Y), reach(across));
        let turn = DQuat::from_mat3(&DMat3::from_cols(along, DVec3::Y, across));
        Some(Stone { key: (0, [0; 3]), half, pose: Pose::new(pose.position, turn) })
    }
}

/// The soil that came out of the last step's pits, on its way back to the ground.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Spoil {
    soil: Ledger,
    /// The cells about the pits.
    round: Vec<CellPos>,
    /// The volume of the stones in them, and of all that was to come out, m³.
    rock: f64,
    taken: f64,
}

/// The boulders of a stretch of ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Boulders {
    /// Its number in the terrain's commits.
    id: u32,
    pub(super) seed: u64,
    /// The kinds of ground that hold stones, and what they hold.
    beds: Vec<(SoilKind, Stones)>,
    met: BTreeSet<(usize, StoneKey)>,
    /// The cells tools cut in the last step.
    cut: Vec<CellPos>,
    /// Where lips go through the bank over the coming step ([`Boulders::feel`]).
    #[serde(default)]
    felt: Vec<DVec3>,
    pub(super) dug: Vec<Dug>,
    spoil: Spoil,
    never: Ledger,
    sub: u32,
    /// How many have broken in two.
    #[serde(default)]
    pub(super) breaks: u64,
}

impl Boulders {
    /// The stones of `beds` by `seed`, numbered `id` in the terrain's commits: a tool's number no tool has.
    #[must_use]
    pub const fn new(id: u32, seed: u64, beds: Vec<(SoilKind, Stones)>) -> Self {
        Self {
            id,
            seed,
            beds,
            met: BTreeSet::new(),
            cut: Vec::new(),
            felt: Vec::new(),
            dug: Vec::new(),
            spoil: Spoil { soil: Ledger::new(), round: Vec::new(), rock: 0.0, taken: 0.0 },
            never: Ledger::new(),
            sub: 0,
            breaks: 0,
        }
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// The stones dug up, in the order they were met.
    pub fn bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.dug.iter().map(|d| d.body)
    }

    /// Its slabs of paving, whole or broken.
    pub fn slabs(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.dug.iter().filter(|d| d.slab.is_some()).map(|d| d.body)
    }

    /// The soil from its last pits, to be laid back at the next [`Self::reach`].
    #[must_use]
    pub const fn held(&self) -> &Ledger {
        &self.spoil.soil
    }

    /// The soil the ground's columns held where there was rock.
    #[must_use]
    pub const fn never(&self) -> &Ledger {
        &self.never
    }

    /// The latent stones lying whole between `lo` and `hi`, m, in `ground` as it was before anything dug it: each inside
    /// one bed of its own kind of soil, under [`COVER`] at the least.
    #[must_use]
    pub fn latent(&self, ground: &Ground, lo: DVec3, hi: DVec3) -> Vec<Stone> {
        let mut out = Vec::new();
        for bed in 0..self.beds.len() {
            self.each(bed, ground, (lo, hi), |stone| out.push(stone));
        }
        out
    }

    /// Calls `found` with each stone of bed `bed` that has any of itself between `lo` and `hi` and lies whole in its
    /// ground.
    fn each(&self, bed: usize, ground: &Ground, (lo, hi): (DVec3, DVec3), mut found: impl FnMut(Stone)) {
        let Some((kind, stones)) = self.beds.get(bed) else { return };
        // A bed's own stream of numbers.
        let seed = self.seed.wrapping_add(0x9E37_79B9_7F4A_7C15_u64.wrapping_mul(1 + u64::try_from(bed).unwrap_or(0)));
        for stone in stones.between(seed, lo, hi) {
            if self.met.contains(&(bed, stone.key)) {
                continue;
            }
            let [bottom, top] = stone.span();
            let p = stone.pose.position;
            let inside = p.x >= lo.x && p.x <= hi.x && p.z >= lo.z && p.z <= hi.z && top >= lo.y && bottom <= hi.y;
            let bedded = foot(&stone, 0.0).into_iter().all(|cell| {
                let surface = ground.original_units(cell);
                let under = |y: f64| surface - whole(y / UNIT.value());
                let kind_at = |y: f64| ground.strata(cell).and_then(|s| s.kind_at(under(y)));
                f64_of(surface) * UNIT.value() - top >= COVER
                    && kind_at(top) == Some(*kind)
                    && kind_at(bottom) == Some(*kind)
            });
            if inside && bedded {
                found(stone);
            }
        }
    }

    /// Notes where a step's `commits` lower the bank, for the next [`Self::reach`].
    pub fn watch<'a>(&mut self, commits: impl IntoIterator<Item = &'a Commit>) {
        self.cut.extend(commits.into_iter().filter_map(|c| match c.edit {
            Edit::Cut { cell, .. } => Some(cell),
            _ => None,
        }));
    }

    /// Notes that `cell` has been dug by other means than a commit.
    pub fn opened(&mut self, cell: CellPos) {
        self.cut.push(cell);
    }

    /// Notes that a lip that breaks the ground as it goes, a plough's or a tine's, is about to be at `at`: a stone that reaches over it there is met by the tool
    /// itself, before the ground over it is open.
    pub fn feel(&mut self, at: DVec3) {
        self.felt.push(at);
    }

    /// Before a step: the stones that the ground the tools have cut ([`Self::watch`]) now stands open to and those a lip meets ([`Self::feel`]), each made a body
    /// and its pit dug round it; the bank that the ones dug before have been shoved into; and what came out of the last
    /// step's cuts laid back. The commits are the terrain's coming step's.
    pub fn reach(&mut self, world: &mut World, ground: &Ground) -> Vec<Commit> {
        let mut cut = core::mem::take(&mut self.cut);
        cut.sort_unstable();
        cut.dedup();
        let level = |cell: CellPos| f64_of(ground.solid_units(cell)) * UNIT.value();
        let mut at: Vec<(CellPos, f64)> = cut.into_iter().map(|cell| (cell, level(cell))).collect();
        for p in core::mem::take(&mut self.felt) {
            at.push((CellPos::under(Meters::new(p.x), Meters::new(p.z)), p.y));
        }
        let mut edits = self.lay_back();
        edits.extend(self.plough(world, ground));
        for bed in 0..self.beds.len() {
            let mut open = Vec::new();
            let wide = self.beds.get(bed).map_or(0.0, |(_, s)| s.widest());
            for &(cell, level) in &at {
                let middle = centre(cell);
                let reach = DVec3::new(wide, 0.0, wide);
                let (lo, hi) = (middle - reach, middle + reach);
                let (lo, hi) = (lo.with_y(level), hi.with_y(level + wide));
                self.each(bed, ground, (lo, hi), |stone| {
                    if stone.span()[1] >= level && covers(&stone, cell, 0.0) && !open.contains(&stone) {
                        open.push(stone);
                    }
                });
            }
            for stone in open {
                self.met.insert((bed, stone.key));
                edits.extend(self.dig_up(world, ground, &stone));
            }
        }
        edits
            .into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }

    /// `stone` as a body, and the cuts that open its pit.
    fn dig_up(&mut self, world: &mut World, ground: &Ground, stone: &Stone) -> Vec<Edit> {
        let shape = Shape::cuboid(stone.half * 2.0);
        let Ok(body) = world.add_body(&BodyDesc::dynamic(shape, rock(), stone.pose)) else { return Vec::new() };
        if let Some(rest) = Rest::new(body, shape, FRICTION) {
            self.dug.push(Dug {
                body,
                rest: rest.through_loose(),
                half: stone.half,
                floor: stone.span()[0],
                struck: 0.0,
                slab: None,
            });
        }
        let (out, taken) = self.open(ground, stone, 0.0, stone.span()[0]);
        self.spoil.rock += stone.volume().min(taken);
        out
    }

    /// The cuts that take the bank down to `floor` where `stone` reaches `into` it or more, m, and the volume they take;
    /// what comes out goes round it.
    fn open(&mut self, ground: &Ground, stone: &Stone, into: f64, floor: f64) -> (Vec<Edit>, f64) {
        let foot = foot(stone, into);
        let bottom = whole(floor / UNIT.value());
        let (mut taken, mut out) = (0.0, Vec::new());
        for &cell in &foot {
            let units = ground.solid_units(cell) - bottom;
            if units > 0 {
                taken += f64_of(units) * UNIT.value() * CELL.value() * CELL.value();
                out.push(Edit::Cut { cell, units });
                out.push(Edit::Loosen { cell });
            }
        }
        // What lies loose there goes with it, away from the stone's middle.
        let under = self::foot(stone, 0.0);
        let round = ring(&under);
        for &cell in under.iter().filter(|&&c| ground.loose_ticks(c).iter().any(|&n| n > 0)) {
            let away = |c: CellPos| centre(c) - stone.pose.position.with_y(0.0);
            let out_of = away(cell).normalize_or(DVec3::X);
            let least = |c: &&CellPos| (away(**c).normalize_or_zero() - out_of).length_squared();
            if let Some(&to) = round.iter().min_by(|a, b| least(a).total_cmp(&least(b))) {
                out.push(Edit::Shift { cell, leave: Meters::new(0.0), to });
            }
        }
        if taken > 0.0 {
            self.spoil.round.extend(round);
            self.spoil.taken += taken;
        }
        (out, taken)
    }

    /// The bank the dug stones have been shoved into since, opened: past half a cell, the ground ahead has failed.
    fn plough(&mut self, world: &World, ground: &Ground) -> Vec<Edit> {
        let shoved: Vec<(Stone, f64)> =
            self.dug.iter().filter_map(|d| d.lying(world).map(|s| (s, d.floor.max(s.span()[0])))).collect();
        shoved.iter().flat_map(|(stone, floor)| self.open(ground, stone, 0.5 * CELL.value(), *floor + SKIN).0).collect()
    }

    /// Phase 4: takes in the `soil` the terrain cut for it: from the pits opened by the last [`Self::reach`].
    pub fn fill(&mut self, soil: &mut Ledger) -> bool {
        self.spoil.soil.absorb(soil)
    }

    /// The soil that came out of the last pits, less what was never there, laid on the cells about them.
    fn lay_back(&mut self) -> Vec<Edit> {
        let mut spoil = core::mem::take(&mut self.spoil);
        let rock = if spoil.taken > 0.0 { spoil.rock / spoil.taken } else { 0.0 };
        let mut rock = spoil.soil.take(share(spoil.soil.total(), rock));
        self.never.absorb(&mut rock);
        let mut out = Vec::new();
        for (i, &cell) in spoil.round.iter().enumerate() {
            let left = u64::try_from(spoil.round.len() - i).unwrap_or(1);
            let part = spoil.soil.take(spoil.soil.total().div_ceil(left));
            for kind in SoilKind::ALL {
                let mut ticks = part.ticks(kind);
                while ticks > 0 {
                    let n = u32::try_from(ticks).unwrap_or(u32::MAX);
                    ticks -= u64::from(n);
                    out.push(Edit::Deposit { cell, kind, ticks: n });
                }
            }
        }
        out
    }

    /// Phase 1: the stones dug up stand on the ground as it is. False where the world refused one's rows.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        self.dug.retain(|d| world.pose(d.body).is_some());
        let gravity = world.settings().gravity.length();
        let mut ok = true;
        for d in &mut self.dug {
            let Some(lying) = d.lying(world) else { continue };
            let wall = |normal: DVec3| Some(passive(gravity, ground, &lying, -normal));
            ok &= d.rest.prepare_against(world, ground, wall);
        }
        ok
    }
}

/// The most the ground ahead of `stone` the way `toward` bears it back with, N: Rankine's passive earth pressure on a wall
/// as wide as the stone is that way and as deep as the ground stands over its bottom, `w (½ γ d² K_p + 2 c d √K_p)`,
/// `K_p = tan²(45° + φ/2)` (Das, *Principles of Foundation Engineering*, 7th ed., 2010, ch. 13).
fn passive(gravity: f64, ground: &Ground, stone: &Stone, toward: DVec3) -> f64 {
    let [along, across] = [DVec3::X, DVec3::Z].map(|a| stone.pose.rotation * a);
    let reach = |axis: DVec3| stone.half.x * along.dot(axis).abs() + stone.half.z * across.dot(axis).abs();
    let beside = DVec3::Y.cross(toward);
    let face = stone.pose.position + toward * (reach(toward) + 0.5 * CELL.value());
    let cell = CellPos::under(Meters::new(face.x), Meters::new(face.z));
    let surface = f64_of(ground.solid_units(cell)) * UNIT.value();
    let depth = (surface - stone.span()[0]).max(0.0);
    let Some(kind) = ground.kind_at(cell, whole((surface - 0.5 * depth) / UNIT.value())) else { return ROCK_WALL };
    let soil = dug(ground, cell, kind, Meters::new(depth));
    let root = libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * soil.friction.value());
    let weight = 0.5 * soil.bank_density.value() * gravity * depth * depth * root * root;
    2.0 * reach(beside) * (weight + 2.0 * soil.cohesion.value() * depth * root)
}

/// Whether `stone`'s footprint reaches more than `into` metres into `cell`: two rectangles, that near along each of
/// their sides.
fn covers(stone: &Stone, cell: CellPos, into: f64) -> bool {
    let (half, c) = (0.5 * CELL.value(), centre(cell));
    let off = c - stone.pose.position;
    let [along, across] = [DVec3::X, DVec3::Z].map(|a| stone.pose.rotation * a);
    let own = |axis: DVec3| stone.half.x * axis.dot(along).abs() + stone.half.z * axis.dot(across).abs();
    let square = |axis: DVec3| half * (axis.x.abs() + axis.z.abs());
    [DVec3::X, DVec3::Z, along, across].iter().all(|&axis| off.dot(axis).abs() + into < own(axis) + square(axis))
}

/// The cells `stone`'s footprint reaches more than `into` metres into, in order.
fn foot(stone: &Stone, into: f64) -> Vec<CellPos> {
    let reach = DVec3::splat(libm::hypot(stone.half.x, stone.half.z));
    let p = stone.pose.position;
    let of = |v: DVec3| CellPos::under(Meters::new(v.x), Meters::new(v.z));
    let (lo, hi) = (of(p - reach), of(p + reach));
    let cells = (lo.z..=hi.z).flat_map(|z| (lo.x..=hi.x).map(move |x| CellPos::new(x, z)));
    cells.filter(|&cell| covers(stone, cell, into)).collect()
}

/// The cells that touch `foot` and are not of it, in order.
fn ring(foot: &[CellPos]) -> Vec<CellPos> {
    let near = foot.iter().flat_map(|c| {
        [-1, 0, 1].into_iter().flat_map(move |z| [-1, 0, 1].map(move |x| CellPos::new(c.x + x, c.z + z)))
    });
    near.filter(|c| !foot.contains(c)).collect::<BTreeSet<_>>().into_iter().collect()
}
