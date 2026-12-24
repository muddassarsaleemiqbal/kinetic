//! Tree roots in the ground a bucket digs (`terrain.md` §3.9).
//!
//! A root lies latent, a straight tapered line, until a lip runs into it from the side: then it bows out ahead of the lip and holds it back, more the further the lip
//! has dragged it, up to what breaks it or draws it out ([`Snag`]). Then it is gone over the bucket's width, and the piece on either side, now cut off there, holds less the next time.
//! What it holds with goes on the lip's cutting row with the soil's draft ([`Bucket::snag`]), where along the lip the root lies.
//!
//! The soil round it holds it across with what a strip of its width bears at its depth (Terzaghi's capacity) and rubs along it with half its strength there, as roots are taken to (Gray and
//! Sotir 1996, by Meijer and others). Its wood takes no soil's place: main roots are under a hundredth of the ground they run through.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::dug;
use kn_terrain_soil::{Footing, capacity};
use kn_terrain_tool::{RootWood, Snag};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Meters, Pascals, PascalsPerMeter};

use crate::Bucket;
use crate::cutter::{f64_of, forward, whole};

/// The part of the soil's own strength that rubs along a root.
const RUBS: f64 = 0.5;
/// Under this width, m, a root is one of the many fine ones that are the soil's own strength.
const FINE: f64 = 0.005;
/// How far behind a lip a root still counts as just met, m.
const JUST: f64 = 0.02;

/// A root, or what is left of one.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Root {
    /// Its two ends, m, world, and its width at each.
    pub ends: [DVec3; 2],
    /// Its width at each end.
    pub widths: [Meters; 2],
    /// Its wood.
    pub wood: RootWood,
    /// Whether it has been cut off at each.
    pub cut: [bool; 2],
}

impl Root {
    fn at(&self, s: f64) -> DVec3 {
        self.ends[0].lerp(self.ends[1], s)
    }

    fn wide(&self, s: f64) -> Meters {
        self.widths[0] + (self.widths[1] - self.widths[0]) * s
    }

    /// The part of it from `from` to `to`, 0 to 1 along it.
    fn part(&self, [from, to]: [f64; 2]) -> Self {
        let cut = [self.cut[0] || from > 0.0, self.cut[1] || to < 1.0];
        Self { ends: [from, to].map(|s| self.at(s)), widths: [from, to].map(|s| self.wide(s)), cut, ..*self }
    }
}

/// One that a lip is dragging.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Caught {
    root: usize,
    /// The bucket's number in the terrain's commits.
    by: u32,
    /// How far ahead of the lip its nearest point lay when it was met, m.
    from: f64,
}

/// Where a root lies before a lip.
struct Meets {
    /// Its part before the lip, 0 to 1 along it, and the point of that nearest to it.
    span: [f64; 2],
    near: f64,
    /// How far ahead of the lip its nearest point and its furthest lie, m.
    ahead: [f64; 2],
    /// Where along the lip it pulls, 0 to 1.
    place: f64,
}

/// The roots of a stretch of ground.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rooted {
    roots: Vec<Root>,
    caught: Vec<Caught>,
    /// How many have parted, and the most one held a lip with, N.
    parted: u32,
    most: f64,
}

impl Rooted {
    /// The ground's `roots`.
    #[must_use]
    pub const fn new(roots: Vec<Root>) -> Self {
        Self { roots, caught: Vec::new(), parted: 0, most: 0.0 }
    }

    /// Those that are left.
    #[must_use]
    pub fn roots(&self) -> &[Root] {
        &self.roots
    }

    /// How many a lip has parted, and the most they have held one with, N.
    #[must_use]
    pub const fn parted(&self) -> (u32, f64) {
        (self.parted, self.most)
    }

    /// Before a step, and before `bucket` is prepared for it: the roots its lip has met and drags hold it, and those that part are gone.
    pub fn hold(&mut self, world: &World, ground: &Ground, bucket: &mut Bucket) {
        let id = bucket.id();
        let Some((lip, speed)) = bucket.going(world) else {
            self.caught.retain(|c| c.by != id);
            return bucket.snag(None);
        };
        let ahead = forward(lip);
        let gravity = world.settings().gravity.length();
        let step = JUST.max(speed * world.settings().step.value());
        let (mut force, mut turn, mut gone) = (0.0, 0.0, Vec::new());
        for (n, root) in self.roots.iter().enumerate() {
            let held = self.caught.iter().position(|c| c.root == n && c.by == id);
            let met = meets(root, lip, ahead).filter(|m| m.ahead[0] <= 0.0);
            let Some(met) = met.filter(|m| held.is_some() || m.ahead[1] >= -step) else {
                held.map(|i| self.caught.swap_remove(i));
                continue;
            };
            let from = match held.and_then(|i| self.caught.get(i)) {
                Some(c) => c.from,
                None => {
                    self.caught.push(Caught { root: n, by: id, from: met.ahead[0] });
                    met.ahead[0]
                }
            };
            let holds = snag(root, met.near, ground, gravity).holds();
            let dragged = (from - met.ahead[0]).max(0.0) / holds.gives.value();
            if dragged >= 1.0 {
                gone.push((n, met.span));
                self.most = self.most.max(holds.most.value());
                continue;
            }
            let now = holds.most.value() * dragged;
            (force, turn) = (force + now, turn + now * met.place);
        }
        self.part(gone);
        bucket.snag((force > 0.0).then(|| (force, turn / force)));
    }

    /// Takes out of each root its part before the lip that parted it.
    fn part(&mut self, gone: Vec<(usize, [f64; 2])>) {
        // From the last, so that the numbers before it still hold.
        for (n, [from, to]) in gone.into_iter().rev() {
            self.parted += 1;
            self.caught.retain(|c| c.root != n);
            let Some(root) = self.roots.get(n).copied() else { continue };
            let left = [[0.0, from], [to, 1.0]].map(|span| root.part(span));
            let mut left = left.into_iter().filter(|r| {
                (r.ends[1] - r.ends[0]).length() > CELL.value() && r.widths.iter().any(|w| w.value() > FINE)
            });
            match left.next() {
                Some(first) => {
                    if let Some(place) = self.roots.get_mut(n) {
                        *place = first;
                    }
                    self.roots.extend(left);
                }
                None => {
                    self.roots.swap_remove(n);
                    let last = self.roots.len();
                    // The last one has its number now.
                    self.caught.iter_mut().filter(|c| c.root == last).for_each(|c| c.root = n);
                }
            }
        }
    }
}

/// Where `root` lies before the lip from `lip[0]` to `lip[1]`, which goes level `ahead`; none where it lies wide of it, or under it.
fn meets(root: &Root, lip: [DVec3; 2], ahead: DVec3) -> Option<Meets> {
    let long = (lip[1] - lip[0]).with_y(0.0).length();
    let across = (lip[1] - lip[0]).with_y(0.0).try_normalize()?;
    let place = |s: f64| (root.at(s) - lip[0]).dot(across) / long;
    let [a, b] = [place(0.0), place(1.0)];
    // The part of it that is between the lip's two ends.
    let span = if (b - a).abs() < 1e-9 {
        (0.0..=1.0).contains(&a).then_some([0.0, 1.0])?
    } else {
        let [p, q] = [(0.0 - a) / (b - a), (1.0 - a) / (b - a)];
        [p.min(q).max(0.0), p.max(q).min(1.0)]
    };
    // A stump of one beside where it parted is not before the lip.
    if (span[1] - span[0]) * (root.ends[1] - root.ends[0]).length() < JUST {
        return None;
    }
    let off = |s: f64| (root.at(s) - lip[0]).dot(ahead);
    let near = if off(span[0]) <= off(span[1]) { span[0] } else { span[1] };
    let far = span[0] + span[1] - near;
    let over = root.at(near).y - lip[0].lerp(lip[1], place(near).clamp(0.0, 1.0)).y;
    // It lies along so much of the lip as is hardly further off: all of it, for one square across.
    let lies = near + (far - near) * (JUST / (off(far) - off(near)).max(JUST));
    (over > 0.0 && root.wide(near).value() > FINE).then(|| Meets {
        span,
        near,
        ahead: [off(near), off(far)],
        place: place(0.5 * (near + lies)).clamp(0.0, 1.0),
    })
}

/// `root` where a lip has it, `s` along it, in the soil round it.
fn snag(root: &Root, s: f64, ground: &Ground, gravity: f64) -> Snag {
    let (at, width) = (root.at(s), root.wide(s));
    let long = (root.ends[1] - root.ends[0]).length();
    let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
    let depth = (f64_of(ground.original_units(cell)) * UNIT.value() - at.y).max(0.0);
    let soil = ground.kind_at(cell, whole(at.y / UNIT.value())).map(|kind| {
        let soil = dug(ground, cell, kind, Meters::new(depth));
        let weight = PascalsPerMeter::new(soil.bank_density.value() * gravity);
        let strip = Footing::new(width, Meters::new(long.max(width.value())));
        let across = capacity(&strip, Meters::new(depth), soil.cohesion, soil.friction, weight);
        let shear = soil.cohesion.value() + weight.value() * depth * libm::tan(soil.friction.value());
        [across, Pascals::new(RUBS * shear)]
    });
    Snag {
        wood: root.wood,
        width,
        arms: [(root.cut[0], s), (root.cut[1], 1.0 - s)].map(|(cut, share)| cut.then_some(Meters::new(share * long))),
        soil: soil.unwrap_or([Pascals::new(0.0); 2]),
    }
}

#[cfg(test)]
mod tests;
