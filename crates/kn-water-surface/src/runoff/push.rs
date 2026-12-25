//! What a step's fluxes leave a row of cells with: first as doubles, which is only where the second fluxes are taken, then
//! for good, in whole nanometres.

use wide::f64x4;

use super::faces::{Asks, Faces};
use super::flow::rubbed;
use super::sheet::{Block, Cells, Grid, THIN, Water, block, blocks};
use super::wide::{LANES, back, count, onward, whole};
use super::window::NM;

/// A step: its seconds a metre of cell, and its seconds by gravity and the bed's roughness squared.
#[derive(Clone, Copy, Debug)]
pub(super) struct Step {
    pub(super) r: f64,
    pub(super) drag: f64,
}

/// A row's own far faces, or what goes through them, and those of the row before it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Round<'a, T> {
    pub(super) own: &'a [T],
    pub(super) before: &'a [T],
}

/// The velocities that cells of `water` are left with, `now` deep, by their far faces, `own`, and the same faces of the cells `west`
/// of them and `north` of them, rubbed by the bed.
#[inline]
fn pushed(water: &Water, now: f64x4, (own, west, north): (&Faces, &Faces, &Faces), step: Step) -> [f64x4; 2] {
    let deep = now.simd_gt(f64x4::splat(THIN));
    if !deep.any() {
        return [f64x4::ZERO; 2];
    }
    let r = f64x4::splat(step.r);
    // Where there is no more than the film, any depth will do: it stands.
    let over = deep.select(now, f64x4::ONE);
    let Water { h, u, v, .. } = *water;
    let along = [back(west.x.far, own.x.far) - own.x.near, north.z.far - own.z.near];
    let across = [back(west.x.along, own.x.along) - own.x.along, north.z.along - own.z.along];
    let x = h * u + r * (along[0] + across[1]);
    let z = h * v + r * (along[1] + across[0]);
    let (u, v) = rubbed((x / over, z / over), over, step.drag);
    [deep & u, deep & v]
}

impl<T: Block> Round<'_, T> {
    /// What is round block `i`: its own, that of the block before it and that of the row before it.
    #[inline]
    fn at(&self, i: usize) -> (&T, &T, &T) {
        (block(self.own, i), block(self.own, i - 1), block(self.before, i))
    }
}

/// Fills `out` with what `faces` leave of a row's `water`, on its `cells` that are `on`, after `step`.
pub(super) fn lean(
    out: &mut [Water],
    (water, cells, on): (&[Water], &[Cells], &[u64]),
    faces: &Round<'_, Faces>,
    step: Step,
) {
    for i in blocks(on) {
        let (water, cells, (own, west, north)) = (block(water, i), block(cells, i), faces.at(i));
        let gain = (back(west.x.water, own.x.water) - own.x.water) + (north.z.water - own.z.water);
        let h = cells.on & (water.h + f64x4::splat(step.r) * gain).fast_max(f64x4::ZERO);
        let [u, v] = pushed(water, h, (own, west, north), step);
        if let Some(out) = out.get_mut(i) {
            *out = Water { h, u, v, w: h + cells.bed };
        }
    }
}

/// What of their water the cells of block `i` give to those before them along x and z and after them along x and z, nm.
#[inline]
pub(super) fn gives(asks: &Round<'_, Asks>, i: usize) -> [f64x4; 4] {
    let (none, (own, west, north)) = (f64x4::ZERO, asks.at(i));
    let less = |nm: f64x4| (-nm).fast_max(none);
    [less(back(west.x, own.x)), less(north.z), own.x.fast_max(none), own.z.fast_max(none)]
}

/// Fills `out` with what `asks` take from each of a row's `cells`, those `on`; whether that is more than one of them holds.
pub(super) fn add_up(out: &mut [f64x4], (cells, on): (&[Cells], &[u64]), asks: &Round<'_, Asks>) -> bool {
    let mut over = f64x4::ZERO;
    for i in blocks(on) {
        let [west, north, east, south] = gives(asks, i);
        let all = west + north + east + south;
        over |= all.simd_gt(block(cells, i).nm);
        if let Some(out) = out.get_mut(i) {
            *out = all;
        }
    }
    over.any()
}

/// Cuts what the far faces of a row's cells take, in `asks`, to the share of what their givers hold, rounded down: `cells`
/// are the row's and the next row's, and `asked` is how much is taken from each.
pub(super) fn share(asks: &mut [Asks], cells: [&[Cells]; 2], asked: [&[f64x4]; 2]) {
    let ([here, next], [asked, asked_next]) = (cells, asked);
    let mut k = (f64x4::ZERO, f64x4::ZERO);
    for (i, asks) in asks.iter_mut().enumerate() {
        let of = |cells: &[Cells], asked: &[f64x4], i: usize| (block(cells, i).nm, *block(asked, i));
        if i == 0 {
            k = of(here, asked, 0);
        }
        let n = of(here, asked, i + 1);
        let (x, z) = ((onward(k.0, n.0), onward(k.1, n.1)), of(next, asked_next, i));
        for (nm, far) in [(&mut asks.x, x), (&mut asks.z, z)] {
            if (k.1.simd_gt(k.0) | far.1.simd_gt(far.0)).any() {
                *nm = cut(*nm, k, far);
            }
        }
        k = n;
    }
}

/// `nm` cut to its share, given by the cells before their faces where it goes on and by those after them where it comes
/// back: what they hold and what is asked of them.
fn cut(nm: f64x4, near: (f64x4, f64x4), far: (f64x4, f64x4)) -> f64x4 {
    let giver = nm.simd_gt(f64x4::ZERO);
    let has = giver.select(near.0, far.0).to_array();
    let asked = giver.select(near.1, far.1).to_array();
    let mut out = nm.to_array();
    for ((nm, has), asked) in out.iter_mut().zip(has).zip(asked) {
        if asked > has {
            // Both are cells' counts, so their product is within 64 bits.
            let part = whole(nm.abs()) * whole(has) / whole(asked).max(1);
            *nm = f64::from(u32::try_from(part).unwrap_or(u32::MAX)).copysign(*nm);
        }
    }
    f64x4::new(out)
}

/// Gives a row's cells, those `on`, whose water was as it `stood`, their `water`, nm, and their velocities, `moving`, after
/// `step` of `faces` and what `asks` took through them, `late` of each block being still to come off them; what was over what a cell counts, 4.29 m of water, and has left with
/// what went over the window's sides along x.
pub(super) fn settle(
    (stood, cells, on): (&[Water], &[Cells], &[u64]),
    (faces, asks, step): (&Round<'_, Faces>, &Round<'_, Asks>, Step),
    late: impl Fn(usize) -> f64x4,
    (water, moving): (&mut [u32], &mut [[f64; 2]]),
    grid: Grid,
) -> u64 {
    let mut lost = 0.0;
    for i in blocks(on) {
        let (cells, (own, west, north)) = (block(cells, i), asks.at(i));
        let all = cells.on & (cells.nm + (back(west.x, own.x) - own.x) + (north.z - own.z));
        let after = all.fast_min(f64x4::splat(f64::from(u32::MAX)));
        if all.simd_gt(after).any() {
            lost += (all - after).to_array().iter().sum::<f64>();
        }
        let (own, west, north) = faces.at(i);
        let [u, v] = pushed(block(stood, i), (after + late(i)) / f64x4::splat(NM), (own, west, north), step);
        let (from, which) = ((i - 1) * LANES, cells.on.to_bitmask());
        let (water, moving) = (water.iter_mut().skip(from), moving.iter_mut().skip(from));
        let values = after.to_array().into_iter().zip(u.to_array().into_iter().zip(v.to_array())).enumerate();
        for ((water, moving), (k, (nm, (u, v)))) in water.zip(moving).zip(values) {
            if which >> k & 1 == 1 {
                *water = count(nm);
                *moving = [u, v];
            }
        }
    }
    let (last, lane) = grid.last();
    let over = |i: usize, lane: usize| block(asks.own, i).x.to_array().get(lane).copied().unwrap_or(0.0);
    whole(lost + over(last, lane) - over(0, LANES - 1))
}

/// What goes over the window's side along z through the far faces of a row.
pub(super) fn over(asks: &[Asks]) -> u64 {
    whole(asks.iter().flat_map(|asks| asks.z.abs().to_array()).sum())
}
