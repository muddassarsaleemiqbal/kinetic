//! The water moved through the faces in whole nanometres, and the soil in it in whole ticks. A cell asked for more than
//! it holds gives each face its share, rounded down, so what one cell loses the next gains to the unit, and nothing
//! depends on the order the cells are taken in.

use super::sheet::{Faces, Sheet};
use super::soil::KINDS;
use super::window::{NM, Runoff};

/// A signed count of whole units in `x` (rounded towards none), within a `u32`'s range.
pub(super) fn whole(x: f64) -> i64 {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    let size = libm::floor(x.abs()).min(4_294_967_295.0);
    let count = i64::try_from((size + TWO52).to_bits() - TWO52.to_bits()).unwrap_or(0);
    if x < 0.0 { -count } else { count }
}

/// Whole nanometres going from one cell to another, by their places among the running cells, or out of the window.
#[derive(Clone, Copy, Debug)]
struct Pour {
    from: usize,
    to: Option<usize>,
    nm: u64,
}

impl Runoff {
    /// Moves `r` seconds a metre of `faces`' water over `sheet`'s cells.
    pub(super) fn pour(&mut self, sheet: &Sheet, faces: &Faces, r: f64) {
        let mut pours: Vec<Pour> = Vec::with_capacity(2 * sheet.cells.len());
        // From cell `k` towards +, or from the cell past it back where the water comes that way; the window's own sides
        // give nothing back.
        let mut give = |k: usize, water: f64, next: Option<usize>, up: bool| {
            let nm = whole(water * r * NM) * if up { 1 } else { -1 };
            let from = if nm > 0 { Some(k) } else { next };
            let to = if nm > 0 { next } else { Some(k) };
            if let Some(from) = from
                && nm != 0
            {
                pours.push(Pour { from, to, nm: nm.unsigned_abs() });
            }
        };
        let beside = sheet.beside.iter().zip(&sheet.ends);
        for (k, ((low, high), (near, ends))) in faces.low.iter().zip(&faces.high).zip(beside).enumerate() {
            let [_, east, _, south] = *near;
            let ([x_low, _, z_low, _], [x, z]) = (*ends, *high);
            give(k, x.water, east, true);
            give(k, z.water, south, true);
            // A face between two cells is the lower one's; the window's low sides are nobody else's.
            let [x, z] = *low;
            if x_low {
                give(k, x.water, None, false);
            }
            if z_low {
                give(k, z.water, None, false);
            }
        }
        self.shared(sheet, &mut pours);
        self.carry(sheet, &pours);
    }

    /// Cuts each pour to its share of what its giver holds.
    fn shared(&self, sheet: &Sheet, pours: &mut [Pour]) {
        let mut asked = vec![0u64; sheet.cells.len()];
        for p in pours.iter() {
            if let Some(a) = asked.get_mut(p.from) {
                *a = a.saturating_add(p.nm);
            }
        }
        for p in pours {
            let has = sheet.cells.get(p.from).map_or(0, |&i| u64::from(self.water(i)));
            let asked = asked.get(p.from).copied().unwrap_or(0);
            if asked > has {
                p.nm = u64::try_from(u128::from(p.nm) * u128::from(has) / u128::from(asked)).unwrap_or(0);
            }
        }
    }

    /// Moves the water and, with it, each giver's soil in the same share.
    fn carry(&mut self, sheet: &Sheet, pours: &[Pour]) {
        let held: Vec<(u32, [u32; KINDS])> = sheet.cells.iter().map(|&i| (self.water(i), self.load(i))).collect();
        let mut change = vec![(0i64, [0i64; KINDS]); sheet.cells.len()];
        for p in pours {
            let (has, load) = held.get(p.from).copied().unwrap_or_default();
            let soil =
                load.map(|t| u64::try_from(u128::from(t) * u128::from(p.nm) / u128::from(has.max(1))).unwrap_or(0));
            if let Some((w, s)) = change.get_mut(p.from) {
                *w -= signed(p.nm);
                s.iter_mut().zip(soil).for_each(|(a, b)| *a -= signed(b));
            }
            if let Some((w, s)) = p.to.and_then(|to| change.get_mut(to)) {
                *w += signed(p.nm);
                s.iter_mut().zip(soil).for_each(|(a, b)| *a += signed(b));
            } else {
                self.left.water += p.nm;
                self.left.soil.iter_mut().zip(soil).for_each(|(a, b)| *a += b);
            }
        }
        for (&i, (dw, ds)) in sheet.cells.iter().zip(change) {
            if let Some(w) = self.water.get_mut(i) {
                // A cell counts 4.29 m of water: what would stand over that has left.
                let now = u64::try_from(i64::from(*w) + dw).unwrap_or(0);
                *w = u32::try_from(now).unwrap_or(u32::MAX);
                self.left.water += now - u64::from(*w);
            }
            if let Some(l) = self.load.get_mut(i) {
                l.iter_mut().zip(ds).for_each(|(t, d)| *t = u32::try_from(i64::from(*t) + d).unwrap_or(0));
            }
        }
    }
}

/// A count within a `u32`'s range, signed.
fn signed(n: u64) -> i64 {
    i64::try_from(n).unwrap_or(0)
}
