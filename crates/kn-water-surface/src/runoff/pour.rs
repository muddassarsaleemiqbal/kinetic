//! The water moved through the faces in whole nanometres, and the soil in it in whole ticks. A cell asked for more than
//! it holds gives each face its share, rounded down, so what one cell loses the next gains to the unit. The part of a tick
//! of soil a pour is short of waits at its giver for the next: a film gives a thousandth of its water at a time, and with
//! each share rounded down on its own a sixth of its soil stayed behind.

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
        // What each has still to give, and the part of a tick it is short of.
        let mut still: Vec<([u32; KINDS], [f64; KINDS])> =
            sheet.cells.iter().map(|&i| (self.load(i), self.short.get(i).copied().unwrap_or_default())).collect();
        let mut change = vec![(0i64, [0i64; KINDS]); sheet.cells.len()];
        for p in pours {
            let (has, load) = held.get(p.from).copied().unwrap_or_default();
            let share = real(p.nm) / f64::from(has.max(1));
            let mut soil = [0u32; KINDS];
            if let Some((left, short)) = still.get_mut(p.from) {
                for (((out, left), short), t) in soil.iter_mut().zip(left).zip(short).zip(load) {
                    let due = *short + f64::from(t) * share;
                    *out = u32::try_from(whole(due)).unwrap_or(0).min(*left);
                    *left -= *out;
                    *short = (due - f64::from(*out)).min(1.0);
                }
            }
            let soil = soil.map(u64::from);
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
        for ((&i, (dw, ds)), (_, short)) in sheet.cells.iter().zip(change).zip(still) {
            if let Some(s) = self.short.get_mut(i) {
                *s = short;
            }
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

/// A count within a `u32`'s range as a double.
fn real(n: u64) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// A count within a `u32`'s range, signed.
fn signed(n: u64) -> i64 {
    i64::try_from(n).unwrap_or(0)
}
