//! A ledger of soil by kind, in ticks.

use kn_units::{Kilograms, floor_u64};

use crate::SoilKind;

/// One tick of soil mass: 625 µg (`terrain.md` §2.4). A 0.125 m cell of 2000 kg/m³ bank soil 1 m deep is about
/// 50 million ticks, so a `u64` per kind never overflows on any real site.
pub const TICK: Kilograms = Kilograms::new(625e-9);

/// Ticks in a kilogram: exactly 1,600,000.
const TICKS_PER_KILOGRAM: f64 = 1_600_000.0;

/// How many whole ticks a mass holds, and the mass left over (less than one tick), for a caller that carries
/// remainders: `None` for a negative or non-finite mass, or one past 2⁵³ ticks, where `f64` stops counting exactly.
#[must_use]
pub fn ticks_in(mass: Kilograms) -> Option<(u64, Kilograms)> {
    let m = mass.value();
    if !m.is_finite() || m < 0.0 {
        return None;
    }
    // Ticks per kilogram is exactly 1,600,000, so the product is one rounding from the true count; a count within a
    // few roundings of a whole number is that number (a mass made from whole ticks gives them back, where dividing by
    // 625e-9, itself rounded, gave 1 kg as 1,599,999 ticks).
    let x = m * TICKS_PER_KILOGRAM;
    let near = libm::round(x);
    let whole = if (x - near).abs() <= 4.0 * f64::EPSILON * x.max(1.0) { near } else { libm::floor(x) };
    if whole >= 9_007_199_254_740_992.0 {
        return None;
    }
    // Exact: a whole number below 2⁵³ converts without rounding; the split into 32-bit halves keeps it free of casts.
    let hi = libm::floor(whole / 4_294_967_296.0);
    let lo = whole - hi * 4_294_967_296.0;
    let (h, l) = (u32_of(hi)?, u32_of(lo)?);
    let ticks = (u64::from(h) << 32) | u64::from(l);
    let rest = ((x - whole) / TICKS_PER_KILOGRAM).max(0.0);
    Some((ticks, Kilograms::new(rest)))
}

/// A whole number in `0..2³²` as a `u32`.
fn u32_of(x: f64) -> Option<u32> {
    floor_u64(x).filter(|_| libm::floor(x) == x).and_then(|n| u32::try_from(n).ok())
}

/// The mass of `ticks` whole ticks, exact below 2⁵³ ticks.
fn mass_of(ticks: u64) -> f64 {
    let hi = u32::try_from(ticks >> 32).unwrap_or(u32::MAX);
    let lo = u32::try_from(ticks & 0xFFFF_FFFF).unwrap_or(u32::MAX);
    (f64::from(hi) * 4_294_967_296.0 + f64::from(lo)) / TICKS_PER_KILOGRAM
}

/// Soil by kind, in whole ticks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct Ledger {
    ticks: [u64; 8],
}

impl Ledger {
    /// An empty ledger.
    #[must_use]
    pub const fn new() -> Self {
        Self { ticks: [0; 8] }
    }

    /// The ticks of one kind.
    #[must_use]
    pub fn ticks(&self, kind: SoilKind) -> u64 {
        self.ticks.get(kind.index()).copied().unwrap_or(0)
    }

    /// Every kind's ticks, in [`SoilKind::ALL`]'s order.
    #[must_use]
    pub const fn all(&self) -> [u64; 8] {
        self.ticks
    }

    /// All its ticks.
    #[must_use]
    pub fn total(&self) -> u64 {
        self.ticks.iter().fold(0u64, |a, &t| a.saturating_add(t))
    }

    /// Its mass.
    #[must_use]
    pub fn mass(&self) -> Kilograms {
        Kilograms::new(mass_of(self.total()))
    }

    /// Adds `ticks` of `kind`: false, and nothing added, where the count would pass `u64::MAX`.
    pub fn add(&mut self, kind: SoilKind, ticks: u64) -> bool {
        match self.ticks.get_mut(kind.index()) {
            Some(t) => t.checked_add(ticks).is_some_and(|sum| {
                *t = sum;
                true
            }),
            None => false,
        }
    }

    /// Moves everything in `other` into it: false, and nothing moved, where a count would overflow.
    pub fn absorb(&mut self, other: &mut Self) -> bool {
        let mut sum = self.ticks;
        for (s, &o) in sum.iter_mut().zip(&other.ticks) {
            match s.checked_add(o) {
                Some(v) => *s = v,
                None => return false,
            }
        }
        self.ticks = sum;
        other.ticks = [0; 8];
        true
    }

    /// Takes `want` ticks (at most all it has) out of it, shared among the kinds in proportion to what it holds, and
    /// returns them. Each kind gives the floor of its share; the ticks the floors leave go one each to the kinds with
    /// the largest remainders, the lower kind first on a tie (Hamilton's largest-remainder method), so the split is
    /// exact and the same on every machine.
    pub fn take(&mut self, want: u64) -> Self {
        let total = self.total();
        let want = want.min(total);
        let mut out = Self::new();
        if want == 0 {
            return out;
        }
        // Soil of one kind, as most is, gives all of it.
        if self.ticks.iter().filter(|&&t| t > 0).count() == 1 {
            for (t, o) in self.ticks.iter_mut().zip(&mut out.ticks).filter(|(t, _)| **t > 0) {
                *o = want;
                *t -= want;
            }
            return out;
        }
        // The share `t want / total` and what it leaves: in 64 bits where the product surely fits, at a tenth of the cost.
        let small = total <= u64::from(u32::MAX);
        let split = |t: u64| {
            if small {
                let share = t * want;
                return (share / total, share % total);
            }
            let share = u128::from(t) * u128::from(want);
            let part = |n: u128| u64::try_from(n).unwrap_or(0);
            (part(share / u128::from(total)), part(share % u128::from(total)))
        };
        let mut rems = [0u64; 8];
        let mut left = want;
        for (&t, (o, r)) in self.ticks.iter().zip(out.ticks.iter_mut().zip(rems.iter_mut())) {
            if t > 0 {
                (*o, *r) = split(t);
                left = left.saturating_sub(*o);
            }
        }
        // The floors leave less than one each, and more kinds than that have a remainder: the largest is looked for that often, seldom more than
        // once or twice, the lower kind first on a tie. A kind with a remainder has not given all it has.
        while left > 0 {
            let most = rems.iter().enumerate().fold((0, 8), |most, (k, &r)| if r > most.0 { (r, k) } else { most }).1;
            let (Some(o), Some(r)) = (out.ticks.get_mut(most), rems.get_mut(most)) else { break };
            *o += 1;
            *r = 0;
            left -= 1;
        }
        for (t, &o) in self.ticks.iter_mut().zip(&out.ticks) {
            *t -= o;
        }
        out
    }
}
