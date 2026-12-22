//! The exact pairwise square-root step (§6.2): the water one opening moves over a step, with no reversal.
//!
//! An explicit Torricelli step at 60 Hz conserves water but, once two compartments' levels meet, overshoots and
//! reverses the flow every step (the design's prototype: 21 µm through a door). Here each regime is integrated
//! exactly over the step, with each side's plan area `A` held at the step's start (exact for wall-sided rooms; the
//! sea's is unbounded, `1/A = 0`):
//!
//! - an orifice on the head between the surfaces: `dΔH/dt = −k √ΔH (1/A_high + 1/A_low)`, `k = C_d A_o √(2g)`, so
//!   `√ΔH(t) = √ΔH₀ − c t/2` and the volume moved is `V(t) = k √ΔH₀ t − k c t²/4`, until the levels meet at
//!   `t = 2 √ΔH₀ / c`, where it stops;
//! - an orifice whose jet falls free (the low side below its centre): the same with `c = k / A_high`, until the low
//!   side reaches the centre;
//! - a free weir, `dh/dt = −w h^{3/2} / A_high`: `h(t)^{−1/2} = h₀^{−1/2} + w t / (2 A_high)`, until the low side
//!   reaches the sill;
//! - a drowned weir, the same with the share of its flow that the low side's water lets by at the step's start, until the levels
//!   meet.
//!
//! When a regime's end falls inside the step the rest of the step goes on in the next regime, so a breach filling a
//! compartment passes from the free jet to the drowned orifice exactly where the inside water reaches it.

use kn_math::det;
use kn_units::{CubicMeters, Meters, MetersPerSecondSquared, Seconds, SquareMeters};

use crate::opening::{Placed, Regime};

/// One side of an opening at the start of a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Side {
    /// Its free surface's height.
    pub level: Meters,
    /// Its free surface's area; `None` for the sea, which no flow raises.
    pub area: Option<SquareMeters>,
    /// The water it can give.
    pub water: CubicMeters,
    /// The room it has left to take.
    pub space: CubicMeters,
    /// The air shut in over it.
    pub air: Pocket,
}

/// The air shut in over a side's water ([`crate::air`]): nothing where the side is open to the air above.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pocket {
    /// Its pressure over the air's outside, as a head of the water.
    pub head: Meters,
    /// How much that head grows for each cubic metre of water that comes in, m/m³.
    pub stiffness: f64,
}

impl Side {
    /// The sea at `level`.
    #[must_use]
    pub fn sea(level: Meters) -> Self {
        let unbounded = CubicMeters::new(f64::INFINITY);
        Self { level, area: None, water: unbounded, space: unbounded, air: Pocket::default() }
    }

    fn inverse_area(&self) -> f64 {
        self.area.map_or(0.0, |a| if a.value() > 0.0 { 1.0 / a.value() } else { 0.0 })
    }
}

/// How many regimes one step may pass through: the free jet, the drowned orifice, and room to spare.
const PHASES: usize = 4;

/// The water the opening `placed` moves from side `a` to side `b` (negative: from `b` to `a`) over `dt` under
/// `gravity`.
#[must_use]
pub fn transfer(placed: &Placed, (a, b): (Side, Side), dt: Seconds, gravity: MetersPerSecondSquared) -> CubicMeters {
    if a.air != Pocket::default() || b.air != Pocket::default() {
        return pressed(placed, (a, b), dt, gravity);
    }
    let (high, low, sign) = if a.level.value() >= b.level.value() { (a, b, 1.0) } else { (b, a, -1.0) };
    let (inv_high, inv_low) = (high.inverse_area(), low.inverse_area());
    let g = gravity.value();
    let (mut moved, mut left) = (0.0, dt.value());
    for _ in 0..PHASES {
        if left <= 0.0 {
            break;
        }
        let h = high.level.value() - moved * inv_high;
        let l = low.level.value() + moved * inv_low;
        let (volume, used) = phase(placed.regime(h, l, g), (placed, h, l), (inv_high, inv_low), left);
        moved += volume;
        left -= used;
        if volume <= 0.0 {
            break;
        }
    }
    let most = high.water.value().min(low.space.value());
    CubicMeters::new(sign * moved.clamp(0.0, most.max(0.0)))
}

/// [`transfer`] where shut-in air presses on a side. Each side stands at the opening with its level, no lower than the
/// opening's centre, and its air's head: water goes from the higher to the lower by the orifice law, over the share of
/// the opening the water it leaves covers, and both the levels and the air's pressures close the gap as it goes.
fn pressed(placed: &Placed, (a, b): (Side, Side), dt: Seconds, gravity: MetersPerSecondSquared) -> CubicMeters {
    let stands = |s: &Side| s.level.value().max(placed.centre) + s.air.head.value();
    let (high, low, sign) = if stands(&a) >= stands(&b) { (a, b, 1.0) } else { (b, a, -1.0) };
    let covered = ((high.level.value() - placed.sill) / (placed.top - placed.sill).max(1e-9)).clamp(0.0, 1.0);
    let k = placed.coefficient * placed.area * covered * det::sqrt(2.0 * gravity.value());
    let closes = |s: &Side| s.air.stiffness + if s.level.value() > placed.centre { s.inverse_area() } else { 0.0 };
    let rate = k * (closes(&high) + closes(&low));
    let (moved, _) = orifice((stands(&high) - stands(&low), k, rate), f64::INFINITY, dt.value(), true);
    let most = high.water.value().min(low.space.value());
    CubicMeters::new(sign * moved.clamp(0.0, most.max(0.0)))
}

/// The water moved in one regime over at most `left` seconds, and the time it took.
fn phase(
    regime: Regime,
    (placed, h, l): (&Placed, f64, f64),
    (inv_high, inv_low): (f64, f64),
    left: f64,
) -> (f64, f64) {
    // The volume that carries the low side up to `height`, unbounded when no flow raises it.
    let raise = |height: f64| if inv_low > 0.0 { (height - l) / inv_low } else { f64::INFINITY };
    match regime {
        Regime::Dry => (0.0, left),
        Regime::Weir { over, coefficient, drowned } => {
            let end = if drowned { (h - l) / (inv_high + inv_low) } else { raise(placed.sill) };
            weir(over, coefficient, inv_high, end, left)
        }
        Regime::Orifice { head, coefficient, free } => {
            if free {
                let rate = coefficient * inv_high;
                // The low side reaching the centre ends the free jet; with the low side at or under the sill the
                // high side falling to the top turns it into a weir.
                let top = if l <= placed.sill && inv_high > 0.0 { (h - placed.brim) / inv_high } else { f64::INFINITY };
                let end = raise(placed.centre).min(top.max(0.0));
                orifice((head, coefficient, rate), end, left, false)
            } else {
                orifice((head, coefficient, coefficient * (inv_high + inv_low)), f64::INFINITY, left, true)
            }
        }
    }
}

/// An orifice on head `head`, `k` and `c`, over at most `left` seconds or until `end` has moved. The volume is
/// `V(t) = k √ΔH₀ t − k c t²/4` until `ΔH` reaches zero at `t = 2 √ΔH₀ / c`; when `meet`, that is the two levels
/// meeting, and the rest of the step passes with nothing moved.
fn orifice((head, k, c): (f64, f64, f64), end: f64, left: f64, meet: bool) -> (f64, f64) {
    let root = det::sqrt(head);
    let (a, b) = (k * root, 0.25 * k * c);
    if a <= 0.0 {
        return (0.0, left);
    }
    let empty = if c > 0.0 { 2.0 * root / c } else { f64::INFINITY };
    let volume = |t: f64| a * t - b * t * t;
    // The time `end` is reached: `a t − b t² = end`, the smaller root, written without cancellation.
    let disc = a * a - 4.0 * b * end;
    let reach = if end.is_finite() && disc >= 0.0 { 2.0 * end / (a + det::sqrt(disc)) } else { f64::INFINITY };
    if reach <= left && reach <= empty {
        (end, reach)
    } else if empty <= left {
        (k * head / c, if meet { left } else { empty })
    } else {
        (volume(left), left)
    }
}

/// A free weir `over` the sill with `w = (2/3) C_d b √(2g)`, over at most `left` seconds or until `end` has moved.
fn weir(over: f64, w: f64, inv_high: f64, end: f64, left: f64) -> (f64, f64) {
    if inv_high <= 0.0 {
        let q = w * over * det::sqrt(over);
        return if q > 0.0 && end / q <= left { (end, end / q) } else { (q * left, left) };
    }
    let start = 1.0 / det::sqrt(over);
    let height = |t: f64| {
        let s = start + 0.5 * w * inv_high * t;
        1.0 / (s * s)
    };
    let reached = over - end * inv_high;
    let reach = if reached > 0.0 { 2.0 * (1.0 / det::sqrt(reached) - start) / (w * inv_high) } else { f64::INFINITY };
    if reach <= left { (end, reach) } else { ((over - height(left)) / inv_high, left) }
}

#[cfg(test)]
mod tests;
