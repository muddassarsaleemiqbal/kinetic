//! Waves running in over a shelving bed (`air-water-hydro.md` §1.2): they slow, steepen and rise, break, and pile the
//! water against the shore.
//!
//! The bands are made for one reference depth. Over a point where the still water is `h` deep each band's waves are read
//! as its mean wave would be there, its frequency kept (Dean and Dalrymple, *Water Wave Mechanics for Engineers and
//! Scientists*, 1991):
//!
//! - **Shoaling** (§4.5.1): the energy flux `½ ρ g a² c_g` is kept, so the height is the reference's times
//!   `√(c_g₀ / c_g)`; the crests crowd, so slopes grow by `k / k₀` more, and the water's sideways motion by
//!   `coth kd / coth k₀h₀`. The mean wave is the band's energy wave, `ω_e = m₀ / m₋₁`, whose flux in deep water is the
//!   band's own.
//! - **Breaking** (§4.8.2): the sea's significant height is held to McCowan's `0.78 d`. Before that its highest waves
//!   break, and past it all do: the share breaking, `Q`, is Battjes and Janssen's, `(1 − Q) / (−ln Q) = r²` with `r` the
//!   height the sea would have over the limit ("Energy loss and set-up due to breaking of random waves", *Proc. 16th
//!   Int. Conf. Coastal Engineering*, 1978). [`Shoaled::broken`] is that, for surf, foam and sound.
//! - **Set-up** (§10.3; Longuet-Higgins and Stewart, "Radiation stresses in water waves", *Deep-Sea Research* 11, 1964):
//!   breaking waves give up their momentum to the water, whose mean rises shoreward of the breaking depth `h_b` by
//!   `K (h_b − h) − κ² h_b / 16` with `K = 1 / (1 + 8 / 3κ²)`, 0.19 for `κ` = 0.78. Its small fall outside the surf, the
//!   second term alone, is left out. `d` is the depth with the set-up in it.
//! - **Rollers** (Svendsen, "Mass flux and undertow in a surf zone", *Coastal Engineering* 8, 1984): a broken wave carries
//!   `0.9 H²` of water on its front, `0.9 H² / T` a second over a layer `H` thick, so the surface drifts by
//!   `0.9 Q H / T` the way the sea heads.
//!
//! - **Turning, and the current along the shore**: where the bed's rise is known ([`super::shore`]).
//!
//! The pattern itself is the reference's: its crests stay as far apart and lie as they did, for the grid is one periodic
//! patch. Its heights, its slopes and the way its water runs are the crowded and turned ones.

#[cfg(test)]
mod tests;

use kn_math::{DVec3, det};
use kn_units::{Meters, RadiansPerMeter, RadiansPerSecond};

use super::BREAKING;
use super::shore::{Bed, Fan, Turned, current, turn, turned};
use crate::dispersion::{group_speed, wavenumber};

/// The set-up's slope over the bed's, `K`.
const PILE: f64 = 1.0 / (1.0 + 8.0 / (3.0 * BREAKING * BREAKING));
/// A roller's section over the wave's height squared (Svendsen 1984).
const ROLLER: f64 = 0.9;
/// The least depth waves are read at, m: under a millimetre there are none.
const LEAST: f64 = 1.0e-3;

/// A band's mean wave.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mean {
    /// Its frequency, `m₀ / m₋₁`, rad/s.
    pub omega: f64,
    /// The band's variance, m².
    pub variance: f64,
    /// The way it runs, along x and z.
    pub heading: [f64; 2],
    /// The ways its energy runs, in equal shares.
    pub fan: Fan,
    /// The depth the band was made for, `None` for deep.
    pub depth: Option<f64>,
}

/// What a depth makes of a band's fields, over the reference's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Local {
    /// Heights and vertical motions.
    pub height: f64,
    /// Slopes.
    pub steep: f64,
    /// Sideways motions.
    pub tilt: f64,
    /// The cosine and sine of the angle the waves have turned by toward the shore, from x toward z.
    pub by: [f64; 2],
}

impl Local {
    /// The reference's own.
    pub const SAME: Self = Self { height: 1.0, steep: 1.0, tilt: 1.0, by: [1.0, 0.0] };
}

/// What a depth makes of the sea.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shoaled {
    pub bands: [Local; 2],
    /// The mean level's rise, m.
    pub setup: f64,
    /// The share of the waves breaking, 0 to 1.
    pub broken: f64,
    /// The rollers' drift at the surface and the current along the shore, m/s.
    pub drift: DVec3,
}

impl Shoaled {
    /// Open water.
    pub const OPEN: Self = Self { bands: [Local::SAME; 2], setup: 0.0, broken: 0.0, drift: DVec3::ZERO };
}

impl Mean {
    /// The mean wave as it is over water `depth` deep, unbroken.
    fn over(&self, depth: f64) -> Local {
        if self.variance <= 0.0 || self.omega <= 0.0 {
            return Local::SAME;
        }
        let read = |depth: Option<f64>| {
            let depth = depth.map(Meters::new);
            let k = wavenumber(RadiansPerSecond::new(self.omega), depth);
            let coth = depth.map_or(1.0, |h| 1.0 / det::tanh(det::min(k.value() * h.value(), 20.0)));
            (k.value(), group_speed(RadiansPerMeter::new(k.value()), depth).value(), coth)
        };
        let ((k0, c0, t0), (k, c, t)) = (read(self.depth), read(Some(depth)));
        let height = det::sqrt(c0 / c);
        Local { height, steep: height * k / k0, tilt: height * t / t0, by: [1.0, 0.0] }
    }

    /// [`Mean::over`] a bed that rises toward `shore`, if any, and what that has made of its fan.
    fn running_in(&self, depth: f64, shore: Option<[f64; 2]>) -> (Local, Turned) {
        let l = self.over(depth);
        let Some(shore) = shore.filter(|_| l.height > 0.0) else { return (l, Turned::NONE) };
        let turned = turned(&self.fan, shore, l.steep / l.height);
        let kept = det::sqrt(turned.energy);
        (Local { height: l.height * kept, steep: l.steep * kept, tilt: l.tilt * kept, by: turned.by }, turned)
    }
}

/// The sea's significant height over water `depth` deep with nothing broken.
fn unbroken(means: &[Mean; 2], depth: f64) -> f64 {
    4.0 * det::sqrt(
        means
            .iter()
            .map(|m| {
                let height = m.over(depth).height;
                m.variance * height * height
            })
            .sum::<f64>(),
    )
}

/// The share of a sea's waves that break where its height would be `over` times what the depth can hold (Battjes and
/// Janssen 1978): all from 1 on, none under a third.
fn breaking_share(over: f64) -> f64 {
    let r2 = over * over;
    if r2 >= 1.0 {
        return 1.0;
    }
    if r2 < 0.1 {
        return 0.0;
    }
    // `(1 − Q) / (−ln Q)` rises from 0 to 1 with `Q`.
    let (mut low, mut high) = (0.0, 1.0);
    for _ in 0..40 {
        let mid = 0.5 * (low + high);
        if (1.0 - mid) / -det::ln(mid) < r2 { low = mid } else { high = mid }
    }
    high
}

/// The depth a sea of `means` running in starts to break at, m: where its height reaches `0.78 h`.
pub(super) fn breaking_depth(means: &[Mean; 2]) -> f64 {
    let open = 4.0 * det::sqrt(means.iter().map(|m| m.variance).sum::<f64>());
    // Shoaling at most doubles a height before it breaks.
    let (mut low, mut high) = (0.0, 2.0 * open / BREAKING);
    for _ in 0..40 {
        let mid = 0.5 * (low + high);
        if unbroken(means, det::max(mid, LEAST)) > BREAKING * mid {
            low = mid;
        } else {
            high = mid;
        }
    }
    high
}

/// The share a slant takes off the depth a sea of `means` breaks in, and the momentum it brings along the shore as it
/// does ([`Turned::along`]). In shallow water `h² √h` goes by the energy it brings in, and `sin θ` by `√h`.
fn slanted(means: &[Mean; 2], breaking: f64, shore: [f64; 2]) -> (f64, f64) {
    let (mut whole, mut kept, mut along) = (0.0, 0.0, 0.0);
    for m in means {
        let (local, turned) = m.running_in(breaking, Some(shore));
        let energy = m.variance * local.height * local.height;
        if turned.energy > 0.0 {
            whole += energy / turned.energy;
            kept += energy;
            along += energy / turned.energy * turned.along;
        }
    }
    if kept <= 0.0 {
        return (0.0, 0.0);
    }
    let less = det::pow(kept / whole, 0.4);
    (less, along / kept * det::sqrt(less))
}

/// The sea of `means`, which breaks at `breaking` deep where it runs straight in, over `bed`.
pub(super) fn shoaled(means: &[Mean; 2], breaking: f64, bed: &Bed) -> Shoaled {
    let (depth, shore) = (bed.depth.value(), bed.ashore());
    let (less, along) = shore.map_or((1.0, 0.0), |shore| slanted(means, breaking, shore));
    let breaking = breaking * less;
    let piled = PILE * (breaking - depth) - BREAKING * BREAKING / 16.0 * breaking;
    let setup = if depth < breaking { det::max(piled, 0.0) } else { 0.0 };
    let deep = det::max(depth + setup, 0.0);
    if deep <= LEAST {
        let none = Local { height: 0.0, steep: 0.0, tilt: 0.0, by: [1.0, 0.0] };
        return Shoaled { bands: [none; 2], setup, broken: 1.0, drift: DVec3::ZERO };
    }
    let grown = means.map(|m| m.running_in(deep, shore).0);
    let brought: f64 = means.iter().zip(&grown).map(|(m, l)| m.variance * l.height * l.height).sum();
    let (height, limit) = (4.0 * det::sqrt(brought), BREAKING * deep);
    let kept = if height > limit { limit / height } else { 1.0 };
    let bands = grown.map(|l| Local { height: l.height * kept, steep: l.steep * kept, tilt: l.tilt * kept, ..l });
    let broken = breaking_share(height / limit);
    let ([swell, chop], [long, short]) = (means, &bands);
    let (led, by) = if swell.variance >= chop.variance { (swell, long.by) } else { (chop, short.by) };
    let speed = broken * ROLLER * height * kept * led.omega / core::f64::consts::TAU;
    let [x, z] = turn(led.heading, by);
    let runs = shore.map_or(DVec3::ZERO, |shore| current(deep, (breaking, BREAKING * breaking), along, shore));
    Shoaled { bands, setup, broken, drift: DVec3::new(x, 0.0, z) * speed + runs }
}
