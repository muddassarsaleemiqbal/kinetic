//! The tread's shear on soft ground, the samples along the sunk contour, and the commit back to terrain.
//!
//! **Thrust** (Janosi–Hanamoto; Wong 2008, §2.5, eq. 2.56): along the contact from its entry, the soil under the tread
//! is sheared `j(x) = (x_e − x) |i|` at slip `i`, under the contact's mean pressure `σ = W / (b l)`:
//!
//! ```text
//! F = b ∫ τ(j(x)) dx (+ the lugs' side shear 2 h_g l (c + K₀ σ tan φ))
//! ```
//!
//! integrated with Simpson's rule so Wong's peak-and-residual law fits as well as Janosi's. For the ductile law with
//! uniform pressure it is `b l τ_max [1 − K / (i l) (1 − e^{−i l / K})]`, the test's reference.

use kn_terrain_contact::{MAX_SAMPLES, PatchCommit, PatchQuery, ShearLocal, grouser_side_shear};
use kn_terrain_soil::{brittle, strength};
use kn_units::{Meters, Newtons, Pascals};

use super::contact::Sunk;

/// Simpson intervals along the contact.
const INTERVALS: u32 = 32;

/// The contact's length: the flat and the front arc (the rigid wheel's rear arc carries nothing).
fn length(sunk: &Sunk) -> f64 {
    sunk.entry.value() + sunk.flat.value()
}

/// The thrust of a tread `tread` wide, sunk as `sunk` under `load`, at longitudinal slip `slip`, with lugs `lugs` high,
/// on soil `soil`. Signed with the slip.
#[must_use]
pub fn thrust(soil: &ShearLocal, sunk: &Sunk, (tread, lugs): (Meters, Meters), load: Newtons, slip: f64) -> Newtons {
    let (b, l, i) = (tread.value(), length(sunk), slip.abs());
    if b <= 0.0 || l <= 0.0 || i.is_nan() {
        return Newtons::new(0.0);
    }
    let sigma = Pascals::new(load.value().max(0.0) / (b * l));
    let tmax = strength(soil.cohesion, sigma, soil.friction);
    let tau = |x: f64| brittle(tmax, Meters::new(x * i), soil.modulus, soil.residual).value();
    // x runs from the entry back along the contact.
    let h = l / f64::from(INTERVALS);
    let mut sum = tau(0.0) + tau(l);
    for k in 1..INTERVALS {
        sum += if k % 2 == 1 { 4.0 } else { 2.0 } * tau(h * f64::from(k));
    }
    let side = if i > 0.0 {
        grouser_side_shear(lugs, Meters::new(l), soil.cohesion, sigma, soil.friction).value()
    } else {
        0.0
    };
    Newtons::new((b * sum * h / 3.0 + side) * slip.signum())
}

/// The sample grid that follows the sunk contour: `n × n` points (3, or 4 when `wide`) forward from the contact's
/// rear end to its entry, across the tread. Off the ground it is the flat patch `±half_length`.
#[must_use]
pub fn sunk_layout(
    sunk: &Sunk,
    half_length: Meters,
    tread: Meters,
    wide: bool,
) -> ([(Meters, Meters); MAX_SAMPLES], u8) {
    let n: u8 = if wide { 4 } else { 3 };
    let (rear, front) = if length(sunk) > 0.0 {
        (-sunk.flat.value(), sunk.entry.value())
    } else {
        (-half_length.value(), half_length.value())
    };
    let mut out = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
    let at = |i: u8, lo: f64, hi: f64| lo + (hi - lo) * f64::from(i) / f64::from(n - 1);
    let half = 0.5 * tread.value();
    for (k, slot) in out.iter_mut().enumerate().take(usize::from(n * n)) {
        let k = u8::try_from(k).unwrap_or(0);
        *slot = (Meters::new(at(k % n, rear, front)), Meters::new(at(k / n, -half, half)));
    }
    (out, n * n)
}

/// The patch's commit back to terrain: the peak pressure, the rut it leaves (static sinkage and slip-sinkage), the
/// shear slip over the step, and how the soil it displaces splits between the berms.
#[must_use]
pub fn commit(query: &PatchQuery, sunk: &Sunk, slip_sinkage: Meters, slip: [Meters; 2], berm: f64) -> PatchCommit {
    PatchCommit {
        owner: query.owner,
        sub_id: query.sub_id,
        centre: query.centre,
        forward: query.forward,
        right: query.right,
        length: Meters::new(length(sunk).max(query.length.value())),
        width: query.width,
        peak_pressure: sunk.peak,
        plastic_sinkage: Meters::new(sunk.sinkage.value() + slip_sinkage.value().max(0.0)),
        slip_displacement: slip,
        lateral_berm_bias: if berm.is_nan() { 0.0 } else { berm.clamp(-1.0, 1.0) },
    }
}
