//! The tread's shear on soft ground, the samples along the sunk contour, and the commit back to terrain.
//!
//! **Thrust** (Janosi–Hanamoto; Wong 2008, §2.5, eq. 2.56): along the contact from its entry, the soil under the tread
//! is sheared `j(x) = (x_e − x) |i|` at slip `i`, under the contact's mean pressure `σ = W / (b l)`:
//!
//! ```text
//! F = b ∫ τ(j(x)) dx (+ the lugs' side shear 2 h_g l (c + K₀ σ tan φ))
//! ```
//!
//! in closed form, for Wong's peak-and-residual law as for Janosi's. Both are a level less exponentials of `x`: with `u = i l / K`,
//! `K_r` the residual's share of the peak and `H = e (1 / (K_r (1 − e⁻¹)) − 1)`,
//!
//! ```text
//! ∫ τ dx = τ_max K_r l [H a(2u) − (H − 1) a(u)],   a(u) = 1 − ∫₀¹ e^{−us} ds
//! ∫ x τ dx = τ_max K_r l² [H b(2u) − (H − 1) b(u)],   b(u) = ½ − ∫₀¹ s e^{−us} ds
//! ```
//!
//! and `H = 0`, `K_r = 1` for the ductile law, whose first is `l τ_max [1 − K / (i l) (1 − e^{−i l / K})]`.

use kn_terrain_contact::{MAX_SAMPLES, PatchCommit, PatchQuery, ShearLocal, grouser_side_shear};
use kn_terrain_soil::strength;
use kn_units::{Meters, Newtons, Pascals};

use super::contact::Sunk;

/// The `u` under which [`missing`] goes by its series, and the terms that it takes: what those leave out is under `10⁻¹⁵` of it.
const SMALL: f64 = 1.0;
const TERMS: u32 = 16;

/// The contact's length: the flat and the front arc (the rigid wheel's rear arc carries nothing).
fn length(sunk: &Sunk) -> f64 {
    sunk.entry.value() + sunk.flat.value()
}

/// `∫ τ dx` and `∫ x τ dx` along the contact from its entry, `x` metres back from it, on soil `soil` as strong as
/// `most`, sheared at slip `i` over a contact `l` long.
fn along(soil: &ShearLocal, most: Pascals, l: f64, i: f64) -> [f64; 2] {
    let modulus = soil.modulus.value();
    if modulus <= 0.0 || soil.residual <= 0.0 {
        return [0.0; 2];
    }
    // A soil whose residual strength is its peak's is a ductile one.
    let (rest, h) = if soil.residual >= 1.0 {
        (1.0, 0.0)
    } else {
        (soil.residual, core::f64::consts::E * (1.0 / (soil.residual * -libm::expm1(-1.0)) - 1.0))
    };
    let u = i * l / modulus;
    let (once, twice) = (missing(u), missing(2.0 * u));
    let share = |k: fn(&[f64; 2]) -> f64| h * k(&twice) - (h - 1.0) * k(&once);
    let level = most.value() * rest * l;
    [level * share(|m| m[0]), level * l * share(|m| m[1])]
}

/// `1 − ∫₀¹ e^{−us} ds` and `½ − ∫₀¹ s e^{−us} ds`: what an exponential that starts at one lacks of it, and of its moment.
fn missing(u: f64) -> [f64; 2] {
    if u >= SMALL {
        let e = libm::exp(-u);
        return [1.0 - (1.0 - e) / u, 0.5 - (1.0 - e * (1.0 + u)) / (u * u)];
    }
    // `Σ (−1)^{k+1} u^k / (k! (k + 1))` and the same over `k + 2`.
    let (mut sums, mut term) = ([0.0; 2], -1.0);
    for k in (1..=TERMS).map(f64::from) {
        term *= -u / k;
        sums = [sums[0] + term / (k + 1.0), sums[1] + term / (k + 2.0)];
    }
    sums
}

/// [`thrust`] of a tread without lugs and [`trail`], both read off one pass along the contact.
#[must_use]
pub fn thrust_and_trail(soil: &ShearLocal, sunk: &Sunk, tread: Meters, load: Newtons, slip: f64) -> (Newtons, Meters) {
    let (b, l, i) = (tread.value(), length(sunk), slip.abs());
    if b <= 0.0 || l <= 0.0 || i.is_nan() {
        return (Newtons::new(0.0), Meters::new(0.0));
    }
    let most = strength(soil.cohesion, Pascals::new(load.value().max(0.0) / (b * l)), soil.friction);
    let [sum, first] = along(soil, most, l, i);
    let behind = if sum > 0.0 { first / sum - sunk.entry.value() } else { 0.0 };
    (Newtons::new(b * sum * slip.signum()), Meters::new(behind))
}

/// How far behind the wheel's lowest point the soil's shear on a tread `tread` wide comes in, sunk as `sunk` under
/// `load` at slip `slip`: the more the tread has sheared the soil the harder it pushes back, so at little slip it is a
/// third of the half-length as on a road, and nothing once the soil is at its strength the contact's whole length.
#[must_use]
pub fn trail(soil: &ShearLocal, sunk: &Sunk, tread: Meters, load: Newtons, slip: f64) -> Meters {
    let (b, l) = (tread.value(), length(sunk));
    if b <= 0.0 || l <= 0.0 || slip.is_nan() {
        return Meters::new(0.0);
    }
    let most = strength(soil.cohesion, Pascals::new(load.value().max(0.0) / (b * l)), soil.friction);
    let [sum, first] = along(soil, most, l, slip.abs());
    Meters::new(if sum > 0.0 { first / sum - sunk.entry.value() } else { 0.0 })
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
    let [sum, _] = along(soil, tmax, l, i);
    let side = if i > 0.0 {
        grouser_side_shear(lugs, Meters::new(l), soil.cohesion, sigma, soil.friction).value()
    } else {
        0.0
    };
    Newtons::new((b * sum + side) * slip.signum())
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

#[cfg(test)]
mod tests {
    use kn_terrain_soil::brittle;
    use kn_units::Radians;

    use super::*;
    use crate::reference::simpson;

    fn soil(modulus: f64, residual: f64) -> ShearLocal {
        ShearLocal {
            cohesion: Pascals::new(4e3),
            friction: Radians::new(0.5),
            modulus: Meters::new(modulus),
            residual,
            adhesion: Pascals::new(0.0),
        }
    }

    /// The shear along the contact and its moment, against the law itself summed over eight thousand slices, for ductile and
    /// brittle soils at slips from a ten-thousandth to five.
    #[test]
    fn the_shear_along_a_contact_is_the_laws_own_sum() {
        for residual in [0.3, 0.661, 0.9, 1.0] {
            for modulus in [0.008, 0.025, 0.06] {
                for i in [1e-4, 0.003, 0.02, 0.04, 0.1, 0.3, 1.0, 5.0] {
                    let (soil, most, l) = (soil(modulus, residual), Pascals::new(61e3), 0.43);
                    let tau = |x: f64| brittle(most, Meters::new(x * i), soil.modulus, residual).value();
                    let by_hand = [simpson(tau, 0.0, l, 8000), simpson(|x| x * tau(x), 0.0, l, 8000)];
                    for (own, hand) in along(&soil, most, l, i).into_iter().zip(by_hand) {
                        assert!((own / hand - 1.0).abs() < 1e-8, "K {modulus} K_r {residual} i {i}: {own}, {hand}");
                    }
                }
            }
        }
        assert_eq!(along(&soil(0.02, 0.7), Pascals::new(1e4), 0.4, 0.0).map(f64::abs), [0.0; 2]);
    }

    /// The two ways to what an exponential lacks meet where one hands over to the other.
    #[test]
    fn the_series_meets_the_closed_form() {
        let (under, over) = (missing(SMALL.next_down()), missing(SMALL));
        for (a, b) in under.into_iter().zip(over) {
            assert!((a / b - 1.0).abs() < 1e-14, "{a} and {b}");
        }
    }
}
