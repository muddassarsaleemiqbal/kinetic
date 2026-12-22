//! A tyre's tread on soil: the series rows take the soil's shear in place of the brush's friction.
//!
//! **Thrust against slip** (Janosi and Hanamoto 1961; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5,
//! eq. 2.56; `kn_tyre::soft::thrust`): along the contact from its entry the soil under the tread is sheared
//! `j(x) = x i` at slip `i`, under the contact's mean pressure `σ = W / (b l)`, so the tread's thrust is
//! `b ∫ τ(j(x)) dx`. For the ductile law that is `b l τ_max [1 − K / (i l) (1 − e^{−i l / K})]`.
//!
//! **Strength:** the tread's Mohr–Coulomb `b l (c + σ tan φ)` and the lugs' side walls
//! (`kn_terrain_contact::grouser_side_shear`, `tyres.md` §5.2 item 2). The lug walls are sheared by the same
//! displacement as the tread under them, so they are mobilised in the same share of their strength, as the tracks'
//! grouser walls are (`docs/decisions.md` §334): the contact's thrust is its strength times the tread's mobilised share
//! `m(i) = F_tread(i) / (b l τ_max)`. Taken rigid-plastic, the walls would hold their whole strength at the least slip,
//! and the tread would stick to its cap with no thrust–slip curve at all.
//!
//! **In the rows:** the series row's tread damper carries a slip speed `a = tread F` (its compliance); the brush gives
//! it `V_r σ / F` at the last force. On soil it is the secant of the thrust curve at the slip the last step left,
//! `tread = U i / F(i)` with `i = |a| / U`, so a steady slip gives exactly `F(i)`. `U` is the speed the soil passes
//! through the contact, the larger of the rolling speed `V_r` and the ground's speed `V`: driven, `i = 1 − V / (r ω)`,
//! and skidding, `i_s = 1 − r ω / V` (Wong 2008, §2.5), so a locked wheel shears every element by the distance it has
//! come from the entry, `j = x`, and not by an endless slip. Soil shears against the contact's slip velocity whichever
//! way it points, so `i` is the resultant slip and both rows share the one compliance, each carrying its part
//! `a_k / |a|` of `F(i)`, as the tracks' rows do (§334). The cap is the strength.
//!
//! **What stays elsewhere:** the contact here is the tyre's own flat `2a` from its deflection, the elastic-wheel mode
//! with the soil's sinkage left out. The tyre's sinkage into the soil, its entry arc and its compaction resistance
//! (Bekker, `kn_tyre::soft::contact`) belong to the soil's normal support in `kn-couple-terrain` (§175), and join these
//! rows in the traction lab. Camber thrust is a tread's deformation on a road that holds it, so it has no part on soil.

use kn_terrain_contact::grouser_side_shear;
use kn_terrain_soil::strength;
use kn_tyre::size::Generated;
use kn_tyre::soft::{Mode, Sunk, thrust, trail};
use kn_units::{Meters, Newtons, Pascals};

use super::Soil;

/// The least slip the secant is read at: below it the curve is its straight start, `F ≈ F_max i l / (2 K)`, and the
/// secant its limit.
const LEAST_SLIP: f64 = 1e-6;

/// The tread's shear on soil for one step: the rows' tread compliance (seconds per kilogram, as the brush's) and their
/// cap (newtons).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shear {
    pub tread: f64,
    pub cap: f64,
    /// How far behind the wheel's centre it comes in, m.
    pub trail: f64,
}

/// The shear of `size`'s tread on `soil` over a flat contact `2 half` long under `load` newtons, the soil passing
/// through it at `speed` with the contact's slip speed `slip` (both m/s, the last step's).
pub(super) fn sheared(size: &Generated, soil: &Soil, half: Meters, load: f64, (speed, slip): (f64, f64)) -> Shear {
    let (b, l) = (size.tread.value(), 2.0 * half.value());
    let none = Shear { tread: 0.0, cap: 0.0, trail: 0.0 };
    if !(b > 0.0 && l > 0.0 && load > 0.0) {
        return none;
    }
    let shear = &soil.shear;
    let sigma = Pascals::new(load / (b * l));
    let tread_most = b * l * strength(shear.cohesion, sigma, shear.friction).value();
    let walls = grouser_side_shear(size.lugs, Meters::new(l), shear.cohesion, sigma, shear.friction).value();
    let most = tread_most + walls;
    if !(tread_most > 0.0 && most.is_finite()) {
        return none;
    }
    let i = if speed > 0.0 { (slip.abs() / speed).max(LEAST_SLIP) } else { LEAST_SLIP };
    let sunk = Sunk {
        mode: Mode::Elastic,
        sinkage: Meters::new(0.0),
        deflection: Meters::new(0.0),
        entry: half,
        flat: half,
        peak: sigma,
    };
    let share = thrust(shear, &sunk, (size.tread, Meters::new(0.0)), Newtons::new(load), i).value() / tread_most;
    let force = most * share;
    let tread = if force > 0.0 { speed.max(0.0) * i / force } else { 0.0 };
    let trail = trail(shear, &sunk, size.tread, Newtons::new(load), i).value();
    Shear { tread, cap: most, trail }
}
