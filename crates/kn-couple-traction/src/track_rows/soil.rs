//! A station's shoes shearing soil (`tracks.md` §4.2): Janosi and Hanamoto's law as a Dahl bristle, in the series
//! row's form.
//!
//! The shoes of a station's cell carry one shear displacement `z` over the ground plane, along and across, which grows
//! as Dahl's bristle, `dz/dt = a − |a| z / K` with `a` their slip velocity over the ground (`kn_track::shoe::Bristle`;
//! Dahl 1968; Canudas de Wit et al. 1995), and push with `F_max (z / K) η(j)`: sheared one way from rest that is
//! Janosi and Hanamoto's `F_max (1 − e^(−j/K))` (Janosi & Hanamoto 1961; Wong, *Theory of Ground Vehicles*, 4th ed.,
//! 2008, eq. 2.28), times Wong and Preston-Thomas's hump `η(j)` for a brittle soil (`kn_track::shoe::hump`).
//!
//! A series row (`kn_articulation::ExternalKind::Series`) is a spring `k` in series with a tread damper of compliance
//! `1 / c_s`, whose rate is the rim point's: `a = dz/dt + F / c_s`. With `k = F_max η / K`, so that the spring's
//! deflection is `z`, and `1 / c_s = |a| / (F_max η)`, the tread's slip `F / c_s = |a| z / K` is Dahl's decay term,
//! and the row is the bristle, its slip speed `|a|` taken from the last step as a brush tyre's `V_r / C` is from its
//! rolling speed. At rest the tread is still and the row is the soil's shear spring alone, static friction, so a
//! parked machine holds on its slope (`tracks.md` §4.2, TR-06). The spring is the ground's own, so beside it sits the
//! waves' damping its motion sends into the ground (Hall's analog, `prepare`'s `radiation`); without it a small rocking
//! of a machine parked on a brittle soil grew, softened the soil and slid it (issue #130).
//!
//! `F_max` is the cell's Mohr–Coulomb strength (`kn_track::shoe::Plate::strength` along, with its grousers' side
//! walls; `Plate::across` across, with the passive wedge at its edge), and the cap is the most the bristle can push,
//! `F_max min(1, η(j))`: the peak strength until the shoes have sheared past the peak at `j = K`, the softening
//! strength after (`z ≤ K (1 − e^(−j/K))`, so `F ≤ F_max η(j) (1 − e^(−j/K)) ≤ F_max min(1, η(j))`).

use kn_track::shoe::{Plate, hump};
use kn_units::{Meters, Newtons};

use super::crawler::State;
use crate::Soil;

/// One series row's terms on soil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shear {
    /// The soil's shear spring `F_max η / K`, N/m.
    pub stiffness: f64,
    /// The tread's compliance `|a| / (F_max η)`, m/(N s).
    pub tread: f64,
    /// The greatest force, N.
    pub cap: f64,
}

/// The along and across rows' terms for a station of `cell` metres of `plate` on `soil`, carrying `load` with its
/// edge sunk `edge` (its grousers and its sinkage), its shoes' state `state`.
pub(super) fn sheared(plate: &Plate, cell: f64, soil: &Soil, state: &State, (load, edge): (f64, f64)) -> [Shear; 2] {
    // The cell's shoes as one plate a cell long: each term of a shoe's strength grows with its pitch.
    let cell_plate = Plate { pitch: Meters::new(cell), ..*plate };
    let normal = Newtons::new(load.max(0.0));
    let along = cell_plate.strength(&soil.shear, soil.class, 1.0, normal).value();
    let wedge = (Meters::new(edge.max(0.0)), soil.unit_weight);
    let across = cell_plate.across(&soil.shear, soil.class, (1.0, normal), wedge).value();
    let modulus = soil.shear.modulus;
    let eta = hump(Meters::new(state.travel), modulus, soil.shear.residual);
    let k = modulus.value();
    [along, across].map(|most| {
        let push = most.max(0.0) * eta;
        let cap = most.max(0.0) * eta.min(1.0);
        if !(k > 0.0 && push > 0.0) {
            // No shear modulus: the shoes stick rigidly up to their strength (a series row with neither spring nor
            // damper); no strength: a cap of nothing.
            return Shear { stiffness: 0.0, tread: 0.0, cap };
        }
        Shear { stiffness: push / k, tread: state.slip.max(0.0) / push, cap }
    })
}
