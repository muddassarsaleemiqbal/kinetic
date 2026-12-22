//! A ship's or an aircraft's screw and a hull's resistance compiled for the statistical tier (`lod-systems.md` §3.1):
//! the coefficients of the near one's own open-water polynomials or blade elements read along the advance ratio up to
//! where its thrust ends, and the near hull's own resistance at even speeds.

use kn_aero_rotor::{Axial, Blade};
use kn_hydro::propeller::MOST_ADVANCE;
use kn_hydro::resist::{form_factor, transom, viscous, wave_making};
use kn_hydro::{BSeries, Hull, Water};
use kn_lod_systems::{HullDrag, Screw};
use kn_units::{Meters, MetersPerSecond};

/// Places along the advance ratio each coefficient is read at.
const PLACES: u32 = 33;
/// Halvings in the search for the advance ratio its thrust ends at.
const HALVINGS: u32 = 40;

/// `of` (`J` to `K_T`, `K_Q`) read from rest to where its thrust ends, or `most`.
fn sampled(diameter: Meters, most: f64, of: impl Fn(f64) -> (f64, f64)) -> Option<Screw> {
    let (mut low, mut high) = (0.0, most);
    if of(most).0 < 0.0 {
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if of(middle).0 >= 0.0 { low = middle } else { high = middle }
        }
    }
    let step = high / f64::from(PLACES - 1);
    let places: Vec<(f64, f64)> = (0..PLACES).map(|k| of(step * f64::from(k))).collect();
    Screw::new(diameter, step, &places)
}

/// A ship's screw: one of `series`, turning with its engine in the open, from its own polynomials, deep enough not to
/// cavitate. Its count, its wake and thrust deduction behind its hull and its gear are the caller's to set.
#[must_use]
pub fn marine_screw(series: &BSeries) -> Option<Screw> {
    let of = |j: f64| (series.thrust_coefficient(j), series.torque_coefficient(j));
    sampled(series.diameter, MOST_ADVANCE, of)
}

/// An aircraft's propeller: `blade` at the pitch, shaft speed and air of `flight` (its climb is not read), from its
/// blade elements.
#[must_use]
pub fn propeller(blade: &Blade, flight: &Axial) -> Option<Screw> {
    let d = 2.0 * blade.radius.value();
    let n = flight.speed.value() / core::f64::consts::TAU;
    let scale = flight.density.value() * n * n * d * d * d * d;
    let of = |j: f64| {
        let made = blade.axial(&Axial { climb: MetersPerSecond::new(j * n * d), ..*flight });
        (made.thrust.value() / scale, made.torque.value() / (scale * d))
    };
    (scale > 0.0).then(|| sampled(Meters::new(d), 2.0 * MOST_ADVANCE, of))?
}

/// The calm-water resistance of `hull`, its plates `roughness` rough (`ΔC_F`), at `steps` even speeds from rest to
/// `top`: its friction with its form, and the waves it makes.
#[must_use]
pub fn hull_drag(hull: &Hull, water: &Water, (top, steps): (MetersPerSecond, u32), roughness: f64) -> Option<HullDrag> {
    let step = top.value() / f64::from(steps.max(1));
    let form = form_factor(hull);
    let force: Vec<_> = (0..=steps)
        .map(|k| {
            let v = MetersPerSecond::new(step * f64::from(k));
            if k == 0 {
                kn_units::Newtons::new(0.0)
            } else {
                viscous(hull, water, v, form, roughness) + wave_making(hull, water, v) + transom(hull, water, v)
            }
        })
        .collect();
    HullDrag::new(MetersPerSecond::new(step), &force)
}
