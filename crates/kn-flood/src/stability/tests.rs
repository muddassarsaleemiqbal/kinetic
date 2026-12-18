//! A 10 × 4 × 2 m barge (HYDW-08's) against the wall-sided hand sums: intact, with water held in one wide hold or in
//! two of the four compartments its three bulkheads make, and with compartments open to the sea.

use kn_hydro::HydroMesh;
use kn_math::{DVec3, det};
use kn_units::{CubicMeters, Kilograms, KilogramsPerCubicMeter, MetersPerSecondSquared};

use super::{Floating, Ship, float, float_at};
use crate::sounding::Compartment;

const RHO: f64 = 1025.0;

fn sea() -> (KilogramsPerCubicMeter, MetersPerSecondSquared) {
    (KilogramsPerCubicMeter::new(RHO), MetersPerSecondSquared::new(9.806_65))
}

/// The barge, its keel at `y = −1`.
fn barge() -> HydroMesh {
    HydroMesh::cuboid(DVec3::new(10.0, 2.0, 4.0))
}

/// The barge's compartment between bulkheads at `from` and `to` along it.
fn compartment(from: f64, to: f64) -> HydroMesh {
    HydroMesh::block(DVec3::new(from, -1.0, -2.0), DVec3::new(to, 1.0, 2.0))
}

/// The barge loaded to `draft` with its centre of mass `kg` above the keel.
fn ship<'a>(hull: &'a HydroMesh, draft: f64, kg: f64, holding: &'a [Compartment], open: &'a [HydroMesh]) -> Ship<'a> {
    Ship { hull, mass: Kilograms::new(RHO * 40.0 * draft), centre: DVec3::new(0.0, kg - 1.0, 0.0), holding, open }
}

fn heeled(ship: &Ship<'_>, degrees: f64) -> Option<Floating> {
    float(ship, degrees.to_radians(), sea())
}

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs()
}

/// `GZ / sin φ` at half a degree and even keel, the metacentric height to within the wall-sided `½ BM tan² φ`.
fn metacentric(ship: &Ship<'_>) -> Option<f64> {
    let phi = 0.5_f64.to_radians();
    float_at(ship, phi, 0.0, sea()).map(|f| f.righting.value() / det::sin(phi))
}

#[test]
fn the_intact_barge_rights_itself_by_the_wall_sided_formula() {
    let hull = barge();
    let intact = ship(&hull, 1.2, 1.0, &[], &[]);
    let at = heeled(&intact, 10.0);
    // GM = KB + BM − KG = 0.6 + 16/14.4 − 1.0; GZ = sin φ (GM + ½ BM tan² φ) (Rawson & Tupper).
    let (gm, bm, phi) = (0.6 + 16.0 / 14.4 - 1.0, 16.0 / 14.4, 10.0_f64.to_radians());
    let hand = det::sin(phi) * (gm + 0.5 * bm * det::tan(phi) * det::tan(phi));
    let righting = at.map_or(0.0, |f| f.righting.value());
    assert!(close(righting, hand, 1e-6), "{at:?} against {hand}");
    // It heels about its waterline's centre, 0.2 m under its origin at a 1.2 m draft.
    let level = at.map_or(0.0, |f| f.position.y);
    let hand = -0.2 * det::cos(phi);
    assert!(close(level, hand, 1e-6), "the barge's origin sits {level} m against {hand} m");
    assert!(at.is_some_and(|f| f.trim.abs() < 1e-9), "{at:?}");
}

#[test]
fn four_tonnes_in_one_wide_hold_capsize_it_and_in_two_bulkheaded_ones_do_not() {
    // 4 m³ of water held: the free surface takes `I_FS / ∇` off GM once. Across the whole 4 m hold that is all of
    // BM, so GM = KB − KG = 0.65 − 0.926923 < 0; split over two 2.5 m compartments it is half, and GM stays positive.
    let hull = barge();
    let wide = [Compartment::new(barge(), CubicMeters::new(4.0))];
    let split = [
        Compartment::new(compartment(-2.5, 0.0), CubicMeters::new(2.0)),
        Compartment::new(compartment(0.0, 2.5), CubicMeters::new(2.0)),
    ];
    let undivided = metacentric(&ship(&hull, 1.2, 1.0, &wide, &[])).unwrap_or(f64::NAN);
    let hand = 0.65 - (49_200.0 + 205.0) / 53_300.0;
    assert!(undivided < 0.0 && close(undivided, hand, 0.005), "{undivided} against {hand}");
    // Free to trim, the hold's water runs to one end, and the barge still will not stand up.
    let free = heeled(&ship(&hull, 1.2, 1.0, &wide, &[]), 0.5);
    assert!(free.is_some_and(|f| f.trim.abs() > 0.01 && f.righting.value() < 0.0), "{free:?}");
    let subdivided = metacentric(&ship(&hull, 1.2, 1.0, &split, &[])).unwrap_or(f64::NAN);
    let hand = 0.65 + 16.0 / 15.6 - (49_200.0 + 410.0) / 53_300.0 - 2.0 * (2.5 * 64.0 / 12.0) / 52.0;
    assert!(subdivided > 0.0 && close(subdivided, hand, 0.005), "{subdivided} against {hand}");
}

#[test]
fn breached_open_to_the_sea_the_undivided_barge_sinks_and_the_subdivided_floats() {
    let hull = barge();
    assert!(heeled(&ship(&hull, 0.8, 1.0, &[], &[barge()]), 0.5).is_none(), "the undivided barge floated");
    // Both middle compartments open: 20 m² of waterplane carry 32 m³, a 1.6 m draft, and the two ends' inertia
    // gives GM = 0.8 + (5 · 64/12)/32 − 1.0.
    let middle = [compartment(-2.5, 0.0), compartment(0.0, 2.5)];
    let gm = metacentric(&ship(&hull, 0.8, 1.0, &[], &middle)).unwrap_or(f64::NAN);
    let hand = 0.8 + (5.0 * 64.0 / 12.0) / 32.0 - 1.0;
    assert!(close(gm, hand, 0.005), "{gm} against {hand}");
    // One end compartment open: it floats trimmed by the bow and still rights itself at 5°.
    let bow = [compartment(2.5, 5.0)];
    let at = heeled(&ship(&hull, 0.8, 1.0, &[], &bow), 5.0);
    assert!(at.is_some_and(|f| f.trim < 0.0 && f.righting.value() > 0.0), "{at:?}");
}
