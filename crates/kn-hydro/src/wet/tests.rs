//! The wetted shell's tests: §9.1's HYDW-01.

use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use crate::{HydroMesh, Wetted, wet};

/// Standard gravity, m/s².
const G: f64 = 9.80665;
/// Sea water, kg/m³.
const SEA: f64 = 1025.0;

/// The 10 × 4 × 2 m barge (length along x, beam along z) at its centre's height `height`, heeled `heel` about x, on
/// flat water at y = 0, with the moment about its centre of gravity 1.10 m above the keel.
fn barge(height: f64, heel: f64) -> (Wetted, DVec3) {
    let shell = HydroMesh::cuboid(DVec3::new(10.0, 2.0, 4.0));
    let (position, rotation) = (DVec3::Y * height, DQuat::from_rotation_x(heel));
    let gravity = position + rotation * (DVec3::Y * 0.1);
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    (wet(&shell, (position, rotation), water, &|_| Meters::new(0.0), gravity), gravity)
}

/// The barge's centre height at which it floats its 40 t heeled `heel`, by bisection on the buoyancy.
fn floating(heel: f64) -> f64 {
    let (mut lo, mut hi) = (-1.0, 1.0);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if barge(mid, heel).0.force.y > 40_000.0 * G { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

/// HYDW-01: the barge of 40 t floats upright at draft `m / (ρ L B)` = 0.975610 m, with its buoyancy straight up,
/// its centre of buoyancy at half the draft (`KB` = 0.4878 m) and wetted area `L B + 2 (L + B) T` = 67.317 m², by
/// hand. Heeled 5° it rights with `Δ g sin φ (GM + ½ BM tan² φ)` = 25 973 N·m (`BM = B²/12T` = 1.3667 m,
/// `GM` = 0.7545 m, Rawson & Tupper ch. 4), wall-sided and so exact for a box while the deck and bilge stay dry. All
/// within 0.1 % (they agree to 1e-9).
#[test]
fn hydw_01_the_barge_floats_at_its_draft_and_rights_itself() {
    let draft = 1.0 - floating(0.0);
    let by_hand = 40_000.0 / (SEA * 10.0 * 4.0);
    assert!((draft / by_hand - 1.0).abs() < 1e-9, "draft {draft} against {by_hand}");
    let (up, _) = barge(1.0 - draft, 0.0);
    assert!(up.force.x.abs() < 1e-6 && up.force.z.abs() < 1e-6 && up.moment.length() < 1e-6, "{up:?}");
    assert!((up.volume.value() * SEA / 40_000.0 - 1.0).abs() < 1e-9, "{:?}", up.volume);
    assert!((up.centre.y + draft / 2.0).abs() < 1e-9, "KB {:?}", up.centre);
    assert!((up.area.value() - (40.0 + 28.0 * draft)).abs() < 1e-9, "{:?}", up.area);
    let heel = 5f64.to_radians();
    let (heeled, _) = barge(floating(heel), heel);
    let bm = 16.0 / (12.0 * by_hand);
    let gm = by_hand / 2.0 + bm - 1.10;
    let tan = heel.tan();
    let righting = 40_000.0 * G * heel.sin() * (gm + 0.5 * bm * tan * tan);
    assert!((righting - 25_973.0).abs() < 1.0, "by hand {righting}");
    assert!((-heeled.moment.x / righting - 1.0).abs() < 1e-9, "M_R {:?} against {righting}", heeled.moment);
}
