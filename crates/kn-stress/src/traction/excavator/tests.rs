//! C2's excavator, small. Set down on T1's loam by a hand that lets go over a second, it stands on its tracks as
//! statics and Bekker have it. The ground carries its weight and the arm's load on its hull, in sum and in pitch
//! about the tracks' middle, to the solver's rounding. Each station sits on its own rut: on Bekker's virgin curve,
//! `z = (p / k)^(1 / n)` (Bekker 1956; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.2), while its load is
//! still its greatest, and otherwise between that curve's depth for its load now and for its greatest. The loam is
//! rigid-plastic, so a station the hull rocks off keeps the rut its greatest load pressed (Wong §2.4). Then it digs
//! its first pass, the bucket's drag and weight carried into it through the arm, and its tracks hold it where it
//! stands: the grousers can shear `A c + W tan φ` (Wong §2.5), about 126 kN, far over the bank's draft. Every tick
//! of soil stays accounted for, and the site hashes alike on one thread and on many.

use kn_math::DVec3;
use kn_terrain_soil::{SoilKind, wetted};
use kn_units::Meters;

use super::Scene;
use super::machine::Stand;
use crate::terrain::trench::STAND;

/// Standard gravity, m/s², the world's.
const G: f64 = 9.81;

/// What the ground must carry: the machine less its bucket, plus the arm's push down on the hull; and the pitch
/// moment the stations' loads must give about the tracks' middle under the hull, against the sprockets' weight
/// (600 kg, 1.825 m behind) and the arm's force and moment through the bucket's centre.
fn statics(s: &Stand) -> (f64, f64) {
    let (force, moment) = s.held;
    let weight = (20_000.0 - 800.0) * G + force.y;
    let r = s.bucket - (s.at - DVec3::new(0.0, 0.9, 0.0));
    let pitch = -(1.825 * 600.0 * G - r.x * force.y + r.y * force.x - moment.z);
    (weight, pitch)
}

/// The load, N, from which a station's depth is checked: half its share of the machine, its rut over 3 mm deep, where
/// the plate's millimetre-scale rest on its ground's cells is a small part of it.
const LOADED: f64 = 5000.0;

/// Bekker's depth, m, for a station's load, N, on its 0.6 m by 3.65 m / 9 shoes.
fn bekker(load: f64) -> f64 {
    let law = wetted(SoilKind::Loam, 0.0);
    let b = 0.6;
    libm::pow(load / (b * 3.65 / 9.0) / law.modulus(Meters::new(b)), 1.0 / law.n)
}

/// Checks each loaded station's depth against Bekker for its load now and its greatest so far, `most`; returns how
/// many were on the virgin curve.
fn ruts(s: &Stand, most: &mut [f64]) -> usize {
    let mut virgin = 0;
    for ((n, bottom), m) in s.loads.iter().zip(&s.bottoms).zip(most) {
        *m = m.max(*n);
        if *n < LOADED {
            continue;
        }
        let (sunk, now, deepest) = (-bottom, bekker(*n), bekker(*m));
        if *n > 0.99 * *m {
            virgin += 1;
            assert!((sunk - now).abs() < 0.03 * now, "sank {sunk} against {now}: {s:?}");
        }
        assert!(sunk > 0.97 * now && sunk < 1.03 * deepest, "sank {sunk}, {now} to {deepest}: {s:?}");
    }
    virgin
}

#[test]
fn c2_excavator_stands_as_statics_and_bekker_have_it_and_holds_its_ground_as_it_digs() {
    let Some(mut scene) = Scene::new(1) else { panic!("the excavator was not built") };
    let mut most = vec![0.0; 18];
    let (mut virgin, mut drift) = (0, 0.0_f64);
    for f in 0..200 {
        let _ = scene.frame();
        let Some(s) = scene.stands().into_iter().next() else { panic!("no stand") };
        virgin += ruts(&s, &mut most);
        if (80..100).contains(&f) {
            assert!(s.down, "{s:?}");
            let (weight, pitch) = statics(&s);
            let total: f64 = s.loads.iter().sum();
            let moment: f64 = s.loads.iter().zip(&s.along).map(|(n, x)| n * x).sum();
            assert!((total - weight).abs() < 0.005 * weight, "carried {total} N against {weight}");
            assert!((moment - pitch).abs() < 0.02 * pitch.abs(), "pitched {moment} N m against {pitch}");
        }
        if f >= 80 {
            drift = drift.max((s.at.x - STAND).abs());
            assert!(s.tilt < 1f64.to_radians(), "{s:?}");
        }
    }
    assert!(virgin > 18, "only {virgin} stations were seen on the virgin curve");
    assert!(drift < 0.01, "it moved {drift} m from where it stands");
    assert!(scene.site.balanced());
    assert!(scene.site.describe().iter().any(|d| !d.ends_with(" 0 kg")), "{:?}", scene.site.describe());
    let (wide, one) = super::machine::determinism(1, 8);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}
