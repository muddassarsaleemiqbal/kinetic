//! LOD-14 (`lod-systems.md` §6): a built shape's compiled polar against its own panels, and a hull's table against
//! Archimedes and the metacentre by hand.

use kn_aero_surface::{Flow, Occlusion, Shape};
use kn_hydro::HydroMesh;
use kn_math::DVec3;
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};

use crate::{aero_polar, hull_table};

const AIR: f64 = 1.225;
/// Sea-level air's viscosity (ISO 2533).
const MU: f64 = 1.789e-5;

/// A 6 × 2.6 × 2.4 m box van (rounded 50 mm edges) compiled over 72 yaws at pitches every 0.1 rad to ±0.3 at 25 m/s:
/// driving at 25 m/s in a 20 m/s crosswind from the right (the air from 38.7° off the bow, between two yaws, just past where its lee side lets go), and
/// at three other winds between the samples, its force from the polar is its panels' within LOD-14's 3 %.
#[test]
fn a_box_vans_polar_gives_its_panels_force() {
    let shape = Shape::cuboid(DVec3::new(6.0, 2.6, 2.4), Meters::new(0.05));
    let (density, viscosity) = (KilogramsPerCubicMeter::new(AIR), PascalSeconds::new(MU));
    let pitches = [-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3];
    let polar = aero_polar(&shape, (72, &pitches), (MetersPerSecond::new(25.0), density, viscosity)).unwrap();
    let occlusion = Occlusion::build(&shape);
    for air in [
        DVec3::new(-25.0, 0.0, -20.0),
        DVec3::new(-30.0, -2.0, 4.0),
        DVec3::new(10.0, 0.0, 15.0),
        DVec3::new(-18.0, 3.0, -9.0),
    ] {
        let full = shape.loads(&Flow { air, spin: DVec3::ZERO, density, viscosity }, Some(&occlusion)).force;
        let (far, _) = polar.loads(air, density);
        let err = (far - full).length() / full.length();
        println!("air {air:?}: panels {full:.1?} N, polar {far:.1?} N, {:.2} %", 100.0 * err);
        assert!(err <= 0.03, "polar off by {:.2} % at {air:?}", 100.0 * err);
    }
}

/// A 30 × 10 m box barge, 4 m deep, of 600 t in fresh water floats at `∇ / (L B)` = 2.000 m with `KB` = 1.000 m,
/// `BM_T = B² / 12 T` = 4.1667 m and `BM_L = L² / 12 T` = 37.5 m: with `KG` 3 m, `GM_T` = 2.1667 m. A V-hulled
/// pontoon (30 m long, 6 m beam at its 3 m deck) of 120 t floats where `L B T² / 2D` = 120 m³: T = 2.000 m, the
/// half-breadth there `b` = 2 m, `KB = 2T/3` = 1.3333 m, `BM_T = 2b²/3T` = 1.3333 m; with `KG` 1.5 m, `GM_T` =
/// 1.1667 m. Each table has eight drafts, so both floats fall between them. Draft within LOD-14's 2 mm, `GM_T` within
/// its 1 %.
#[test]
fn a_hull_tables_draft_and_metacentre_are_the_hulls() {
    let water = KilogramsPerCubicMeter::new(1_000.0);
    let barge = hull_table(&HydroMesh::cuboid(DVec3::new(30.0, 4.0, 10.0)), 8).unwrap();
    let a = barge.afloat(Kilograms::new(600_000.0), water, Meters::new(3.0)).unwrap();
    println!("barge: T {:.4} m, KB {:.4} m, GM {:.4?}", a.draft.value(), a.buoyancy.value(), a.gm);
    assert!((a.draft.value() - 2.0).abs() <= 2e-3);
    assert!((a.gm.0.value() - 2.166_667).abs() <= 0.01 * 2.166_667);
    assert!((a.gm.1.value() + 3.0 - 1.0 - 37.5).abs() <= 0.01 * 37.5);
    let v = vee(30.0, 6.0, 3.0);
    let pontoon = hull_table(&v, 8).unwrap();
    let p = pontoon.afloat(Kilograms::new(120_000.0), water, Meters::new(1.5)).unwrap();
    println!("pontoon: T {:.4} m, KB {:.4} m, GM {:.4?}", p.draft.value(), p.buoyancy.value(), p.gm);
    assert!((p.draft.value() - 2.0).abs() <= 2e-3);
    assert!((p.buoyancy.value() - 4.0 / 3.0).abs() <= 2e-3);
    assert!((p.gm.0.value() - 1.166_667).abs() <= 0.01 * 1.166_667);
    // Its waterplane, 30 × 4 m: `BM_L = (2b) L³ / 12 ∇` = 75 m, so `GM_L` = 74.833 m.
    assert!((p.gm.1.value() - 74.833_333).abs() <= 0.01 * 74.833_333);
}

/// A prism `length` long whose section is a V, `beam` wide at its deck `depth` above its keel: keel on the origin's
/// level less `depth / 2`, its length along `x`, beam along `z`.
fn vee(length: f64, beam: f64, depth: f64) -> HydroMesh {
    let (l, b, h) = (length / 2.0, beam / 2.0, depth / 2.0);
    let section = [DVec3::new(0.0, -h, 0.0), DVec3::new(0.0, h, b), DVec3::new(0.0, h, -b)];
    let mut vertices = Vec::new();
    for x in [-l, l] {
        vertices.extend(section.iter().map(|s| *s + DVec3::X * x));
    }
    // Aft end 0, 1, 2; fore end 3, 4, 5; outward winding.
    let triangles = vec![[0, 1, 2], [3, 5, 4], [0, 4, 1], [0, 3, 4], [1, 5, 2], [1, 4, 5], [2, 3, 0], [2, 5, 3]];
    HydroMesh::new(vertices, triangles).unwrap()
}
