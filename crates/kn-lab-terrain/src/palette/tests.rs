//! The palette against what the issue asked (#123): soils told apart, wetness shaded across its range, colours in
//! the space the renderer reads, and an exposure that keeps a lit surface its own colour.

use bevy::color::{Laba, Srgba};
use kn_terrain_soil::SoilKind;

use super::{ROCK, ambient, exposure, height, soil, vertex, wetness, white_on_flat};

/// CIE ΔE76 between two sRGB colours: the distance in L*a*b* (Bevy's `Laba` holds L* / 100).
fn delta_e(a: [f32; 3], b: [f32; 3]) -> f32 {
    let lab = |c: [f32; 3]| Laba::from(Srgba::rgb(c[0], c[1], c[2]));
    let (p, q) = (lab(a), lab(b));
    100.0 * ((p.lightness - q.lightness).powi(2) + (p.a - q.a).powi(2) + (p.b - q.b).powi(2)).sqrt()
}

/// L*, 0 to 100.
fn lightness(c: [f32; 3]) -> f32 {
    100.0 * Laba::from(Srgba::rgb(c[0], c[1], c[2])).lightness
}

#[test]
fn every_soil_and_the_rock_differ_by_at_least_ten() {
    // ΔE76 of 2.3 is a just-noticeable difference (Sharma, *Digital Color Imaging Handbook*, 2003); 10 is a
    // difference seen at a glance.
    let mut all: Vec<(String, [f32; 3])> = SoilKind::ALL.iter().map(|k| (format!("{k:?}"), soil(*k))).collect();
    all.push(("rock".into(), ROCK));
    let mut least = f32::MAX;
    for (i, (na, a)) in all.iter().enumerate() {
        for (nb, b) in all.iter().skip(i + 1) {
            let d = delta_e(*a, *b);
            assert!(d >= 10.0, "{na} and {nb} differ by only {d:.1}");
            least = least.min(d);
        }
    }
    println!("closest two of the soils and rock: ΔE76 {least:.1}");
}

#[test]
fn wetness_spans_its_range_and_falls_evenly_in_lightness() {
    let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6);
    assert!(near(wetness(0), [0.86, 0.74, 0.5]), "{:?}", wetness(0));
    assert!(near(wetness(255), [0.08, 0.2, 0.56]), "{:?}", wetness(255));
    let l: Vec<f32> = (0..=255u8).map(|m| lightness(wetness(m))).collect();
    for pair in l.windows(2) {
        assert!(pair[1] < pair[0], "lightness rises with wetness: {pair:?}");
    }
    assert!(l[0] - l[255] > 50.0, "dry to saturated spans only {:.1} in L*", l[0] - l[255]);
    // The benches' three wetnesses (`Wetness::byte`: 64, 153, 242) each told apart.
    let [dry, moist, saturated] = [64, 153, 242].map(wetness);
    for (a, b) in [(dry, moist), (moist, saturated), (dry, saturated)] {
        assert!(delta_e(a, b) >= 20.0, "{a:?} and {b:?} differ by {:.1}", delta_e(a, b));
    }
    println!(
        "wetness: L* {:.1} to {:.1}; dry-moist ΔE76 {:.1}, moist-saturated {:.1}",
        l[0],
        l[255],
        delta_e(dry, moist),
        delta_e(moist, saturated)
    );
}

#[test]
fn height_runs_dark_to_light() {
    assert!(lightness(height(1.0)) - lightness(height(0.0)) > 60.0);
    assert_eq!(height(-1.0), height(0.0));
    assert_eq!(height(2.0), height(1.0));
}

#[test]
fn vertex_colours_are_linear() {
    // The sRGB transfer function (IEC 61966-2-1): 0.5 is 0.214 linear; black and white stay.
    let [r, g, b, a] = vertex([0.5, 0.0, 1.0]);
    assert!((r - 0.2140).abs() < 1e-3, "{r}");
    assert_eq!([g, b, a], [0.0, 1.0, 1.0]);
}

#[test]
fn a_white_surface_in_full_sun_reads_one_before_tonemapping() {
    // Before the fix the camera's exposure was Bevy's default, EV100 9.7, under the same 18,000 lx sun: a white
    // surface on flat ground read about 4.8, four times over, and the tonemapper took every colour to near white.
    let ev = exposure();
    assert!((ev - 12.27).abs() < 0.01, "EV100 {ev}");
    assert!((white_on_flat() - 1.0).abs() < 1e-4, "{}", white_on_flat());
    assert!(ambient() > 1_000.0 && ambient() < 1_300.0, "{}", ambient());
}
