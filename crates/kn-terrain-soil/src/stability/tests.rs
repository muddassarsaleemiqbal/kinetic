//! `terrain.md` §8, cases 11 and 21: Culmann's height against hand calculations, to 1e-9 relative.

use kn_units::{Pascals, PascalsPerMeter, Radians};

use super::{Slice, Slip, culmann_height, flooded_crack, tension_crack_depth};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

#[test]
fn culmanns_height_matches_its_hand_calculation() {
    let (c, phi, g) = (Pascals::new(10_000.0), deg(20.0), PascalsPerMeter::new(18_000.0));
    // Vertical: 4 · 10 / 18 · tan 55° = 3.173,662 m; at 60°: 4 · 10 / 18 · sin 60° cos 20° / (1 − cos 40°) = 7.729,841 m.
    let vertical = culmann_height(c, phi, g, deg(90.0)).unwrap().value();
    assert!((vertical - 3.173_662_237_204_698_8).abs() < 1e-9 * 3.17);
    let sixty = culmann_height(c, phi, g, deg(60.0)).unwrap().value();
    assert!((sixty - 7.729_841_154_434_209).abs() < 1e-9 * 7.73);
    // A vertical face stands twice as high as the tension crack is deep.
    assert!((tension_crack_depth(c, phi, g).value() - 1.586_831_118_602_349_4).abs() < 1e-9 * 1.59);
    // With no friction a flooded crack leaves 8 c / (3 γ + γ_w) = 1.253,8 m of its 2.222,2, 0.564,2.
    assert!((flooded_crack(deg(0.0), g) - 0.564_204).abs() < 1e-6);
    // A face no steeper than the friction angle stands at any height.
    assert!(culmann_height(c, phi, g, deg(20.0)).is_none());
}

/// A straight face at `beta` of height `h` with `q` all over its crest, on the plane at `theta` through its toe or the
/// arc bowed from it: what the slip has to spare, cut into 4,000 slices, and all there is where it leans back over itself.
fn spare(h: f64, beta: f64, theta: f64, (q, bow): (f64, f64)) -> f64 {
    let (c, tan, g) = (10_000.0, 20f64.to_radians().tan(), 18_000.0);
    let (run, edge) = (h / theta.tan(), h / beta.tan());
    let n = 4_000;
    let width = run / f64::from(n);
    let slices: Vec<Slice> = (0..n)
        .map(|k| {
            let x = run - (f64::from(k) + 0.5) * width;
            let on = x > edge;
            Slice { top: if on { h } else { x * beta.tan() }, load: if on { q } else { 0.0 } }
        })
        .collect();
    Slip { run, toe: 0.0, head: h, bow }.spare(&slices, |_, _| (g, c, tan)).unwrap_or(f64::MAX)
}

/// On planes, the worst of them at `(β + φ) / 2`, a 70° face fails at Culmann's height, and with 20 kPa over its crest
/// `2 q / γ` = 2.222 m lower, both to 0.1 %.
#[test]
fn slices_on_a_plane_are_culmanns_wedge_with_its_surcharge() {
    let beta = 70f64.to_radians();
    let free = culmann_height(Pascals::new(1e4), deg(20.0), PascalsPerMeter::new(18e3), deg(70.0)).unwrap().value();
    let worst = |h: f64, q: f64| {
        (0..400)
            .map(|i| spare(h, beta, (21.0 + 48.0 * f64::from(i) / 400.0_f64).to_radians(), (q, 0.0)))
            .fold(f64::MAX, f64::min)
    };
    for (q, height) in [(0.0, free), (20e3, free - 2.0 * 20e3 / 18e3)] {
        let scale = 10e3 * height;
        assert!(worst(0.999 * height, q) > 0.0, "{q}: {}", worst(0.999 * height, q) / scale);
        assert!(worst(1.001 * height, q) < 0.0, "{q}: {}", worst(1.001 * height, q) / scale);
    }
}

/// On a 45° slope a bowed slip is worse than any plane (Culmann's plane overrates a flat slope: Taylor 1937 has a 45°
/// slope of φ 20° stand to `c / (0.062 γ)` = 8.96 m where Culmann gives 15.8 m), so arcs through the toe find it failing
/// between 8.5 and 10 m.
#[test]
fn bowed_slips_fail_a_flat_slope_where_taylor_has_it() {
    let beta = 45f64.to_radians();
    let worst = |h: f64| {
        let tries = (0..60).flat_map(|i| (0..12).map(move |k| (f64::from(i), f64::from(k))));
        tries.map(|(i, k)| spare(h, beta, (18.0 + 0.4 * i).to_radians(), (0.0, 0.03 * k))).fold(f64::MAX, f64::min)
    };
    let (mut low, mut high) = (4.0, 17.0);
    for _ in 0..20 {
        let mid = 0.5 * (low + high);
        if worst(mid) > 0.0 { low = mid } else { high = mid }
    }
    eprintln!("a 45° slope stands to {low:.2} m on bowed slips");
    assert!(low > 8.5 && low < 10.0, "{low}");
}
