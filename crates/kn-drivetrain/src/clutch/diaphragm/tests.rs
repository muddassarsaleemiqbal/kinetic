//! The diaphragm's curve against Almen and László's own limits, and a cover worn and released.

use super::*;

/// A 330 mm truck cover's spring: 7.3 mm of cone on 4.0 mm of steel.
fn spring() -> Diaphragm {
    Diaphragm {
        cone: Meters::new(7.3e-3),
        thickness: Meters::new(4.0e-3),
        outer: Meters::new(0.180),
        inner: Meters::new(0.142),
        load: Meters::new(0.178),
        pivot: Meters::new(0.145),
        modulus: Pascals::new(206e9),
    }
}

fn cover(release: Release, adjusts: f64) -> Cover {
    Cover {
        spring: spring(),
        set: Meters::new(5.6e-3),
        cushion: Cushion { travel: Meters::new(1.0e-3), load: Newtons::new(11e3) },
        fingers: 4.0,
        adjusts: Meters::new(adjusts),
        release,
    }
}

fn mm(x: f64) -> Meters {
    Meters::new(x * 1e-3)
}

/// The curve's two turning points are where Almen and László's cubic is flat, `q λ = H ± √((H² − 2 t²) / 3)`, and at
/// `q λ = H`, where the disc is flat, its force is the plain plate's `π E t⁴… / 6` term alone.
#[test]
fn the_diaphragm_peaks_dips_and_rises_where_almen_and_laszlo_put_it() {
    let s = spring();
    let (h, t) = (s.cone.value(), s.thickness.value());
    let q = (s.outer.value() - s.inner.value()) / (s.load.value() - s.pivot.value());
    let turn = ((h * h - 2.0 * t * t) / 3.0).sqrt();
    let at = |x: f64| s.force(Meters::new(x / q)).value();
    let (peak, dip) = (h - turn, h + turn);
    assert!(at(peak) > at(peak - 2e-5) && at(peak) > at(peak + 2e-5), "peak at {peak}");
    assert!(at(dip) < at(dip - 2e-5) && at(dip) < at(dip + 2e-5), "dip at {dip}");
    let arm = s.load.value() - s.pivot.value();
    let flat = core::f64::consts::PI * 206e9 * t.powi(3) * (h / q) * (s.outer.value() / s.inner.value()).ln()
        / (6.0 * 0.91 * arm * arm);
    assert!((at(h) / flat - 1.0).abs() < 1e-12);
    eprintln!("peak {:.0} N, set {:.0} N, dip {:.0} N", at(peak), s.force(mm(5.6)).value(), at(dip));
}

/// A plain cover's clamp climbs over its spring's peak as the facings wear, is back at its new force some 3 mm on, and
/// falls away after. A self-adjusting one holds until its ring runs out.
#[test]
fn wear_takes_the_clamp_over_the_peak_and_then_away() {
    let plain = cover(Release::Hydraulic, 0.0);
    let adjusting = cover(Release::Hydraulic, 3e-3);
    let up = Meters::ZERO;
    let new = plain.clamp(up, mm(0.0)).value();
    let at = |c: &Cover, w: f64| c.clamp(up, mm(w)).value() / new;
    let row: Vec<f64> = (0..=10).map(|k| at(&plain, 0.5 * f64::from(k))).collect();
    eprintln!("new {new:.0} N, then {row:.3?}");
    assert!((new - plain.spring.force(plain.set).value()).abs() < 1e-6, "the cushion balances the spring");
    assert!(at(&plain, 1.5) > 1.03, "it should rise first");
    assert!((at(&plain, 3.0) - 1.0).abs() < 0.12 && at(&plain, 5.0) < 0.5);
    assert!((at(&adjusting, 3.0) - 1.0).abs() < 1e-12 && at(&adjusting, 8.0) < 0.5);
}

/// The clamp falls to nothing at the bite point, the bearing's push peaks and then eases as the spring goes over
/// centre. On a rod the bite climbs the pedal as the disc wears until the play is gone and the clutch is held part
/// released; a hydraulic release keeps its place.
#[test]
fn the_release_bearing_opens_the_clutch_and_wear_moves_the_bite_on_a_rod() {
    let (rod, oil) = (cover(Release::Rod(mm(2.0)), 0.0), cover(Release::Hydraulic, 0.0));
    let new = Meters::ZERO;
    let bite = rod.bite(new).value();
    let clamp = |x: f64, w: Meters| rod.clamp(Meters::new(x), w).value();
    assert!(clamp(0.9 * bite, new) > 0.0 && clamp(bite + 1e-6, new) <= 0.0);
    assert!((clamp(1.9e-3, new) - clamp(0.0, new)).abs() < 1e-6, "inside its free play");
    let push = |k: u32| oil.push(mm(f64::from(k)), new).value();
    let most = (1..=12).map(push).fold(0.0, f64::max);
    eprintln!("bite {:.2} mm, push at most {most:.0} N, on the floor {:.0} N", bite * 1e3, push(10));
    assert!((800.0..3_000.0).contains(&most) && push(10) < most);
    let worn = mm(0.4);
    assert!(rod.bite(worn).value() < bite - 1.2e-3, "up the pedal: {}", rod.bite(worn).value());
    assert!((oil.bite(worn).value() - oil.bite(new).value()).abs() < 0.3e-3);
    let gone = mm(1.2);
    assert!(rod.risen(gone).value() > 2e-3 && clamp(0.0, gone) < 0.7 * oil.clamp(new, gone).value());
}
