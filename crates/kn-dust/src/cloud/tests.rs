use super::*;

fn puff(at: DVec3, wide: f64, grams: f64) -> Puff {
    Puff { at, wide: [Meters::new(wide); 2], mass: Kilograms::new(grams * 1e-3), goes: DVec3::ZERO }
}

/// A gram a cubic metre, a brownout's, hides by hand 3 · 0.001 / (2,650 · 12e-6) = 0.094 of the light a metre and is seen
/// through for 41 m. The dust along a line through a puff is its column, against a sum over a thousand steps.
#[test]
fn a_brownout_is_seen_through_for_forty_metres() {
    let thick = KilogramsPerCubicMeter::new(1e-3);
    assert!((veil(thick).value() - 0.0943).abs() < 1e-4 && (sight(thick).value() - 41.5).abs() < 0.1);
    let mut cloud = Cloud::default();
    cloud.raise(Puff { wide: [Meters::new(3.0), Meters::new(1.5)], ..puff(DVec3::new(0.0, 40.0, 0.0), 1.0, 500.0) });
    let (from, to) = (DVec3::new(-8.0, 38.0, 1.0), DVec3::new(6.0, 41.0, 0.0));
    let step = (to - from) / 1_000.0;
    let column: f64 = (0..1_000)
        .map(|k| cloud.at(from + step * (f64::from(k) + 0.5), Meters::new(0.0)).value() * step.length())
        .sum();
    let through = cloud.lets_through(from, to);
    let hand = libm::exp(-94.34 * column);
    println!("{through} against {hand}");
    assert!((through / hand - 1.0).abs() < 1e-3);
    assert!(cloud.lets_through(from, from + DVec3::Y * -20.0) > 0.99);
}

/// Dust let go in a 5 m/s wind 1 m up goes 300 m in a minute, spreading as Briggs has it to `1 + 0.08 · 300` = 25 m by 19; what of
/// it does not hang in the air lies on the ground, to rounding. A thin layer in still air comes down in the time its grains
/// take to fall through it.
#[test]
fn a_cloud_goes_with_the_wind_and_settles() {
    let mut cloud = Cloud::default();
    (0..100).for_each(|_| cloud.raise(puff(DVec3::Y, 1.0, 10.0)));
    assert_eq!(cloud.puffs().len(), 1, "raised in one place, one puff");
    let dt = Seconds::new(1.0 / 60.0);
    (0..3_600).for_each(|_| cloud.step(dt, |_| DVec3::X * 5.0, |_| Meters::new(0.0)));
    let p = cloud.puffs()[0];
    assert!((p.at.x - 300.0).abs() < 1e-6 && (p.wide[0].value() - 25.0).abs() < 1e-6, "{p:?}");
    let all = cloud.hangs().value() + cloud.fallen().value();
    println!("{:?} hangs, {:?} fell", cloud.hangs(), cloud.fallen());
    assert!((all - 1.0).abs() < 1e-9 && cloud.hangs().value() > 0.8);
    let mut still = Cloud::default();
    still.raise(puff(DVec3::Y * 0.2, 0.2, 10.0));
    (0..3_600 * 5).for_each(|_| still.step(dt, |_| DVec3::ZERO, |_| Meters::new(0.0)));
    assert!(still.hangs().value() < 0.75 * 0.01, "{:?}", still.hangs());
}

/// 20 mm/h of rain, by hand `1.5 × 0.5 × 5.56e-6 / 1.5e-3` = 2.78e-3 a second: half the dust is down in four minutes.
#[test]
fn rain_washes_it_out() {
    let mut cloud = Cloud::default();
    cloud.raise(puff(DVec3::Y * 40.0, 5.0, 100.0));
    cloud.washed(MetersPerSecond::new(0.02 / 3600.0), Seconds::new(249.5));
    assert!((cloud.hangs().value() / 0.05 - 1.0).abs() < 1e-3, "{:?}", cloud.hangs());
    assert!((cloud.hangs().value() + cloud.fallen().value() - 0.1).abs() < 1e-12);
}
