//! Wall loss against ISO 9224's power law, live ticks against time skips.

use kn_math::det;
use kn_units::{Meters, Seconds};

use super::{Finish, Metal, Segment, Surface};
use crate::class::{Alloy, Class};
use crate::layer::{Layer, STEEL_EXPONENT, YEAR};

/// The live tick: corrosion steps every 100 s of simulated time.
const TICK: f64 = 100.0;

/// A surface's loss after `years` of live ticks through these (class, years) stretches, in micrometres.
fn live(mut surface: Surface, stretches: &[(Class, f64)]) -> f64 {
    for &(class, years) in stretches {
        let ticks = (years * YEAR / TICK).round();
        let mut done = 0.0;
        while done < ticks {
            surface.tick(Seconds::new(TICK), class);
            done += 1.0;
        }
    }
    surface.loss().value() * 1e6
}

/// The same stretches as one time skip, in micrometres.
fn skipped(mut surface: Surface, stretches: &[(Class, f64)]) -> f64 {
    let segments: Vec<Segment> =
        stretches.iter().map(|&(class, years)| Segment { duration: Seconds::new(years * YEAR), class }).collect();
    let total = stretches.iter().map(|(_, years)| years * YEAR).sum();
    surface.advance_calendar(Seconds::new(total), &segments);
    surface.loss().value() * 1e6
}

fn bare_steel() -> Surface {
    Surface::new(Metal::CarbonSteel, Finish::Bare)
}

/// WR-10: bare carbon steel for 10 years in C4 (65 µm a first year) and C5 (150 µm). ISO 9224 with B = 0.523:
/// 65 × 10^0.523 = 216.73 µm and 150 × 10^0.523 = 500.14 µm. Live 100 s ticks and one 10-year skip agree with
/// those within 0.1 %, and with each other within 1e-9.
#[test]
fn wr_10_ten_years_in_c4_and_c5_by_ticks_and_by_one_skip() {
    for (class, expected) in [(Class::C4, 216.727_168), (Class::C5, 500.139_619)] {
        let ticks = live(bare_steel(), &[(class, 10.0)]);
        let skip = skipped(bare_steel(), &[(class, 10.0)]);
        assert!((skip / expected - 1.0).abs() < 1e-3, "{class:?}: skip {skip} µm");
        assert!((ticks / skip - 1.0).abs() < 1e-9, "{class:?}: ticks {ticks} µm against the skip's {skip}");
    }
}

/// WR-14: ten years alternating half-years of C3 and C4. By equivalent age the skip, a season at a time, gives
/// 179.524 µm (the research's prototype), as the live ticks do, within 1e-6; one skip at the mean rate, 52.5 µm a
/// first year, gives 175.049 µm, 2.5 % short, which is why the skip takes segments.
#[test]
fn wr_14_a_seasonal_skip_by_segments_matches_the_live_ticks() {
    let seasons: Vec<(Class, f64)> =
        (0..20).map(|season| (if season % 2 == 0 { Class::C3 } else { Class::C4 }, 0.5)).collect();
    let skip = skipped(bare_steel(), &seasons);
    let ticks = live(bare_steel(), &seasons);
    assert!((skip / 179.524_102 - 1.0).abs() < 1e-6, "skip {skip} µm");
    assert!((ticks / skip - 1.0).abs() < 1e-6, "ticks {ticks} µm");
    let mut mean = Layer::new(STEEL_EXPONENT);
    mean.grow(10.0, 52.5e-6);
    assert!((mean.loss().value() * 1e6 / 175.048_867 - 1.0).abs() < 1e-6);
    assert!(skip / (mean.loss().value() * 1e6) > 1.02);
}

/// Finishes, against the power law by hand (d = r t^B is linear in r):
/// - intact paint in C4 for 10 years lets 2 % through: 0.02 × 216.73 = 4.335 µm;
/// - chipped after 5 years: the 5 years' loss (0.02 × 65 × 5^B) is 0.02^(1/B) × 5 years old at the bare rate, so
///   five more give 65 (0.02^(1/B) × 5 + 5)^B;
/// - a 10 µm zinc coat in C4 lasts (10 / 5.2)^(1/B) = 3.491 years at 8 % of 65 µm, then the steel loses
///   65 (5 − 3.491)^B by year 5;
/// - 5083 in C5 touching steel loses 0.15 × 150 × 4 = 90 µm a first year, so 90 × 10^B in 10 years.
#[test]
fn finishes_and_galvanic_contact_change_the_rate_as_the_design_says() {
    let b = STEEL_EXPONENT;
    let painted = Surface::new(Metal::CarbonSteel, Finish::Painted);
    let near = |actual: f64, expected: f64| (actual / expected - 1.0).abs() < 1e-9;
    assert!(near(skipped(painted, &[(Class::C4, 10.0)]), 0.02 * 65.0 * det::pow(10.0, b)));

    let mut chipped = painted;
    chipped.advance_calendar(
        Seconds::new(5.0 * YEAR),
        &[Segment { duration: Seconds::new(5.0 * YEAR), class: Class::C4 }],
    );
    chipped.chip();
    let after = skipped(chipped, &[(Class::C4, 5.0)]);
    assert!(near(after, 65.0 * det::pow(det::pow(0.02, 1.0 / b) * 5.0 + 5.0, b)));

    let galvanised = Surface::new(Metal::CarbonSteel, Finish::Galvanised(Meters::new(10e-6)));
    // ISO 9223's C4 zinc, 3.15 µm a year, with ISO 9224's zinc exponent 0.813: 10 µm lasts (10 / 3.15)^(1/0.813).
    let gone = det::pow(10.0 / 3.15, 1.0 / 0.813);
    assert!((gone - 4.141).abs() < 1e-3);
    let mut coat = galvanised;
    coat.advance_calendar(
        Seconds::new(3.0 * YEAR),
        &[Segment { duration: Seconds::new(3.0 * YEAR), class: Class::C4 }],
    );
    assert!(coat.loss().value().abs() < f64::MIN_POSITIVE, "the steel is untouched while zinc stands");
    assert!(coat.zinc_left().value() > 0.0);
    assert!(near(skipped(galvanised, &[(Class::C4, 5.0)]), 65.0 * det::pow(5.0 - gone, b)));

    let mut marine = Surface::new(Metal::Aluminium(Alloy::Marine5083), Finish::Bare);
    marine.galvanic = true;
    assert!(near(skipped(marine, &[(Class::C5, 10.0)]), 90.0 * det::pow(10.0, b)));
}
