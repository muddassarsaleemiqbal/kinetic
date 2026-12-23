//! WR-02, WR-05, WR-06 and WR-12: the fluid side's wear against hand values.

use kn_units::{
    CubicMetersPerSecond, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Newtons, PascalSeconds, Pascals, Seconds,
    SquareMeters, SquareMetersPerSecond,
};

use crate::{BrakeFluid, Filter, Grade, Hose, Oil};

fn celsius(value: f64) -> Kelvin {
    Kelvin::from_celsius(value).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

const YEAR: f64 = 31_557_600.0;

/// WR-02: DOT 4 boils at 230 °C dry and 155 °C wet (FMVSS 116). Three years' service takes it to 3.7 % water and
/// its wet point, within 2 °C, whether soaked a month at a time or skipped in one go; at 175 °C on an Alpine descent
/// the dry fluid stays liquid and the wet fluid boils with 20 K of superheat.
#[test]
fn wr_02_three_year_old_brake_fluid_boils_on_a_long_descent() {
    let fresh = BrakeFluid::fresh(Grade::Dot4);
    assert!((fresh.boiling_point().value() - celsius(230.0).value()).abs() < 1e-9);
    assert!(!fresh.boils(celsius(175.0)));
    let mut monthly = fresh;
    for _ in 0..36 {
        monthly.soak(Seconds::new(YEAR / 12.0));
    }
    let mut skipped = fresh;
    skipped.soak(Seconds::new(3.0 * YEAR));
    assert!((monthly.water - skipped.water).abs() < 1e-12);
    assert!((skipped.water - 0.037).abs() < 1e-9, "water {}", skipped.water);
    assert!((skipped.boiling_point().value() - celsius(155.0).value()).abs() < 2.0);
    assert!(skipped.boils(celsius(175.0)));
    assert!((skipped.superheat(celsius(175.0)).value() - 20.0).abs() < 1e-6);
}

/// Twelve years in Kuwait's air, 28 °C (3.78 kPa) and 33 %, bring a fluid to 1.9 % (surveyed: 2.05 % on average, 1 to 3.5 %); one year in the
/// tropics, 27 °C (3.57 kPa) and 85 %, to 4.86 (1 − e^(−1.81)) = 4.06 %, past its wet point, where temperate air takes three; and a year at −20 °C to 0.3 %.
#[test]
fn damp_heat_wets_brake_fluid_and_a_desert_does_not() {
    let after = |years: f64, humidity: f64, kilopascals: f64| {
        let mut f = BrakeFluid::fresh(Grade::Dot4);
        f.soak_in(Seconds::new(years * YEAR), humidity, Pascals::new(1e3 * kilopascals));
        100.0 * f.water
    };
    let [kuwait, tropics, frost] = [after(12.0, 0.33, 3.78), after(1.0, 0.85, 3.57), after(1.0, 0.8, 0.125)];
    println!("{kuwait:.2} %, {tropics:.2} %, {frost:.2} %");
    assert!((kuwait - 1.886).abs() < 0.01 && (tropics - 4.06).abs() < 0.03 && frost < 0.35);
    // Dry air takes water back out of it.
    let mut wet = BrakeFluid { water: 0.037, ..BrakeFluid::fresh(Grade::Dot4) };
    wet.soak_in(Seconds::new(YEAR), 0.33, Pascals::new(3_780.0));
    assert!(wet.water < 0.022);
}

/// A hose laid over a frame's edge, pressed on it with 20 N and shaken 2 mm to and fro thirty times a second, slides 432 m an hour and
/// loses `10⁻¹² · 20 · 432 / 10⁻⁴` = 0.0864 mm of cover: its wire shows after 17.4 h, and then a tenth as fast it frays, holding
/// less by the wire that is gone, until its own working pressure splits it.
#[test]
fn a_hose_that_rubs_wears_to_its_braid_and_then_bursts() {
    let mut hose = Hose::braided(Pascals::new(275e5), SquareMeters::new(1.23e-4));
    let hour = |hose: &mut Hose| hose.chafe(Newtons::new(20.0), Meters::new(432.0));
    let until = |hose: &mut Hose, done: fn(&Hose) -> bool| {
        (1..500).find(|_| {
            hour(hose);
            done(hose)
        })
    };
    assert_eq!(until(&mut hose, Hose::bare), Some(18));
    assert!(close(hose.burst_pressure().value(), 1_100e5, 0.02));
    let more = until(&mut hose, |h| h.burst_pressure().value() < 275e5).unwrap();
    assert!((50..56).contains(&more), "{more} h");
    assert!(hose.check(Pascals::new(275e5)) && hose.frayed() > 0.75);
}

/// WR-05: a 2SN DN12 hose, 275 bar working. (a) Nitrile at 80 °C lives 44,999 h on its Arrhenius clock (B = 9,910 K),
/// so the crimp weeps 0.05 mm² after 80 % of that, 36,000 h, within 0.5 %. (b) 100,000 spikes at its 133 % impulse
/// pressure spend half its rated 200,000, so it bursts at 4 − 1.5 = 2.5 times working, 687.5 bar, within 0.5 %:
/// it holds 680 bar and splits at 690, opening half its bore.
#[test]
fn wr_05_an_aged_hose_weeps_and_a_fatigued_one_bursts_at_its_residual_pressure() {
    let bore = SquareMeters::new(core::f64::consts::PI * 0.006 * 0.006);
    let mut aged = Hose::braided(Pascals::new(275e5), bore);
    let mut hours = 0.0;
    while aged.leak().value() == 0.0 && hours < 100_000.0 {
        aged.heat(Seconds::new(3600.0), celsius(80.0));
        hours += 1.0;
    }
    assert!(close(hours, 0.8 * 44_999.2, 5e-3), "weeps after {hours} h");
    assert!(close(aged.leak().value(), 0.05e-6, 1e-12));
    let mut pumped = Hose::braided(Pascals::new(275e5), bore);
    for _ in 0..100_000 {
        assert!(!pumped.pressure(Pascals::new(1.33 * 275e5)));
    }
    assert!(close(pumped.fatigue(), 0.5, 1e-9));
    assert!(close(pumped.burst_pressure().value(), 687.5e5, 5e-3));
    assert!(!pumped.pressure(Pascals::new(680e5)));
    assert!(pumped.pressure(Pascals::new(690e5)) && pumped.burst());
    assert!(close(pumped.leak().value(), 0.5 * bore.value(), 1e-12));
}

/// WR-06: an oil filter, β₁₀ = 200 (99.5 % capture), 20 g capacity, 0.25 bar clean and 3.0 bar terminal at
/// 60 L/min, a 2.5 bar bypass. Its cake factor k = 11 opens the bypass at (9/11)^(1/3.5) of capacity, 18.886 g,
/// within 1 %; the drop then holds at 2.5 bar, and once half the flow goes round the element the oil leaving carries
/// a hundred times the dirt it did.
#[test]
fn wr_06_a_loading_filter_opens_its_bypass_and_lets_dirt_through() {
    let flow = CubicMetersPerSecond::new(1e-3);
    let viscosity = PascalSeconds::new(0.03);
    let mut filter = Filter::new(
        200.0,
        Kilograms::new(0.02),
        (Pascals::new(0.25e5), Pascals::new(3.0e5)),
        (flow, viscosity),
        Some(Pascals::new(2.5e5)),
    );
    assert!(close(filter.efficiency(), 0.995, 1e-12));
    let dirt = KilogramsPerCubicMeter::new(0.01);
    let clean = filter.pass(flow, viscosity, dirt, Seconds::new(0.0));
    let mut opened = None;
    let mut last = clean;
    for _ in 0..20_000 {
        last = filter.pass(flow, viscosity, dirt, Seconds::new(1.0));
        if opened.is_none() && last.bypassed > 0.0 {
            opened = Some(filter.dirt().value());
        }
        if last.bypassed > 0.5 {
            break;
        }
    }
    let opened = opened.unwrap_or(0.0);
    assert!(close(opened, 0.018_886, 1e-2), "bypass at {opened} kg");
    assert!(close(last.drop.value(), 2.5e5, 1e-12));
    assert!(last.outlet.value() / clean.outlet.value() > 99.0);
}

/// WR-12: engine oil, 105 cSt at 40 °C and 14.5 at 100 °C. Run at 115 °C it oxidises 2^2.5 = 5.66 times as fast as
/// at 90 °C, within 1 %. Walther's line through its two points gives 24.39 cSt at 80 °C, within 3 %. Hard running
/// shears its hot viscosity toward 65 %, 9.43 cSt before oxidation thickens it; soot to 4 % leaves it, to 6 %
/// thickens it by 10 %.
#[test]
fn wr_12_oil_oxidises_by_the_rule_of_ten_and_shears_and_soots_by_walther() {
    let new = Oil::engine(SquareMetersPerSecond::new(105e-6), SquareMetersPerSecond::new(14.5e-6));
    let ratio = new.life_at(celsius(90.0)).value() / new.life_at(celsius(115.0)).value();
    assert!(close(ratio, 5.656_854, 1e-2));
    assert!(close(new.viscosity(celsius(80.0)).value(), 24.393e-6, 3e-2));
    assert!(close(new.viscosity(celsius(100.0)).value(), 14.5e-6, 1e-6));
    let mut hot = new;
    hot.run(Seconds::new(10.0 * 3600.0), celsius(115.0), 0.0);
    assert!(close(hot.oxidation(), 10.0 / 150.0, 1e-2));
    let mut sheared = new;
    sheared.run(Seconds::new(10_000.0 * 3600.0), celsius(25.0), 1.0);
    let thick = 1.0 + 0.5 * sheared.oxidation();
    assert!(close(sheared.shear(), 0.35, 1e-6));
    let hot = sheared.viscosity(celsius(100.0)).value();
    assert!(close(hot, 0.65 * 14.5e-6 * thick, 1e-6), "{hot} {thick}");
    let mut sooty = new;
    sooty.add_soot(0.04);
    assert!(close(sooty.viscosity(celsius(40.0)).value(), 105e-6, 1e-6));
    sooty.add_soot(0.02);
    assert!(close(sooty.viscosity(celsius(40.0)).value(), 1.1 * 105e-6, 1e-6));
}
