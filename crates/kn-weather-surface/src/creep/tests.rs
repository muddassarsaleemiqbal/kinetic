use super::*;

/// Panfilov's own result, as Kerr gives it: the load that a sheet still holds after six hours is 0.4 of what it holds at once, because it has
/// bent 2.5 times over by then. At the two hours the guides allow it has bent twice over, and a day under load leaves it a quarter of the
/// a day under load leaves it a twelfth of the stiffness of a fast bend, 0.6 GPa of ice's 7: under the gigapascal, where work on ice under
/// load for hours puts it.
#[test]
fn a_load_for_six_hours_must_be_under_two_fifths() {
    assert!((1.0 / grown(6.0) - 0.4).abs() < 1e-9, "{}", grown(6.0));
    assert!((grown(2.0) - 2.04).abs() < 0.01, "{}", grown(2.0));
    assert!((grown(0.0) - 1.0).abs() < 1e-12);
    for hours in [0.25, 1.0, 2.0, 6.0, 24.0] {
        println!("{hours} h: bent {:.2} times over, {:.2} GPa left of 7", grown(hours), 7.0 * softened(hours));
    }
    assert!((0.4..0.9).contains(&(7.0 * softened(24.0))), "{}", softened(24.0));
}

/// A sheet 0.3 m thick stands 24.8 mm out of the water, which is how far it may sag before the water is level with its top.
#[test]
fn a_sheet_may_sag_by_its_freeboard() {
    let out = freeboard(Meters::new(0.3)).value();
    assert!((out - 0.3 * 0.083).abs() < 1e-4, "{out}");
    assert!(freeboard(Meters::new(0.0)).value().abs() < 1e-12);
}

/// A load that drives on starts its sheet's hours again; one that only shuffles does not.
#[test]
fn driving_on_starts_it_again() {
    let mut stood = Standing::new();
    let (step, shift) = (Seconds::new(600.0), MetersPerSecond::new(0.0));
    for _ in 0..12 {
        stood.step(shift, step);
    }
    assert!((stood.hours() - 2.0).abs() < 1e-9 && !stood.overstayed());
    stood.step(MetersPerSecond::new(0.01), step);
    assert!(stood.hours() > 2.0 && stood.overstayed());
    stood.step(MetersPerSecond::new(0.4), step);
    assert!(stood.hours().abs() < 1e-12 && !stood.overstayed());
}

/// 0.3 m of ice bears Gold's own driving load, 3.5 kg/cm² of its thickness squared, which is 3.15 t: 9.3 mm of sag by hand against the
/// 24.9 mm it stands out of the water. Creeping, it keeps its freeboard through the two hours the guides allow, sagging 19 mm, and the
/// water comes up over it after some eight. Four times that load floods it at once, and the pool that lies there weighs 0.7 t, a dish 6 m
/// across and 12 mm deep by hand, which the ice then bears as well.
#[test]
fn golds_driving_load_keeps_its_freeboard_for_the_two_hours_allowed() {
    use crate::bearing::{Load, Sheet};

    let thick = Meters::new(0.3);
    let gold: f64 = 3.5 * 9.806_65 * 1e4 * 0.09;
    let load = |force: f64| Load { at: [0.0, 0.0], force: kn_units::Newtons::new(force), foot: Meters::new(0.3) };
    let sheet = |hours: f64| Sheet { thick, deep: Meters::new(5.0), soft: softened(hours) };
    let out = freeboard(thick).value();
    let sag = |hours: f64, force: f64| sheet(hours).sag([0.0, 0.0], &[load(force)]).value();
    assert!((gold / 9_806.65 - 3.15).abs() < 0.01 && (out - 0.0249).abs() < 1e-4, "{out}");
    assert!((sag(0.0, gold) - 0.0093).abs() < 2e-4, "{}", sag(0.0, gold));
    assert!((sag(2.0, gold) - 0.019).abs() < 5e-4 && !sheet(2.0).floods([0.0, 0.0], &[load(gold)]));
    let floods = (1..).map(f64::from).find(|&hours| sheet(hours).floods([0.0, 0.0], &[load(gold)])).unwrap_or_default();
    println!(
        "{:.1} mm of sag at once, {:.1} at 2 h, flooded at {floods} h",
        1e3 * sag(0.0, gold),
        1e3 * sag(2.0, gold)
    );
    assert!((7.0..=10.0).contains(&floods), "{floods}");
    let four = 4.0 * gold;
    assert!(sheet(0.0).floods([0.0, 0.0], &[load(four)]) && (sag(0.0, four) - 0.0372).abs() < 1e-3);
    let pool = sheet(0.0).pool(0, &[load(four)]).value();
    println!("{:.2} t of water on it under {:.1} t", pool / 9_806.65, four / 9_806.65);
    assert!((0.5..1.0).contains(&(pool / 9_806.65)), "{pool}");
}
