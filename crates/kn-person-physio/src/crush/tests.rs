//! The bands against the paper's own figures.

use kn_units::Newtons;

use super::{BORNE, DIAPHRAGM, FLAIL, SPREAD, breathes, flail};

#[test]
fn a_thousand_newtons_on_the_chest_is_borne_and_two_thousand_leaves_the_diaphragm() {
    // Volunteers under 1,000 N lost nothing of their breathing that mattered.
    assert!((breathes(Newtons::new(0.0)) - 1.0).abs() < 1e-12);
    assert!((breathes(Newtons::new(BORNE)) - 1.0).abs() < 1e-12);
    // At 2,000 N they are down to the diaphragm: something, but little.
    let left = breathes(Newtons::new(DIAPHRAGM));
    assert!((0.2..0.5).contains(&left), "at 2,000 N they breathe {left:.2} of a breath");
    // 180 kg was survived with speech, 260 kg was not.
    assert!(breathes(Newtons::new(1_800.0)) > 0.4, "1,800 N leaves {:.2}", breathes(Newtons::new(1_800.0)));
    assert!(breathes(Newtons::new(FLAIL)) == 0.0, "a flail load leaves them a breath");
}

#[test]
fn a_flail_chest_comes_at_the_papers_own_load_and_the_spread_is_kept() {
    assert!(!flail(Newtons::new(FLAIL - SPREAD)), "it flails a chest under 2,300 N");
    assert!(flail(Newtons::new(FLAIL)) && flail(Newtons::new(FLAIL + SPREAD)));
    // The cadaver steering-wheel tests gave minimal fractures up to 3.3 kN, which the flail load stands well under,
    // and nothing is breathed at it or past it.
    assert!(flail(Newtons::new(3_300.0)) && breathes(Newtons::new(3_300.0)) == 0.0);
}

#[test]
fn the_breath_left_falls_as_the_load_grows() {
    let mut last = 1.1;
    for n in (0..3_600).step_by(100) {
        let now = breathes(Newtons::new(f64::from(n)));
        assert!(now <= last + 1e-12, "{n} N leaves {now:.3} against {last:.3} before it");
        assert!((0.0..=1.0).contains(&now));
        last = now;
    }
}
