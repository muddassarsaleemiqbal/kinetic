//! PER-01's mass checks.

use kn_units::{Kilograms, Meters};

use super::{Build, row};
use crate::skeleton::Segment;

/// The bare fractions sum to one (`≤ 1e-6`; de Leva 1996, Table 4).
#[test]
fn fractions_sum_to_one() {
    let sum: f64 = Segment::ALL.iter().map(|s| row(*s).mass_fraction).sum();
    assert!((sum - 1.0).abs() <= 1e-6, "{sum}");
}

/// The reference operator: 77.5 kg bare and 2.5 kg of gear; the torso 25.025 kg bare as §1.2's table.
#[test]
fn reference_masses() {
    let b = Build::REFERENCE;
    assert!((b.gear().value() - 2.5).abs() < 1e-12);
    assert!((b.bare_mass().value() - 77.5).abs() < 1e-12);
    let torso = b.segment_mass(Segment::Torso).value() - 0.70;
    assert!((torso - 25.025).abs() < 1e-3, "{torso}");
    let total: f64 = Segment::ALL.iter().map(|s| b.segment_mass(*s).value()).sum();
    assert!((total - 80.0).abs() < 1e-9, "{total}");
}

/// The envelope is the 5th to 95th percentile.
#[test]
fn envelope() {
    assert!(Build::new(Meters::new(1.53), Kilograms::new(52.0)).is_ok());
    assert!(Build::new(Meters::new(1.88), Kilograms::new(102.0)).is_ok());
    assert!(Build::new(Meters::new(1.40), Kilograms::new(60.0)).is_err());
    assert!(Build::new(Meters::new(1.70), Kilograms::new(140.0)).is_err());
}
