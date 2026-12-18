//! The moon against Meeus's worked examples 47.a and 48.a (1992 April 12, 0h) and Krisciunas & Schaefer's
//! brightness law.

use kn_units::{Kelvin, Pascals, Radians, Seconds};

use super::{Moon, brightness, ecliptic};
use crate::sun::{EPOCH, Place};

/// Meeus example 47.a: λ = 133.162655°, β = −3.229126°, Δ = 368,409.7 km. The low-precision series holds λ within
/// 0.3°, β within 0.2° and Δ within 0.5 %.
#[test]
fn place_on_meeus_example() {
    let (longitude, latitude, distance) = ecliptic(2_448_724.5);
    assert!((longitude.to_degrees().rem_euclid(360.0) - 133.162_655).abs() < 0.3, "{}", longitude.to_degrees());
    assert!((latitude.to_degrees() + 3.229_126).abs() < 0.2, "{}", latitude.to_degrees());
    assert!((distance / 368_409.7 - 1.0).abs() < 5e-3, "{distance}");
}

/// Meeus example 48.a: on the same day the phase angle is 69.0756° and 0.6786 of the disc is lit.
#[test]
fn phase_on_meeus_example() {
    let place = Place {
        latitude: Radians::new(0.0),
        longitude: Radians::new(0.0),
        pressure: Pascals::new(101_325.0),
        temperature: Kelvin::STANDARD_AMBIENT,
    };
    let moon = Moon::at(Seconds::new((2_448_724.5 - EPOCH) * 86_400.0), &place);
    assert!((moon.phase_angle.value().to_degrees() - 69.075_6).abs() < 0.5, "{:?}", moon.phase_angle);
    assert!((moon.illuminated - 0.678_6).abs() < 0.01, "{}", moon.illuminated);
}

/// Krisciunas & Schaefer: the full moon at its mean distance gives 10^(−0.4 × 3.84) foot-candles, 0.3133 lx above the
/// air; at a phase angle of 90°, V = −10.128 and 0.0285 lx; and a quarter nearer, (4/3)² as much.
#[test]
fn brightness_by_phase() {
    assert!((brightness(0.0, 384_400.0) - 0.313_307).abs() < 1e-5);
    assert!((brightness(90.0, 384_400.0) - 0.028_510).abs() < 1e-5);
    assert!((brightness(0.0, 0.75 * 384_400.0) / 0.313_307 - 16.0 / 9.0).abs() < 1e-4);
}
