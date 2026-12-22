use kn_aero_surface::Section;
use kn_units::{Meters, Radians};

use super::{Blade, Twist};

#[test]
fn the_stations_integrate_the_span_exactly() {
    let blade = Blade {
        radius: Meters::new(3.85),
        chord: Meters::new(0.18),
        count: 2,
        root: 0.15,
        twist: Twist::Linear(Radians::new(-0.14)),
        section: Section::thin(0.01),
        slope: 1.0,
        induced: 1.0,
    };
    // ∫ r³ dr from 0.15 to 1 by hand: (1 − 0.15⁴)/4; eight Gauss points are exact to degree 15.
    let cubic: f64 = blade.stations().map(|(r, w)| w * r * r * r).sum();
    assert!((cubic - (1.0 - 0.15_f64.powi(4)) / 4.0).abs() < 1e-14, "{cubic}");
    let span: f64 = blade.stations().map(|(_, w)| w).sum();
    assert!((span - 0.85).abs() < 1e-14, "{span}");
}
