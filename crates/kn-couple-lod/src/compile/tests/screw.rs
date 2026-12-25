//! The statistical tier's screws and hulls against the near models they are compiled from.

use kn_aero_rotor::{Axial, Blade, Twist};
use kn_aero_surface::Section;
use kn_hydro::resist::{form_factor, transom, viscous, wave_making};
use kn_hydro::{BSeries, Hull, Water};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, Radians,
    RadiansPerSecond, SquareMeters,
};

use crate::{hull_drag, marine_screw, propeller};

/// A four-bladed B-series screw, `P/D` 0.8 and `A_E/A_0` 0.55: over the advance ratios a ship runs it at (0.2 to 0.7)
/// its far twin's thrust and torque are its own polynomials' within 0.2 %, and so is its efficiency.
#[test]
fn a_far_ships_screw_is_its_near_ones() {
    let near = BSeries { diameter: Meters::new(6.0), pitch_ratio: 0.8, area_ratio: 0.55, blades: 4 };
    let far = marine_screw(&near).unwrap();
    let mut worst = 0.0_f64;
    for k in 4..=14 {
        let j = 0.05 * f64::from(k);
        let (thrust, torque) = far.coefficients(j);
        let (t, q) = (thrust / near.thrust_coefficient(j), torque / near.torque_coefficient(j));
        worst = worst.max((t - 1.0).abs()).max((q - 1.0).abs()).max((t / q - 1.0).abs());
    }
    println!("worst {:.3} %", 100.0 * worst);
    assert!(worst < 0.002, "off by {worst}");
}

/// A light aircraft's two-bladed propeller of 1.9 m, 22° at three quarters of its radius and twisted −20°, at
/// 2,500 rpm: over the advance ratios it climbs and cruises at (0.4 to 0.8) its far twin's thrust and torque are its
/// blade elements' within 0.2 %, and at 2,400 rpm, where its tips meet the air at a lower Mach number, within 4 %
/// (`docs/decisions.md` §1520: the far twin holds `K_T` and `K_Q` against the advance ratio alone, so none of the
/// tip's compressibility, which is Prandtl–Glauert's lift slope and, since §1476, a little wave drag, follows a
/// change of shaft speed).
#[test]
fn a_far_aircrafts_propeller_is_its_near_ones() {
    let blade = Blade {
        radius: Meters::new(0.95),
        chord: Meters::new(0.13),
        count: 2,
        root: 0.2,
        twist: Twist::Linear(Radians::new(-20.0_f64.to_radians())),
        section: Section::thin(0.008),
        slope: 1.0,
        induced: 1.0,
    };
    let flight = |rpm: f64, climb: f64| Axial {
        density: KilogramsPerCubicMeter::new(1.0),
        sound: MetersPerSecond::new(334.0),
        speed: RadiansPerSecond::new(rpm * core::f64::consts::PI / 30.0),
        climb: MetersPerSecond::new(climb),
        collective: Radians::new(22.0_f64.to_radians()),
    };
    let far = propeller(&blade, &flight(2_500.0, 0.0)).unwrap();
    for (rpm, within) in [(2_500.0, 0.002), (2_400.0, 0.04)] {
        let n = rpm / 60.0;
        for k in 0..=4 {
            let j = 0.4 + 0.1 * f64::from(k);
            let near = blade.axial(&flight(rpm, j * n * 1.9));
            let (thrust, torque) = far.coefficients(j);
            let (t, q) = (n * n * 1.9_f64.powi(4) * thrust, n * n * 1.9_f64.powi(5) * torque);
            let (t, q) = (t / near.thrust.value() - 1.0, q / near.torque.value() - 1.0);
            println!("{rpm} rpm, J {j:.1}: thrust {:+.2} %, torque {:+.2} %", 100.0 * t, 100.0 * q);
            assert!(t.abs() < within && q.abs() < within, "off by {t}, {q} at J {j}, {rpm} rpm");
        }
    }
}

/// A 150 m, 20,000 t ship's resistance kept at every quarter of a metre a second to 9 m/s: read between them at any speed it is
/// its hull's own friction and waves within 0.5 %.
#[test]
fn a_far_hulls_resistance_is_its_near_ones() {
    let hull = Hull {
        length: Meters::new(150.0),
        beam: Meters::new(24.0),
        draft: Meters::new(8.0),
        volume: CubicMeters::new(150.0 * 24.0 * 8.0 * 0.68),
        wetted: SquareMeters::new(4_900.0),
        prismatic: 0.69,
        midship: 0.985,
        waterplane: 0.80,
        centre: 0.5,
        transom: SquareMeters::new(0.0),
    };
    let sea = Water {
        density: KilogramsPerCubicMeter::new(1_025.0),
        viscosity: PascalSeconds::new(1.22e-3),
        gravity: MetersPerSecondSquared::new(9.81),
    };
    let far = hull_drag(&hull, &sea, (MetersPerSecond::new(9.0), 36), 4e-4).unwrap();
    for v in [2.2, 3.75, 5.3, 6.75, 7.2, 8.25, 8.9].map(MetersPerSecond::new) {
        let near = viscous(&hull, &sea, v, form_factor(&hull), 4e-4).value()
            + wave_making(&hull, &sea, v).value()
            + transom(&hull, &sea, v).value();
        let off = far.at(v).value() / near - 1.0;
        println!("{} m/s: {:.0} kN, off by {:+.3} %", v.value(), near / 1e3, 100.0 * off);
        assert!(off.abs() < 0.005, "off by {off} at {} m/s", v.value());
    }
}
