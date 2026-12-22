//! Ice on blades against hand calculations.

use kn_aero_surface::{Ice, Icing};
use kn_math::DVec3;
use kn_units::{
    Kelvin, KilogramMetersSquared, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMetersPerRadian,
    PascalSeconds, Radians, RadiansPerSecond, Seconds,
};

use super::{STATIONS, bond, stations};
use crate::{Blade, Controls, Hub, Motion, Rotor, State, Twist};

const SPIN: f64 = 44.0;

/// Two blades of `R` 4 m and `c` 0.2 m, 12 % thick, held rigid.
fn rotor() -> Rotor {
    Rotor {
        blade: Blade {
            radius: Meters::new(4.0),
            chord: Meters::new(0.2),
            count: 2,
            root: 0.1,
            twist: Twist::Linear(Radians::new(0.0)),
            section: kn_aero_surface::Section::thin(0.01),
            slope: 1.0,
            induced: 1.0,
        },
        hub: Hub::Rigid,
        inertia: KilogramMetersSquared::new(100.0),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: 0.97,
    }
}

fn motion() -> Motion {
    Motion {
        air: DVec3::ZERO,
        rate: DVec3::ZERO,
        acceleration: DVec3::ZERO,
        spin: RadiansPerSecond::new(SPIN),
        density: KilogramsPerCubicMeter::new(1.3),
        sound: MetersPerSecond::new(325.0),
        height: None,
    }
}

fn cloud(celsius: f64) -> Icing {
    Icing {
        water: KilogramsPerCubicMeter::new(0.5e-3),
        droplet: Meters::new(20e-6),
        temperature: Kelvin::new(273.15 + celsius).unwrap_or(Kelvin::ABSOLUTE_ZERO),
        viscosity: PascalSeconds::new(1.69e-5),
        density: KilogramsPerCubicMeter::new(1.3),
    }
}

/// In air at −5 °C the recovery temperature passes 0 °C at `M = √(5 / (0.175 × 268.15)) = 0.3264`, 106.1 m/s, which a
/// blade turning at 44 rad/s reaches 2.411 m out: inside it the blade ices, outside it stays clean.
#[test]
fn a_fast_tip_stays_clear_of_ice() {
    let (rotor, mut state) = (rotor(), State::new(&rotor()));
    let _ = state.accrete(&rotor, &cloud(-5.0), &motion(), MetersPerSecond::ZERO, Seconds::new(1.0));
    let first = state.ice.first().copied().unwrap_or_default();
    for (ice, (r, _)) in first.iter().zip(stations(&rotor)) {
        assert!((ice.mass > 0.0) == (r < 2.411), "{} kg/m at {r} m", ice.mass);
    }
}

/// At −20 °C the bond holds `14.358 × 20 − 62.652 = 224.508` kPa. The blades of a rotor flown on in the cloud keep no
/// ice whose pull `m' Ω² r / h` passes its bond's strength, the weaker bond of the second blade lets go first, and the
/// first piece off the first blade weighs what its bond could hold, `τ h w / (Ω² r)`, to one second's growth.
#[test]
fn ice_is_thrown_off_when_its_bond_gives() {
    let cold = Kelvin::new(253.15).unwrap_or(Kelvin::ABSOLUTE_ZERO);
    assert!((bond(cold).value() - 224_508.0).abs() < 1.0, "{}", bond(cold));
    let (rotor, mut state, icing) = (rotor(), State::new(&rotor()), cloud(-20.0));
    let mut thrown = Vec::new();
    for _ in 0..3_000 {
        thrown.extend(state.accrete(&rotor, &icing, &motion(), MetersPerSecond::ZERO, Seconds::new(1.0)));
    }
    let strength = |r: f64| bond(icing.recovery(SPIN * r / 325.0)).value();
    for ice in &state.ice {
        for (ice, (r, _)) in ice.iter().zip(stations(&rotor)) {
            assert!(ice.mass / 0.024 * SPIN * SPIN * r <= strength(r), "{} kg/m stays at {r} m", ice.mass);
        }
    }
    assert_eq!(thrown.first().map(|s| s.blade), Some(1), "{thrown:?}");
    let first = thrown.iter().find(|s| s.blade == 0).copied();
    let held = first.and_then(|s| {
        let (r, w) = stations(&rotor)
            .min_by(|a, b| (a.0 - s.radius.value()).abs().total_cmp(&(b.0 - s.radius.value()).abs()))?;
        Some(s.mass.value() / (strength(r) * 0.024 * w / (SPIN * SPIN * r)))
    });
    assert!(held.is_some_and(|x| (1.0..1.02).contains(&x)), "{first:?} is {held:?} of what holds");
}

/// Even ice pulls the hub nowhere. With 0.5 kg/m along the first blade alone, `∫ m' r dr` over 0.4 m to 3.88 m is
/// 3.7236 kg·m, a pull of `3.7236 × 44² = 7208.9` N toward that blade, which the shaft turns: over a step of 1/1000 s
/// from azimuth 0 its mean lies 0.022 rad on, `sin(0.022)/0.022` of it long.
#[test]
fn uneven_ice_pulls_the_hub_round() {
    let (rotor, mut state) = (rotor(), State::new(&rotor()));
    let laid = [Ice { thickness: Meters::new(0.0), mass: 0.5 }; STATIONS];
    state.ice = vec![laid; 2];
    assert!(state.unbalance(&rotor, SPIN, 0.3, 0.001).length() < 1e-9);
    let still = Motion { density: KilogramsPerCubicMeter::new(0.0), ..motion() };
    state.ice = vec![laid, [Ice::default(); STATIONS]];
    let pull = state.step(&rotor, &still, &Controls::default(), Seconds::new(0.001)).force;
    let (size, angle) = (pull.length(), kn_math::det::atan2(pull.y, pull.x));
    assert!((size / 7_208.9 - 1.0).abs() < 2e-4, "{size} N");
    assert!((angle - 0.022).abs() < 1e-9 && pull.z.abs() < 1e-9, "{angle} rad");
}
