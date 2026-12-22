//! A waterjet's thrust (`docs/design/air-water-hydro.md` §5.3): the momentum it gives the water it takes in,
//! `T = ṁ (v_j − V_in)`, `ṁ = ρ Q`, `v_j = Q / A_n`, with `A_n` the nozzle's area and `V_in` the speed the water
//! enters at (the boat's speed through it, less any wake) (Carlton, *Marine Propellers and Propulsion*, 4th ed., 2018).
//! Intake and nozzle losses fall on the pump's head, not here. A reversing bucket turns the jet by an angle `θ` behind
//! the nozzle and keeps its speed, so the water leaves with `v_j cos θ` along the hull: `T = ṁ (v_j cos θ − V_in)`,
//! no push past 90° but a pull, with the pump turning the same way throughout. A real bucket's jet loses a little
//! speed on it, which is left out. [`pump`] gives the flow.

pub mod pump;

use kn_math::det;
use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Radians};

/// The jet's speed leaving a nozzle of `diameter` at volume flow `flow`.
#[must_use]
pub fn jet_speed(diameter: Meters, flow: CubicMetersPerSecond) -> MetersPerSecond {
    let area = core::f64::consts::FRAC_PI_4 * diameter.value() * diameter.value();
    MetersPerSecond::new(if area > 0.0 { flow.value() / area } else { 0.0 })
}

/// The thrust of a jet through a nozzle of `diameter` at `flow` in water of `density`, taken in at `inflow`.
#[must_use]
pub fn jet_thrust(
    density: KilogramsPerCubicMeter,
    diameter: Meters,
    flow: CubicMetersPerSecond,
    inflow: MetersPerSecond,
) -> Newtons {
    let mass_flow = density.value() * flow.value();
    Newtons::new(mass_flow * (jet_speed(diameter, flow).value() - inflow.value()))
}

/// [`jet_thrust`] with a reversing bucket turning the jet by `bucket` from straight aft.
#[must_use]
pub fn bucket_thrust(
    density: KilogramsPerCubicMeter,
    diameter: Meters,
    flow: CubicMetersPerSecond,
    inflow: MetersPerSecond,
    bucket: Radians,
) -> Newtons {
    let along = jet_speed(diameter, flow).value() * det::cos(bucket.value());
    Newtons::new(density.value() * flow.value() * (along - inflow.value()))
}

#[cfg(test)]
mod tests {
    use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians};

    use super::{bucket_thrust, jet_speed, jet_thrust};

    #[test]
    fn a_reversing_bucket_pulls_with_the_jet_it_turns_back() {
        // The test above's jet turned 120°: 1025 · 1.22718 · (−12.5 − 12) = −30817.7 N; straight aft, the jet's own.
        let flow = CubicMetersPerSecond::new(25.0 * core::f64::consts::FRAC_PI_4 * 0.0625);
        let (nozzle, sea, way) = (Meters::new(0.25), KilogramsPerCubicMeter::new(1025.0), MetersPerSecond::new(12.0));
        let pull = bucket_thrust(sea, nozzle, flow, way, Radians::from_degrees(120.0)).value();
        assert!((pull + 30_817.674).abs() < 1.0, "{pull}");
        let open = bucket_thrust(sea, nozzle, flow, way, Radians::new(0.0)).value();
        assert!((open - jet_thrust(sea, nozzle, flow, way).value()).abs() < 1e-9);
    }

    #[test]
    fn hydw_07_a_waterjet_pushes_with_its_mass_flow_times_the_speed_it_adds() {
        // 0.25 m nozzle, 25 m/s jet (Q = 1.22718 m³/s) at 12 m/s: 1025 · 1.22718 · 13 = 16352.2 N.
        let flow = CubicMetersPerSecond::new(25.0 * core::f64::consts::FRAC_PI_4 * 0.0625);
        let (nozzle, sea) = (Meters::new(0.25), KilogramsPerCubicMeter::new(1025.0));
        assert!((jet_speed(nozzle, flow).value() - 25.0).abs() < 1e-12);
        let thrust = jet_thrust(sea, nozzle, flow, MetersPerSecond::new(12.0)).value();
        assert!((thrust - 16_352.235_198_860_937).abs() < 1e-6, "{thrust}");
    }
}
