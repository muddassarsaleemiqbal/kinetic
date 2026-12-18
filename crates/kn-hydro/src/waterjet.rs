//! A waterjet's thrust (`docs/design/air-water-hydro.md` §5.3): the momentum it gives the water it takes in,
//! `T = ṁ (v_j − V_in)`, `ṁ = ρ Q`, `v_j = Q / A_n`, with `A_n` the nozzle's area and `V_in` the speed the water
//! enters at (the boat's speed through it, less any wake) (Carlton, *Marine Propellers and Propulsion*, 4th ed., 2018).
//! Intake and nozzle losses fall on the pump's head, not here.

use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons};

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

#[cfg(test)]
mod tests {
    use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond};

    use super::{jet_speed, jet_thrust};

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
