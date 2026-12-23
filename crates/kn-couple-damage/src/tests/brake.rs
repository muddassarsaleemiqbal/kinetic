//! WR-02 in the network: a caliper of three-year-old DOT 4 at 175 °C holds a vapour pocket, so the pedal's push
//! fills it at the vapour's pressure, where dry fluid builds its full clamp pressure.

use kn_net_core::{Domain, Network, Settings};
use kn_net_fluid::{Fluid, Orifice, Volume};
use kn_units::{
    CubicMeters, JoulesPerKilogram, JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, PascalSeconds, Pascals,
    Seconds, SquareMeters,
};
use kn_wear::{BrakeFluid, Grade};

use super::{Source, close};
use crate::VapourLock;

const STEP: Seconds = Seconds::new(1.0 / 240.0);

/// DOT 4 in a caliper and its hose: 1,050 kg/m³, 1 GPa with the hose's compliance.
const DOT4: Fluid = Fluid {
    density: KilogramsPerCubicMeter::new(1050.0),
    viscosity: PascalSeconds::new(0.002),
    bulk_modulus: Pascals::new(1.0e9),
    specific_heat: JoulesPerKilogramKelvin::new(2400.0),
    heating_value: JoulesPerKilogram::new(0.0),
};

/// A 30 mL caliper at 175 °C, its compensating port open to the reservoir for 10 s while any vapour forms, then shut;
/// then the pedal pushes 0.2 mL over half a second. Gives the clamp pressure and, for wet fluid, the pocket and its
/// saturation pressure.
fn press(water: f64) -> (f64, f64, f64) {
    let mut net = Network::<f64>::new(Settings::default());
    let caliper = net.node(Domain::Hydraulic);
    let volume = net.add(Volume::new(caliper, CubicMeters::new(30e-6), DOT4));
    let port = net.add(Orifice::new(caliper, kn_net_core::Node::REFERENCE, SquareMeters::new(1e-4), DOT4));
    let pedal = net.add(Source::pushing(caliper));
    let mut fluid = BrakeFluid::fresh(Grade::Dot4);
    fluid.water = water;
    let lock = VapourLock::new(fluid, volume, CubicMeters::new(30e-6));
    let hot = Kelvin::from_celsius(175.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    for _ in 0..2400 {
        lock.sample(&mut net, hot);
        net.step(STEP).ok();
    }
    if let Some(port) = net.get_mut(port) {
        port.set_area(SquareMeters::new(0.0));
    }
    if let Some(pedal) = net.get_mut(pedal) {
        pedal.push = 0.2e-6 / 0.5;
    }
    for _ in 0..120 {
        lock.sample(&mut net, hot);
        net.step(STEP).ok();
    }
    (net.potential(caliper), lock.pocket(hot).value(), lock.saturation(hot).value())
}

/// Dry DOT 4 (230 °C) stays liquid at 175 °C, and 0.2 mL into 30 mL at 1 GPa builds 0.2/30 × 1 GPa = 66.7 bar,
/// within 1 %. At 3.7 % water it boils at 155 °C: the 20 K superheat boils 0.669 g of water into a pocket of
/// 0.820 L at its Clausius–Clapeyron pressure of 0.674 bar gauge, which empties the 30 mL caliper; the pedal's 0.2 mL condenses a share f of that room, so
/// the clamp pressure stands at p_sat + 1 kPa × ln(f / (1 − f)), within 1 % of p_sat: a vapour lock that loses all
/// but about 0.6 bar of the clamp.
#[test]
fn wr_02_wet_brake_fluid_vapour_locks_a_hot_caliper() {
    let (dry, none, _) = press(0.0);
    assert!(none == 0.0);
    assert!(close(dry, 0.2 / 30.0 * 1e9, 1e-2), "dry clamp {dry} Pa");
    let (wet, pocket, saturation) = press(0.037);
    assert!(close(saturation, 67_365.0, 1e-2), "saturation {saturation} Pa");
    assert!(close(pocket, 0.820e-3, 1e-2), "pocket {pocket} m³");
    let share = 0.2e-6 / 30e-6;
    let hand = saturation + 1000.0 * libm::log(share / (1.0 - share));
    assert!((wet - hand).abs() < 0.01 * saturation, "wet clamp {wet} Pa against {hand}");
    assert!(dry - wet > 65e5);
}
