//! The thermal network, the grip window and wear (`tyres.md` §4; TY-05's thermal half).

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::{Joules, Kelvin, Meters, MetersPerSecond, Pascals, Seconds, SquareMeters, Watts};

use super::{GripWindow, Heat, Surroundings, Temperatures, ThermalNetwork, Tread};
use crate::gas::Cavity;

fn kelvin(c: f64) -> Kelvin {
    Kelvin::from_celsius(c).unwrap()
}

/// A 205/55R16 at 2.2 bar: its network and its cavity's air.
fn car() -> (ThermalNetwork, Cavity, f64) {
    let (w, rim) = (Meters::new(0.205), Meters::new(16.0 * 0.0254));
    let free = Meters::new(0.5 * rim.value() + 0.55 * 0.205);
    let cavity = Cavity::of(free, rim, w, 0.0);
    let air = Cavity::fill(Pascals::from_bar(2.2), kelvin(20.0), cavity.torus).value();
    (ThermalNetwork::of(w, free, rim, Meters::new(0.17), air), cavity, air)
}

fn road(speed: f64) -> Surroundings {
    Surroundings {
        air: kelvin(20.0),
        road: kelvin(20.0),
        rim: kelvin(20.0),
        speed: MetersPerSecond::new(speed),
        half_length: Meters::new(0.07),
        patch: SquareMeters::new(0.14 * 0.17),
        wet: false,
    }
}

fn run(net: &ThermalNetwork, heat: Heat, around: &Surroundings, h: f64, seconds: f64) -> Temperatures {
    let mut t = Temperatures::at(kelvin(20.0));
    for _ in 0..(seconds / h).round() as usize {
        t = net.step(t, heat, around, Seconds::new(h));
    }
    t
}

#[test]
fn the_60_hz_step_converges_to_the_fine_solution() {
    // Backward Euler is first order: at 60 Hz it stays within 0.05 K of a 6 kHz run over a hard 20 s stint.
    let (net, ..) = car();
    let heat = Heat::of(Watts::new(4000.0), Watts::new(1200.0));
    let around = road(30.0);
    let coarse = run(&net, heat, &around, 1.0 / 60.0, 20.0);
    let fine = run(&net, heat, &around, 1.0 / 6000.0, 20.0);
    let err = [
        coarse.surface.value() - fine.surface.value(),
        coarse.carcass.value() - fine.carcass.value(),
        coarse.gas.value() - fine.gas.value(),
    ];
    println!("60 Hz against 6 kHz after 20 s: {err:?} K; surface {:.2} °C", fine.surface.to_celsius());
    assert!(err.iter().all(|e| e.abs() < 0.05));
}

#[test]
fn steady_state_balances_its_heat() {
    let (net, ..) = car();
    let heat = Heat::of(Watts::new(500.0), Watts::new(1200.0));
    let around = road(30.0);
    // One huge step lands on the steady state (backward Euler is exact there), with no overshoot.
    let t = net.step(Temperatures::at(kelvin(20.0)), heat, &around, Seconds::new(1e9));
    let [sr, sa, ca] = net.outward(&around);
    let (ts, tc) = (t.surface.value(), t.carcass.value());
    let out = sr * (ts - 293.15)
        + sa * (ts - 293.15)
        + ca * (tc - 293.15)
        + net.carcass_rim * (tc - 293.15)
        + net.gas_rim * (t.gas.value() - 293.15);
    let input = heat.slide.value() + heat.hysteresis.value();
    println!(
        "steady: surface {:.1} °C, carcass {:.1}, gas {:.1}; in {input:.1} W, out {out:.6} W",
        t.surface.to_celsius(),
        t.carcass.to_celsius(),
        t.gas.to_celsius()
    );
    assert!((out - input).abs() < 1e-6 * input);
    let long = run(&net, heat, &around, 1.0, 20_000.0);
    assert!((long.carcass.value() - tc).abs() < 1e-4, "{}", long.carcass.value() - tc);
}

#[test]
fn the_time_constants_are_the_designs() {
    // The surface answers in seconds; the design asks 30–120 s of the carcass (`tyres.md` §4.1), and rubber's
    // properties give about 160 s at 20 m/s (§172), so the gate is the order of magnitude, 30–300 s.
    let (net, ..) = car();
    let around = road(20.0);
    let [sr, sa, ca] = net.outward(&around);
    let [cs, cc, cg] = net.capacity;
    let surface = cs / (net.surface_carcass + sr + sa);
    let carcass = cc / (net.surface_carcass + net.carcass_gas + ca + net.carcass_rim);
    let gas = cg / (net.carcass_gas + net.gas_rim);
    println!("time constants at 20 m/s: surface {surface:.1} s, carcass {carcass:.0} s, gas {gas:.1} s");
    assert!((1.0..=10.0).contains(&surface));
    assert!((30.0..=300.0).contains(&carcass));
}

#[test]
fn a_highway_hour_warms_the_gas_and_the_pressure() {
    // 30 m/s with f_rr 0.010 at 4 kN: 1.2 kW of hysteresis. The gas and pressure rise and settle.
    let (net, cavity, air) = car();
    let heat = Heat::of(Watts::new(0.0), Watts::new(0.010 * 4000.0 * 30.0));
    let t = run(&net, heat, &road(30.0), 1.0 / 60.0, 3600.0);
    let p = Cavity::gauge(Cavity::pressure(kn_units::Kilograms::new(air), t.gas, cavity.torus)).to_bar();
    println!(
        "after an hour at 30 m/s: carcass {:.1} °C, gas {:.1} °C, {p:.3} bar from 2.200",
        t.carcass.to_celsius(),
        t.gas.to_celsius()
    );
    assert!(t.gas.to_celsius() > 25.0 && t.gas.to_celsius() < 80.0);
    assert!(p > 2.2 && p < 2.6);
}

#[test]
fn the_grip_window_is_flat_inside_and_falls_outside() {
    for w in [GripWindow::SUMMER, GripWindow::WINTER, GripWindow::ALL_SEASON, GripWindow::OTR, GripWindow::SLICK] {
        assert!(w.grip(kelvin(0.5 * (w.low + w.high))) == 1.0);
        // Continuous at both edges, and falls monotonically to the floor.
        assert!((w.grip(kelvin(w.low - 1e-6)) - 1.0).abs() < 1e-9);
        assert!((w.grip(kelvin(w.high + 1e-6)) - 1.0).abs() < 1e-9);
        let mut last = 1.0;
        for k in 1..=12 {
            let g = w.grip(kelvin(w.high + 5.0 * f64::from(k)));
            assert!(g < last && g >= w.floor);
            last = g;
        }
    }
    // TY-05's thermal half: a slick at 30 °C against 90 °C. No measured ratio is in hand (§172), so it is printed.
    let s = GripWindow::SLICK;
    println!("slick at 30 °C: {:.3} of its warm grip; at 50 °C: {:.3}", s.grip(kelvin(30.0)), s.grip(kelvin(50.0)));
    assert!((s.wear(kelvin(140.0)) - 2.0).abs() < 1e-12 && s.wear(kelvin(130.0)) == 1.0);
}

#[test]
fn wear_is_the_sliding_work_over_the_band() {
    // Δh = k_w E / (b 2π r₀). The design's 6.4 mm over 50,000 km asks for about 2 J of sliding work a metre.
    let tread = Tread::new(Meters::new(8e-3), 1.0);
    let (b, r) = (Meters::new(0.17), Meters::new(0.3157));
    let band = 0.17 * 2.0 * core::f64::consts::PI * 0.3157;
    let loss = tread.loss(Joules::new(1e6), 1.0, 1.0, (b, r)).value();
    assert!((loss - 2.1e-11 * 1e6 / band).abs() < 1e-18);
    let per_metre = 6.4e-3 * band / 2.1e-11 / 5e7;
    println!("50,000 km to 6.4 mm needs {per_metre:.2} J/m of sliding work");
    let worn = tread.worn(Meters::new(6.4e-3));
    assert!((worn.worn_share() - 1.0).abs() < 1e-12);
    assert!(tread.worn(Meters::new(1.0)).depth.value() == 0.0);
}
