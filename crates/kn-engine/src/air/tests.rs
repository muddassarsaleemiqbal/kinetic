use core::f64::consts::PI;

use super::*;

fn petrol_turbo() -> AirPath {
    let d = 0.045;
    AirPath {
        filter: 2500.0 / 0.1f64.powf(1.75),
        blower: None,
        turbo: Some(Turbo {
            compressor: Compressor::typical(d),
            turbine: Turbine {
                diameter: 0.040,
                area: 6e-4,
                variable: false,
                wastegate: 3e-4,
                eta_max: 0.72,
                bsr_best: 0.7,
            },
            // Held at speed for the surge test: a heavy rotor.
            rotor: Rotor { inertia: 10.0, loss: 0.0 },
        }),
        intercooler: 0.7,
        intercooler_loss: 0.0,
        throttle: 15e-4,
        idle: 2e-6,
        egr: 0.0,
        egr_cooler: 0.0,
        boost_volume: 4e-3,
        intake_volume: 3e-3,
        exhaust_volume: 1.5e-3,
        tailpipe: 0.0,
    }
}

#[test]
fn the_map_is_smooth_and_its_slope_is_analytic() {
    let c = Compressor::typical(0.05);
    let omega = 150_000.0 * PI / 30.0;
    let tip = 0.5 * omega * 0.05;
    let scale = 1.2 * 0.25 * PI * 0.05 * 0.05 * tip;
    let mut last = 0.0;
    for k in 0..60 {
        let flow = scale * (-0.05 + 0.006 * f64::from(k));
        let p = c.point(flow, omega, 1.0e5, 290.4);
        let h = 1e-6;
        let fd =
            (c.point(flow + h, omega, 1.0e5, 290.4).ratio - c.point(flow - h, omega, 1.0e5, 290.4).ratio) / (2.0 * h);
        assert!((fd - p.slope).abs() < 1e-4 * (1.0 + fd.abs()), "Φ {}: {fd} vs {}", p.phi, p.slope);
        if k > 0 {
            assert!((p.ratio - last).abs() < 0.2, "jump at Φ {}", p.phi);
        }
        last = p.ratio;
    }
    // The surge line is the speed line's peak.
    let at = |phi: f64| c.point(phi * scale, omega, 1.0e5, 290.4).ratio;
    assert!(at(0.09) > at(0.085) && at(0.09) > at(0.095));
}

/// A 2.0 L four at 600 rad/s, its throttle wide open, its exhaust's flow still to be told.
fn two_litres(pa: f64, ta: f64) -> AirInputs {
    AirInputs {
        p_ambient: pa,
        t_ambient: ta,
        omega: 600.0,
        breathing: 0.9 * 2.0e-3 / (4.0 * PI * 287.0),
        exhaust_flow: 0.0,
        t_exhaust: 900.0,
        p_after: pa,
        throttle: 1.0,
        leak: 0.0,
        vanes: 1.0,
        wastegate: 0.0,
        egr: 0.0,
        gap: 0.0,
        spent: 1.0,
        erosion: 0.0,
        t_coolant: 360.0,
        filter: 1.0,
        t_sink: ta,
        bearing: 1.0,
    }
}

#[test]
fn a_shut_throttle_on_a_spooled_compressor_surges() {
    // A petrol turbo at 150,000 rpm with no blow-off valve: the throttle snaps shut (Greitzer 1976's deep surge).
    let path = petrol_turbo();
    let (pa, ta) = (1.0e5, 290.0);
    let mut s = AirState::ambient(pa, ta);
    s.omega_tc = 150_000.0 * PI / 30.0;
    let mut i = two_litres(pa, ta);
    let dt = 1.0 / 240.0;
    for _ in 0..480 {
        i.exhaust_flow = s.flow_cylinders;
        path.step(&mut s, &i, dt);
    }
    let open = (s.flow, s.p_boost, s.phi);
    println!("open: ṁ {:.3} kg/s, boost {:.2} bar, Φ {:.3}", open.0, open.1 / 1e5, open.2);
    assert!(open.2 > 0.09, "open throttle runs right of the surge line");
    i.throttle = 0.0;
    let mut flows = Vec::new();
    for _ in 0..480 {
        i.exhaust_flow = s.flow_cylinders;
        path.step(&mut s, &i, dt);
        flows.push(s.flow);
        assert!(s.flow.is_finite() && s.p_boost.is_finite());
    }
    // A limit cycle: flow reverses, and the cycle (the design's 5–15 Hz) is resolved at 240 Hz.
    let tail = &flows[240..];
    let reversed = tail.iter().any(|&f| f < 0.0);
    let mean = tail.iter().sum::<f64>() / 240.0;
    let crossings = tail.windows(2).filter(|w| (w[0] - mean) * (w[1] - mean) < 0.0).count();
    let hz = 0.5 * f64::from(u32::try_from(crossings).unwrap()) / 1.0;
    let (lo, hi) = tail.iter().fold((f64::MAX, f64::MIN), |(a, b), &f| (a.min(f), b.max(f)));
    println!("shut: flow {lo:.3}..{hi:.3} kg/s, {hz:.1} Hz");
    assert!(reversed, "no reversed flow");
    assert!((5.0..=15.0).contains(&hz), "{hz} Hz");
}

/// A throttle thrown open lets its manifold up to what stands before it and no further, at the steps a machine is run at, with a
/// turbocharger that has not woken yet or with none.
#[test]
fn a_throttle_thrown_open_fills_its_manifold_and_no_more() {
    for turbo in [true, false] {
        let mut path = AirPath { throttle: 2.2e-3, boost_volume: 2e-3, intake_volume: 2e-3, ..petrol_turbo() };
        if !turbo {
            path.turbo = None;
        }
        let mut s = AirState::ambient(101_325.0, 293.15);
        let shut = AirInputs { throttle: 0.0, omega: 200.0, wastegate: 1.0, ..two_litres(101_325.0, 293.15) };
        for _ in 0..480 {
            path.step(&mut s, &shut, 1.0 / 240.0);
        }
        let vacuum = s.p_intake;
        println!("{vacuum} of {}", s.p_boost);
        let mut last = vacuum;
        for _ in 0..24 {
            path.step(&mut s, &AirInputs { throttle: 1.0, ..shut }, 1.0 / 240.0);
            assert!(
                s.p_intake > last - 300.0 && s.p_intake < s.p_boost + 300.0,
                "{last} to {} of {}",
                s.p_intake,
                s.p_boost
            );
            last = s.p_intake;
        }
        assert!(vacuum < 0.5e5 && last > 0.95e5, "{vacuum} to {last}");
    }
}
