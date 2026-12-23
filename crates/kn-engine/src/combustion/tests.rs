use core::f64::consts::PI;

use kn_math::det;
use kn_units::Meters;

use super::*;
use crate::gas;
use crate::spec::{Cycle, Geometry};

fn four() -> Geometry {
    Geometry::new(Meters::new(0.108), Meters::new(0.123), Meters::new(0.200), 17.0, 4, Cycle::FourStroke).unwrap()
}

fn env(g: &Geometry, rpm: f64, woschni: bool, leak: f64) -> Surroundings {
    let omega = rpm * PI / 30.0;
    Surroundings {
        omega,
        piston_speed: g.stroke * omega / PI,
        wall: 450.0,
        crankcase: 1.0e5,
        leak,
        woschni: if woschni { 3.26 * det::pow(g.bore, -0.2) } else { 0.0 },
        swept: g.swept(),
        vent: None,
    }
}

/// Runs one closed cycle and returns it with its pressure trace.
fn run(g: &Geometry, burn: Burn, fuel: f64, env: &Surroundings, p_ivc: f64, t_ivc: f64) -> (Closed, Vec<f64>) {
    let table = Table::new(g, Timing::four_stroke());
    let m = p_ivc * table.volume[0] / (gas::R * t_ivc);
    let (mut p, mut w) = (vec![0.0; POINTS], vec![0.0; POINTS]);
    let mut c = Closed::trap(&table, m, t_ivc, &mut p, &mut w);
    // Two stages, split ten points before TDC.
    c.advance(&table, TDC - 10, Burn::None, 0.0, env, &mut p, &mut w);
    c.advance(&table, EVO, burn, fuel * 42.6e6 * 0.985, env, &mut p, &mut w);
    (c, p)
}

#[test]
fn an_adiabatic_motored_compression_is_isentropic_with_the_gas_law() {
    let g = four();
    let e = env(&g, 2000.0, false, 0.0);
    let table = Table::new(&g, Timing::four_stroke());
    let (c, p) = run(&g, Burn::None, 0.0, &e, 1.0e5, 300.0);
    // The isentrope of c_v = a + kT: a ln(T/T₀) + k (T − T₀) = R ln(V₀/V), solved by Newton.
    let isentrope = |v: f64| {
        let (a, k) = (gas::cv(0.0), 0.20);
        let rhs = gas::R * (table.volume[0] / v).ln();
        let mut t: f64 = 800.0;
        for _ in 0..30 {
            let f = a * (t / 300.0_f64).ln() + k * (t - 300.0) - rhs;
            t -= f / (a / t + k);
        }
        t
    };
    // 28 compression points read TDC within 1 K, and the expansion comes back down the same isentrope.
    let t_tdc = p[TDC] * table.volume[TDC] / (c.m_ivc * gas::R);
    assert!((t_tdc - isentrope(table.volume[TDC])).abs() < 1.0, "TDC {t_tdc} K");
    assert!((c.temperature - isentrope(table.volume[EVO])).abs() < 1.0, "EVO {} K", c.temperature);
}

#[test]
fn a_fired_cycles_books_close_to_round_off() {
    let g = four();
    let e = env(&g, 2200.0, true, 8.0e-6 * g.bore);
    let burn = Burn::Diesel { soi: -8f64.to_radians(), duration: 50f64.to_radians(), aid: 0.0, cooling: 15.0 };
    let (c, p) = run(&g, burn, 0.15e-3, &e, 2.6e5, 330.0);
    let start = c.m_ivc * gas::energy(c.t_ivc);
    let out = c.energy() + c.work + c.wall + c.blowby;
    let err = (start + c.released - out).abs() / c.released;
    assert!(err < 1e-12, "books off by {err}");
    let ignition = c.ignition.expect("fires").to_degrees();
    let imep = c.work / g.swept();
    println!(
        "ignition {ignition:.2}°, p_max {:.1} bar, IMEP_g {:.2} bar, wall {:.1} %, blow-by {:.2} %, released {:.1} %",
        c.p_max / 1e5,
        imep / 1e5,
        100.0 * c.wall / c.released,
        100.0 * c.blowby_mass / c.m_ivc,
        100.0 * c.released / (0.15e-3 * 42.6e6)
    );
    // A warm, boosted diesel ignites within a few degrees of injection, peaks at 120–200 bar, and keeps its wall
    // loss at 10–25 % of the fuel heat (Heywood 2018, §12.1: 15–35 % of fuel energy to coolant in total).
    assert!((-8.0..0.0).contains(&ignition), "ignition {ignition}°");
    assert!((120e5..200e5).contains(&c.p_max), "p_max {}", c.p_max);
    assert!((0.10..0.25).contains(&(c.wall / c.released)));
    assert!(p.iter().take(EVO + 1).all(|x| x.is_finite() && *x > 0.0));
}

#[test]
fn delays_have_their_published_scales() {
    // Wolfer at 40 atm and 800 K: 0.44 · 40^-1.19 · e^5.8125 ms = 0.18 ms.
    let t = diesel_delay(40.0 * 101_325.0, 800.0);
    assert!((t - 0.44e-3 * 40f64.powf(-1.19) * (4650.0f64 / 800.0).exp()).abs() < 1e-12);
    // Douaud–Eyzat: 98 RON resists 1.50 times as long as 87.
    let r = end_gas_delay(50e5, 850.0, 98.0) / end_gas_delay(50e5, 850.0, 87.0);
    assert!((r - (98.0f64 / 87.0).powf(3.402)).abs() < 1e-9 && (r - 1.50).abs() < 0.01, "{r}");
}

/// The gross work, J, of the cycle of [`run`] and its peak pressure, Pa, by a crank-angle model of its own: the first law
/// `m c_v(T) dT = dQ − h A (T − T_w) dt − p dV` at a tenth of a degree by the midpoint rule, its burn, its delay and
/// Woschni's heat transfer from the same published laws and nothing else shared.
fn by_angle(
    g: &Geometry,
    (soi, duration): (f64, f64),
    heat: f64,
    env: &Surroundings,
    (p0, t0): (f64, f64),
) -> (f64, f64) {
    let (ivc, evo) = (-150f64.to_radians(), 140f64.to_radians());
    let (v0, n) = (g.volume(ivc), 2_900_u32);
    let m = p0 * v0 / (gas::R * t0);
    let step = (evo - ivc) / f64::from(n);
    let (mut t, mut work, mut most) = (t0, 0.0, p0);
    let (mut delay, mut start): (f64, Option<f64>) = (0.0, None);
    // Wiebe's law with a = 5 and m = 1.
    let burned =
        |x: f64, start: Option<f64>| start.map_or(0.0, |s| 1.0 - (-5.0 * ((x - s) / duration).max(0.0).powi(2)).exp());
    for k in 0..n {
        let x = ivc + f64::from(k) * step;
        let dt = step / env.omega;
        let slope = |x: f64, t: f64, burning: bool| {
            let (v, p) = (g.volume(x), m * gas::R * t / g.volume(x));
            let motored = p0 * (v0 / v).powf(1.35);
            let c2 = if burning { 3.24e-3 * env.swept * t0 / (p0 * v0) } else { 0.0 };
            let w = 2.28 * env.piston_speed + c2 * (p - motored);
            let h = env.woschni * (1e-3 * p * w).powf(0.8) * t.powf(-0.53);
            let dv = (g.volume(x + 1e-6) - g.volume(x - 1e-6)) / 2e-6;
            (-h * g.wall_area(x) * (t - env.wall) / env.omega - p * dv, p * dv)
        };
        if start.is_none() && x >= soi {
            delay += dt / diesel_delay(m * gas::R * t / g.volume(x), t - 15.0);
            start = (delay >= 1.0).then_some(x + step);
        }
        let burning = start.is_some();
        let fire = heat * (burned(x + step, start) - burned(x, start));
        let half = t + 0.5 * (step * slope(x, t, burning).0 + fire) / (m * gas::cv(t));
        let (rate, push) = slope(x + 0.5 * step, half, burning);
        t += (step * rate + fire) / (m * gas::cv(half));
        work += step * push;
        most = most.max(m * gas::R * t / g.volume(x + step));
    }
    (work, most)
}

/// ENG-09: the event's cycle, 64 graded steps, against that crank-angle model, for a warm boosted diesel at 1,000, 2,000
/// and 3,000 rpm, part and full load: gross indicated work within 2 % and peak pressure within 3 %. What an event costs
/// is printed.
#[test]
fn eng_09_the_events_cycle_does_the_crank_angle_models_work() {
    let g = four();
    for (rpm, fuel) in [(1_000.0, 0.10e-3), (2_000.0, 0.05e-3), (2_000.0, 0.15e-3), (3_000.0, 0.12e-3)] {
        let e = env(&g, rpm, true, 0.0);
        let (soi, duration) = (-8f64.to_radians(), 50f64.to_radians());
        let burn = Burn::Diesel { soi, duration, aid: 0.0, cooling: 15.0 };
        let clock = std::time::Instant::now();
        let (c, _) = run(&g, burn, fuel, &e, 2.6e5, 330.0);
        let cost = clock.elapsed();
        let (work, most) = by_angle(&g, (soi, duration), fuel * 42.6e6 * 0.985, &e, (2.6e5, 330.0));
        println!(
            "{rpm} rpm, {:.0} mg: {:.2} bar against {:.2}, peak {:.1} against {:.1}; {cost:?}",
            1e6 * fuel,
            c.work / g.swept() / 1e5,
            work / g.swept() / 1e5,
            c.p_max / 1e5,
            most / 1e5
        );
        assert!((c.work / work - 1.0).abs() < 0.02, "{} J against {work}", c.work);
        assert!((c.p_max / most - 1.0).abs() < 0.03, "{} Pa against {most}", c.p_max);
    }
}

/// A 2.0 l diesel, 85 by 88 mm, cranked at 170 rpm in a cylinder soaked at −20 °C, its intake closed 17° past the bottom
/// (Laget, Pacaud and Perrin, *Oil & Gas Science and Technology* 64(3), 2009, Table 1 and Fig. 6): their §4.1 has 587 K at the
/// top at a compression ratio of 17 and 555 K at 13.7, and 0.35 MPa less for what leaks past the rings. Unmatched: 24 K less for
/// the leak, for 12 here; and the pressures they measured, 28 bar at 17, which their sensors' drift leaves in doubt.
#[test]
fn a_cold_cranked_cylinder_is_as_warm_as_a_measured_one() {
    let timing = Timing { ivc_after_bdc: 17f64.to_radians(), ..Timing::four_stroke() };
    let cranked = |ratio: f64, leak: f64| {
        let [bore, stroke, rod] = [0.085, 0.088, 0.145].map(Meters::new);
        let g = Geometry::new(bore, stroke, rod, ratio, 4, Cycle::FourStroke).unwrap();
        let table = Table::new(&g, timing);
        let e = Surroundings { wall: 253.15, ..env(&g, 170.0, true, leak * g.bore) };
        let (mut p, mut w) = (vec![0.0; POINTS], vec![0.0; POINTS]);
        let m = 1.013e5 * table.volume[0] / (gas::R * 253.15);
        let mut c = Closed::trap(&table, m, 253.15, &mut p, &mut w);
        c.advance(&table, EVO, Burn::None, 0.0, &e, &mut p, &mut w);
        (c.t_max, c.p_max / 1e5)
    };
    let [(high, whole), (low, _), (_, tight)] = [(17.0, 3e-6), (13.7, 3e-6), (17.0, 0.0)].map(|(r, l)| cranked(r, l));
    println!("{high:.0} K, {low:.0} K, {whole:.1} bar of {tight:.1}");
    assert!((high - 587.0).abs() < 6.0 && (low - 555.0).abs() < 6.0, "{high} {low}");
    assert!((tight - whole - 3.5).abs() < 0.7, "{}", tight - whole);
}
