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
