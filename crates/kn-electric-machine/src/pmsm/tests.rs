//! EM-05: an interior PMSM's locus against a brute-force search of the same limits, and its regeneration into a link
//! whose battery is disconnected.

use kn_units::{
    Amps, Farads, Henries, Hertz, Joules, NewtonMeters, Ohms, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts,
};

use super::{Foc, Gates, Inverter, Magnet, PmsmParams, Point, TractionDrive};
use crate::drive::dc_link::{DcLink, Feed};

/// EM-05's machine: `L_d` 0.25 mH and `L_q` 0.60 mH (validation case); the rest typical of an 80 kW traction machine
/// (estimates): 4 pole pairs, 0.08 Wb, 10 mΩ, a 400 A peak limit. `ψ_f/L_d` = 320 A is inside the limit, so the
/// machine reaches maximum torque per volt at high speed.
fn em05() -> PmsmParams {
    PmsmParams {
        pole_pairs: 4,
        ld: Henries::new(0.25e-3),
        lq: Henries::new(0.60e-3),
        flux: VoltSecondsPerRadian::new(0.08),
        remanence: -0.0011,
        rs: Ohms::new(0.01),
        current: Amps::new(400.0),
    }
}

const VMAX: f64 = 400.0 / 1.732_050_807_568_877_2;
const PSI: f64 = 0.08;

/// The flux linkage's square at `i`, `(L_d i_d + ψ)² + (L_q i_q)²`.
fn linkage(p: &PmsmParams, i: Point) -> f64 {
    let d = p.ld.value() * i.id + PSI;
    let q = p.lq.value() * i.iq;
    d * d + q * q
}

/// Every current on a polar grid over the upper half-disk.
fn grid(limit: f64) -> impl Iterator<Item = Point> {
    let (n_mag, n_ang) = (600_u32, 3000_u32);
    (1..=n_mag).flat_map(move |m| {
        let r = limit * f64::from(m) / f64::from(n_mag);
        (0..=n_ang).map(move |a| {
            let beta = core::f64::consts::PI * f64::from(a) / f64::from(n_ang);
            Point { id: -r * kn_math::det::sin(beta), iq: r * kn_math::det::cos(beta).abs() }
        })
    })
}

/// MTPA's closed form gives the most torque for its current: no current angle on a fine sweep gives more.
#[test]
fn em05_mtpa_is_the_most_torque_per_ampere() {
    let p = em05();
    let foc = Foc::new(p);
    for is in [50.0, 200.0, 400.0] {
        let m = foc.mtpa(is, PSI);
        let best = (0..=200_000)
            .map(|k| {
                let beta = core::f64::consts::FRAC_PI_2 * f64::from(k) / 200_000.0;
                p.torque(Point { id: -is * kn_math::det::sin(beta), iq: is * kn_math::det::cos(beta) }, PSI)
            })
            .fold(f64::NEG_INFINITY, f64::max);
        let t = p.torque(m, PSI);
        assert!(m.id < 0.0 && (m.magnitude() - is).abs() < 1e-9);
        assert!(t >= best * (1.0 - 1e-9) && t / best - 1.0 < 1e-9, "{t} against {best}");
    }
}

/// The envelope from half to three times base speed against a brute-force search of the disk under the ellipse
/// (1.8 million currents a speed): within 1 %, never below it, always inside both limits. Above base speed its power
/// never falls below base speed's to three times base: it rises into maximum torque per volt.
#[test]
fn em05_the_envelope_is_the_best_the_limits_allow() {
    let p = em05();
    let foc = Foc::new(p);
    let base = foc.base_speed(VMAX, PSI);
    let base_power = p.torque(foc.envelope(base, VMAX, PSI), PSI) * base / f64::from(p.pole_pairs);
    for k in 2..=12 {
        let we = base * f64::from(k) / 4.0;
        let rho2 = (VMAX / we) * (VMAX / we);
        let env = foc.envelope(we, VMAX, PSI);
        let t = p.torque(env, PSI);
        assert!(env.magnitude() <= 400.0 * (1.0 + 1e-9) && linkage(&p, env) <= rho2 * (1.0 + 1e-9), "{k}: outside");
        let best = grid(400.0).filter(|&i| linkage(&p, i) <= rho2).map(|i| p.torque(i, PSI)).fold(0.0, f64::max);
        assert!(
            t >= best * (1.0 - 1e-9) && (t / best - 1.0).abs() < 0.01,
            "{}× base: {t:.3} against {best:.3}",
            f64::from(k) / 4.0
        );
        if k >= 4 {
            let power = t * we / f64::from(p.pole_pairs);
            assert!(
                power >= base_power * (1.0 - 1e-9),
                "{}× base: power {power:.0} against {base_power:.0}",
                f64::from(k) / 4.0
            );
        }
    }
}

/// Far above base speed the current limit no longer binds: the envelope is the ellipse's most torque (maximum torque
/// per volt), below the limit, and no current under the ellipse gives more.
#[test]
fn em05_maximum_torque_per_volt_far_above_base() {
    let p = em05();
    let foc = Foc::new(p);
    let base = foc.base_speed(VMAX, PSI);
    for k in [5.0, 8.0] {
        let we = base * k;
        let rho2 = (VMAX / we) * (VMAX / we);
        let env = foc.envelope(we, VMAX, PSI);
        let t = p.torque(env, PSI);
        let best = grid(400.0).filter(|&i| linkage(&p, i) <= rho2).map(|i| p.torque(i, PSI)).fold(0.0, f64::max);
        assert!(env.magnitude() < 400.0 && (linkage(&p, env) / rho2 - 1.0).abs() < 1e-9, "{k}× base: {env:?}");
        assert!(t >= best * (1.0 - 1e-9) && (t / best - 1.0).abs() < 0.01, "{k}× base: {t:.3} against {best:.3}");
    }
}

/// A demand below the envelope takes the least current that gives it, against a brute-force search: within 1 %, its
/// torque exactly the demand, inside both limits. Regeneration mirrors it.
#[test]
fn em05_a_demand_takes_the_least_current() {
    let p = em05();
    let foc = Foc::new(p);
    let base = foc.base_speed(VMAX, PSI);
    for (k, share) in [(0.5, 0.6), (1.5, 0.5), (2.0, 0.9), (3.0, 0.4)] {
        let we = base * k;
        let rho2 = (VMAX / we) * (VMAX / we);
        let want = share * p.torque(foc.envelope(we, VMAX, PSI), PSI);
        let i = foc.command(want, we, VMAX, PSI);
        assert!((p.torque(i, PSI) / want - 1.0).abs() < 1e-9, "{k}× base: torque {}", p.torque(i, PSI));
        assert!(linkage(&p, i) <= rho2 * (1.0 + 1e-9), "{k}× base: outside the ellipse");
        let least = grid(400.0)
            .filter(|&j| linkage(&p, j) <= rho2 && p.torque(j, PSI) >= want)
            .map(|j| j.magnitude())
            .fold(f64::INFINITY, f64::min);
        assert!(
            i.magnitude() <= least * (1.0 + 1e-9) && (i.magnitude() / least - 1.0).abs() < 0.01,
            "{k}× base: {} A against {least} A",
            i.magnitude()
        );
        let back = foc.command(-want, we, VMAX, PSI);
        assert!((back.id - i.id).abs() < 1e-12 && (back.iq + i.iq).abs() < 1e-12);
    }
}

fn inverter() -> Inverter {
    // Typical of a 600 A, 750 V IGBT module set (estimates).
    Inverter {
        knee: Volts::new(0.8),
        on: Ohms::new(2e-3),
        switching: Joules::new(0.06),
        reference_voltage: Volts::new(400.0),
        reference_current: Amps::new(300.0),
        frequency: Hertz::new(10e3),
    }
}

/// EM-05's regeneration trip: braking at 200 N·m demand at twice base speed into a 400 V battery's link, the battery's
/// contactor opens. A 1 mF link rises past its 500 V trip in under a millisecond at this power, so it trips on the
/// first step, at exactly its trip voltage, having taken the charge `C (V_trip − V₀)` that brought it there (backward
/// Euler's charge balance with the inverter's current at the step's start); the inverter stops, the torque falls to
/// zero, and nothing is NaN.
#[test]
fn em05_regeneration_with_the_battery_disconnected_trips() {
    let p = em05();
    let mut drive = TractionDrive::new(Foc::new(p), inverter());
    let mut link = DcLink::new(
        Farads::new(1e-3),
        Feed::Battery(Volts::new(400.0), Ohms::new(0.05)),
        Volts::new(500.0),
        Volts::new(400.0),
    );
    let base = Foc::new(p).base_speed(VMAX, PSI) / 4.0;
    let speed = RadiansPerSecond::new(2.0 * base);
    let dt = Seconds::new(1.0 / 240.0);
    for _ in 0..240 {
        drive.step(NewtonMeters::new(-200.0), speed, &mut link, dt);
    }
    let returned = -drive.dc_power().value();
    assert!(returned > 0.0 && drive.torque().value() < 0.0 && !link.tripped(), "{returned} W");
    link.feed = Feed::None;
    let v0 = link.voltage().value();
    let tau = drive.step(NewtonMeters::new(-200.0), speed, &mut link, dt);
    assert!(link.tripped() && (link.voltage().value() - 500.0).abs() < 1e-9, "{} V", link.voltage().value());
    let charge = -drive.dc_power().value() / v0 * dt.value();
    assert!((charge / (1e-3 * (500.0 - v0)) - 1.0).abs() < 1e-9, "{charge} C");
    assert!(tau.value() < 0.0 && tau.value() > -200.0, "the trip step's mean torque {}", tau.value());
    for _ in 0..240 {
        let tau = drive.step(NewtonMeters::new(-200.0), speed, &mut link, dt);
        assert!(tau.value() == 0.0 && link.voltage().value().is_finite() && drive.dc_power().value() == 0.0);
    }
    assert!(drive.point() == Point::default() && (link.voltage().value() - 500.0).abs() < 1e-9);
}

/// What the locus costs a step (`machines-electric.md` §5.2 estimates 0.15 µs for its Newton iterations): printed, not
/// gated, below base speed (MTPA's bisection) and in field weakening (two bisections).
#[test]
fn the_locus_a_step() {
    let foc = Foc::new(em05());
    let base = foc.base_speed(VMAX, PSI);
    for (name, k) in [("MTPA", 0.5), ("field weakening", 2.0)] {
        let n = 100_000_u32;
        let start = std::time::Instant::now();
        let mut sink = 0.0;
        for i in 0..n {
            let want = 50.0 + 1e-3 * f64::from(i % 1000);
            sink += foc.command(std::hint::black_box(want), base * k, VMAX, PSI).id;
        }
        std::hint::black_box(sink);
        let ns = start.elapsed().as_secs_f64() / f64::from(n) * 1e9;
        println!("PMSM locus, {name}: {ns:.0} ns a step");
    }
}

fn battery(volts: f64) -> DcLink {
    let feed = Feed::Battery(Volts::new(volts), Ohms::new(0.05));
    DcLink::new(Farads::new(1e-3), feed, Volts::new(500.0), Volts::new(volts))
}

/// EM-05's inverter switched off with its shaft held at speed. At 9,000 rpm the magnets' voltage is over what the diodes hold on a
/// 355 V battery: they charge it and brake the shaft, which gives what the battery, the copper and the diodes take. Slowed
/// under it they stop. With nothing on the link its capacitor is all they charge, to where they stop, and the braking goes.
#[test]
fn a_towed_machine_brakes_itself_through_its_diodes() {
    let dt = Seconds::new(1.0 / 240.0);
    let rpm = |n: f64| RadiansPerSecond::new(n * core::f64::consts::PI / 30.0);
    let mut drive = TractionDrive::new(Foc::new(em05()), inverter());
    drive.set_gates(Gates::Off);
    let mut link = battery(355.0);
    let run = |drive: &mut TractionDrive, link: &mut DcLink, n: f64| {
        for _ in 0..240 {
            drive.step(NewtonMeters::ZERO, rpm(n), link, dt);
        }
        drive.torque().value()
    };
    let t = run(&mut drive, &mut link, 9_000.0);
    println!("off at 9,000 rpm: {t:.1} N·m, {:.1} kW into the battery", -link.fed().value() / 1e3);
    let books = t * rpm(9_000.0).value() + drive.losses().value() - drive.dc_power().value();
    assert!(t < -20.0 && books.abs() < 1e-6 * drive.dc_power().value().abs(), "{books} W unaccounted for");
    assert!((link.fed().value() / drive.dc_power().value() - 1.0).abs() < 1e-6, "all of it into the battery");
    assert!(run(&mut drive, &mut link, 6_000.0) == 0.0 && drive.point() == Point::default());
    link.feed = Feed::None;
    assert!(run(&mut drive, &mut link, 9_000.0).abs() < 1e-3);
    let emf = rpm(9_000.0).value() * 4.0 * 0.08;
    let rest = libm::sqrt(3.0) * emf - 1.6;
    assert!((link.voltage().value() / rest - 1.0).abs() < 0.03, "{} V, want {rest}", link.voltage().value());
}

/// Hot magnets of N38UH (`magnet`'s tests) field weakening at 400 A keep their strength at 125 °C and lose some for good at 155;
/// shorted at speed, the first swing, `−(ψ + |λ|) / L_d`, takes it from cooler magnets than the steady 320 A does.
#[test]
fn hot_magnets_lose_strength_for_good() {
    let magnet = Magnet {
        remanence: 1.26,
        coercivity: 1.99e6,
        coefficients: (-0.0012, -0.0051),
        recoil: 1.05,
        working: 0.8,
        linked: 0.7,
    };
    let dt = Seconds::new(1.0 / 240.0);
    let speed = RadiansPerSecond::new(900.0);
    let left = |celsius: f64, gates: Gates| {
        let mut drive = TractionDrive::new(Foc::new(em05()), inverter()).with_magnet(magnet);
        let mut link = battery(355.0);
        drive.set_magnet(celsius);
        for _ in 0..10 {
            drive.step(NewtonMeters::new(300.0), speed, &mut link, dt);
        }
        drive.set_gates(gates);
        for _ in 0..240 {
            drive.step(NewtonMeters::new(300.0), speed, &mut link, dt);
        }
        drive.set_magnet(20.0);
        drive.step(NewtonMeters::ZERO, speed, &mut link, dt);
        assert!((drive.flux() - 0.08 * drive.strength()).abs() < 1e-12);
        drive.strength()
    };
    let [warm, hot, shorted] =
        [(125.0, Gates::Driven), (155.0, Gates::Driven), (125.0, Gates::Shorted)].map(|(c, g)| left(c, g));
    println!("strength left: {warm:.3} at 125 °C, {hot:.3} at 155 °C, {shorted:.3} shorted at 125 °C");
    assert!(warm >= 1.0 && hot < 0.95 && shorted < 0.95 && hot > 0.0 && shorted > 0.0);
}
