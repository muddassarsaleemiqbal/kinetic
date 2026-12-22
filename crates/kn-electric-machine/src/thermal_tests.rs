//! THM-04 and the network's hand calculations.

use kn_units::{JoulesPerKelvin, Kelvin, RadiansPerSecond, Seconds, Watts, WattsPerKelvin};

use super::{Bodies, Cooling, InsulationClass, Losses, MachineHeat, Status};

const STEP: Seconds = Seconds::new(1.0 / 240.0);
/// 1,475 rpm, a four-pole motor's rated speed at 50 Hz.
const RATED: RadiansPerSecond = RadiansPerSecond::new(154.46);

fn celsius(c: f64) -> Kelvin {
    Kelvin::from_celsius(c).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// THM-04's single body: `R_th` = 0.062 K/W, `C_th` = 19.36 kJ/K, all cooling by the shaft fan at rated speed.
fn thm04() -> MachineHeat {
    let bodies = Bodies { winding: JoulesPerKelvin::new(19_360.0), frame: None, rotor: None };
    let cooling = Cooling { natural: WattsPerKelvin::ZERO, fan: WattsPerKelvin::new(1.0 / 0.062), rated_speed: RATED };
    MachineHeat::new(bodies, cooling, InsulationClass::F, InsulationClass::B, celsius(40.0))
}

/// THM-04's losses at `load` (a multiple of rated): 1,286.6 W at rated, 60 % copper as the load squared.
fn losses(load: f64) -> Losses {
    Losses { copper: Watts::new(1286.6 * 0.6 * load * load), core: Watts::new(1286.6 * 0.4), rotor: Watts::ZERO }
}

/// `validation.md` THM-04, a 15 kW IE3 motor (IEC 60034-1 Table 7): (a) at rated load `ΔT = 1,286.6 × 0.062`
/// = 79.8 K, within class B's 80 K; (b) at 125 % `ΔT = 1,720.9 × 0.062` = 106.7 K, 146.7 °C, past the B rise it was
/// designed to (a warning) and short of its F insulation's 155 °C. The transient: at `t = τ = R C` = 1,200 s the rise
/// is `1 − e⁻¹` of its final value. Tolerances: 1 % steady, 2 % transient.
#[test]
fn thm04_winding_rise_at_rated_and_overload() {
    for (load, want, status) in [(1.0, 79.77, Status::Normal), (1.25, 106.70, Status::Warning)] {
        let mut m = thm04();
        let tau = 19_360.0 * 0.062;
        let steps = libm::round(tau / STEP.value());
        let mut n = 0.0;
        while n < steps {
            m.step(&losses(load), RATED, STEP);
            n += 1.0;
        }
        let rise = m.winding().value() - celsius(40.0).value();
        let at_tau = want * (1.0 - libm::exp(-1.0));
        assert!((rise - at_tau).abs() < 0.02 * at_tau, "{load}: {rise} K at τ, expected {at_tau} K");
        for _ in 0..2_000 {
            m.step(&losses(load), RATED, Seconds::new(60.0));
        }
        let rise = m.winding().value() - celsius(40.0).value();
        assert!((rise - want).abs() < 0.01 * want, "{load}: {rise} K steady, expected {want} K");
        assert_eq!(m.status(), status, "{load}: {} °C", m.winding().to_celsius());
    }
}

/// Two bodies by hand: in the steady state the frame sits `(P_cu + P_fe) / G_cool` over the air and the winding
/// `P_cu / G_wf` over the frame. A TEFC motor's shaft fan at a fifth of rated speed (a VFD at 10 Hz) keeps
/// `G_nat + G_fan 0.2^0.8` of its cooling, and the same losses run it hotter by exactly that.
#[test]
fn two_bodies_settle_by_hand_and_a_slow_fan_runs_hot() {
    let bodies = Bodies {
        winding: JoulesPerKelvin::new(4_000.0),
        frame: Some((JoulesPerKelvin::new(40_000.0), WattsPerKelvin::new(60.0))),
        rotor: None,
    };
    let cooling = Cooling { natural: WattsPerKelvin::new(4.0), fan: WattsPerKelvin::new(26.0), rated_speed: RATED };
    let l = Losses { copper: Watts::new(600.0), core: Watts::new(300.0), rotor: Watts::new(100.0) };
    for fraction in [1.0, 0.2] {
        let mut m = MachineHeat::new(bodies, cooling, InsulationClass::F, InsulationClass::B, celsius(40.0));
        let speed = RadiansPerSecond::new(RATED.value() * fraction);
        for _ in 0..5_000 {
            m.step(&l, speed, Seconds::new(30.0));
        }
        let g = 4.0 + 26.0 * libm::pow(fraction, 0.8);
        let frame = 40.0 + 1_000.0 / g;
        let winding = frame + 600.0 / 60.0;
        assert!((m.frame().to_celsius() - frame).abs() < 1e-6, "{fraction}: frame {} °C", m.frame().to_celsius());
        assert!((m.winding().to_celsius() - winding).abs() < 1e-6, "{fraction}: winding {}", m.winding().to_celsius());
    }
}

/// Three bodies conserve heat: over a long step the losses in equal the heat the air takes plus what the bodies store.
#[test]
fn three_bodies_conserve_heat() {
    let bodies = Bodies {
        winding: JoulesPerKelvin::new(3_000.0),
        frame: Some((JoulesPerKelvin::new(30_000.0), WattsPerKelvin::new(50.0))),
        rotor: Some((JoulesPerKelvin::new(8_000.0), WattsPerKelvin::new(12.0))),
    };
    let cooling = Cooling { natural: WattsPerKelvin::new(20.0), fan: WattsPerKelvin::ZERO, rated_speed: RATED };
    let mut m = MachineHeat::new(bodies, cooling, InsulationClass::H, InsulationClass::F, celsius(25.0));
    let l = Losses { copper: Watts::new(800.0), core: Watts::new(200.0), rotor: Watts::new(150.0) };
    let energy =
        |m: &MachineHeat| 3_000.0 * m.winding().value() + 30_000.0 * m.frame().value() + 8_000.0 * m.rotor().value();
    let before = energy(&m);
    let h = 10.0;
    m.step(&l, RATED, Seconds::new(h));
    let lost = 20.0 * (m.frame().value() - celsius(25.0).value()) * h;
    let stored = energy(&m) - before;
    assert!((1_150.0 * h - lost - stored).abs() < 1e-6 * 1_150.0 * h, "{stored} J stored, {lost} J lost");
    assert!(m.rotor() > m.frame(), "the rotor's own loss runs it above the frame");
}

/// Montsinger: at the class temperature the insulation ages a class-hour an hour, at 10 K over it two; 30 K past its
/// class the winding fails.
#[test]
fn insulation_ages_by_montsinger_and_fails_past_its_class() {
    let bodies = Bodies { winding: JoulesPerKelvin::new(1e-3), frame: None, rotor: None };
    let cooling = Cooling { natural: WattsPerKelvin::new(1.0), fan: WattsPerKelvin::ZERO, rated_speed: RATED };
    let mut m = MachineHeat::new(bodies, cooling, InsulationClass::F, InsulationClass::F, celsius(40.0));
    let held = |rise: f64| Losses { copper: Watts::new(rise), core: Watts::ZERO, rotor: Watts::ZERO };
    m.step(&held(115.0), RATED, Seconds::new(1e6));
    assert!((m.ageing_rate() - 1.0).abs() < 1e-6, "{}", m.ageing_rate());
    m.step(&held(125.0), RATED, Seconds::new(1e6));
    assert!((m.ageing_rate() - 2.0).abs() < 1e-6, "{}", m.ageing_rate());
    assert_eq!(m.status(), Status::Alarm);
    m.step(&held(146.0), RATED, Seconds::new(1e6));
    assert_eq!(m.status(), Status::Failed);
}

/// A shaft fan's cooling against a 4 kW motor's as measured at each supply frequency (Boglietti et al., *Energies* 14, 2021,
/// 6578, Table 3: its forced convection's resistance, 0.960, 0.334, 0.226, 0.189 and 0.167 K/W at 220, 565, 866, 1,147 and
/// 1,402 rpm). `ω^0.8` holds within 0.07 of the full-speed value at every one of them, and is the kindest at a crawl.
#[test]
fn a_shaft_fans_cooling_falls_as_measured() {
    let fan = Cooling {
        natural: WattsPerKelvin::ZERO,
        fan: WattsPerKelvin::new(1.0 / 0.167),
        rated_speed: RadiansPerSecond::new(1_402.0),
    };
    for (rpm, resistance) in [(220.0, 0.960), (565.0, 0.334), (866.0, 0.226), (1_147.0, 0.189), (1_402.0, 0.167)] {
        let share = fan.conductance(RadiansPerSecond::new(rpm)) * 0.167;
        let measured = 0.167 / resistance;
        println!("{rpm} rpm: {share:.3} of full cooling, {measured:.3} measured");
        assert!((share - measured).abs() < 0.07, "{rpm} rpm: {share} against {measured}");
    }
}
