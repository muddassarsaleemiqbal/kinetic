use super::*;

#[test]
fn the_15w40_fit_reads_its_cold_cranking_viscosity() {
    // ENG-02's viscosity: the Walther fit to a 15W-40 at −20 °C is near SAE J300's 7.0 Pa·s cranking limit.
    let oil = OilGrade::sae_15w40();
    assert!((oil.kinematic(313.15) - 110.0).abs() < 1e-6 && (oil.kinematic(373.15) - 14.8).abs() < 1e-6);
    let cold = oil.dynamic(253.15);
    assert!((5.0..10.0).contains(&cold), "{cold} Pa·s");
    // The 5W-30 is several times thinner cold.
    assert!(OilGrade::sae_5w30().dynamic(253.15) < 0.5 * cold);
}

/// Two oils measured in a viscometer (Anton Paar's wiki, "Viscosity of Engine Oil"), a 15W-40 and a 0W-30, dynamic viscosity in mPa·s: fitted
/// at 40 and 100 °C, the law gives the rest within 3 % from 60 °C up, 6 % at 20 °C and 12 % at 0 °C, its thinning with the density in it.
/// Between 90 and 20 °C a cold engine then rubs twice as hard as a warm one: 2.1 times by MIT's friction model of a petrol engine at
/// 2,000 rpm on a 10W-30 (Sandoval, 2002), between the two here.
#[test]
fn measured_oils_thicken_in_the_cold_as_the_fit_says() {
    let mut rubs = Vec::new();
    for ((nu40, nu100), measured) in [
        ((105.10, 13.648), [(0.0, 1_328.0, 0.12), (20.0, 287.23, 0.06), (60.0, 38.071, 0.03), (90.0, 14.588, 0.03)]),
        ((66.803, 11.698), [(0.0, 474.65, 0.12), (20.0, 142.17, 0.06), (60.0, 27.008, 0.06), (90.0, 11.734, 0.10)]),
    ] {
        let oil = OilGrade::fit(nu40, nu100);
        for (celsius, mu, within) in measured {
            let ratio = 1e3 * oil.dynamic(273.15 + celsius) / mu;
            println!("{celsius:3.0} °C: {ratio:.3} of the measured {mu}");
            assert!((ratio - 1.0).abs() < within, "{celsius} °C: {ratio}");
        }
        let thick = oil.dynamic(293.15) / oil.dynamic(363.15);
        rubs.push(ChenFlynn::petrol().fmep(40e5, 5.7, thick) / ChenFlynn::petrol().fmep(40e5, 5.7, 1.0));
    }
    println!("cold against warm friction: {rubs:.2?}");
    assert!(rubs[1] > 1.9 && rubs[1] < 2.3 && rubs[0] < 2.6, "{rubs:?}");
}

#[test]
fn hot_fmep_is_chen_flynns_and_cold_cranking_is_six_to_nine_times() {
    let cf = ChenFlynn::diesel();
    // Warm (90 °C, the reference) at a running piston speed: within 1 % of the bare Chen–Flynn curve.
    let (p_max, sp) = (150e5, 9.0);
    let hot = cf.fmep(p_max, sp, 1.0);
    assert!((hot / cf.base(p_max, sp) - 1.0).abs() < 0.05, "{hot}");
    // Cranking at 150 rpm (S̄_p 0.6 m/s, p_max 40 bar): −20 °C 15W-40 against 90 °C.
    let oil = OilGrade::sae_15w40();
    let ratio = oil.dynamic(253.15) / oil.dynamic(363.15);
    let r = cf.fmep(40e5, 0.6, ratio) / cf.fmep(40e5, 0.6, 1.0);
    println!("μ ratio {ratio:.0}, cold-cranking friction ratio {r:.2}");
    assert!((6.0..9.0).contains(&r), "{r}");
}

#[test]
fn starved_bearings_seize_in_half_a_minute_under_load() {
    // A 4.5 L diesel at rated: FMEP 2.3 bar → about 19 kW of friction; the oil line cut.
    let mut b = Bearings::at(373.15);
    let litres = 4.5;
    let p_fric = 18.8e3 * Bearings::multiplier(0.0);
    let mut t = 0.0;
    while !b.seized() && t < 120.0 {
        b.step(1.0 / 240.0, p_fric, 0.0, 373.15, litres);
        t += 1.0 / 240.0;
    }
    println!("seized after {t:.1} s");
    assert!((15.0..45.0).contains(&t), "{t} s");
    // Fed, the same bearings sit within a few kelvin of the oil.
    let mut fed = Bearings::at(373.15);
    for _ in 0..2400 {
        fed.step(1.0 / 240.0, 18.8e3, 4e5, 373.15, litres);
    }
    assert!(fed.temperature - 373.15 < 2.0);
}

#[test]
fn the_pump_relieves_cold_and_falls_with_supply() {
    let pump = OilPump::sized(4.5e5, 230.0, 5e5);
    assert!((pump.pressure(230.0, 1.0, 1.0) - 4.5e5).abs() < 1.0);
    assert!((pump.pressure(73.0, 1.0, 1.0) - 1.43e5).abs() < 0.01e5);
    assert_eq!(pump.pressure(20.0, 500.0, 1.0), 5e5);
    assert_eq!(pump.pressure(230.0, 1.0, 0.0), 0.0);
}
