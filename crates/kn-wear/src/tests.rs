//! WR-01, 03, 04, 07, 09 and 15 against their hand and published values.

use kn_units::{Joules, Kelvin, Meters, NewtonMeters, Newtons, Radians, Seconds, SquareMeters, SquareMetersPerSecond};

use crate::{Bearing, BearingStage, Bush, Edge, Insulation, Pad, Rolling};

fn celsius(value: f64) -> Kelvin {
    Kelvin::from_celsius(value).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

fn front_pad() -> Pad {
    Pad::organic(SquareMeters::new(50e-4), Meters::new(9e-3))
}

/// WR-01: an organic pad (A = 50 cm², k = 1.5 × 10⁻¹⁴ m³/(N·m), μ = 0.40) absorbing a 101.3 kJ stop at 200 °C:
/// F_n s = E / μ = 253,250 N·m, so dV = 3.80 mm³ and dh = 0.760 µm (Archard), within 0.5 %. At 450 °C friction
/// has faded into SAE J866's code E (0.25–0.35) and the wear rate is over ten times the cold one (hand: 21.2 ×).
#[test]
fn wr_01_a_stop_wears_the_archard_depth_and_fades_when_hot() {
    let mut pad = front_pad();
    let depth = pad.absorb(Joules::new(101.3e3), celsius(200.0));
    assert!(close(depth.value(), 0.7598e-6, 5e-3), "{depth:?}");
    assert!(close(depth.value() * 50e-4, 3.7988e-9, 5e-3));
    let hot = pad.friction_at(celsius(450.0));
    assert!((0.25..=0.35).contains(&hot), "faded friction {hot}");
    assert!((pad.friction_at(celsius(200.0)) - 0.40).abs() < 1e-12);
    let ratio = pad.wear_at(celsius(450.0)) / pad.wear_at(celsius(200.0));
    assert!(ratio > 10.0 && close(ratio, 21.15, 1e-2), "hot wear ×{ratio}");
}

/// A pad two minutes under water gives half its grip, and gets it back a stop at a time, all of it by the fifth from 30 mph
/// (FMVSS 105 §5.1.5's water recovery): a 1.6 t car's front pad takes 25 kJ of each. Its water is what 9 mm of lining and its
/// face hold, `50 cm² (0.15 × 9 mm × (1 − e⁻²) + 0.1 mm)`, 6.3 g, and a stop boils off `0.15 × 25 kJ / 2.59 MJ/kg`, 1.45 g.
#[test]
fn a_soaked_pad_dries_out_within_five_stops() {
    let mut pad = front_pad();
    pad.soak(Seconds::new(120.0));
    let mut grips = vec![pad.friction_at(celsius(20.0))];
    for _ in 0..5 {
        pad.absorb(Joules::new(25e3), celsius(80.0));
        grips.push(pad.friction_at(celsius(80.0)));
    }
    assert!(close(grips[0], 0.20, 1e-9) && close(grips[5], 0.40, 1e-9), "{grips:?}");
    // After two, the film and 2.4 g of the 5.8 g in the pores are gone, of the 6.75 g they can hold.
    assert!(close(grips[2], 0.40 * (1.0 - 0.5 * (6.336 - 2.0 * 1.448) / 6.75), 5e-3), "{grips:?}");
    assert!(grips.windows(2).all(|g| g[0] < g[1]));
}

/// WR-15: on the research's mixed drive a front pad takes 33 kJ a kilometre. At k = 1.5 × 10⁻¹⁴ a 9 mm lining
/// lasts 9 mm × 50 cm² / (k × 33 kJ / 0.40) = 36,364 km, at 0.9 × 10⁻¹⁴ 60,606 km: both inside the 30,000–70,000 km
/// that real pads last (service data from memory, as the design says).
#[test]
fn wr_15_pads_last_as_long_as_real_ones_on_a_mixed_drive() {
    for (wear, expected) in [(1.5e-14, 36_364.0), (0.9e-14, 60_606.0)] {
        let mut pad = front_pad();
        pad.wear = wear;
        let mut kilometres = 0.0;
        while !pad.on_backing() && kilometres < 100_000.0 {
            pad.absorb(Joules::new(33e3), celsius(150.0));
            kilometres += 1.0;
        }
        assert!(close(kilometres, expected, 2e-3), "k {wear}: {kilometres} km");
        assert!((30_000.0..=70_000.0).contains(&kilometres));
        assert!((pad.friction_at(celsius(150.0)) - 0.18).abs() < 1e-12, "the backing plate rubs");
    }
}

/// WR-03: a 6208 ball bearing (C = 32.5 kN, C_u = 1.40 kN) at P = 6.5 kN and 1500 rpm, κ = 1: L₁₀ = 125 million
/// revolutions (1388.9 h); clean oil (e_c = 0.6) gives a_ISO = 3.435 and L₁₀ₘ = 4,771 h, dirty bypassed oil
/// (e_c = 0.1) a_ISO = 0.592 and 823 h (ISO 281:2007; the research's figures). Within 0.5 %. Run to its life it seizes,
/// past 80 % it spalls.
#[test]
fn wr_03_a_6208_bearing_lives_its_iso_281_hours_clean_and_dirty() {
    let bearing = Bearing::ball(Newtons::new(32.5e3), Newtons::new(1.40e3));
    let load = Newtons::new(6.5e3);
    let per_hour = 1500.0 * 60.0;
    assert!(close(bearing.rating_life(load), 125e6, 5e-3));
    assert!(close(bearing.rating_life(load) / per_hour, 1388.9, 5e-3));
    for (contamination, factor, hours) in [(0.6, 3.435, 4771.0), (0.1, 0.592, 823.0)] {
        assert!(close(bearing.life_factor(load, 1.0, contamination), factor, 5e-3));
        assert!(close(bearing.modified_life(load, 1.0, contamination) / per_hour, hours, 5e-3));
        let mut running = bearing;
        running.turn(0.85 * hours * per_hour, load, 1.0, contamination);
        assert_eq!(running.stage(), BearingStage::Spalling);
        running.turn(0.2 * hours * per_hour, load, 1.0, contamination);
        assert_eq!(running.stage(), BearingStage::Seized);
    }
}

/// By hand: a hub's tapered roller of `C` 60 kN and `C_u` 7 kN under 6 kN lives `10^(10/3)` million turns, ×2.806 in clean oil at κ
/// 1; a slewing ring 1 m across under 100 kN of weight, 20 kN of side pull and 150 kN·m of tipping carries `100 + 15 + 300` kN.
#[test]
fn rollers_and_slewing_rings_carry_their_own_way() {
    let (n, m) = (Newtons::new, Meters::new);
    let hub = Bearing::ball(n(60e3), n(7e3)).of(Rolling::Roller);
    assert!(close(hub.rating_life(n(6e3)), 2154.4e6, 1e-3) && close(hub.life_factor(n(6e3), 1.0, 0.6), 2.8056, 1e-3));
    let no_moment = NewtonMeters::new(0.0);
    assert!(close(hub.equivalent(n(5e3), n(3e3), no_moment).value(), 0.4 * 5e3 + 1.6 * 3e3, 1e-12));
    let ring = Bearing::ball(n(400e3), n(30e3)).of(Rolling::Slewing(m(1.0)));
    assert!(close(ring.equivalent(n(20e3), n(100e3), NewtonMeters::new(150e3)).value(), 415e3, 1e-12));
    assert!(close(ring.life_factor(n(100e3), 1.0, 0.6), 1.3641, 1e-3));
}

/// WR-04: a 90 × 90 mm bronze boom bush under 80 kN swinging ±0.5 rad a thousand times (2,000 rad of turning):
/// p = 80 kN / (0.09 × 0.09) m² and s = 0.045 m × 2,000, so greased (k = 5 × 10⁻¹⁷ m²/N) it wears
/// k p s = 0.0444 µm, dry and dusty fifteen times that; the clearance grows by exactly the depth. Within 1 %.
#[test]
fn wr_04_a_dry_bush_wears_fifteen_times_a_greased_one_and_knocks() {
    let new = Bush::new(Meters::new(0.09), Meters::new(0.09), 5e-17, Meters::new(0.2e-3));
    let swing = |mut bush: Bush| {
        for _ in 0..2000 {
            bush.turn(Newtons::new(80e3), Radians::new(1.0));
        }
        bush
    };
    let greased = swing(new);
    let mut dry = new;
    dry.grease = 0.0;
    let dry = swing(dry);
    let hand = 5e-17 * 80e3 / (0.09 * 0.09) * 0.045 * 2000.0;
    assert!(close(greased.clearance_now().value() - 0.2e-3, hand, 1e-2));
    assert!(close(hand, 4.444e-8, 1e-3));
    let ratio = (dry.clearance_now().value() - 0.2e-3) / (greased.clearance_now().value() - 0.2e-3);
    assert!(ratio >= 10.0 && close(ratio, 15.0, 1e-9));
}

/// WR-07: class B insulation (130 °C, 20,000 h, halving every 10 K) held at 150 °C. IEC 60085's Arrhenius form:
/// B = 11,545.2 K and L(150 °C) = 5,166.5 h, 0.2583 of rated, within 0.2 %. Aged through that life an hour at a
/// time, its resistance falls steadily from 500 MΩ (22.4 MΩ at half life) to 1 MΩ and it breaks down.
#[test]
fn wr_07_class_b_insulation_at_150_c_lives_its_arrhenius_life() {
    let mut winding = Insulation::class(130.0);
    assert!(close(winding.activation(), 11_545.158, 2e-3));
    let life = winding.life(celsius(150.0)).value() / 3600.0;
    assert!(close(life, 5_166.52, 2e-3), "{life} h");
    assert!(close(life / 20_000.0, 0.2583, 2e-3));
    let mut previous = winding.resistance().value();
    let mut hours = 0.0;
    while !winding.broken_down() && hours < 10_000.0 {
        winding.age(Seconds::new(3600.0), celsius(150.0));
        hours += 1.0;
        assert!(winding.resistance().value() <= previous);
        previous = winding.resistance().value();
        if (hours - 2583.0_f64).abs() < 0.5 {
            assert!(close(previous, 22.4e6, 5e-3), "half-life resistance {previous}");
        }
    }
    assert!(close(hours, 5_167.0, 1e-3), "broke down after {hours} h");
    assert!(close(winding.resistance().value(), 1e6, 1e-9));
}

/// WR-09: a 500 HBW tooth (2,000 mm² in the soil, K = 2 × 10⁻³) cutting 1 km under 20 kN: Rabinowicz gives
/// dh = K f F s / (A H) = 4.079 mm × f, so quarry gravel (f = 0.9) wears it six times faster than loam (f = 0.15),
/// within 2 %; its tip rounds from 2 mm toward 25 mm and stops there.
#[test]
fn wr_09_gravel_wears_a_tooth_six_times_faster_than_loam() {
    let tooth = Edge::new(SquareMeters::new(2e-3), Edge::brinell(500.0), 2e-3, (Meters::new(2e-3), Meters::new(25e-3)));
    let mut gravel = tooth;
    let mut loam = tooth;
    gravel.cut(Newtons::new(20e3), Meters::new(1000.0), 0.9);
    loam.cut(Newtons::new(20e3), Meters::new(1000.0), 0.15);
    let hand = 2e-3 * 20e3 * 1000.0 / (2e-3 * 500.0 * 9.806_65e6);
    assert!(close(hand, 4.0789e-3, 1e-3));
    assert!(close(gravel.worn().value(), 0.9 * hand, 2e-2));
    assert!(gravel.worn().value() / loam.worn().value() >= 5.0);
    assert!(close(gravel.tip().value(), 2e-3 + 0.9 * hand, 1e-9));
    for _ in 0..10 {
        gravel.cut(Newtons::new(20e3), Meters::new(1000.0), 0.9);
    }
    assert!(close(gravel.tip().value(), 25e-3, 1e-12), "fully blunt");
}

mod fluids;
mod lots;
mod parts;

/// A 15W-40 (108 and 14.5 cSt) with a twentieth of diesel in it: the refiners' index gives `ln ln 15.3 = 1.0036` and `ln ln 1.9 = −0.4434`, so at 100 °C
/// `exp exp(0.9312) − 0.8 = 11.85 cSt`. Diesel stays however long it runs; as much petrol is gone in some hours at 90 °C.
#[test]
fn fuel_thins_oil_by_the_blending_index() {
    let nu = SquareMetersPerSecond::new;
    let hot = Kelvin::from_celsius(100.0).unwrap();
    let mut oil = crate::Oil::engine(nu(108e-6), nu(14.5e-6));
    oil.add_fuel(0.05, false);
    assert!((oil.viscosity(hot).value() * 1e6 - 11.85).abs() < 0.02, "{}", oil.viscosity(hot).value() * 1e6);
    oil.add_fuel(0.05, true);
    oil.run(Seconds::new(5.0 * 3600.0), Kelvin::from_celsius(90.0).unwrap(), 0.0);
    assert!((0.05..0.0501).contains(&oil.fuel()), "{}", oil.fuel());
    oil.renew();
    assert!(oil.fuel() == 0.0);
}
