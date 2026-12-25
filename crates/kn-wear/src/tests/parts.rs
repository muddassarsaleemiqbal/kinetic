//! WR-08 and WR-11: contacts, clutches and seals against hand values.

use kn_units::{Amps, Joules, JoulesPerKelvin, Kelvin, Meters, Newtons, Pascals, Seconds, WattsPerKelvin};

use crate::{Clutch, Contact, Cover, Load, OilDiscSpec, OilDiscs, Seal};

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

/// WR-08: a 12 V 40 A relay (100,000 operations at its rating) switching a 30 A inductive load spends
/// 3 × 0.75^1.6 / 100,000 a cycle, so it lasts 52,818 cycles, within 1 %, its resistance rising from 5 mΩ to
/// 52.5 mΩ at half life. Closing into a 250 A dead short, over its 160 A making capacity, welds it shut; 150 A
/// does not.
#[test]
fn wr_08_a_relay_erodes_by_holm_and_welds_on_a_short() {
    let mut relay = Contact::relay(Amps::new(40.0));
    let mut cycles = 0.0;
    while relay.eroded() < 1.0 && cycles < 200_000.0 {
        relay.close(Amps::new(30.0), Load::Inductive);
        relay.open(Amps::new(0.0), Load::Inductive);
        cycles += 1.0;
        if (cycles - 26_409.0_f64).abs() < 0.5 {
            assert!(close(relay.resistance().value(), 52.5e-3, 1e-2));
        }
    }
    assert!(close(cycles, 52_818.0, 1e-2), "{cycles} cycles");
    assert!(!relay.welded());
    let mut fresh = Contact::relay(Amps::new(40.0));
    assert!(!fresh.close(Amps::new(150.0), Load::Resistive));
    assert!(fresh.close(Amps::new(250.0), Load::Resistive) && fresh.welded());
}

/// WR-11: a 280 × 180 mm organic clutch (two faces of 0.036 13 m², mean radius 0.1168 m, μ 0.30, 7 kN clamp,
/// k = 10⁻¹⁴) carries 490.6 N·m. Two hundred 20 kJ hill starts thin each facing by 200 × 9.226 nm = 1.845 µm,
/// within 1 %, moving a diaphragm cover's bite point four times what the disc's two facings lost and leaving a self-adjusting one's put. Oil at
/// 0.5 halves the capacity (inside the 40–60 % loss); slipping past 320 °C glazes it to 70 % of its friction.
#[test]
fn wr_11_a_clutch_wears_by_slip_energy_and_slips_when_oiled() {
    let new = Clutch::organic(Meters::new(0.14), Meters::new(0.09), Newtons::new(7000.0));
    assert!(close(new.capacity().value(), 490.61, 1e-3));
    let mut plain = new;
    let mut adjusting = new;
    adjusting.cover = Cover::SelfAdjusting(Meters::new(3e-3));
    let warm = Kelvin::from_celsius(150.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    for _ in 0..200 {
        plain.slip(Joules::new(20e3), warm);
        adjusting.slip(Joules::new(20e3), warm);
    }
    assert!(close(plain.worn().value(), 1.845_27e-6, 1e-2));
    assert!(close(plain.bite_shift().value(), 4.0 * 2.0 * plain.worn().value(), 1e-12));
    assert!(adjusting.bite_shift().value() == 0.0);
    assert!(close(plain.capacity().value(), new.capacity().value(), 1e-12), "still inside its wear margin");
    let mut oiled = new;
    oiled.oil = 0.5;
    let loss = 1.0 - oiled.capacity().value() / new.capacity().value();
    assert!((0.4..=0.6).contains(&loss) && close(loss, 0.5, 1e-9));
    let mut abused = new;
    abused.slip(Joules::new(60e3), Kelvin::from_celsius(350.0).unwrap_or(Kelvin::STANDARD_AMBIENT));
    assert!(abused.glazed() && close(abused.friction_now(), 0.21, 1e-9));
}

/// A 100 mm piston seal with 0.3 mm of squeeze, 2 MPa of preload and 10⁻¹⁵ m²/N, stroking a metre under 250 bar: 27 nm a
/// stroke, so its squeeze is gone after 11,111 strokes and 10 µm of gap, 3.14 mm² all round, is open 370 on. On a pitted
/// rod, thirty times as harsh, it is gone after 371.
#[test]
fn a_seal_wears_through_its_squeeze_before_it_leaks() {
    let new = Seal::new(Meters::new(0.1), Meters::new(3e-4), Pascals::new(2e6), 1e-15);
    let strokes = |mut seal: Seal, n: u32| {
        for _ in 0..n {
            seal.slide(Pascals::new(25e6), Meters::new(1.0));
        }
        seal.leak().value()
    };
    assert!(strokes(new, 11_111) == 0.0 && strokes(new, 11_112) > 0.0);
    assert!(close(strokes(new, 11_481), core::f64::consts::PI * 0.1 * 9.987e-6, 1e-9));
    let mut pitted = new;
    pitted.grit = 30.0;
    assert!(strokes(pitted, 370) == 0.0 && strokes(pitted, 371) > 0.0);
}

/// A facing's friction falls from 250 °C to half its cool value at 400 °C, a cerametallic one's not before 450 °C.
/// At 400 °C the same slip wears it 42.3 times as fast as cool: 1 + 0.05 e⁶ = 21.2 of charring, and twice again
/// because half the friction slides twice as far for the same energy. At its rivets it rubs at 0.18.
#[test]
fn a_hot_clutch_facing_fades_and_chars() {
    let at = |c: f64| Kelvin::from_celsius(c).unwrap_or(Kelvin::STANDARD_AMBIENT);
    let (outer, inner, clamp) = (Meters::new(0.14), Meters::new(0.09), Newtons::new(7000.0));
    let organic = Clutch::organic(outer, inner, clamp);
    let metal = Clutch::cerametallic(outer, inner, clamp);
    assert!(close(organic.friction_at(at(249.0)), 0.30, 1e-12) && close(organic.friction_at(at(325.0)), 0.225, 1e-9));
    assert!(close(organic.friction_at(at(500.0)), 0.15, 1e-12));
    assert!(close(metal.friction_at(at(449.0)), 0.35, 1e-12) && metal.friction_at(at(550.0)) < 0.30);
    let (mut cool, mut hot) = (organic, organic);
    let ratio = hot.slip(Joules::new(1e4), at(400.0)).value() / cool.slip(Joules::new(1e4), at(20.0)).value();
    assert!(close(ratio, 2.0 * 21.17, 2e-2), "charred and slipping {ratio} times as fast");
    while !hot.on_rivets() {
        hot.slip(Joules::new(1e6), at(500.0));
    }
    assert!(close(hot.friction_at(at(20.0)), 0.18, 1e-12));
    assert!(close(hot.thinned().value(), 2.0 * hot.worn().value(), 1e-12));
}

/// Discs in oil held on a hill at 60 kW: the oil settles over the air by all of it through the housing and the faces over the oil by all of it
/// through the film, by hand 60 / 0.5 = 120 K and 60 / 6 = 10 K. Cold they warm by `Q / C`. Past 350 °C half their friction is gone, and cold
/// again they have kept the glaze: 0.7.
#[test]
fn discs_in_oil_settle_over_the_air_and_glaze_past_their_limit() {
    let spec = OilDiscSpec {
        steel: JoulesPerKelvin::new(20e3),
        oil: JoulesPerKelvin::new(100e3),
        passes: WattsPerKelvin::new(6e3),
        cools: WattsPerKelvin::new(500.0),
    };
    let (air, dt) = (Kelvin::from_celsius(20.0).unwrap(), Seconds::new(0.1));
    let mut discs = OilDiscs::new(spec, air);
    for _ in 0..100 {
        discs.step(Joules::new(60e3 * 0.1), air, dt);
    }
    // Ten seconds in, 600 kJ are in 120 kJ/K, less the little that the housing has lost.
    let held = 20e3 * (discs.faces().value() - air.value()) + 100e3 * (discs.bath().value() - air.value());
    assert!((held / 600e3 - 1.0).abs() < 0.03 && !discs.warns(), "{held} J");
    for _ in 0..30_000 {
        discs.step(Joules::new(60e3 * 0.1), air, dt);
    }
    let (faces, bath) = (discs.faces().to_celsius(), discs.bath().to_celsius());
    assert!((bath - 140.0).abs() < 0.1 && (faces - 150.0).abs() < 0.1 && discs.warns(), "{faces} over {bath}");
    assert!(discs.grip() > 0.999 && !discs.glazed());
    let mut burnt = OilDiscs::new(spec, Kelvin::from_celsius(350.0).unwrap());
    burnt.step(Joules::ZERO, Kelvin::from_celsius(350.0).unwrap(), dt);
    assert!((burnt.grip() - 0.5).abs() < 1e-3 && burnt.glazed(), "{}", burnt.grip());
    for _ in 0..60_000 {
        burnt.step(Joules::ZERO, air, dt);
    }
    assert!((burnt.grip() - 0.7).abs() < 1e-12);
}
