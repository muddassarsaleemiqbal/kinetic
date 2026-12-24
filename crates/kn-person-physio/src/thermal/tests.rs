//! PER-16: the cold wind and the heated cab, and the two-node model's flows against a hand calculation.

use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond, Seconds, SquareMeters, Watts};

use super::{Clothing, Medium, Surroundings, TwoNode, body_area, wbgt};

const MASS: Kilograms = Kilograms::new(80.0);

fn k(celsius: f64) -> Kelvin {
    Kelvin::from_celsius(celsius).unwrap_or(Kelvin::ABSOLUTE_ZERO)
}

fn gale() -> Surroundings {
    Surroundings {
        medium: Medium::Air,
        temperature: k(-10.0),
        radiant: k(-10.0),
        air_speed: MetersPerSecond::new(10.0),
        humidity: 0.8,
    }
}

/// Standing still: Pandolf's 1.5 W a kilogram.
const STANDING: Watts = Watts::new(120.0);

/// DuBois's area for the reference build is 1.956 m².
#[test]
fn dubois_area() {
    let a = body_area(MASS, Meters::new(1.755)).value();
    assert!((a - 1.956).abs() < 0.001, "{a}");
}

/// The first second out of the neutral state in the gale, by hand: h_c = 8.6 · 10^0.53 = 29.09, f_cl = 1.12,
/// R_cl = 0.124, operative −10 °C, so the dry loss is 43.7 K over 0.124 + 1 / (1.12 · 33.79) = 0.1504, 290.6 W/m²;
/// core to skin (5.28 + 1.163 · 6.3) · 3.1 = 39.08 W/m²; sweat is nil and diffusion 6 % of E_max.
#[test]
fn first_second_by_hand() {
    let area = body_area(MASS, Meters::new(1.755));
    let mut b = TwoNode::neutral();
    let ex = b.step((area, MASS), STANDING, Watts::new(0.0), &gale(), Clothing::WORKWEAR, Seconds::new(1.0));
    let a = area.value();
    let h_c = 8.6 * kn_math::det::pow(10.0, 0.53);
    let r_total = 0.124 + 1.0 / (1.12 * (h_c + 4.7));
    let dry = 43.7 / r_total;
    let p_sat = |t: f64| 0.133_322 * kn_math::det::exp(18.6686 - 4_030.183 / (t + 235.0));
    let p_a = 0.8 * p_sat(-10.0);
    let e_max = (p_sat(33.7) - p_a) / (0.124 / (16.5 * 0.45) + 1.0 / (1.12 * 16.5 * h_c));
    let to_skin = (5.28 + 1.163 * 6.3) * 3.1;
    let skin = 33.7 + (to_skin - dry - 0.06 * e_max) * a / (0.1 * 80.0 * 0.97 * 3_600.0);
    assert!((ex.dry.value() - dry * a).abs() < 1e-9, "{} {}", ex.dry.value(), dry * a);
    assert!((b.skin().to_celsius() - skin).abs() < 1e-9, "{} {skin}", b.skin().to_celsius());
}

/// Runs `seconds` of the body in `around` and returns the skin each second.
fn run(b: &mut TwoNode, around: &Surroundings, clothing: Clothing, seconds: u32) -> Vec<f64> {
    let area = body_area(MASS, Meters::new(1.755));
    (0..seconds)
        .map(|_| {
            b.step((area, MASS), STANDING, Watts::new(0.0), around, clothing, Seconds::new(1.0));
            b.skin().to_celsius()
        })
        .collect()
}

/// PER-16: 10 min standing in −10 °C and a 10 m/s wind in workwear takes the skin below 30 °C (the cold cue); in a
/// +20 °C cab the skin then warms monotonically and the cue clears. Gagge's shivering needs a cold core as well as a
/// cold skin, and ten minutes leave the core at 36.8 °C, so none yet.
#[test]
fn per_16_cold_wind_then_heated_cab() {
    let mut b = TwoNode::neutral();
    let out = run(&mut b, &gale(), Clothing::WORKWEAR, 600);
    let below = out.iter().position(|t| *t < 30.0).map(|i| i + 1);
    eprintln!(
        "outdoors: below 30 °C after {below:?} s; after 600 s skin {:.2} °C, core {:.2} °C, shiver {:.1} W/m²",
        b.skin().to_celsius(),
        b.core().to_celsius(),
        b.shivering()
    );
    assert!(b.cold() && below.is_some());
    assert!(b.shivering() >= 0.0);
    let cab = Surroundings::still_air(k(20.0));
    let inside = run(&mut b, &cab, Clothing::WORKWEAR, 7_200);
    let mut last = out.last().copied().unwrap_or(0.0);
    for t in &inside {
        assert!(*t >= last - 1e-12, "{t} after {last}");
        last = *t;
    }
    let warm = inside.iter().position(|t| *t >= 30.0).map(|i| i + 1);
    eprintln!("in the cab: above 30 °C after {warm:?} s, skin {:.2} °C after 2 h", last);
    assert!(warm.is_some() && !b.cold());
}

/// A comfortable room keeps the body near neutral for an hour: 22 °C, still air, workwear, standing.
#[test]
fn neutral_room_stays_neutral() {
    let mut b = TwoNode::neutral();
    run(&mut b, &Surroundings::still_air(k(22.0)), Clothing::WORKWEAR, 3_600);
    let (skin, core) = (b.skin().to_celsius(), b.core().to_celsius());
    eprintln!("an hour at 22 °C: skin {skin:.2} °C, core {core:.2} °C");
    assert!((32.0..34.5).contains(&skin) && (36.5..37.1).contains(&core));
    assert!(!b.cold() && b.shivering() == 0.0);
}

/// Water cools much faster than air of the same temperature, and soaked clothing faster than dry.
#[test]
fn water_and_wet_clothing() {
    let air = Surroundings::still_air(k(8.0));
    let water = Surroundings { medium: Medium::Water, ..air };
    let (mut a, mut w) = (TwoNode::neutral(), TwoNode::neutral());
    run(&mut a, &air, Clothing::WORKWEAR, 120);
    run(&mut w, &water, Clothing { wetness: 1.0, ..Clothing::WORKWEAR }, 120);
    eprintln!("2 min at 8 °C: air {:.2} °C, water {:.2} °C", a.skin().to_celsius(), w.skin().to_celsius());
    assert!(w.skin().to_celsius() < a.skin().to_celsius() - 1.0);
    let (mut dry, mut wet) = (TwoNode::neutral(), TwoNode::neutral());
    run(&mut dry, &gale(), Clothing::WORKWEAR, 300);
    run(&mut wet, &gale(), Clothing { wetness: 1.0, ..Clothing::WORKWEAR }, 300);
    assert!(wet.skin().to_celsius() < dry.skin().to_celsius());
    assert!((Clothing { wetness: 1.0, ..Clothing::WORKWEAR }.effective() - 0.44).abs() < 1e-12);
}

/// Wet through at 5 °C in 10 m/s, workwear stands at the temperature the skin's heat and the air's agree on: the skin
/// gives it `(33.7 − T) / 0.068`, the air takes `1.066 × (29.1 + 4.7) (T − 5)` dry and `1.066 × 16.5 × 29.1 (p(T) −
/// 0.70)` with the water, which meet at 8.86 °C: 364 W/m² off the skin, 225 of it with the water, against 191 dry.
#[test]
fn wet_clothes_in_a_wind_stand_near_the_air() {
    let rain = Surroundings { temperature: k(5.0), radiant: k(5.0), humidity: 0.8, ..gale() };
    let off = |wetness: f64| {
        let body = (SquareMeters::new(1.0), Kilograms::new(41.0));
        let worn = Clothing { wetness, ..Clothing::WORKWEAR };
        let e = TwoNode::neutral().step(body, Watts::new(58.2), Watts::new(0.0), &rain, worn, Seconds::new(0.01));
        [e.dry.value(), e.drying.value()]
    };
    let ([dry, none], [wet, drying]) = (off(0.0), off(1.0));
    eprintln!("dry {dry:.0} W/m², wet {wet:.0}, of which the water takes {drying:.0}");
    assert!((dry / 191.0 - 1.0).abs() < 0.02 && none == 0.0);
    assert!((wet / 364.0 - 1.0).abs() < 0.02 && (drying / 225.0 - 1.0).abs() < 0.02);
}

/// Heavy work in hot, humid sun: the body sweats and the core warms; ISO 7243's WBGT from its readings.
#[test]
fn heat_and_wbgt() {
    let hot = Surroundings {
        medium: Medium::Air,
        temperature: k(33.0),
        radiant: k(45.0),
        air_speed: MetersPerSecond::new(0.5),
        humidity: 0.6,
    };
    let area = body_area(MASS, Meters::new(1.755));
    let mut b = TwoNode::neutral();
    let mut ex = super::Exchange::default();
    for _ in 0..1_200 {
        ex = b.step((area, MASS), Watts::new(600.0), Watts::new(0.0), &hot, Clothing::WORKWEAR, Seconds::new(1.0));
    }
    eprintln!("20 min of 600 W: core {:.2} °C, evaporating {:.0} W", b.core().to_celsius(), ex.evaporation.value());
    assert!(b.core().to_celsius() > 37.0 && ex.evaporation.value() > 100.0);
    let w = wbgt(k(25.0), k(40.0), k(30.0), true).to_celsius();
    assert!((w - (0.7 * 25.0 + 0.2 * 40.0 + 0.1 * 30.0)).abs() < 1e-9);
}
