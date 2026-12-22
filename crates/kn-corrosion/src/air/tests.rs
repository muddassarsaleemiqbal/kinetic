use super::*;

fn air(celsius: f64, humidity: f64, salt: f64) -> Air {
    Air {
        temperature: Kelvin::new(FREEZING + celsius).unwrap(),
        humidity,
        sulphur: TOWN,
        salt: KilogramsPerSquareMeterSecond::new(salt / DAILY),
    }
}

/// By hand at 10 °C: 8.6 mg/(m²·d) of sulphur at 100 % humidity is `1.77 · 8.6^0.52 · e²` = 40.04 µm a year, C3's 40; at
/// 60 % it is 17.99, C2; and 137 mg/(m²·d) of chloride at 80 % adds `0.102 · 137^0.62 · e^3.04` = 45.03 to 26.84, C4.
#[test]
fn iso_9223s_dose_response_puts_the_air_in_the_designs_classes() {
    for (sample, rate, class) in [
        (air(10.0, 1.0, 0.0), 40.04, Class::C3),
        (air(10.0, 0.6, 0.0), 17.99, Class::C2),
        (air(10.0, 0.8, 137.0), 71.87, Class::C4),
    ] {
        let got = sample.steel_rate().value() * 1e6;
        assert!((got / rate - 1.0).abs() < 2e-3, "{got} µm against {rate}");
        assert_eq!(sample.class(), class);
    }
    // A hard frost all but stops it, and a tropical surf line is extreme.
    assert_eq!(air(-20.0, 0.9, 0.0).class(), Class::C1);
    assert_eq!(air(28.0, 0.9, 600.0).class(), Class::CX);
}
