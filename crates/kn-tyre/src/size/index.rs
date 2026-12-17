//! The load index and speed symbol tables (ISO 4000-1:2024 Annex; ISO 4209-1:2023; ETRTO Standards Manual).
//!
//! The load-index table is a geometric series rounded by the standard's rules, and it repeats exactly tenfold every 80
//! indices: LI 80–159 run 450–4,375 kg in whole kilograms, LI 0–79 are the same figures over ten (45, 46.2, 47.5 …),
//! LI 160–239 the same times ten (4,500, 4,625 …). So 80 mantissas give the whole table, LI 0–279, exactly.

use kn_units::{Kilograms, MetersPerSecond};

/// LI 80–159, kg.
const MANTISSA: [u16; 80] = [
    450, 462, 475, 487, 500, 515, 530, 545, 560, 580, // 80–89
    600, 615, 630, 650, 670, 690, 710, 730, 750, 775, // 90–99
    800, 825, 850, 875, 900, 925, 950, 975, 1000, 1030, // 100–109
    1060, 1090, 1120, 1150, 1180, 1215, 1250, 1285, 1320, 1360, // 110–119
    1400, 1450, 1500, 1550, 1600, 1650, 1700, 1750, 1800, 1850, // 120–129
    1900, 1950, 2000, 2060, 2120, 2180, 2240, 2300, 2360, 2430, // 130–139
    2500, 2575, 2650, 2725, 2800, 2900, 3000, 3075, 3150, 3250, // 140–149
    3350, 3450, 3550, 3650, 3750, 3875, 4000, 4125, 4250, 4375, // 150–159
];

/// The rated load of load index `index`, 0–279.
#[must_use]
pub fn load_index(index: u16) -> Option<Kilograms> {
    if index > 279 {
        return None;
    }
    let m = *MANTISSA.get(usize::from(index % 80))?;
    let scale = match index / 80 {
        0 => 0.1,
        1 => 1.0,
        2 => 10.0,
        3 => 100.0,
        _ => return None,
    };
    Some(Kilograms::new(f64::from(m) * scale))
}

/// The speed a speed symbol rates, km/h converted: `A1`–`A8`, `B`–`Y`. `Z` (over 240 km/h, an old marking) reads as
/// 240.
#[must_use]
pub fn speed_symbol(symbol: &str) -> Option<MetersPerSecond> {
    let kmh = match symbol {
        "A1" => 5.0,
        "A2" => 10.0,
        "A3" => 15.0,
        "A4" => 20.0,
        "A5" => 25.0,
        "A6" => 30.0,
        "A7" => 35.0,
        "A8" => 40.0,
        "B" => 50.0,
        "C" => 60.0,
        "D" => 65.0,
        "E" => 70.0,
        "F" => 80.0,
        "G" => 90.0,
        "J" => 100.0,
        "K" => 110.0,
        "L" => 120.0,
        "M" => 130.0,
        "N" => 140.0,
        "P" => 150.0,
        "Q" => 160.0,
        "R" => 170.0,
        "S" => 180.0,
        "T" => 190.0,
        "U" => 200.0,
        "H" => 210.0,
        "V" => 240.0,
        "Z" => 240.0,
        "W" => 270.0,
        "Y" => 300.0,
        _ => return None,
    };
    Some(MetersPerSecond::new(kmh / 3.6))
}
