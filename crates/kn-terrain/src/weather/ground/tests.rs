//! The topsoil's water and frost against hand calculations.

use super::*;

const DAY: f64 = 86_400.0;

/// A cell of `kind` half full, nothing on it.
fn half(kind: SoilKind) -> Cell {
    Cell { kind, moisture: 128, depths: Depths::default(), standing: 0, snow: SnowCover::default() }
}

/// `cell` after `days` of `degrees` C on the bare ground and nothing falling, a minute at a time.
fn left(mut cell: Cell, days: f64, degrees: f64) -> Cell {
    let skin = Kelvin::new(273.15 + degrees);
    let falls = Falls { rain: 0, evaporation: 0, skin, dt: Seconds::new(60.0) };
    let mut left = days * DAY;
    while left > 0.0 {
        cell = cell.weathered(&falls);
        left -= 60.0;
    }
    cell
}

/// The water in `cell`'s topsoil, nm, its pores 0.3 m of `pores`.
fn held(cell: &Cell, pores: f64) -> f64 {
    f64::from(cell.moisture) * (0.3 * pores * 1e9 / 255.0) + f64::from(cell.depths.damp)
}

/// 36 mm/h on dry sandy loam all goes in: its front draws `1.09 cm/h (1 + 0.1101 × 0.453 / 0.002)`, 78 533 nm/s; dry clay takes 6 343 of the
/// 10 000 nm that fall in a second. Wet through, sand passes on Rawls's 11.78 cm/h, 32 722 nm in a second, and no water is lost on the way.
#[test]
fn rain_soaks_in_as_fast_as_the_soil_drinks() {
    let rain = Falls { rain: 10_000, evaporation: 0, skin: None, dt: Seconds::new(1.0) };
    let dry = |kind| Cell { moisture: 0, ..half(kind) };
    let (loam, clay) = (dry(SoilKind::Loam).weathered(&rain), dry(SoilKind::Clay).weathered(&rain));
    assert!(loam.standing == 0 && loam.depths.damp == 10_000, "{loam:?}");
    assert!(
        clay.standing.abs_diff(3_657) <= 1 && clay.depths.damp.cast_unsigned() + clay.standing == 10_000,
        "{clay:?}"
    );
    let full = Cell { moisture: 255, ..half(SoilKind::Sand) };
    let still = Falls { rain: 0, ..rain };
    let lost = held(&full, 0.437) - held(&full.weathered(&still), 0.437);
    assert!((lost - 32_722.0).abs() < 2.0, "{lost}");
}

/// A wet loam under a week of rainless weather that would dry 5 mm of open water a day: it drains toward what it holds, 0.207 of its volume, and
/// dries under it, slower and slower, never past roots' last water, 0.095.
#[test]
fn wet_ground_dries_out_slower_and_slower() {
    let mut cell = Cell { moisture: 255, ..half(SoilKind::Loam) };
    let falls = Falls {
        rain: 0,
        evaporation: nanometres(MetersPerSecond::new(0.005 / 1440.0), Seconds::new(1.0)),
        skin: None,
        dt: Seconds::new(60.0),
    };
    let mut water = vec![0.453];
    for _ in 0..14 {
        for _ in 0..1440 {
            cell = cell.weathered(&falls);
        }
        water.push(held(&cell, 0.453) / 0.3e9);
    }
    println!("{water:?}");
    assert!(water.windows(2).all(|w| w[1] < w[0]) && water[14] > 0.095);
    // In the third week's straight fall each day takes a set share of what is left over 0.095.
    let share = |i: usize| (water[i + 1] - 0.095) / (water[i] - 0.095);
    assert!((share(12) / share(13) - 1.0).abs() < 0.01, "{} {}", share(12), share(13));
}

/// Ten days with the bare ground at −10 °C freeze a half-full sandy loam 0.628 m down: Stefan's `√(2 k ΔT t / L ρ θ)` with Johansen's 1.733 W/(m K) and
/// 0.227 of water. A day at 5 °C then thaws 0.126 m of it from the top, at 1.436 W/(m K). Under 20 cm of snow at 200 kg/m³ the same frost gets 6 cm.
#[test]
fn frost_follows_stefan_through_the_soil_and_the_snow() {
    let cold = left(half(SoilKind::Loam), 10.0, -10.0);
    let deep = f64::from(cold.depths.frozen) * 1e-9;
    assert!((deep - 0.628).abs() < 0.002 && cold.depths.frost_cm() == 63, "{deep} m");
    let thawed = left(cold, 1.0, 5.0);
    let top = f64::from(thawed.depths.thawed) * 1e-9;
    assert!((top - 0.126).abs() < 0.001 && thawed.depths.frozen == cold.depths.frozen, "{top} m");
    let snow = SnowCover { mm: 200, packing: 45, glaze: 0 };
    let under = left(Cell { snow, ..half(SoilKind::Loam) }, 10.0, -10.0);
    let frost = f64::from(under.depths.frozen) * 1e-9;
    assert!((frost - 0.0604).abs() < 0.002, "{frost} m");
}

/// Rain on frozen ground stands. Thawed 10 cm down, the ground takes some in and keeps it, for it cannot drain through the frost; the same rain on
/// ground without frost has all gone in and some of it on down in two days.
#[test]
fn a_thaw_over_frost_holds_its_water() {
    let rain = Falls { rain: 30_000_000, evaporation: 0, skin: None, dt: Seconds::new(1.0) };
    let still = Falls { rain: 0, dt: Seconds::new(60.0), ..rain };
    let run = |depths: Depths| {
        let mut cell = Cell { depths, ..half(SoilKind::Loam) }.weathered(&rain);
        for _ in 0..2 * 1440 {
            cell = cell.weathered(&still);
        }
        cell
    };
    let hard = run(Depths { frozen: 300_000_000, ..Depths::default() });
    assert!(hard.standing == 30_000_000 && hard.moisture == 128, "{hard:?}");
    let soft = run(Depths { frozen: 300_000_000, thawed: 100_000_000, damp: 0 });
    let free = run(Depths::default());
    println!("{soft:?} {free:?}");
    // The thawed third full and the rest at 0.207 of 0.453: 0.638 of its pores, 162.7 of 255.
    assert!(soft.moisture == 163 && soft.standing > 0 && free.standing == 0 && free.moisture < 180);
}
