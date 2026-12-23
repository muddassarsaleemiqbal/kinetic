//! Aluminium in a fire (`damage-wear-impacts.md` §7.2): it is soft long before steel is, and stays soft.
//!
//! **Hot.** Torić, Brnić, Boko, Brčić, Burgess and Uzelac, "Experimental Analysis of the Behaviour of Aluminium Alloy EN 6082AW T6 at High Temperature", *Metals* 7(4):126, 2017 (CC BY 4.0), table 1: bars held half an
//! hour at each temperature and pulled. At 200 °C they keep two thirds of their 0.2 % strength and at 300 °C a fifth, where steel has lost nothing. Between their temperatures it is taken straight, and from the last, 350 °C, straight to
//! nothing at [`MELTS`].
//!
//! **After.** A 6000 alloy owes its strength to what was baked into it at some 180 °C; hotter than that it is overaged, and cold again it has not come back: 0.99 of its strength from 200 °C, 0.35 from 300 and 0.16 from 400
//! (Gkantou, Cabrera, Bock and Theofanous, *Thin-Walled Structures* 224:114686, 2026 (CC BY 4.0), table 1, half an hour each).
//!
//! Both take half an hour at a heat; a quicker fire leaves it somewhat stronger than this.

use kn_units::Kelvin;

/// 6082-T6 pulled hot: °C, and the shares it keeps of its 0.2 % strength, 288.0 MPa, and of its modulus, 71.0 GPa.
const HOT: [(f64, f64, f64); 7] = [
    (20.0, 1.0, 1.0),
    (100.0, 278.4 / 288.0, 70.0 / 71.0),
    (150.0, 243.3 / 288.0, 65.0 / 71.0),
    (200.0, 190.4 / 288.0, 65.0 / 71.0),
    (250.0, 107.5 / 288.0, 63.4 / 71.0),
    (300.0, 58.2 / 288.0, 48.0 / 71.0),
    (350.0, 19.5 / 288.0, 24.0 / 71.0),
];
/// The same pulled cold once it has been that hot, of its 265 MPa.
const AFTER: [(f64, f64, f64); 4] =
    [(20.0, 1.0, 1.0), (200.0, 263.0 / 265.0, 1.0), (300.0, 93.0 / 265.0, 1.0), (400.0, 43.0 / 265.0, 1.0)];
/// Where 6082 begins to melt, °C (about its solidus).
const MELTS: f64 = 575.0;

/// Its density, kg/m³, its specific heat about 200 °C, J/(kg·K), and how black a sooted sheet of it is (an estimate: clean, it is 0.05 to 0.3).
pub const DENSITY: f64 = 2_700.0;
/// See [`DENSITY`].
pub const HEAT: f64 = 960.0;
/// See [`DENSITY`].
pub const EMISSIVITY: f64 = 0.6;

/// `rows` read at `celsius`, straight between them, its first row's below it and its last row's past it.
fn read(rows: &[(f64, f64, f64)], celsius: f64) -> (f64, f64) {
    let mut below: Option<&(f64, f64, f64)> = None;
    for row in rows {
        if celsius <= row.0 {
            let Some(b) = below else { return (row.1, row.2) };
            let s = (celsius - b.0) / (row.0 - b.0);
            return (b.1 + s * (row.1 - b.1), b.2 + s * (row.2 - b.2));
        }
        below = Some(row);
    }
    below.map_or((0.0, 0.0), |b| (b.1, b.2))
}

/// The shares of its cold yield strength and modulus it has at `now`, once it has been as hot as `hottest`.
#[must_use]
pub fn keeps(now: Kelvin, hottest: Kelvin) -> [f64; 2] {
    let (celsius, was) = (now.to_celsius(), hottest.to_celsius());
    let (hot, stiff) = read(&HOT, celsius);
    // Straight to nothing from the last test to where it melts.
    let last = HOT.last().map_or(0.0, |r| r.0);
    let left = ((MELTS - celsius) / (MELTS - last)).clamp(0.0, 1.0);
    let (after, _) = read(&AFTER, was);
    [(hot * left).min(after), stiff * left]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(c: f64) -> Kelvin {
        Kelvin::from_celsius(c).unwrap()
    }

    /// Torić's bars, the middles between them, and Gkantou's cold again.
    #[test]
    fn it_softens_early_and_stays_soft() {
        let hot = |c: f64| keeps(at(c), at(c));
        assert!((hot(200.0)[0] - 0.661).abs() < 1e-3 && (hot(300.0)[0] - 0.202).abs() < 1e-3);
        assert!((hot(275.0)[0] - 0.5 * (107.5 + 58.2) / 288.0).abs() < 1e-12);
        assert!((hot(350.0)[1] - 24.0 / 71.0).abs() < 1e-12 && hot(600.0) == [0.0; 2]);
        let cold = keeps(at(20.0), at(300.0));
        assert!((cold[0] - 93.0 / 265.0).abs() < 1e-12 && (cold[1] - 1.0).abs() < 1e-12, "{cold:?}");
        // Once as hot, it is no weaker at that heat than the hot test has it.
        assert!((keeps(at(300.0), at(300.0))[0] - hot(300.0)[0]).abs() < 1e-12);
    }
}
