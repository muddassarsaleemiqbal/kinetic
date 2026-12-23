//! What a sheet of ice on water bears: a plate on an elastic bed, the bed being the water's own lift.
//!
//! - **It sags** under a load `P` as `w = −P l² kei(r/l) / (2π D)`, `D = E h³ / 12 (1 − ν²)` and `l = (D / ρ g)^¼`, and bends by
//!   `(1 + ν) P ker(r/l) / 4π` at `r` from it, the mean of the moments along and across (H. Hertz 1884; M. Wyman, *Can. J. Research* A28, 1950). Loads add,
//!   so a lorry's wheels bend it together. Under a wheel itself `r` is Westergaard's `b = √(1.6 a² + h²) − 0.675 h` for its footprint `a` (1926).
//! - **It breaks** where that stress passes fresh ice's bending strength, 1.76 MPa (G. W. Timco and S. O'Brien, *Cold Regions Science and
//!   Technology* 22, 1994, their fit with no brine), and cracks to be heard from half of that. L. W. Gold's rule for driving on ice, `P = A h²` with
//!   `A` 3.5 kg/cm² (*Canadian Geotechnical Journal* 8, 1971), comes out at 0.4 of the strength.
//! - **Under a load left standing** it creeps, bending on for hours; [`crate::creep`] has that, and gives the share of its stiffness it has
//!   left as `soft` here.
//! - **Beside a hole** it is a plate's edge and bends some twice as much (Westergaard's edge formula against his interior one).
//! - **A moving load** drives a wave in the water under it. At the speed that the slowest wave of ice and water together goes,
//!   `2 (D g³ / 27 ρ)^⅛` over deep water and no more than `√(g H)` over shallow, the sheet bends over twice as far as under
//!   a standing load, and less past it (V. A. Squire and others, *Moving Loads on Ice Plates*, Kluwer 1996). The peak's shape here is that of
//!   a damped oscillator, 2.5 high: an estimate.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals};

use crate::creep::freeboard;

/// Standard gravity, m/s², and fresh water's density, kg/m³.
const G: f64 = 9.806_65;
const WATER: f64 = 1_000.0;
/// Ice's modulus as a sheet bends in seconds, an estimate between a crystal's 9 GPa and a slow bend's 4, and its Poisson's ratio.
const MODULUS: f64 = 7.0e9;
const POISSON: f64 = 0.33;
/// Its bending strength.
pub const STRENGTH: Pascals = Pascals::new(1.76e6);
/// The share of that from which it cracks without breaking.
pub const CRACKS: f64 = 0.5;
/// How much more it bends by a free edge, and the damping of the wave under a moving load that makes its peak 2.5.
const EDGE: f64 = 2.0;
const DAMPED: f64 = 0.2;
/// The Euler–Mascheroni constant.
const EULER: f64 = core::f64::consts::EULER_GAMMA;
/// Past this many characteristic lengths a load is not felt.
const FAR: f64 = 8.0;
/// The least share of its stiffness a sheet is taken to keep, however long a load stands on it.
const SOFTEST: f64 = 1e-3;
/// How many steps the edge of a pool on it is sought in.
const STEPS: u32 = 24;

/// A load on a sheet.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Load {
    /// Where it stands on the sheet, m.
    pub at: [f64; 2],
    /// Its weight there.
    pub force: Newtons,
    /// The radius of its footprint.
    pub foot: Meters,
}

/// A sheet of ice so thick over water so deep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sheet {
    /// Its thickness.
    pub thick: Meters,
    /// The water under it.
    pub deep: Meters,
    /// The share of its short-term bending stiffness it has left: 1 under a load that comes and goes in seconds, less under one that has
    /// stood on it (see [`crate::creep::softened`]).
    pub soft: f64,
}

/// Kelvin's functions of the second kind of order nought, `(ker x, kei x)`, by their power series (Abramowitz and Stegun 1964,
/// 9.9.10 and 9.9.12), good to `x` of ten.
fn kelvin(x: f64) -> [f64; 2] {
    let half = 0.5 * det::max(x, 1e-9);
    let (square, log) = (half * half, det::ln(half));
    // The terms `(x/2)^2n / (n!)²`: even ones are ber's, odd ones bei's, with signs + + − −.
    let (mut term, mut harmonic) = (1.0, 0.0);
    let (mut ber, mut bei, mut even, mut odd) = (0.0, 0.0, 0.0, 0.0);
    for n in 0..40_u32 {
        let sign = if n % 4 < 2 { 1.0 } else { -1.0 };
        let psi = harmonic - EULER;
        if n % 2 == 0 {
            ber += sign * term;
            even += sign * term * psi;
        } else {
            bei += sign * term;
            odd += sign * term * psi;
        }
        let next = f64::from(n + 1);
        harmonic += 1.0 / next;
        term *= square / (next * next);
    }
    let quarter = core::f64::consts::FRAC_PI_4;
    [-log * ber + quarter * bei + even, -log * bei - quarter * ber + odd]
}

impl Sheet {
    /// How stiff it is in bending, `E h³ / 12 (1 − ν²)`, N·m.
    fn stiff(&self) -> f64 {
        let h = det::max(self.thick.value(), 1e-4);
        let soft = det::clamp(self.soft, SOFTEST, 1.0);
        soft * MODULUS * h * h * h / (12.0 * (1.0 - POISSON * POISSON))
    }

    /// Its characteristic length: how far round a load it carries it.
    #[must_use]
    pub fn length(&self) -> Meters {
        Meters::new(det::sqrt(det::sqrt(self.stiff() / (WATER * G))))
    }

    /// How far it sags at `at` under `loads`.
    #[must_use]
    pub fn sag(&self, at: [f64; 2], loads: &[Load]) -> Meters {
        let l = self.length().value();
        let of = l * l / (core::f64::consts::TAU * self.stiff());
        let each = |load: &Load| -load.force.value() * of * kelvin(det::min(away(at, load.at) / l, FAR))[1];
        Meters::new(loads.iter().map(each).sum())
    }

    /// The greatest bending stress under the `n`th of `loads`, in the open sheet.
    #[must_use]
    pub fn stress(&self, n: usize, loads: &[Load]) -> Pascals {
        let Some(under) = loads.get(n) else { return Pascals::new(0.0) };
        let (h, l) = (det::max(self.thick.value(), 1e-4), self.length().value());
        let a = under.foot.value();
        let own = det::max(det::sqrt(1.6 * a * a + h * h) - 0.675 * h, 1e-3);
        let moment = |(k, load): (usize, &Load)| {
            let r = if k == n { own } else { det::max(away(under.at, load.at), own) };
            load.force.value() * kelvin(det::min(r / l, FAR))[0]
        };
        let sum: f64 = loads.iter().enumerate().map(moment).sum();
        Pascals::new(6.0 * (1.0 + POISSON) * det::max(sum, 0.0) / (4.0 * core::f64::consts::PI * h * h))
    }

    /// The speed at which a load on it raises the greatest wave.
    #[must_use]
    pub fn critical(&self) -> MetersPerSecond {
        let deep = 2.0 * det::pow(self.stiff() * G * G * G / (27.0 * WATER), 0.125);
        MetersPerSecond::new(det::min(deep, det::sqrt(G * det::max(self.deep.value(), 0.0))))
    }

    /// How many times over a load that goes at `speed` bends it.
    #[must_use]
    pub fn driven(&self, speed: MetersPerSecond) -> f64 {
        let r = speed.value().abs() / det::max(self.critical().value(), 1e-3);
        let (up, along) = (1.0 - r * r, 2.0 * DAMPED * r);
        1.0 / det::sqrt(up * up + along * along)
    }

    /// How much more it bends `clear` of a hole's edge: twice over at the edge, and no more past its characteristic length.
    #[must_use]
    pub fn edge(&self, clear: Meters) -> f64 {
        let share = det::clamp(clear.value() / self.length().value(), 0.0, 1.0);
        EDGE + (1.0 - EDGE) * share
    }

    /// Whether the water stands level with its top at `at`: it has sagged there as far as it stood out of the lake, so the lake comes up
    /// through its cracks and any hole.
    #[must_use]
    pub fn floods(&self, at: [f64; 2], loads: &[Load]) -> bool {
        self.sag(at, loads) >= freeboard(self.thick)
    }

    /// The weight of the pool lying over it round the `n`th of `loads`, once it has sagged that far: the pool is taken for a paraboloid as
    /// deep as the sag is past the freeboard and as wide as the sag reaches it, which is an estimate.
    #[must_use]
    pub fn pool(&self, n: usize, loads: &[Load]) -> Newtons {
        let Some(under) = loads.get(n) else { return Newtons::new(0.0) };
        let out = freeboard(self.thick).value();
        let deep = self.sag(under.at, loads).value() - out;
        if deep <= 0.0 {
            return Newtons::new(0.0);
        }
        let sunk = |r: f64| self.sag([under.at[0] + r, under.at[1]], loads).value() > out;
        let (mut inside, mut outside) = (0.0, FAR * self.length().value());
        for _ in 0..STEPS {
            let half = 0.5 * (inside + outside);
            if sunk(half) {
                inside = half;
            } else {
                outside = half;
            }
        }
        Newtons::new(0.5 * core::f64::consts::PI * inside * inside * deep * WATER * G)
    }
}

/// How far `a` is from `b`.
fn away(a: [f64; 2], b: [f64; 2]) -> f64 {
    det::hypot(a[0] - b[0], a[1] - b[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tables' values (Abramowitz and Stegun 1964, table 9.12).
    #[test]
    fn kelvins_functions_are_the_tables() {
        for (x, ker, kei) in [(1.0, 0.286_706, -0.494_995), (2.0, -0.041_665, -0.202_400), (5.0, -0.011_512, 0.011_188)]
        {
            let [a, b] = kelvin(x);
            assert!((a - ker).abs() < 2e-6 && (b - kei).abs() < 2e-6, "{x}: {a} {b}");
        }
    }

    /// A tonne at the middle of 0.3 m of ice sinks it `P / 8 √(ρ g D)`, 2.9 mm. Its stress is Westergaard's interior one, `0.275 (1 + ν) P / h² ·
    /// log₁₀(E h³ / k b⁴)`, which gives its load a quarter's more, to within that. Gold's rule leaves it under half its strength at any thickness.
    #[test]
    fn it_sags_and_bends_as_a_plate_on_water() {
        let sheet = Sheet { thick: Meters::new(0.3), deep: Meters::new(5.0), soft: 1.0 };
        let load = |force: f64| Load { at: [0.0, 0.0], force: Newtons::new(force), foot: Meters::new(0.3) };
        let d = 7.0e9 * 0.027 / (12.0 * (1.0 - 0.33 * 0.33));
        let sinks = 9_806.65 / (8.0 * (9_806.65_f64 * d).sqrt());
        let sag = sheet.sag([0.0, 0.0], &[load(9_806.65)]).value();
        assert!((sag / sinks - 1.0).abs() < 1e-6, "{sag} {sinks}");
        let b = (1.6 * 0.09 + 0.09_f64).sqrt() - 0.675 * 0.3;
        let westergaard = 0.275 * 1.33 * 9_806.65 / 0.09 * (7.0e9 * 0.027 / (9_806.65 * b.powi(4))).log10();
        let stress = sheet.stress(0, &[load(9_806.65)]).value();
        println!("{:.2} mm, {:.0} kPa against {:.0}", sag * 1e3, stress / 1e3, westergaard / 1e3);
        assert!((0.75..1.0).contains(&(stress / westergaard)));
        for thick in [0.1, 0.2, 0.4, 0.8] {
            let sheet = Sheet { thick: Meters::new(thick), ..sheet };
            let gold = 3.5 * 9.806_65 * 1e4 * thick * thick;
            let share = sheet.stress(0, &[load(gold)]) / STRENGTH;
            println!("{thick} m bears {:.1} t by Gold's rule, at {share:.2} of its strength", gold / 9_806.65);
            assert!((0.25..0.5).contains(&share), "{share}");
        }
    }

    /// Four wheels together bend it more than any alone, and the wave under a load is worst at some 40 km/h on 0.3 m of ice over
    /// deep water, at 14 over 1.5 m of it.
    #[test]
    fn wheels_add_and_a_wave_runs_with_them() {
        let sheet = Sheet { thick: Meters::new(0.3), deep: Meters::new(30.0), soft: 1.0 };
        let wheel = |x, z| Load { at: [x, z], force: Newtons::new(6_400.0), foot: Meters::new(0.1) };
        let four = [wheel(1.6, 0.85), wheel(1.6, -0.85), wheel(-1.6, 0.85), wheel(-1.6, -0.85)];
        let (alone, all) = (sheet.stress(0, &four[..1]), sheet.stress(0, &four));
        println!("{:.0} kPa alone, {:.0} with the rest", alone.value() / 1e3, all.value() / 1e3);
        assert!(all.value() > 1.3 * alone.value() && all.value() < 3.0 * alone.value());
        let kmh = |s: &Sheet| s.critical().value() * 3.6;
        assert!((36.0..42.0).contains(&kmh(&sheet)), "{}", kmh(&sheet));
        let shallow = Sheet { deep: Meters::new(1.5), ..sheet };
        assert!((kmh(&shallow) - 13.8).abs() < 0.1, "{}", kmh(&shallow));
        assert!((sheet.driven(sheet.critical()) - 2.5).abs() < 1e-9);
        assert!(sheet.driven(MetersPerSecond::new(2.0)) < 1.05 && sheet.driven(MetersPerSecond::new(25.0)) < 0.3);
    }
}
