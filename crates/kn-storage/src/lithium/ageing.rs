//! Lithium-ion ageing (`machines-storage.md` §2.2): calendar fade, cycle fade and cold-charge lithium plating, with
//! the cell's resistance growing as its capacity fades.
//!
//! The laws are Schmalstieg, Käbitz, Ecker & Sauer, "A holistic aging model for Li(NiMnCo)O₂ based 18650 lithium-ion
//! batteries", *J. Power Sources* 257, 2014, eqs. (21)–(24), with their constants (read where two open papers print
//! them: *Energies* 13(18):4742, and *Applied Sciences* 10(15):5330, both 2020):
//!
//! ```text
//! calendar  ΔQ = α t^0.75,   α = (7.543 V − 23.75) · 10⁶ · e^(−6976 / T)       t in days
//! cycle     ΔQ = β √Q,       β = 7.348·10⁻³ (V̄ − 3.667)² + 7.60·10⁻⁴ + 4.081·10⁻³ ΔDOD   Q in Ah of a 2.05 Ah cell
//! ```
//!
//! Both are integrated by *equivalent time*: a cell that has faded `ΔQ` under the old stress is given the time (or
//! throughput) that would have faded it as much under the new, and goes on from there. Under constant stress this is
//! the closed form exactly, however the time is cut, so a time skip of a year is one call (§5.3). Other chemistries
//! scale NMC's laws, and read their stress voltage as NMC's at the same state of charge (`docs/decisions.md` §187).
//!
//! Plating: charging faster than `I_lim(T)` plates lithium, losing a share of the excess charge for good.

use crate::cell::{Chemistry, fitted};

/// The capacity, Ah, of the cell Schmalstieg's cycle law was fitted to.
const REFERENCE_AH: f64 = 2.05;

/// How often an ageing cell folds its gathered stress into its fade, s.
pub const PERIOD: f64 = 1.0;

/// A chemistry's ageing law.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ageing {
    /// The calendar law's scale on Schmalstieg's NMC law.
    pub calendar: f64,
    /// The cycle law's scale on Schmalstieg's.
    pub cycle: f64,
    /// The depth of discharge assumed for the cycle law (cycles are not counted).
    pub depth: f64,
    /// The temperature, K, at which the allowed charge current is half a C-rate; it is zero 5 K below and
    /// rises by 0.1 C a kelvin above, to 2 C.
    pub plating: f64,
    /// The share of charge pushed in past the limit that plates and is lost.
    pub plated: f64,
    /// Resistance growth per unit of capacity fade.
    pub growth: f64,
    /// The most capacity it can lose.
    pub floor: f64,
}

/// The ageing law of `chemistry` (lead-acid has none), its scales set on measured cells (`docs/decisions.md` §850): LFP's
/// calendar on three makes, between which it is four times apart, its cycles on Naumann and others' law, LTO's cycles on Stroe and others'
/// 13 Ah cells before their late fall. No measured calendar was found for LTO. Resistance grows about twice as fast as capacity fades by
/// Schmalstieg's own resistance law (2.1 times on the shelf, 1.4 to 2 times over 1,000 to 2,000 Ah), and 1.6 times in LFP.
#[must_use]
pub const fn ageing(chemistry: Chemistry) -> Option<Ageing> {
    let (calendar, cycle, plating) = match chemistry {
        Chemistry::LeadAcid => return None,
        Chemistry::Nmc => (1.0, 1.0, 273.15),
        Chemistry::Lfp => (0.7, 0.3, 273.15),
        Chemistry::Lto => (0.1, 0.1, 243.15),
    };
    Some(Ageing { calendar, cycle, depth: 0.5, plating, plated: 0.1, growth: 2.0, floor: 0.9 })
}

impl Ageing {
    /// The calendar fade coefficient `α` (per day^0.75) at stress voltage `v` (V) and temperature `t` (K).
    fn alpha(&self, v: f64, t: f64) -> f64 {
        let k = kn_math::det::max(7.543 * v - 23.75, 0.0);
        self.calendar * k * 1.0e6 * kn_math::det::exp(-6976.0 / t)
    }

    /// The cycle fade coefficient `β` (per √Ah) at mean stress voltage `v` (V).
    fn beta(&self, v: f64) -> f64 {
        let d = v - 3.667;
        self.cycle * (7.348e-3 * d * d + 7.60e-4 + 4.081e-3 * self.depth)
    }

    /// The charge current, A, a cell of `amp_hours` takes at `t` (K) without plating.
    #[must_use]
    pub fn charge_limit(&self, amp_hours: f64, t: f64) -> f64 {
        amp_hours * kn_math::det::clamp(0.5 + 0.1 * (t - self.plating), 0.0, 2.0)
    }
}

/// One cell's age: its calendar, cycle and plating fade, and the stress it has gathered since it last aged.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Aged {
    calendar: f64,
    cycle: f64,
    plated: f64,
    elapsed: f64,
    heat: f64,
    amp_hours: f64,
    excess: f64,
}

impl Aged {
    /// Gathers one step of `dt` seconds at temperature `t` (K, held inside [`crate::cell::FITTED`] like every
    /// temperature law) carrying `current` (A, discharge positive) in a cell
    /// of `amp_hours`; true once a [`PERIOD`] has gathered and [`Self::age`] is due.
    pub fn gather(&mut self, law: &Ageing, amp_hours: f64, t: f64, current: f64, dt: f64) -> bool {
        self.elapsed += dt;
        self.heat += fitted(t) * dt;
        self.amp_hours += current.abs() * dt / 3600.0;
        self.excess += kn_math::det::max(-current - law.charge_limit(amp_hours, t), 0.0) * dt / 3600.0;
        self.elapsed >= PERIOD
    }

    /// Folds the gathered stress into its fade at stress voltage `v` (V, NMC's at its state of charge), in a cell of
    /// `amp_hours`; returns its capacity fade and resistance growth.
    pub fn age(&mut self, law: &Ageing, amp_hours: f64, v: f64) -> (f64, f64) {
        if self.elapsed > 0.0 {
            let t = self.heat / self.elapsed;
            self.calendar = advance(self.calendar, law.alpha(v, t), 0.75, self.elapsed / 86_400.0);
            self.cycle = advance(self.cycle, law.beta(v), 0.5, self.amp_hours * REFERENCE_AH / amp_hours);
            self.plated += law.plated * self.excess / amp_hours;
        }
        self.elapsed = 0.0;
        self.heat = 0.0;
        self.amp_hours = 0.0;
        self.excess = 0.0;
        let fade = self.fade(law);
        (fade, 1.0 + law.growth * fade)
    }

    /// Its capacity fade, a fraction.
    #[must_use]
    pub fn fade(&self, law: &Ageing) -> f64 {
        kn_math::det::min(self.calendar + self.cycle + self.plated, law.floor)
    }

    /// Its calendar, cycle and plating fade.
    #[must_use]
    pub const fn parts(&self) -> (f64, f64, f64) {
        (self.calendar, self.cycle, self.plated)
    }
}

/// `y = a x^z` advanced by `dx` from where `y` stands: the equivalent `x` that gives `y` at `a`, plus `dx`.
fn advance(y: f64, a: f64, z: f64, dx: f64) -> f64 {
    if a <= 0.0 || dx <= 0.0 {
        return y;
    }
    let x = kn_math::det::pow(y / a, 1.0 / z);
    a * kn_math::det::pow(x + dx, z)
}

#[cfg(test)]
mod tests {
    use super::{Aged, PERIOD, ageing};
    use crate::cell::Chemistry;
    use crate::lithium::stress;

    /// Under constant stress the equivalent-time step is the closed form, however the time is cut: a day of one-second
    /// periods, and the same day in one call, both give `α t^0.75` to 1e-9.
    #[test]
    fn calendar_fade_is_the_closed_form_however_it_is_cut() {
        let Some(law) = ageing(Chemistry::Nmc) else { unreachable!() };
        let t: f64 = 273.15 + 50.0;
        let want = (7.543 * 4.1 - 23.75) * 1.0e6 * (-6976.0 / t).exp();
        let mut stepped = Aged::default();
        for _ in 0..86_400 {
            stepped.gather(&law, 5.0, t, 0.0, PERIOD);
            stepped.age(&law, 5.0, 4.1);
        }
        let mut once = Aged::default();
        once.gather(&law, 5.0, t, 0.0, 86_400.0);
        once.age(&law, 5.0, 4.1);
        assert!((stepped.parts().0 - want).abs() < 1e-9 * want, "{} vs {want}", stepped.parts().0);
        assert!((once.parts().0 - want).abs() < 1e-12);
        let mut year = Aged::default();
        year.gather(&law, 5.0, t, 0.0, 365.0 * 86_400.0);
        let (fade, growth) = year.age(&law, 5.0, 4.1);
        assert!((fade - want * 365.0_f64.powf(0.75)).abs() < 1e-12 && (growth - 1.0 - 2.0 * fade).abs() < 1e-12);
        println!(
            "ageing: NMC at 4.1 V and 50 °C fades {:.2} % in a day, {:.1} % in a year",
            100.0 * want,
            100.0 * fade
        );
    }

    /// The cycle law by throughput: 1000 Ah through a 2.05 Ah cell at 3.7 V mean fades `β √1000`; a 5 Ah cell needs
    /// 5/2.05 times the throughput to fade as much.
    #[test]
    fn cycle_fade_follows_the_root_of_throughput() {
        let Some(law) = ageing(Chemistry::Nmc) else { unreachable!() };
        let beta = 7.348e-3 * (3.7_f64 - 3.667).powi(2) + 7.60e-4 + 4.081e-3 * 0.5;
        let mut aged = Aged::default();
        for _ in 0..1000 {
            aged.gather(&law, 5.0, 298.15, 5.0 * 3600.0 / 2.05, 1.0);
            aged.age(&law, 5.0, 3.7);
        }
        let want = beta * 1000.0_f64.sqrt();
        assert!((aged.parts().1 - want).abs() < 1e-9 * want, "{} vs {want}", aged.parts().1);
    }

    /// Measured cells on the shelf and in use: LFP stored 30 months at 70 % (two makes) and to 20 % lost at 50 % (Sui and others,
    /// *Energies* 14:1732, 2021), each within two and a half times and right on the mean; LFP worked 1,000 full cycles half deep at
    /// 1 C, 5.5 % (Naumann and others, *J. Power Sources* 451, 2020, their law as *Batteries* 12(2):56 prints it); LTO worked
    /// 3,000, under 4 % (Stroe and others, Aalborg).
    #[test]
    fn measured_cells_fade_as_much() {
        let lfp = ageing(Chemistry::Lfp).unwrap();
        let shelf = |c: f64, z: f64, months: f64| {
            let mut cell = Aged::default();
            cell.gather(&lfp, 3.0, 273.15 + c, 0.0, months * 30.4 * 86_400.0);
            cell.age(&lfp, 3.0, stress(z)).0
        };
        let mut off = 1.0;
        for (c, z, months, lost) in [
            (20.0, 0.7, 30.0, 0.0133),
            (35.0, 0.7, 30.0, 0.0533),
            (20.0, 0.7, 30.0, 0.064),
            (35.0, 0.7, 30.0, 0.10),
            (55.0, 0.5, 13.0, 0.20),
            (47.5, 0.5, 26.0, 0.20),
        ] {
            let ratio = shelf(c, z, months) / lost;
            println!("LFP {months} months at {c} °C: {:.1} % for {:.1} %", 100.0 * ratio * lost, 100.0 * lost);
            assert!((0.4..2.5).contains(&ratio), "{c} °C: {ratio}");
            off *= ratio;
        }
        assert!((off.powf(1.0 / 6.0) - 1.0).abs() < 0.1, "on the mean {}", off.powf(1.0 / 6.0));
        let worked = |kind: Chemistry, cycles: f64| {
            let law = ageing(kind).unwrap();
            let mut cell = Aged::default();
            cell.gather(&law, 1.0, 298.15, 2.0 * cycles * 3600.0, 1.0);
            cell.age(&law, 1.0, 3.7);
            cell.parts().1
        };
        let naumann = 0.01 * (0.0630 + 0.0971) * (4.0253 * (0.5_f64 - 0.6).powi(3) + 1.0923) * 1000.0_f64.sqrt();
        assert!((worked(Chemistry::Lfp, 1000.0) / naumann - 1.0).abs() < 0.05, "{naumann}");
        let titanate = worked(Chemistry::Lto, 3000.0);
        assert!((0.02..0.04).contains(&titanate), "{titanate}");
    }

    /// Plating: an hour's charge at 1 C plates nothing at 25 °C and loses a share of what exceeds the limit at −10 °C
    /// (the limit is zero there, so 10 % of the whole charge).
    #[test]
    fn cold_fast_charge_plates_lithium() {
        let Some(law) = ageing(Chemistry::Nmc) else { unreachable!() };
        let charge = |t: f64| {
            let mut aged = Aged::default();
            for _ in 0..3600 {
                aged.gather(&law, 5.0, t, -5.0, 1.0);
                aged.age(&law, 5.0, 3.7);
            }
            aged.parts().2
        };
        assert!(charge(298.15) == 0.0);
        assert!((charge(263.15) - 0.1).abs() < 1e-9, "{}", charge(263.15));
        assert!((law.charge_limit(5.0, 278.15) - 5.0).abs() < 1e-12);
    }
}
