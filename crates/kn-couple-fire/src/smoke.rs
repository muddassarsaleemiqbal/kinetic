//! The smoke off a field that burns (`damage-wear-impacts.md` §7.3): puffs that rise on the fire's own heat, lean with the wind, widen as they take in air, and hide what lies behind them.
//!
//! - **How much:** 8.3 g of particles to a kilogram of savanna and grass burnt (M. O. Andreae and P. Merlet, Global Biogeochem. Cycles 15, 2001), of which each gram hides 4.5 m² of
//!   whatever is behind it (the middle of what J. S. Reid et al., Atmos. Chem. Phys. 5, 2005, collect for such smoke in green light).
//! - **How high:** G. A. Briggs's bent-over plume, `1.6 (F x²)^⅓ / u` up after `x` along the wind with the heat's buoyancy flux `F`, until `49 F^⅝` m on, or `119 F^⅖` for a large one.
//! - **How wide:** 0.6 of its rise to its edge (Briggs's entrainment), and past that rise as a neutral open country's air spreads it, `0.08 x` and `0.06 x`, slower further on (his rural class D).

use core::f64::consts::{PI, SQRT_2, TAU};

use kn_math::{DVec3, det};
use kn_units::{Kilograms, KilogramsPerCubicMeter, PerMeter, Seconds, Watts};

use crate::plume::RADIANT;

/// Smoke's particles, kg to a kilogram burnt, and the heat that kilogram gives, J; and what a kilogram of them hides, m².
const YIELD: f64 = 8.3e-3;
const GIVES: f64 = 18.6e6;
const HIDES: f64 = 4.5e3;
/// Its buoyancy flux, m⁴/s³ to a watt let into the air: `g / (π c_p ρ T)`.
const LIFTS: f64 = 9.81 / (PI * 1_006.0 * 1.2 * 293.0);
/// How often puffs are let go, s, how many squares of the fire go into one, m on a side, how long one is kept, s, and the least wind they are carried by, m/s.
const EVERY: f64 = 1.0;
const TOGETHER: f64 = 6.0;
const KEPT: f64 = 60.0;
const LEAST: f64 = 1.0;

/// A puff of smoke.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Billow {
    /// Its middle.
    pub at: DVec3,
    /// How fast it goes, m/s.
    pub goes: DVec3,
    /// How wide it is sideways and up and down: its Gaussian's deviations, m.
    pub wide: [f64; 2],
    /// The particles in it.
    pub mass: Kilograms,
    /// How long ago it left, s, how far the wind has carried it since, m, and its buoyancy flux.
    age: f64,
    run: f64,
    flux: f64,
}

impl Billow {
    /// What a metre of its middle hides.
    #[must_use]
    pub fn veil(&self) -> PerMeter {
        let [side, high] = self.wide;
        PerMeter::new(HIDES * self.mass.value() / (det::pow(TAU, 1.5) * side * side * high))
    }

    /// How high over where it left and how wide it is once a wind of `speed` has carried it `along`.
    fn stands(&self, along: f64, speed: f64) -> (f64, [f64; 2]) {
        let ends = if self.flux < 55.0 { 49.0 * det::pow(self.flux, 0.625) } else { 119.0 * det::pow(self.flux, 0.4) };
        let rises = det::min(along, ends);
        let up = 1.6 * det::pow(self.flux * rises * rises, 1.0 / 3.0) / speed;
        let own = 0.25 * TOGETHER;
        let taken = 0.6 * up / SQRT_2;
        let wide = |air: f64| det::sqrt(own * own + taken * taken + air * air);
        let (side, high) =
            (0.08 * along / det::sqrt(1.0 + 1e-4 * along), 0.06 * along / det::sqrt(1.0 + 1.5e-3 * along));
        (up, [wide(side), wide(high)])
    }
}

/// The smoke in the air.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Smoke {
    puffs: Vec<Billow>,
    /// What burns now, gathered since the last puffs: where, its heat summed over the time, J.
    owed: Vec<(DVec3, f64)>,
    waited: f64,
}

impl Smoke {
    /// Its puffs.
    #[must_use]
    pub fn puffs(&self) -> &[Billow] {
        &self.puffs
    }

    /// `dt` of the fires at `burn`, each with its place and its heat, in `wind`.
    pub fn step(&mut self, burn: impl IntoIterator<Item = (DVec3, Watts)>, wind: DVec3, dt: Seconds) {
        let flat = DVec3::new(wind.x, 0.0, wind.z);
        let (speed, way) = (det::max(flat.length(), LEAST), flat.normalize_or(DVec3::X));
        for (at, heat) in burn {
            let given = heat.value() * dt.value();
            // With the nearest that is near enough.
            let near = self.owed.iter_mut().find(|(p, _)| {
                let off = (*p - at).abs();
                det::max(off.x, off.z) <= 0.5 * TOGETHER
            });
            match near {
                Some((_, all)) => *all += given,
                None => self.owed.push((at, given)),
            }
        }
        self.waited += dt.value();
        if self.waited >= EVERY {
            for (from, given) in self.owed.drain(..) {
                let flux = LIFTS * (1.0 - RADIANT) * given / self.waited;
                let mass = Kilograms::new(YIELD * given / GIVES);
                if mass.value() > 0.0 {
                    self.puffs.push(Billow {
                        at: from,
                        goes: DVec3::ZERO,
                        wide: [1.0; 2],
                        mass,
                        age: 0.0,
                        run: 0.0,
                        flux,
                    });
                }
            }
            self.waited = 0.0;
        }
        for puff in &mut self.puffs {
            puff.age += dt.value();
            // It goes on from where it is: a wind that turns bends the plume and does not swing it round whole.
            let was = puff.run;
            puff.run += speed * dt.value();
            let ((before, _), (up, wide)) = (puff.stands(was, speed), puff.stands(puff.run, speed));
            let on = way * (puff.run - was) + DVec3::Y * (up - before);
            puff.goes = on / dt.value();
            (puff.at, puff.wide) = (puff.at + on, wide);
        }
        self.puffs.retain(|p| p.age < KEPT);
    }

    /// The particles in the air at `point`.
    #[must_use]
    pub fn at(&self, point: DVec3) -> KilogramsPerCubicMeter {
        let thick = |p: &Billow| {
            let ([side, high], off) = (p.wide, point - p.at);
            let far = (off.x * off.x + off.z * off.z) / (side * side) + off.y * off.y / (high * high);
            p.veil().value() / HIDES * det::exp(-0.5 * far)
        };
        KilogramsPerCubicMeter::new(self.puffs.iter().map(thick).sum())
    }

    /// The share of the light that gets from `from` to `to` through it.
    #[must_use]
    pub fn lets_through(&self, from: DVec3, to: DVec3) -> f64 {
        const STEPS: u32 = 48;
        let part = (to - from) / f64::from(STEPS);
        let hides: f64 = (0..STEPS).map(|k| self.at(from + part * (f64::from(k) + 0.5)).value()).sum();
        det::exp(-HIDES * hides * part.length())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The wind turns: smoke 100 m off goes on from there, and only what leaves after it goes the new way from the start.
    #[test]
    fn a_turning_wind_bends_it() {
        let dt = Seconds::new(0.5);
        let mut smoke = Smoke::default();
        (0..40).for_each(|_| smoke.step([(DVec3::ZERO, Watts::new(10e6))], DVec3::X * 5.0, dt));
        (0..20).for_each(|_| smoke.step([(DVec3::ZERO, Watts::new(10e6))], DVec3::Z * 5.0, dt));
        // A puff is one batch of what the fire gave, so their ages run in steps of the gather's own second.
        let nearest = |age: f64| {
            let near = |p: &&&Billow| (p.age - age).abs();
            *smoke.puffs().iter().min_by(|a, b| near(&a).total_cmp(&near(&b))).expect("a puff")
        };
        // Older than the ten seconds since the wind turned, it ran with the old wind first and then across it.
        for age in [25.0, 5.0] {
            let puff = nearest(age);
            let (x, z) = (5.0 * (puff.age - 10.0).max(0.0), 5.0 * puff.age.min(10.0));
            assert!((puff.at - DVec3::new(x, puff.at.y, z)).length() < 1e-9, "{age}: {}", puff.at);
        }
        assert!(smoke.puffs().iter().all(|p| p.goes.length() < 8.0));
    }

    /// 10 MW in 5 m/s: 61.8 m⁴/s³ of buoyancy by hand with the 0.7 of it that the air takes, so 100 m on the smoke stands `1.6 (F · 10⁴)^⅓ / 5` = 27.3 m up; and it holds 4.5 g for each second.
    #[test]
    fn it_rises_by_its_heat_and_leans_with_the_wind() {
        let (wind, dt) = (DVec3::X * 5.0, Seconds::new(0.5));
        let mut smoke = Smoke::default();
        for _ in 0..100 {
            smoke.step([(DVec3::ZERO, Watts::new(10e6))], wind, dt);
        }
        let puff =
            smoke.puffs().iter().min_by(|a, b| (a.at.x - 100.0).abs().total_cmp(&(b.at.x - 100.0).abs())).unwrap();
        let flux = LIFTS * (1.0 - RADIANT) * 10e6;
        println!(
            "{flux:.1} m4/s3, {:.1} m up at {:.0} m, {:?} wide, {:.4} kg",
            puff.at.y,
            puff.at.x,
            puff.wide,
            puff.mass.value()
        );
        let high = 1.6 * det::pow(flux * puff.at.x * puff.at.x, 1.0 / 3.0) / 5.0;
        assert!((puff.at.y - high).abs() < 1e-6 && (24.0..29.0).contains(&puff.at.y), "{high}");
        assert!((puff.mass.value() - 8.3e-3 * 10e6 / 18.6e6).abs() < 1e-9);
        assert!((puff.goes.x - 5.0).abs() < 1e-9 && puff.goes.y > 0.0);
        // Across it, it hides some of what is behind, and beside it nothing.
        let (through, beside) = [0.0, 80.0]
            .map(|z| DVec3::new(20.0, 10.0, z))
            .map(|m| smoke.lets_through(m - DVec3::Z * 15.0, m + DVec3::Z * 15.0))
            .into();
        println!("{through:.2} {beside:.3}");
        assert!(through < 0.9 && beside > 0.99);
    }
}
