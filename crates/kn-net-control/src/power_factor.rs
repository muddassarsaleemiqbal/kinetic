//! A power-factor regulator (IEC 61921; IEEE Std 1036, *Guide for application of shunt power capacitors*): it reads the active and the reactive
//! power that a site draws and switches its bank's steps until what is left is within its target.
//!
//! It acts only when the reactive power over its target's is more than two thirds of a step, for as long as its delay, so that no
//! step hunts in and out; a step just switched off is left off until its resistors have drained it (IEC 60831-1: to 75 V within three
//! minutes, a contactor bank's resistors in one), since closed on again charged it would draw twice the inrush. Of steps alike the one that has
//! rested longest goes in, so they wear alike. On a standby set it is told to **hold**: capacitors on a lightly loaded alternator raise its
//! voltage past what its regulator can bring down.

use kn_units::Seconds;

/// A bank's regulator.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Regulator {
    /// The most reactive power a watt it aims for: `tan φ` of its target.
    slope: f64,
    delay: f64,
    drains: f64,
    /// Each step's reactive power, var, whether it is in, and how long it has been as it is, s.
    steps: Vec<(f64, bool, f64)>,
    /// How long it has wanted to switch, and which way, s.
    waited: f64,
    way: f64,
}

/// The share of a step by which the site must be off its target.
const OFF: f64 = 2.0 / 3.0;

impl Regulator {
    /// A regulator for `target` power factor over `steps`, var each, that waits `delay` before it acts and lets a step drain for `drains`.
    #[must_use]
    pub fn new(target: f64, steps: &[f64], delay: Seconds, drains: Seconds) -> Self {
        let f = kn_math::det::clamp(target.abs(), 0.1, 1.0);
        let slope = kn_math::det::sqrt(1.0 - f * f) / f;
        let steps = steps.iter().map(|&q| (q.abs(), false, f64::INFINITY)).collect();
        Self { slope, delay: delay.value(), drains: drains.value(), steps, waited: 0.0, way: 0.0 }
    }

    /// Which steps are in.
    pub fn steps(&self) -> impl Iterator<Item = bool> + '_ {
        self.steps.iter().map(|s| s.1)
    }

    /// The reactive power of the steps that are in, at rated voltage, var.
    #[must_use]
    pub fn makes(&self) -> f64 {
        self.steps.iter().filter(|s| s.1).map(|s| s.0).sum()
    }

    /// Goes on by `dt` with the site drawing `active` watts and `reactive` var, its bank's part included; `hold` takes every step out.
    pub fn step(&mut self, (active, reactive): (f64, f64), hold: bool, dt: Seconds) {
        for s in &mut self.steps {
            s.2 += dt.value();
            if hold && s.1 {
                (s.1, s.2) = (false, 0.0);
            }
        }
        if hold {
            self.waited = 0.0;
            return;
        }
        // Over its target it wants steps in; giving reactive power back it wants them out.
        let over = reactive - active.max(0.0) * self.slope;
        let spare = -reactive;
        let (way, by) = if over > 0.0 { (1.0, over) } else { (-1.0, spare) };
        let Some(k) = self.next(way > 0.0, by) else {
            self.waited = 0.0;
            return;
        };
        self.waited = if way * self.way > 0.0 { self.waited + dt.value() } else { dt.value() };
        self.way = way;
        if self.waited >= self.delay - 1e-9
            && let Some(s) = self.steps.get_mut(k)
        {
            (s.1, s.2, self.waited) = (!s.1, 0.0, 0.0);
        }
    }

    /// The step to switch for `by` var: the largest that is no more than half again too much, of those alike the one longest as it is.
    fn next(&self, comes: bool, by: f64) -> Option<usize> {
        let fits = |s: &(f64, bool, f64)| s.1 != comes && s.0 * OFF <= by && (!comes || s.2 >= self.drains);
        let free = self.steps.iter().enumerate().filter(|(_, s)| fits(s));
        free.max_by(|(_, a), (_, b)| a.0.total_cmp(&b.0).then(a.2.total_cmp(&b.2))).map(|(k, _)| k)
    }
}

#[cfg(test)]
mod tests {
    use kn_units::Seconds;

    use super::Regulator;

    fn regulator() -> Regulator {
        Regulator::new(0.98, &[5e3, 10e3, 10e3, 25e3], Seconds::new(10.0), Seconds::new(60.0))
    }

    /// Runs a site of `active` and `reactive` for `seconds`, counting switchings.
    fn runs(r: &mut Regulator, (active, reactive): (f64, f64), hold: bool, seconds: u32) -> u32 {
        let mut count = 0;
        for _ in 0..seconds {
            let before: Vec<bool> = r.steps().collect();
            r.step((active, reactive - r.makes()), hold, Seconds::new(1.0));
            count += u32::try_from(r.steps().zip(before).filter(|(a, b)| a != b).count()).unwrap();
        }
        count
    }

    /// 60 kW at 0.75 draws 52.9 kvar; 0.98 allows 12.2. It puts 25 and then 10 in and has 17.9, puts 5 more in, and stays: 0.978 or better.
    #[test]
    fn it_brings_a_site_to_its_target_and_stays() {
        let mut r = regulator();
        let q = 60e3 * (1.0 / (0.75_f64 * 0.75) - 1.0).sqrt();
        let switched = runs(&mut r, (60e3, q), false, 600);
        let left = q - r.makes();
        let factor = 60e3 / 60e3_f64.hypot(left);
        println!("{switched} switchings, {:.0} kvar in, {factor:.3}", r.makes() / 1e3);
        assert!((0.975..=1.0).contains(&factor) && switched <= 5 && left > 0.0);
        assert_eq!(runs(&mut r, (60e3, q), false, 3_600), 0, "no hunting");
        // The site shuts down: all of it comes out, one at a time.
        assert!(runs(&mut r, (1e3, 1e3), false, 120) >= 3 && r.makes() == 0.0);
    }

    /// Off, a step rests a minute before it goes in again; and on a standby set none goes in.
    #[test]
    fn a_step_drains_before_it_goes_in_again() {
        let mut r = Regulator::new(0.98, &[25e3], Seconds::new(10.0), Seconds::new(60.0));
        runs(&mut r, (60e3, 50e3), false, 11);
        assert!(r.makes() > 0.0);
        runs(&mut r, (60e3, 50e3), true, 1);
        assert_eq!(r.makes(), 0.0);
        runs(&mut r, (60e3, 50e3), false, 55);
        assert_eq!(r.makes(), 0.0);
        runs(&mut r, (60e3, 50e3), false, 20);
        assert!(r.makes() > 0.0);
        assert_eq!(runs(&mut r, (60e3, 50e3), true, 300), 1);
    }
}
