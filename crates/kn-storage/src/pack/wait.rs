//! What a calm pack's cells have waiting. Nothing in a sound lithium-ion cell moves in less than seconds: its pairs, its charge,
//! its heat and its age are the same for all a sixtieth of a second can do to them. So its cells are looked at once in
//! [`SPAN`], however short its network's steps, and in between the pack is the sums over its cells of what each was found to
//! be: one straight line, and what the books need. What it carried meanwhile waits for them: the charge, exactly, and the
//! mean of the current's square, so that the cells heat by what every step's current made in them.
//!
//! A pack with a short, a hot or a frozen cell is not calm, and its cells are looked at every step.

use super::Power;

/// How long a calm pack's cells wait, s.
pub(super) const SPAN: f64 = 1.0 / 60.0;

/// The warmest cell of a calm pack, K: 60 °C, some twenty short of where a cell's first reaction starts.
pub(super) const WARMEST: f64 = 333.15;

/// The current of a step of the cells.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Carried {
    /// Its mean, A, and how far the mean of its square is past the mean's own, A².
    pub mean: f64,
    pub over: f64,
    /// What a charge that came and went within the step lost to side reactions past what the mean does, A.
    pub lost: f64,
}

impl Carried {
    /// One current all the while.
    pub fn steady(current: f64) -> Self {
        Self { mean: current, ..Self::default() }
    }
}

/// What a pack carried since its cells were last looked at.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Wait {
    /// How long the cells are to wait in all, s; nought when none do.
    pub whole: f64,
    /// How long they have, s.
    pub time: f64,
    /// The charge, C, and the current's square times its time, A² s.
    charge: f64,
    square: f64,
    /// Of the charge, what went in, C.
    into: f64,
    /// What the books took for the side reactions, J.
    side: f64,
}

impl Wait {
    /// How long the cells of a calm pack stepped by `dt` wait: as many whole steps as [`SPAN`] is nearest to, and one at least.
    pub fn whole(dt: f64) -> f64 {
        dt * (SPAN / dt).round().max(1.0)
    }

    /// Whether a step of `dt` that starts now is the last of the wait.
    pub fn last(&self, dt: f64) -> bool {
        self.time + 1.5 * dt > self.whole
    }

    /// Takes in a step of `dt` at `current`, whose side reactions the books put at `side` W.
    pub fn add(&mut self, current: f64, side: f64, dt: f64) {
        self.time += dt;
        self.charge += current * dt;
        self.square += current * current * dt;
        self.into += (-current).max(0.0) * dt;
        self.side += side * dt;
    }

    /// What its cells carried, of which they keep `efficiency` of a charge.
    pub fn carried(&self, efficiency: f64) -> Carried {
        let mean = self.charge / self.time;
        let over = (self.square / self.time - mean * mean).max(0.0);
        let lost = (1.0 - efficiency) * (self.into / self.time - (-mean).max(0.0)).max(0.0);
        Carried { mean, over, lost }
    }

    /// What the books are still to take for the side reactions, J, if they were `side` W all the while.
    pub fn owed(&self, side: f64) -> f64 {
        side * self.time - self.side
    }
}

/// The sums over a calm pack's cells `k`, each carrying the pack's current and its own bleed `b`.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Sums {
    /// Its cells' line, `Σ(e − r b)` and `Σ r`.
    e: f64,
    r: f64,
    /// Their equilibrium voltages `Σ u`, and `Σ u b`.
    u: f64,
    ub: f64,
    /// Their reversible heat's `Σ T dU/dT`, and the same times `b`.
    s: f64,
    sb: f64,
    /// Their bleeds' `Σ (e − r b) b` and `Σ r b`.
    vb: f64,
    rb: f64,
    /// Their leaks' `Σ u q`, W.
    leak: f64,
}

impl Sums {
    /// Adds a cell of line `(e, r)`, equilibrium voltage `u`, `T dU/dT` of `s` and leak `leak` A, that bleeds `b` A.
    pub fn add(&mut self, (e, r): (f64, f64), [u, s, leak]: [f64; 3], b: f64) {
        self.e += e - r * b;
        self.r += r;
        self.u += u;
        self.ub += u * b;
        self.s += s;
        self.sb += s * b;
        self.vb += (e - r * b) * b;
        self.rb += r * b;
        self.leak += u * leak;
    }

    /// The cells' voltage in all at `i` A.
    pub fn volts(&self, i: f64) -> f64 {
        self.e - self.r * i
    }

    /// The cells' resistance in all, Ω.
    pub const fn resistance(&self) -> f64 {
        self.r
    }

    /// The books of a step at `i` A, but for the terminals' own part, of cells that keep `efficiency` of a charge and whose
    /// reactions give `reactions` W.
    pub fn power(&self, i: f64, efficiency: f64, reactions: f64) -> Power {
        let chemical = self.u * i + self.ub;
        let reversible = -(self.s * i + self.sb);
        let bleed = self.vb - self.rb * i;
        let side = self.leak + if i < 0.0 { (efficiency - 1.0) * chemical } else { 0.0 };
        let heat = chemical - self.volts(i) * i - bleed + reversible + reactions;
        Power { chemical, side, heat, reversible, reactions, bleed, ..Power::default() }
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Amps, JoulesPerKelvin, Kelvin, Seconds, WattsPerKelvin};

    use super::super::{Bms, Contactors, Fault, Pack, Thermal};
    use super::Sums;
    use crate::cell::Chemistry;
    use crate::lithium::cell;

    const DT: f64 = 1.0 / 240.0;

    /// Forty cells of 50 Ah, no two alike, closed on their load.
    fn pack() -> Pack {
        let thermal = Thermal {
            heat_capacity: JoulesPerKelvin::new(900.0),
            adjacent: WattsPerKelvin::new(5.0),
            cooling: WattsPerKelvin::new(2.0),
            coolant: Kelvin::from_celsius(20.0).unwrap(),
        };
        let mut bms = Bms::new((2.8, 4.2), 400.0, 273.15 + 60.0, 273.15);
        // It balances once its cells were looked at, so a drive that brakes would bleed at other steps.
        bms.balance_window = 1.0;
        let mut pack = Pack::new(cell(Chemistry::Nmc, 50.0), 40, thermal).with_bms(bms);
        pack.spread(7, 0.02, 0.05);
        let spec = pack.spec().clone();
        for c in pack.cells_mut() {
            c.set_state_of_charge(&spec, 0.6);
        }
        pack.bms_mut().unwrap().close();
        pack.advance(Amps::ZERO, Seconds::new(1.0));
        assert_eq!(pack.bms().unwrap().contactors(), Contactors::Closed);
        pack
    }

    /// A current that is another at every step: a drive's, with its brake's charge.
    fn current(k: u32) -> f64 {
        let t = f64::from(k) * DT;
        120.0 + 150.0 * (0.7 * t).sin() + if k.is_multiple_of(3) { 60.0 } else { -20.0 }
    }

    /// A minute's drive with the cells waiting is the same drive with every cell looked at every step: the same charge drawn
    /// from each, their heat and voltages alike, and the books of both the same in sum.
    #[test]
    fn cells_that_wait_come_to_what_cells_looked_at_every_step_do() {
        let (mut waits, mut looks) = (pack(), pack());
        let mut sums = [[0.0; 7]; 2];
        let mut waited = 0;
        for k in 0..14_400 {
            let i = Amps::new(current(k));
            // Its cells touched, a pack looks at them this step.
            let _ = looks.cells_mut();
            for (p, sum) in [&mut waits, &mut looks].into_iter().zip(&mut sums) {
                let _ = p.stamp(Seconds::new(DT));
                let v = p.advance(i, Seconds::new(DT)).value();
                let b = p.power();
                let parts = [b.chemical, b.side, b.heat, b.reversible, b.bleed, b.terminal, p.to_coolant().value()];
                assert!((v * i.value() - b.terminal).abs() < 1e-9);
                assert!(
                    (b.chemical + b.reversible + b.reactions - b.heat - b.bleed - b.terminal).abs() < 1e-7,
                    "{b:?}"
                );
                for (s, x) in sum.iter_mut().zip(parts) {
                    *s += x * DT;
                }
            }
            waited += u32::from(waits.wait.time > 0.0);
            let (a, b) = (waits.volts().iter().sum::<f64>(), looks.volts().iter().sum::<f64>());
            assert!(waits.wait.time > 0.0 || (a - b).abs() < 1e-3 * 40.0, "{a} {b}");
        }
        assert_eq!(waited, 14_400 * 3 / 4);
        // A cell ages by the charge that goes through it, and what comes and goes within a wait it does not count: a share of
        // 2e-5 of its capacity here.
        for (a, b) in waits.cells().iter().zip(looks.cells()) {
            assert!((a.state_of_charge() - b.state_of_charge()).abs() < 1e-6);
            assert!((a.temperature() - b.temperature()).abs() < 1e-3);
        }
        let [a, b] = sums;
        for (a, b) in a.iter().zip(&b) {
            assert!((a - b).abs() <= 1e-3 * b.abs(), "{a} {b}");
        }
    }

    /// A pack loaded while its cells wait goes on as the one that was not, to the last bit.
    #[test]
    fn a_wait_is_saved() {
        let mut one = pack();
        let mut other = None;
        for k in 0..200 {
            if k == 102 {
                assert!(one.wait.time > 0.0);
                // What a save leaves out.
                let mut loaded = one.clone();
                (loaded.ahead, loaded.sums) = (None, Sums::default());
                loaded.starts.clear();
                other = Some(loaded);
            }
            let i = Amps::new(current(k));
            let v = one.advance(i, Seconds::new(DT));
            if let Some(o) = &mut other {
                assert_eq!(o.advance(i, Seconds::new(DT)).value().to_bits(), v.value().to_bits());
            }
        }
    }

    /// A current past the limit opens the pack at once, whether its cells wait or not, and a cell touched while they wait has
    /// taken all that was waiting for it.
    #[test]
    fn a_wait_hides_neither_a_fault_nor_a_change() {
        let step = Seconds::new(DT);
        let mut pack = pack();
        pack.advance(Amps::new(100.0), step);
        pack.advance(Amps::new(100.0), step);
        assert!(pack.wait.time > 0.0);
        let before = pack.clone();
        assert!(pack.cells_mut().iter().zip(before.cells()).all(|(a, b)| a.state_of_charge() < b.state_of_charge()));
        assert!(pack.wait.time <= 0.0);
        pack.advance(Amps::new(100.0), step);
        pack.advance(Amps::new(500.0), step);
        assert!(pack.wait.time > 0.0);
        assert_eq!(pack.bms().unwrap().fault(), Some(Fault::OverCurrent));
    }
}
