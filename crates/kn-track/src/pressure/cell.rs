//! One road wheel's cell of the ground run: the wheels' sinkage that carries the track's load, and the pressure along
//! the run that follows.

use kn_terrain_soil::Bekker;
use kn_units::{Meters, Newtons, Pascals};

use super::cable::{STEPS, Span, illinois};

/// A track's road wheels on its ground run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rollers {
    /// How many road wheels share the run.
    pub count: u32,
    /// The track's pitch: the length of the rigid shoe each wheel stands on.
    pub pitch: Meters,
    /// The track's width `b`.
    pub width: Meters,
    /// The run's contact length `L`.
    pub run: Meters,
}

/// The solved run: the wheels' and the spans' sinkage, and the line load along a cell.
#[derive(Clone, Debug, PartialEq)]
pub struct Cell {
    cell: f64,
    shoe: f64,
    wheel: f64,
    middle: f64,
    /// The line load `b p` at the `STEPS + 1` points from a span's middle to the end of its wheel's shoe, N/m.
    load: Vec<f64>,
    peak: f64,
    /// The line load on the shoe under each wheel.
    wheel_load: f64,
    mean: f64,
}

impl Cell {
    /// The run of `rollers` under tension `tension` carrying `load` on soil of law `law`. `None` without wheels,
    /// tension, width or load, or where the soil cannot carry it within two metres.
    #[must_use]
    pub fn solve(rollers: &Rollers, law: &Bekker, tension: Newtons, load: Newtons) -> Option<Self> {
        let count = f64::from(rollers.count);
        let (b, run, t, w) = (rollers.width.value(), rollers.run.value(), tension.value(), load.value());
        if rollers.count == 0 || [b, run, t, w].iter().any(|v| v.is_nan() || *v <= 0.0) {
            return None;
        }
        let cell = run / count;
        let span = Span {
            law: *law,
            modulus: law.modulus(rollers.width),
            width: b,
            tension: t,
            half: cell / 2.0,
            shoe: (rollers.pitch.value() / 2.0).clamp(0.0, cell / 2.0),
        };
        let mut scratch = Vec::with_capacity(129);
        let mut profile = Vec::with_capacity(129);
        let mut carried = |wheel: f64| -> f64 {
            let middle = span.middle(wheel, &mut scratch);
            span.belt(middle, &mut profile);
            count * Self::cell_load(&span, wheel, &profile) - w
        };
        let mut hi = 0.01;
        while carried(hi) < 0.0 {
            hi *= 2.0;
            if hi > 2.0 {
                return None;
            }
        }
        let wheel = illinois(0.0, hi, &mut carried);
        let middle = span.middle(wheel, &mut scratch);
        span.belt(middle, &mut profile);
        Some(Self {
            cell,
            shoe: span.shoe,
            wheel,
            middle,
            load: profile.iter().map(|z| b * span.pressure(*z)).collect(),
            peak: span.pressure(wheel),
            wheel_load: b * span.pressure(wheel),
            mean: w / (b * run),
        })
    }

    /// What one cell carries: twice the half cell's `∫ b p`, the shoe under the wheel at the wheel's sinkage and the
    /// free span by the trapezoid rule.
    fn cell_load(span: &Span, wheel: f64, profile: &[f64]) -> f64 {
        let h = span.free() / f64::from(STEPS);
        let pressures: Vec<f64> = profile.iter().map(|z| span.pressure(*z)).collect();
        let inner: f64 = pressures.windows(2).map(|pair| pair.iter().sum::<f64>() / 2.0).sum();
        2.0 * span.width * (h * inner + span.shoe * span.pressure(wheel))
    }

    /// The peak pressure, under the wheels.
    #[must_use]
    pub fn peak(&self) -> Pascals {
        Pascals::new(self.peak)
    }

    /// The mean pressure `W / (b L)`.
    #[must_use]
    pub fn mean(&self) -> Pascals {
        Pascals::new(self.mean)
    }

    /// The wheels' sinkage.
    #[must_use]
    pub fn wheel_sinkage(&self) -> Meters {
        Meters::new(self.wheel)
    }

    /// The sinkage midway between two wheels.
    #[must_use]
    pub fn middle_sinkage(&self) -> Meters {
        Meters::new(self.middle)
    }

    /// The line load `b p` at `along` from the run's front, N/m; the wheels stand at the middle of each cell.
    #[must_use]
    pub fn line_load(&self, along: Meters) -> f64 {
        let s = along.value();
        if s.is_nan() || self.cell <= 0.0 {
            return 0.0;
        }
        let from_wheel = (s.rem_euclid(self.cell) - self.cell / 2.0).abs();
        let free = self.cell / 2.0 - self.shoe;
        if from_wheel <= self.shoe || free <= 0.0 {
            return self.wheel_load;
        }
        // The profile runs from the middle (index 0) to the shoe's end (index STEPS).
        let at = (self.cell / 2.0 - from_wheel) / free * f64::from(STEPS);
        let below = at.floor().clamp(0.0, f64::from(STEPS));
        let frac = at - below;
        let mut low = 0.0;
        let mut high = 0.0;
        let mut i = 0.0;
        for q in &self.load {
            if i == below {
                low = *q;
                high = *q;
            } else if i == below + 1.0 {
                high = *q;
            }
            i += 1.0;
        }
        low + frac * (high - low)
    }
}
