//! Streaming four-point rainflow counting with bounded memory.
//!
//! The counter keeps the stress history's turning points on a stack and closes a cycle whenever the middle of the
//! top four points' three ranges is no larger than either neighbour (Downing & Socie 1982, *Int. J. Fatigue* 4(1),
//! 31–40; Amzallag et al. 1994, *Int. J. Fatigue* 16(4), 287–293). Its cycles are those of ASTM E1049-85 §5.4.4's
//! rainflow count; what is left on the stack is the residue, which counts as half cycles. A turning point is taken
//! only once the history has come back from it by more than a gate, so chatter far below any damaging range never
//! reaches the stack. When the stack is full, its oldest range leaves as a half cycle, so the memory never grows.

use kn_math::det;
use kn_units::Pascals;

/// The most turning points the stack holds.
pub const DEPTH: usize = 32;

/// One counted cycle or half cycle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cycle {
    /// Its stress range, from trough to peak.
    pub range: Pascals,
    /// Its mean stress.
    pub mean: Pascals,
    /// 1 for a closed cycle, 0.5 for a half cycle.
    pub count: f64,
}

impl Cycle {
    /// The cycle between two turning points, counted `count` times.
    fn between(first: f64, second: f64, count: f64) -> Self {
        Self { range: Pascals::new((first - second).abs()), mean: Pascals::new(0.5 * (first + second)), count }
    }
}

/// Which way the history is heading from its last turning point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Heading {
    /// Not yet past the gate from the first point.
    Unknown,
    /// Rising toward a peak.
    Rising,
    /// Falling toward a trough.
    Falling,
}

/// A streaming rainflow counter.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rainflow {
    /// The turning points not yet closed into cycles, oldest first.
    stack: [f64; DEPTH],
    /// How many of `stack` are in use.
    len: usize,
    /// The furthest point reached since the last turning point: the next turning point once the history turns back.
    extreme: f64,
    /// Which way the history is heading.
    heading: Heading,
    /// How far the history must come back from an extreme to make it a turning point, in pascals.
    gate: f64,
}

impl Rainflow {
    /// An empty counter with this gate.
    #[must_use]
    pub fn new(gate: Pascals) -> Self {
        Self { stack: [0.0; DEPTH], len: 0, extreme: 0.0, heading: Heading::Unknown, gate: gate.value().abs() }
    }

    /// How many turning points wait on the stack.
    #[must_use]
    pub const fn depth(&self) -> usize {
        self.len
    }

    /// Takes the next stress sample, handing each cycle it closes (and each half cycle a full stack sheds) to `each`.
    pub fn sample(&mut self, stress: Pascals, mut each: impl FnMut(Cycle)) {
        let value = stress.value();
        let Some(&last) = self.points().last() else {
            self.push(value, &mut each);
            self.extreme = value;
            return;
        };
        match self.heading {
            Heading::Unknown => {
                if value - last > self.gate {
                    self.heading = Heading::Rising;
                    self.extreme = value;
                } else if last - value > self.gate {
                    self.heading = Heading::Falling;
                    self.extreme = value;
                }
            }
            Heading::Rising => {
                if value >= self.extreme {
                    self.extreme = value;
                } else if self.extreme - value > self.gate {
                    self.push(self.extreme, &mut each);
                    self.heading = Heading::Falling;
                    self.extreme = value;
                }
            }
            Heading::Falling => {
                if value <= self.extreme {
                    self.extreme = value;
                } else if value - self.extreme > self.gate {
                    self.push(self.extreme, &mut each);
                    self.heading = Heading::Rising;
                    self.extreme = value;
                }
            }
        }
    }

    /// Hands what is still open to `each` as half cycles: the stack's ranges and the range to the extreme reached
    /// since, as an offline count would at the end of the history.
    pub fn residue(&self, mut each: impl FnMut(Cycle)) {
        let pending = (self.heading != Heading::Unknown).then_some(self.extreme);
        let mut points = self.points().iter().copied().chain(pending);
        let Some(mut previous) = points.next() else { return };
        for point in points {
            each(Cycle::between(previous, point, 0.5));
            previous = point;
        }
    }

    /// Forgets the whole history.
    pub fn clear(&mut self) {
        self.len = 0;
        self.heading = Heading::Unknown;
    }

    /// The turning points on the stack, oldest first.
    fn points(&self) -> &[f64] {
        self.stack.get(..self.len).unwrap_or(&[])
    }

    /// Puts a turning point on the stack and closes every cycle it completes.
    fn push(&mut self, point: f64, each: &mut impl FnMut(Cycle)) {
        if self.len == DEPTH {
            let [first, second, ..] = self.stack;
            each(Cycle::between(first, second, 0.5));
            self.stack.copy_within(1.., 0);
            self.len -= 1;
        }
        if let Some(slot) = self.stack.get_mut(self.len) {
            *slot = point;
            self.len += 1;
        }
        while let Some(&[s0, s1, s2, s3]) = self.points().last_chunk::<4>() {
            let (r1, r2, r3) = ((s0 - s1).abs(), (s1 - s2).abs(), (s2 - s3).abs());
            if r2 > det::min(r1, r3) {
                break;
            }
            each(Cycle::between(s1, s2, 1.0));
            if let Some(slot) = self.stack.get_mut(self.len - 3) {
                *slot = s3;
            }
            self.len -= 2;
        }
    }
}

#[cfg(test)]
mod tests;
