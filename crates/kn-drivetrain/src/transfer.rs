//! A part-time transfer case (`transfer_case`, `machines-drivetrain.md` §5.2): an input from the gearbox, a rear
//! output always driven through the high range (direct) or the low range (a planetary reduction, 2.64:1 on a
//! typical pickup's), and a front output a dog clutch locks to the rear in four-wheel drive. Locked, the front and rear
//! shafts turn together however their wheels' paths differ, so on a grippy road in a turn the driveline winds up
//! through its shafts' and tyres' compliance (binding), as a real part-time case does (Naunheimer et al., *Automotive
//! Transmissions*, 2nd ed. 2011, on all-wheel drive; Gillespie, *Fundamentals of Vehicle Dynamics*, 1992, ch. 9).
//!
//! The range is a rigid row `ω_in − r ω_rear = 0`; a new range engages only within `dog` of its synchronous speed,
//! as the gearbox's dogs do (`gearbox/compound.rs`), and between the two the case stands in neutral. The front's dog is
//! a rigid row `ω_rear − ω_front = 0`, engaged on request within `dog` of matched speeds, released on request at once.

use kn_units::{NewtonMeters, RadiansPerSecond};

use crate::line::{Driveline, Motion, Part, Plan, RIGID, RowId, RowKind, Shaft, Solved};

/// A transfer case's range.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Range {
    /// Direct drive.
    High,
    /// Through the reduction.
    Low,
    /// Neither: the input turns free of the outputs.
    Neutral,
}

/// A part-time transfer case.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct TransferCase {
    input: Shaft,
    rear: Shaft,
    front: Shaft,
    drive: RowId,
    lock: RowId,
    low: f64,
    dog: f64,
    range: Range,
    wanted: Range,
    four: bool,
    wants_four: bool,
    torques: [f64; 2],
}

impl TransferCase {
    /// A case from `input` to `rear` and `front`, its low range `low` to one, its dogs engaging within `dog`; in high
    /// range, two-wheel drive.
    pub fn new(line: &mut Driveline, [input, rear, front]: [Shaft; 3], low: f64, dog: RadiansPerSecond) -> Self {
        let drive = line.row((input, 1.0), Some((rear, -1.0)), RowKind::friction(RIGID));
        let lock = line.row((rear, 1.0), Some((front, -1.0)), RowKind::OPEN);
        Self {
            input,
            rear,
            front,
            drive,
            lock,
            low: if low.is_finite() && low > 0.0 { low } else { 1.0 },
            dog: dog.value().abs(),
            range: Range::High,
            wanted: Range::High,
            four: false,
            wants_four: false,
            torques: [0.0; 2],
        }
    }

    /// Asks for a range; it goes through neutral and engages when its dog meets synchronous speed.
    pub fn shift(&mut self, range: Range) {
        self.wanted = range;
        if range != self.range {
            self.range = Range::Neutral;
        }
    }

    /// Asks for four-wheel drive (the front locked to the rear) or two.
    pub fn four_wheel(&mut self, on: bool) {
        self.wants_four = on;
        if !on {
            self.four = false;
        }
    }

    /// The range engaged.
    #[must_use]
    pub const fn range(&self) -> Range {
        self.range
    }

    /// Whether the front is locked to the rear.
    #[must_use]
    pub const fn four(&self) -> bool {
        self.four
    }

    /// The torques the range and the front's dog carried over the last step: on the input, and from rear to front.
    #[must_use]
    pub const fn torques(&self) -> [NewtonMeters; 2] {
        [NewtonMeters::new(self.torques[0]), NewtonMeters::new(self.torques[1])]
    }

    /// The overall ratio of the range engaged, input over rear.
    fn ratio(range: Range, low: f64) -> Option<f64> {
        match range {
            Range::High => Some(1.0),
            Range::Low => Some(low),
            Range::Neutral => None,
        }
    }
}

impl Part for TransferCase {
    fn prepare(&mut self, motion: &Motion<'_>, plan: &mut Plan<'_>) {
        let (input, rear, front) = (motion.rate(self.input), motion.rate(self.rear), motion.rate(self.front));
        if self.range == Range::Neutral
            && let Some(r) = Self::ratio(self.wanted, self.low)
            && (input - r * rear).abs() <= self.dog
        {
            self.range = self.wanted;
        }
        if self.wants_four && !self.four && (rear - front).abs() <= self.dog {
            self.four = true;
        }
        match Self::ratio(self.range, self.low) {
            Some(r) => {
                plan.set_ratios(self.drive, 1.0, -r);
                plan.set(self.drive, RowKind::friction(RIGID));
            }
            None => plan.set(self.drive, RowKind::OPEN),
        }
        plan.set(self.lock, if self.four { RowKind::friction(RIGID) } else { RowKind::OPEN });
    }

    fn settle(&mut self, _: &Motion<'_>, solved: &Solved<'_>) {
        self.torques = [solved.force(self.drive), solved.force(self.lock)];
    }
}
