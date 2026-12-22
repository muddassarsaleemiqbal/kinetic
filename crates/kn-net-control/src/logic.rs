//! A small programmable controller (IEC 61131-3's instruction list; IEC 61131-1's scan): it reads its inputs, works its program through
//! from top to bottom, and only then sets its outputs, once a scan.
//!
//! A program is lines of text, one instruction to a line, which make **rungs**: a rung begins with `LD`, combines contacts, and ends in
//! what it drives.
//!
//! ```text
//! LD   I0        // the start button
//! OR   Q0        // or already running: it holds itself in
//! ANDN I1        // and the stop button not pressed
//! ST   Q0
//! TON  T0 5s     // five seconds of that
//! LD   T0
//! ST   Q1
//! ```
//!
//! | instruction | does |
//! |---|---|
//! | `LD`, `LDN` a | begins a rung, or a block within one, with a or not a |
//! | `AND`, `ANDN`, `OR`, `ORN`, `XOR` a | combines a with the result so far |
//! | `ANB`, `ORB` | combines the last two blocks |
//! | `NOT`, `UP`, `DN` | turns the result about; its coming on, its going off, for one scan |
//! | `ST`, `STN` a | puts the result, or its opposite, in a |
//! | `S`, `R` a | with the result on, sets a, or clears it (a counter back to nothing) |
//! | `TON`, `TOF`, `TP` Tn time | runs timer n ([`Timer`]) on the result |
//! | `CTU` Cn count | counts the result's comings on; Cn is on from that count |
//!
//! Places are `I0` to `I31`, `Q0` to `Q31`, and memory `M0` to `M63`, timers `T0` to `T63` and counters `C0` to `C63`. A program that
//! would read an empty stack or drive an input is refused when it is read, with the line that is wrong ([`Fault`]), so a running one cannot
//! fail.

use kn_units::Seconds;

use crate::timer::{Kind, Timer};

mod read;

/// The most blocks a rung holds at once.
const DEEP: usize = 16;

/// Where a value is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Place {
    /// An input's terminal.
    Input(u8),
    /// An output's relay.
    Output(u8),
    /// A bit of its memory.
    Memory(u8),
    /// A timer's output.
    Timer(u8),
    /// Whether a counter has reached its count.
    Counter(u8),
}

/// How a contact joins the result so far.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Join {
    Load,
    And,
    Or,
    Xor,
}

/// One instruction.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
enum Step {
    /// A contact, turned about or not.
    Contact(Join, Place, bool),
    /// The last two blocks, both or either.
    Block(Join),
    Not,
    /// An edge of the result, up or down, and which of the controller's memories of edges keeps it.
    Edge(bool, usize),
    Store(Place, bool),
    Set(Place),
    Reset(Place),
    Time(u8, Kind, f64),
    Count(u8, u32, usize),
}

/// What is wrong with a program's text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fault {
    /// The line, counted from one.
    pub line: usize,
    /// What is wrong there.
    pub what: String,
}

impl core::fmt::Display for Fault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "line {}: {}", self.line, self.what)
    }
}

impl core::error::Error for Fault {}

/// A checked program.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Program {
    steps: Vec<Step>,
    edges: usize,
}

impl Program {
    /// Reads a program from its text.
    ///
    /// # Errors
    ///
    /// The first line that is no instruction, or that cannot stand where it does.
    pub fn read(text: &str) -> Result<Self, Fault> {
        read::program(text)
    }

    /// Its instructions.
    #[must_use]
    pub fn len(&self) -> usize {
        self.steps.len()
    }

    /// Whether it has none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.steps.is_empty()
    }
}

/// A controller running a program.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Controller {
    program: Program,
    inputs: u32,
    outputs: u32,
    memory: u64,
    timers: Vec<Option<Timer>>,
    counts: Vec<(u32, u32)>,
    edges: Vec<bool>,
}

fn bit(n: u8) -> u64 {
    1_u64.checked_shl(u32::from(n)).unwrap_or(0)
}

/// The low half of a word.
fn low(word: u64) -> u32 {
    u32::try_from(word & u64::from(u32::MAX)).unwrap_or(0)
}

impl Controller {
    /// A controller with `program` in it, everything off.
    #[must_use]
    pub fn new(program: Program) -> Self {
        let edges = vec![false; program.edges];
        let (timers, counts) = (vec![None; 64], vec![(0, u32::MAX); 64]);
        Self { program, inputs: 0, outputs: 0, memory: 0, timers, counts, edges }
    }

    /// Its outputs, `Q0` in the lowest bit.
    #[must_use]
    pub const fn outputs(&self) -> u32 {
        self.outputs
    }

    /// Whether `place` is on.
    #[must_use]
    pub fn on(&self, place: Place) -> bool {
        match place {
            Place::Input(n) => u64::from(self.inputs) & bit(n) != 0,
            Place::Output(n) => u64::from(self.outputs) & bit(n) != 0,
            Place::Memory(n) => self.memory & bit(n) != 0,
            Place::Timer(n) => self.timers.get(usize::from(n)).copied().flatten().is_some_and(|t| t.on()),
            Place::Counter(n) => self.counts.get(usize::from(n)).is_some_and(|(c, to)| c >= to),
        }
    }

    /// What counter `n` stands at.
    #[must_use]
    pub fn count(&self, n: u8) -> u32 {
        self.counts.get(usize::from(n)).map_or(0, |c| c.0)
    }

    fn put(&mut self, place: Place, on: bool) {
        match place {
            Place::Output(n) => {
                let word = u64::from(self.outputs);
                self.outputs = low(if on { word | bit(n) } else { word & !bit(n) });
            }
            Place::Memory(n) => self.memory = if on { self.memory | bit(n) } else { self.memory & !bit(n) },
            Place::Counter(n) if !on => {
                if let Some(c) = self.counts.get_mut(usize::from(n)) {
                    c.0 = 0;
                }
            }
            Place::Timer(n) if !on => {
                if let Some(t) = self.timers.get_mut(usize::from(n)).and_then(Option::as_mut) {
                    t.reset();
                }
            }
            Place::Input(_) | Place::Timer(_) | Place::Counter(_) => {}
        }
    }

    /// Stops it, as when its supply goes: its outputs drop and it forgets everything but its program.
    pub fn stop(&mut self) {
        *self = Self::new(core::mem::take(&mut self.program));
    }

    /// One scan with its inputs at `inputs`, `dt` after the last; gives its outputs.
    pub fn scan(&mut self, inputs: u32, dt: Seconds) -> u32 {
        self.inputs = inputs;
        let mut stack = [false; DEEP];
        let mut depth = 0_usize;
        // Whether the rung has driven something: the next contact loaded begins another.
        let mut driven = false;
        for k in 0..self.program.steps.len() {
            let Some(step) = self.program.steps.get(k).copied() else { break };
            if let Step::Contact(Join::Load, place, turned) = step {
                depth = if driven { 0 } else { depth };
                if let Some(s) = stack.get_mut(depth) {
                    *s = self.on(place) != turned;
                }
                (depth, driven) = (depth + 1, false);
                continue;
            }
            let top = depth.saturating_sub(1);
            let result = stack.get(top).copied().unwrap_or(false);
            let next = match step {
                Step::Contact(join, place, turned) => joined(join, result, self.on(place) != turned),
                Step::Block(join) => {
                    depth = top;
                    let under = stack.get(depth.saturating_sub(1)).copied().unwrap_or(false);
                    joined(join, under, result)
                }
                Step::Not => !result,
                Step::Edge(up, at) => self.edge(at, result, up),
                drives => {
                    driven = true;
                    self.drive(drives, result, dt);
                    continue;
                }
            };
            if let Some(s) = stack.get_mut(depth.saturating_sub(1)) {
                *s = next;
            }
        }
        self.outputs
    }

    /// Whether `now` has just come on, or gone off, since the last scan's.
    fn edge(&mut self, at: usize, now: bool, up: bool) -> bool {
        let before = self.edges.get_mut(at).map_or(now, |e| core::mem::replace(e, now));
        if up { now && !before } else { before && !now }
    }

    fn drive(&mut self, step: Step, result: bool, dt: Seconds) {
        match step {
            Step::Store(place, turned) => self.put(place, result != turned),
            Step::Set(place) if result => self.put(place, true),
            Step::Reset(place) if result => self.put(place, false),
            Step::Time(n, kind, preset) => {
                if let Some(t) = self.timers.get_mut(usize::from(n)) {
                    t.get_or_insert_with(|| Timer::new(kind, Seconds::new(preset))).step(result, dt);
                }
            }
            Step::Count(n, to, at) => {
                let more = u32::from(self.edge(at, result, true));
                if let Some(c) = self.counts.get_mut(usize::from(n)) {
                    *c = (c.0.saturating_add(more), to);
                }
            }
            _ => {}
        }
    }
}

const fn joined(join: Join, a: bool, b: bool) -> bool {
    match join {
        Join::Load => b,
        Join::And => a && b,
        Join::Or => a || b,
        Join::Xor => a != b,
    }
}

#[cfg(test)]
mod tests;
