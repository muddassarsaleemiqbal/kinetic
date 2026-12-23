//! What the road takes out of a spring in its place (`kn_suspension::steel`): it sets where a hole drives it past its yield,
//! sags as it ages, counts its turns by rainflow (`kn_fatigue`), and breaks.

use kn_fatigue::Rainflow;
use kn_suspension::steel::Steel;
use kn_units::{Meters, Pascals, Seconds};

use super::sprung::{Parts, Sprung};

/// A swing of the stress smaller than this is none, Pa: under a fortieth of what any spring steel minds.
const GATE: f64 = 10e6;
/// Where the next of a stack's leaves, or the next turn of a broken coil, stands as one breaks, of its own life: they were in
/// one batch and on one road, but no two last alike. An estimate.
const NEXT: f64 = 0.8;
/// A spring's creep is taken off it this much at a time, m, so that a parked vehicle sleeps on.
const STEP: f64 = 2e-5;

/// One corner's spring and its years: the coil's, or the leaves' where it has no coil.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tired {
    /// The share of its coat that is gone, 0 none to 1 all: what is bare rusts.
    pub rust: f64,
    /// How many turns each of the road's counts for, and how many seconds each of its own: 1 in life.
    pub pace: f64,
    /// How old it is.
    pub age: Seconds,
    /// The share of its life that is gone, broken at 1.
    pub spent: f64,
    turns: Rainflow,
    /// How much shorter it is for having been worked past its yield, and for its age.
    set: Meters,
    crept: Meters,
    /// How much of its creep it has not been shortened by yet.
    due: Meters,
    broken: u32,
}

impl Tired {
    /// A spring just fitted, `rust` of its coat gone.
    #[must_use]
    pub fn new(rust: f64) -> Self {
        let turns = Rainflow::new(Pascals::new(GATE));
        let none = Meters::new(0.0);
        Self {
            rust,
            pace: 1.0,
            age: Seconds::new(0.0),
            spent: 0.0,
            turns,
            set: none,
            crept: none,
            due: none,
            broken: 0,
        }
    }

    /// How many times it has broken: a coil's turns, a stack's leaves.
    #[must_use]
    pub const fn broken(&self) -> u32 {
        self.broken
    }

    /// How much lower it lets its corner stand, unbroken, for its set and its age.
    #[must_use]
    pub fn sagged(&self) -> Meters {
        self.set + self.crept
    }

    /// Takes the step the world has just made of `sprung`. True as it breaks.
    pub fn finish(&mut self, sprung: &mut Sprung, step: Seconds) -> bool {
        let length = sprung.length();
        let Parts { coil, leaf, .. } = &mut sprung.parts;
        let (gone, broke, left) = if let Some((coil, more)) = coil {
            let far = coil.free + *more - length;
            let (gone, broke) = self.works(coil, far, step);
            coil.free -= gone;
            let left = !broke || coil.breaks().is_some();
            (gone, broke, left)
        } else if let Some((leaf, free)) = leaf {
            let (gone, broke) = self.works(leaf, *free - length, step);
            *free -= gone;
            let left = !broke || leaf.breaks().is_some();
            (gone, broke, left)
        } else {
            return false;
        };
        if !left {
            (sprung.parts.coil, sprung.parts.leaf) = (None, None);
        }
        if broke {
            self.broken += 1;
            self.spent = NEXT;
            // What is left has yielded nowhere yet as it is now.
            self.set = Meters::new(0.0);
        }
        if broke || gone.value() > 0.0 {
            sprung.changed();
        }
        broke
    }

    /// One step of a `spring` squeezed by `far`: how much shorter it is for it, and whether it has broken.
    fn works(&mut self, spring: &impl Steel, far: Meters, step: Seconds) -> (Meters, bool) {
        let set = spring.sets(far + self.set).max(self.set) - self.set;
        let dt = step * self.pace;
        let crept = if far.value() > 0.0 { spring.creeps(far, (self.age, dt)) } else { Meters::new(0.0) };
        self.age += dt;
        self.set += set;
        self.crept += crept;
        self.due += crept;
        let mut gone = set;
        if self.due.value() > STEP {
            gone += self.due;
            self.due = Meters::new(0.0);
        }
        let (rust, spent) = (self.rust, &mut self.spent);
        let pace = self.pace;
        self.turns.sample(spring.stress(far), |turn| {
            *spent += pace * turn.count * spring.spends(turn.range, turn.mean, rust);
        });
        (gone, self.spent >= 1.0)
    }
}
