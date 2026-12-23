//! What a spring's steel stands: how it takes a set worked past its yield, how it creeps under what it carries, how many
//! turns of the road it lasts, and what is left of a coil or a stack of leaves that has broken.
//!
//! **Set.** A section worked past its skin's yield keeps an elastic core. A round bar twisted to `e` times the twist at its
//! yield bears `4/3 (1 − 1/(4 e³))` of its yield's torque, a flat one bent as far `3/2 (1 − 1/(3 e²))` of its yield's moment
//! (elastic–perfectly plastic; Timoshenko, *Strength of Materials*, part II). Let go, it springs back by what it bore and
//! keeps the rest.
//!
//! **Creep.** Under a standing load a spring loses length by the logarithm of time, the presetting it had at its maker's its
//! first day. How much is an estimate: 4 % of its travel in ten years for a car's coil at 0.56 of its yield, by the stress
//! squared.
//!
//! **Life.**
//! - A coil's wire, in shear: 0.9 of its ultimate at 1 000 turns down to its endurance at 10⁷, a straight line on logarithms
//!   (Budynas & Nisbett, *Shigley's Mechanical Engineering Design*, §6-8, §10-9), its mean by Goodman's line, its
//!   ultimate in shear 0.67 of that in tension. A peened wire's endurance is Zimmerli's, 398 MPa either way about 534 (the
//!   same, eq. 10-29), which a car's spring under its coat has. One whose coat is gone rusts, and the pits take its peening
//!   with them: it is left with what unpeened oil-tempered wire bears, 0.13 of its tensile strength either way (Associated
//!   Spring's figure, as D. A. N. Smith's *Design and Analysis* notes give it).
//! - A leaf, in bending: 51CrV4's own bending tests, `σ_max ((1 − R)/2)^0.143 = 3 623 MPa N^(−0.1419)`, which ran out at
//!   5 × 10⁶ (Gomes and others, *Metals* 15(3), 315, 2025; yield 1 271 MPa). A range that would outlast that does nothing.
//!   Its leaves are nipped as a truck's are, so that all bear alike.
//!
//! **Broken.** A coil's two pieces wind past each other until the broken ends lie on the next turn: one turn works no longer,
//! and one pitch has closed to a wire's thickness. A stack loses one leaf, and the rest bear its share; the first leaf has the
//! eyes, and goes last.

use kn_units::{Meters, Newtons, Pascals, Seconds};

use crate::leaf::Leaf;
use crate::spring::Coil;

/// A car's spring wire's tensile strength, Pa: 54SiCr6 hardened and tempered (EN 10089's 1 450 to 1 750, its top).
pub const WIRE: f64 = 1.75e9;
/// Its shear yield once preset, of that (Shigley, table 10-6: 0.65 to 0.75 for hardened and tempered steel).
const YIELDS: f64 = 0.65;
/// Its ultimate in shear, of that (Shigley, eq. 10-30).
const SHEARS: f64 = 0.67;
/// Zimmerli's endurance for peened wire: how much either way, Pa, about what mean.
const PEENED: [f64; 2] = [398e6, 534e6];
/// An unpeened wire's either way about none, of its tensile strength.
const PITTED: f64 = 0.13;
/// The turns its line runs between, and where it starts, of its ultimate in shear.
const TURNS: [f64; 2] = [1e3, 1e7];
const STARTS: f64 = 0.9;
/// A leaf's yield in bending, Pa (Gomes and others).
const LEAF_YIELDS: f64 = 1.271e9;
/// Its curve: its strength at one turn, Pa, its exponent, its mean's, and the turns past which it lasts.
const LEAF: [f64; 4] = [3.623e9, 0.1419, 0.143, 5e6];
/// What a spring at its yield creeps by in each tenfold of time, of its travel: an estimate.
const CREEPS: f64 = 0.036;
/// The age its presetting gave it, s: a day's.
const PRESET: f64 = 86_400.0;

/// A section that is twisted or bent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Section {
    Round,
    Flat,
}

impl Section {
    /// What it bears worked to `far` times its yield's travel, of what it bears there.
    fn bears(self, far: f64) -> f64 {
        if far <= 1.0 {
            return far;
        }
        match self {
            Self::Round => 4.0 / 3.0 * (1.0 - 0.25 / (far * far * far)),
            Self::Flat => 1.5 * (1.0 - 1.0 / (3.0 * far * far)),
        }
    }
}

/// What it keeps of a travel of `far`, m, that would take a stress `asked` were it elastic, yielding at `yields`.
fn kept(section: Section, far: Meters, [asked, yields]: [Pascals; 2]) -> Meters {
    let over = asked.value() / yields.value();
    if over <= 1.0 { Meters::new(0.0) } else { far * (1.0 - section.bears(over) / over) }
}

/// What a travel of `far`, borne at a `stress` for `dt` by a spring `age` old, creeps by.
fn creeps(far: Meters, [stress, yields]: [Pascals; 2], (age, dt): (Seconds, Seconds)) -> Meters {
    let share = stress.value() / yields.value();
    far * (CREEPS * share * share * dt.value() / ((age.value() + PRESET) * core::f64::consts::LN_10))
}

/// A spring whose steel sets, creeps, tires and breaks.
pub trait Steel {
    /// What it keeps, squeezed by `far` from the length it had before it ever yielded.
    fn sets(&self, far: Meters) -> Meters;
    /// What it creeps by over `dt`, `age` old, squeezed by `far`.
    fn creeps(&self, far: Meters, clock: (Seconds, Seconds)) -> Meters;
    /// The stress in it squeezed by `far` as it is.
    fn stress(&self, far: Meters) -> Pascals;
    /// The share of its life one turn of stress between two takes, `rust` of its coat gone: 0 none, 1 all.
    fn spends(&self, range: Pascals, mean: Pascals, rust: f64) -> f64;
    /// Breaks it once: how much shorter it stands free, or none where nothing of it is left to push.
    fn breaks(&mut self) -> Option<Meters>;
}

impl Steel for Coil {
    fn sets(&self, far: Meters) -> Meters {
        kept(Section::Round, far, [Steel::stress(self, far), Pascals::new(YIELDS * WIRE)])
    }

    fn creeps(&self, far: Meters, clock: (Seconds, Seconds)) -> Meters {
        creeps(far, [Steel::stress(self, far), Pascals::new(YIELDS * WIRE)], clock)
    }

    fn stress(&self, far: Meters) -> Pascals {
        self.shear(Newtons::new(self.rate().value() * far.value().max(0.0)))
    }

    fn spends(&self, range: Pascals, mean: Pascals, rust: f64) -> f64 {
        let most = SHEARS * WIRE;
        let new = PEENED[0] / (1.0 - PEENED[1] / most);
        let endures = new * libm::pow(PITTED * WIRE / new, rust.clamp(0.0, 1.0));
        let alone = 0.5 * range.value() / (1.0 - mean.value().max(0.0) / most).max(0.05);
        if alone <= 0.0 {
            return 0.0;
        }
        let slope = libm::log(TURNS[1] / TURNS[0]) / libm::log(STARTS * most / endures);
        (libm::pow(alone / endures, slope) / TURNS[1]).min(1.0)
    }

    fn breaks(&mut self) -> Option<Meters> {
        let pitch = (self.free - self.wire * (2.0 + self.dead)) / self.active;
        if self.active < 2.0 {
            return None;
        }
        self.active -= 1.0;
        self.dead += 1.0;
        self.free = self.free - pitch + self.wire;
        Some(pitch - self.wire)
    }
}

impl Steel for Leaf {
    fn sets(&self, far: Meters) -> Meters {
        kept(Section::Flat, far, [Steel::stress(self, far), Pascals::new(LEAF_YIELDS)])
    }

    fn creeps(&self, far: Meters, clock: (Seconds, Seconds)) -> Meters {
        creeps(far, [Steel::stress(self, far), Pascals::new(LEAF_YIELDS)], clock)
    }

    fn stress(&self, far: Meters) -> Pascals {
        Self::stress(self, Newtons::new(self.rate().value() * far.value().max(0.0)))
    }

    fn spends(&self, range: Pascals, mean: Pascals, _rust: f64) -> f64 {
        let half = 0.5 * range.value();
        let most = mean.value() + half;
        if half <= 0.0 || most <= 0.0 {
            return 0.0;
        }
        let [at_one, slope, share, outlasts] = LEAF;
        let turns = libm::pow(at_one / (most * libm::pow((half / most).min(1.0), share)), 1.0 / slope);
        if turns > outlasts { 0.0 } else { (1.0 / turns).min(1.0) }
    }

    fn breaks(&mut self) -> Option<Meters> {
        if self.graded > 1.0 {
            self.graded -= 1.0;
        } else if self.full >= 1.0 {
            self.full -= 1.0;
        } else {
            return None;
        }
        self.held = 0.0;
        Some(Meters::new(0.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn coil() -> Coil {
        let [wire, coil, free] = [0.013, 0.12, 0.407].map(Meters::new);
        Coil { wire, coil, active: 6.3, free, dead: 0.0 }
    }

    #[test]
    fn a_rusted_coil_lasts_a_hundredth_of_a_new_one_and_a_new_one_lasts() {
        let c = coil();
        let turn = |half: f64, rust| c.spends(Pascals::new(2e6 * half), Pascals::new(640e6), rust);
        // By hand: Goodman 250 / (1 − 640/1172.5) = 550 MPa; ln 10⁴ / ln(1055/227.5) = 6.00; (550/227.5)^6 = 200:
        // 10⁷ / 200 = 50 000 turns.
        let rusted = 1.0 / turn(250.0, 1.0);
        assert!((rusted / 50_000.0 - 1.0).abs() < 0.02, "{rusted}");
        assert!(1.0 / turn(250.0, 0.0) > 1e9);
        // Zimmerli's own point is 10⁷ turns of a new one.
        let zimmerli = c.spends(Pascals::new(796e6), Pascals::new(534e6), 0.0);
        assert!((1e7 * zimmerli - 1.0).abs() < 1e-9, "{zimmerli}");
    }

    #[test]
    fn a_leaf_lasts_as_51crv4_does_in_bending() {
        let [length, width, thickness] = [1.6, 0.09, 0.018].map(Meters::new);
        let l = Leaf { length, width, thickness, full: 1.0, graded: 5.0, friction: 0.0, held: 0.0 };
        // Its load a third up and down, 465 ± 155 MPa: 620^0.857 × 155^0.143 = 508, (3623/508)^7.047 = 1.02 × 10⁶.
        let turns = 1.0 / l.spends(Pascals::new(310e6), Pascals::new(465e6), 0.0);
        assert!((turns / 1.02e6 - 1.0).abs() < 0.03, "{turns}");
        // A tenth does nothing.
        assert!(l.spends(Pascals::new(93e6), Pascals::new(465e6), 0.0) == 0.0);
    }

    #[test]
    fn a_spring_past_its_yield_keeps_a_set() {
        let (c, l) = (coil(), Leaf { full: 1.0, ..leaf() });
        // Twisted to one and a half its yield's: 4/3 (1 − 1/13.5) = 1.2346 borne, 0.2654 of 1.5 kept.
        let far = Meters::new(1.5 * YIELDS * WIRE / Steel::stress(&c, Meters::new(1.0)).value());
        assert!((c.sets(far) / far - 0.2654 / 1.5).abs() < 1e-4);
        assert!(c.sets(far * 0.6) == Meters::new(0.0));
        // Bent to twice: 3/2 (1 − 1/12) = 1.375, 0.625 of 2 kept.
        let far = Meters::new(2.0 * LEAF_YIELDS / Steel::stress(&l, Meters::new(1.0)).value());
        assert!((l.sets(far) / far - 0.3125).abs() < 1e-9);
    }

    fn leaf() -> Leaf {
        let [length, width, thickness] = [1.4, 0.06, 0.0075].map(Meters::new);
        Leaf { length, width, thickness, full: 0.0, graded: 7.0, friction: 0.0, held: 0.0 }
    }

    #[test]
    fn a_broken_coil_stands_a_loaded_pitch_less_a_wire_shorter() {
        let mut c = coil();
        let load = 4_000.0;
        let stands = |c: &Coil| c.free.value() - load / c.rate().value();
        let was = stands(&c);
        // Its pitch free is (407 − 26) / 6.3 = 60.5 mm; loaded, 155.6 / 6.3 = 24.7 less: 35.8, and a wire of 13 stays.
        let _ = c.breaks().unwrap();
        assert!((was - stands(&c) - 0.0228).abs() < 2e-4, "{}", was - stands(&c));
        assert!((c.solid() - coil().solid()).value().abs() < 1e-12);
        // Seven leaves lose one after the other, the first last.
        let mut l = leaf();
        let rate = l.rate().value();
        assert!(l.breaks().is_some() && (l.rate().value() / rate - 6.0 / 7.0).abs() < 1e-12);
        assert_eq!((0..9).take_while(|_| l.breaks().is_some()).count(), 5);
    }

    #[test]
    fn a_coil_sags_a_few_per_cent_in_ten_years() {
        let mut c = coil();
        let free = c.free;
        let far = Meters::new(0.156);
        // A day at a time.
        let day = Seconds::new(PRESET);
        for n in 0..3_650_u32 {
            c.free -= c.creeps(far, (day * f64::from(n), day));
        }
        let share = (free - c.free) / far;
        assert!((0.03..0.05).contains(&share), "{share}");
    }
}
