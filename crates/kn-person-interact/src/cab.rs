//! Getting into a cab through a real opening (`person-motion-interaction.md` §3.1, steps 1 and 2; ISO 7250-1).
//!
//! A door is used only when its latch opens: a locked, jammed or blocked door refuses. The body passes an opening
//! crouched, a box 0.48 m wide, 0.34 m deep and 1.05 m high, or crawling, 0.88 m high; a narrower opening than the
//! body's width, or lower than its crawl, refuses entry with its reason, and the builder warns of it.

use kn_units::Meters;

/// The crouched body's width (§3.1).
pub const WIDTH: Meters = Meters::new(0.48);
/// The crouched body's depth (§3.1).
pub const DEPTH: Meters = Meters::new(0.34);
/// The crouched body's height (§3.1).
pub const CROUCHED: Meters = Meters::new(1.05);
/// The body's height crawling tight (§3.1).
pub const CRAWL: Meters = Meters::new(0.88);

/// An opening in a cab's side or roof, as the body meets it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Opening {
    /// Its clear width.
    pub width: Meters,
    /// Its clear height (or, for a hatch, its other side).
    pub height: Meters,
    /// Whether its latch opens.
    pub unlocked: bool,
    /// Whether something outside or crash damage stops it opening.
    pub blocked: bool,
}

/// How a body goes through an opening, or why not.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Entry {
    /// Crouched.
    Crouched,
    /// Crawling.
    Crawling,
    /// Locked.
    Locked,
    /// Blocked or jammed.
    Blocked,
    /// Too narrow for the body ("Door opening too narrow to enter").
    TooNarrow {
        /// By how much.
        short: Meters,
    },
    /// Too low even crawling.
    TooLow {
        /// By how much.
        short: Meters,
    },
}

impl Opening {
    /// How the crouched body passes through it: the body's section across its way, its width by its height, must
    /// fit within the opening's (a straight sweep through a flat opening).
    #[must_use]
    pub fn entry(&self) -> Entry {
        if !self.unlocked {
            return Entry::Locked;
        }
        if self.blocked {
            return Entry::Blocked;
        }
        // The body's width goes across the opening's narrower side, its height along the wider: a hatch may be met
        // either way round, and a door is taller than it is wide.
        let (w, h) = (self.width.value(), self.height.value());
        let (narrow, tall) = if w <= h { (w, h) } else { (h, w) };
        if narrow < WIDTH.value() {
            return Entry::TooNarrow { short: Meters::new(WIDTH.value() - narrow) };
        }
        if tall >= CROUCHED.value() {
            Entry::Crouched
        } else if tall >= CRAWL.value() {
            Entry::Crawling
        } else {
            Entry::TooLow { short: Meters::new(CRAWL.value() - tall) }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn door(width: f64, height: f64) -> Opening {
        Opening { width: Meters::new(width), height: Meters::new(height), unlocked: true, blocked: false }
    }

    /// PER-11: an unlocked 0.85 m door (1.2 m high) is entered crouched; the same door locked or blocked refuses; a
    /// 0.35 m player-built hatch is too narrow by 0.13 m; a 0.6 × 0.9 m hatch is crawled through.
    #[test]
    fn per11_openings() {
        assert_eq!(door(0.85, 1.2).entry(), Entry::Crouched);
        assert_eq!(Opening { unlocked: false, ..door(0.85, 1.2) }.entry(), Entry::Locked);
        assert_eq!(Opening { blocked: true, ..door(0.85, 1.2) }.entry(), Entry::Blocked);
        let Entry::TooNarrow { short } = door(0.35, 0.35).entry() else { panic!() };
        assert!((short.value() - 0.13).abs() < 1e-12);
        assert_eq!(door(0.6, 0.9).entry(), Entry::Crawling);
        assert!(matches!(door(0.6, 0.6).entry(), Entry::TooLow { .. }));
    }
}
