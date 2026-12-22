//! Glazing breaking (`damage-wear-impacts.md` §5; UN ECE Regulation 43). Toughened glass holds its temper's stored
//! energy until a blow passes its dicing energy, then dices whole and leaves its frame open; laminated glass cracks
//! its plies at a few joules into a star and then a web, and its interlayer (0.76 mm PVB) holds the pane in its frame,
//! airtight, until the blow passes the interlayer's tearing energy. The energies are each pane's own numbers: the
//! design gives 2–6 J sharp and 15–30 J blunt to dice a toughened pane, 3–8 J to crack a laminated ply and 180–350 J
//! for the interlayer to tear through.

mod racking;

pub use racking::Rebate;

/// The breach an interlayer tears for each tearing energy, m²: the design's 10 cm.
const BREACH: f64 = 0.01;

/// What kind of glazing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// Toughened (tempered): dices whole past `dice` joules.
    Toughened {
        /// The blunt blow that dices it, J.
        dice: f64,
    },
    /// Laminated: cracks past `crack` joules, tears through its interlayer past `tear`.
    Laminated {
        /// The blow that cracks a ply, J.
        crack: f64,
        /// The blow that tears the interlayer through, J.
        tear: f64,
    },
}

/// A pane's state.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Pane {
    /// Whole.
    Intact,
    /// A toughened pane diced: its frame is open.
    Diced,
    /// A laminated pane cracked into a web: `density` of its area crazed, still airtight.
    Cracked {
        /// How much of it the cracks cover, 0 to 1.
        density: f64,
    },
    /// A laminated pane torn through its interlayer: the breach, m², a 10 cm square for each tearing energy.
    Torn {
        /// The breach's area, m².
        hole: f64,
    },
}

/// A pane of glazing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Glazing {
    /// Its kind.
    pub kind: Kind,
    /// Its state.
    pub pane: Pane,
}

impl Glazing {
    /// A whole pane of `kind`.
    #[must_use]
    pub const fn new(kind: Kind) -> Self {
        Self { kind, pane: Pane::Intact }
    }

    /// A blow of `energy` joules.
    pub fn strike(&mut self, energy: f64) {
        self.pane = match (self.kind, self.pane) {
            (_, Pane::Diced | Pane::Torn { .. }) => self.pane,
            (Kind::Toughened { dice }, _) => {
                if energy > dice {
                    Pane::Diced
                } else {
                    self.pane
                }
            }
            (Kind::Laminated { crack, tear }, before) => {
                if energy > tear {
                    Pane::Torn { hole: BREACH * energy / tear }
                } else if energy > crack {
                    let earlier = match before {
                        Pane::Cracked { density } => density,
                        _ => 0.0,
                    };
                    Pane::Cracked { density: (earlier + energy / tear).min(1.0) }
                } else {
                    before
                }
            }
        };
    }

    /// The area open through a frame of `frame` m²: all of it diced, the breach torn, none whole or cracked.
    #[must_use]
    pub fn open(&self, frame: f64) -> f64 {
        match self.pane {
            Pane::Diced => frame,
            Pane::Torn { hole } => hole.min(frame),
            Pane::Intact | Pane::Cracked { .. } => 0.0,
        }
    }
}

#[cfg(test)]
mod tests;
