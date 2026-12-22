//! Glazing breaking (`damage-wear-impacts.md` §5; UN ECE Regulation 43). Toughened glass holds its temper's stored
//! energy until a blow passes its dicing energy, then dices whole and leaves its frame open; laminated glass cracks
//! its plies at a few joules into a star and then a web, and its interlayer (0.76 mm PVB) holds the pane in its frame,
//! airtight, until the blow passes the interlayer's tearing energy. The energies are each pane's own numbers: the
//! design gives 2–6 J sharp and 15–30 J blunt to dice a toughened pane, 3–8 J to crack a laminated ply and 180–350 J
//! for the interlayer to tear through. A plastic pane does neither: polycarbonate bows and stays, acrylic runs a crack and
//! then loses a piece, and both, thirty times softer than glass, bend with a frame that would break it.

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
    /// Polycarbonate, a forestry cab's: bows for good past `yields` joules and is only holed past `tear`.
    Polycarbonate {
        /// The blow that leaves it bowed, J.
        yields: f64,
        /// The blow that goes through it, J.
        tear: f64,
    },
    /// Stretched acrylic, an aircraft's: a line of crack past `crack` joules, a piece out of it past `breaks`.
    Acrylic {
        /// The blow that starts a crack, J.
        crack: f64,
        /// The blow that knocks a piece out, J.
        breaks: f64,
    },
}

impl Kind {
    /// The blows that crack and go through a sheet of the same thickness stand about so to a toughened pane's: ten times for
    /// polycarbonate (`damage-wear-impacts.md` §5), for which 15 J dices a 5 mm pane and 150 go through a 5 mm sheet.
    pub const FORESTRY: Self = Self::Polycarbonate { yields: 40.0, tear: 150.0 };
    /// A light aircraft's 6 mm canopy (estimates).
    pub const CANOPY: Self = Self::Acrylic { crack: 12.0, breaks: 45.0 };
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
    /// A plastic pane bowed out of its shape for good, still tight.
    Bowed {
        /// The work that has gone into bowing it, over what would go through it, 0 to 1.
        share: f64,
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
            (Kind::Polycarbonate { yields, tear }, before) => {
                let earlier = if let Pane::Bowed { share } = before { share } else { 0.0 };
                if energy > tear {
                    Pane::Torn { hole: BREACH * energy / tear }
                } else if energy > yields {
                    Pane::Bowed { share: (earlier + (energy - yields) / tear).min(1.0) }
                } else {
                    before
                }
            }
            (Kind::Acrylic { crack, breaks }, before) => {
                let earlier = if let Pane::Cracked { density } = before { density } else { 0.0 };
                // A crack in it already is where the next blow opens it: it breaks the sooner for it.
                if energy > breaks * (1.0 - earlier) {
                    Pane::Torn { hole: BREACH * energy / breaks }
                } else if energy > crack {
                    Pane::Cracked { density: (earlier + energy / breaks).min(1.0) }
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
            Pane::Intact | Pane::Cracked { .. } | Pane::Bowed { .. } => 0.0,
        }
    }
}

#[cfg(test)]
mod tests;
