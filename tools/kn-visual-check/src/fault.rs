//! What a check finds.

use crate::cluster::Patch;

/// A box on the frame: its left, top, right and bottom edges, pixels, the last two past its end.
pub type Area = [usize; 4];

/// What is wrong, by the name a planted bench gives it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    /// A held scene seen from a still camera changed between two frames.
    Unsteady,
    /// Something was there, or gone, for one frame only.
    Flash,
    /// A surface showed something else every frame, as two in one plane do.
    Boil,
    /// Something changed at once and stayed, though only the camera moved.
    Step,
    /// A speck of pure black where a pass wrote what is not a number.
    Hole,
    /// The same bench 60 km from the origin looked different.
    Far,
    /// It looked different with what is out of view drawn too: something in view had been left out.
    Culled,
    /// It showed nothing but its background.
    Empty,
}

impl Kind {
    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Unsteady => "unsteady",
            Self::Flash => "flash",
            Self::Boil => "boil",
            Self::Step => "step",
            Self::Hole => "hole",
            Self::Far => "far",
            Self::Culled => "culled",
            Self::Empty => "empty",
        }
    }
}

/// One fault of a clip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    /// What is wrong.
    pub kind: Kind,
    /// The frame it is worst on, and how many show it.
    pub frame: usize,
    /// How many frames show it.
    pub frames: usize,
    /// Where it is on that frame.
    pub area: Area,
    /// The box round it on all of them.
    pub seen: Area,
    /// How many pixels it takes there.
    pub pixels: usize,
    /// How far the worst of them is from what it should be, levels of 255.
    pub levels: u8,
}

impl Fault {
    /// `patch` of frame `frame`, on that frame alone.
    #[must_use]
    pub const fn new(kind: Kind, frame: usize, patch: Patch) -> Self {
        let Patch { area, pixels, levels } = patch;
        Self { kind, frame, frames: 1, area, seen: area, pixels, levels }
    }

    /// Whether the two were seen in one place.
    #[must_use]
    pub const fn meets(&self, other: &Self) -> bool {
        let ([al, at, ar, ab], [bl, bt, br, bb]) = (self.seen, other.seen);
        al < br && bl < ar && at < bb && bt < ab
    }

    /// How bad it is, to list the worst first: how much of the picture, how strongly and how often.
    #[must_use]
    pub fn weight(&self) -> usize {
        self.pixels * usize::from(self.levels) * self.frames
    }
}
