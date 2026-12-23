//! A load under a tarpaulin in a wind that rises until something gives ([`kn_couple_weather::tarp`]): bench 4 of the weather lab.

use kn_couple_weather::fabric::Cloth;
use kn_couple_weather::tarp::Tarp;
use kn_units::{MetersPerSecond, Newtons, Seconds};

const DT: f64 = 1.0 / 240.0;
/// Steps in a beat of a sixtieth of a second.
const PER_BEAT: u32 = 4;
/// The wind at the start and at its height, m/s, and how much it rises a second, m/s².
const WIND: (f64, f64, f64) = (6.0, 40.0, 0.5);

/// How it is tied, and how old it is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum How {
    /// New, with a rope at every eyelet.
    #[default]
    New,
    /// New, one long side of it left loose.
    Loose,
    /// Ten years in the sun, with half its ropes.
    Old,
}

impl How {
    /// The one after it, round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::New => Self::Loose,
            Self::Loose => Self::Old,
            Self::Old => Self::New,
        }
    }

    /// In words.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::New => "new, tied all round",
            Self::Loose => "new, one side left loose",
            Self::Old => "ten years old, half its ropes",
        }
    }

    fn sheet(self) -> Tarp {
        match self {
            Self::New => Tarp::new(&Cloth::LORRY, |_| true),
            Self::Loose => Tarp::new(&Cloth::LORRY, |k| k >= 26 || k % 2 == 0),
            Self::Old => Tarp::new(&Cloth::LORRY.after(10.0), |k| k % 4 < 2),
        }
    }
}

/// What the panel reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TarpedReading {
    /// The wind.
    pub wind: MetersPerSecond,
    /// How many ropes hold, and of how many.
    pub ropes: (usize, usize),
    /// The hardest pull on one now, and since the start.
    pub pulls: (Newtons, Newtons),
    /// How long it is torn, m.
    pub torn: f64,
    /// Whether it has blown away.
    pub gone: bool,
}

/// The load under its sheet.
pub struct Tarped {
    how: How,
    tarp: Tarp,
    time: Seconds,
    most: f64,
}

impl Tarped {
    /// The sheet as `how` says, the wind at its start.
    #[must_use]
    pub fn new(how: How) -> Self {
        Self { how, tarp: how.sheet(), time: Seconds::new(0.0), most: 0.0 }
    }

    /// How it is tied.
    #[must_use]
    pub const fn how(&self) -> How {
        self.how
    }

    /// The sheet and its ropes, to draw.
    #[must_use]
    pub const fn tarp(&self) -> &Tarp {
        &self.tarp
    }

    /// The wind now, along the load.
    #[must_use]
    pub fn wind(&self) -> MetersPerSecond {
        let (start, most, rises) = WIND;
        MetersPerSecond::new((start + rises * self.time.value()).min(most))
    }

    /// What it reads.
    #[must_use]
    pub fn reading(&self) -> TarpedReading {
        TarpedReading {
            wind: self.wind(),
            ropes: (self.tarp.held(), self.tarp.ties.len()),
            pulls: (Newtons::new(self.tarp.hardest()), Newtons::new(self.most)),
            torn: self.tarp.sheet.torn(),
            gone: self.tarp.gone(),
        }
    }

    /// One 60 Hz beat.
    pub fn beat(&mut self) {
        if self.tarp.gone() {
            return;
        }
        for _ in 0..PER_BEAT {
            self.tarp.step(self.wind().value(), DT);
            self.time += Seconds::new(DT);
            self.most = self.most.max(self.tarp.hardest());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// In a wind that rises half a metre a second faster each second, the old sheet goes in the forties of seconds and the new ones are there after it.
    #[test]
    fn the_old_sheet_goes_and_the_new_ones_stay() {
        let ends = |how: How| {
            let mut t = Tarped::new(how);
            (0..60 * 60).for_each(|_| t.beat());
            println!("{how:?}: {:?} after {:?}", t.reading(), t.time);
            t.reading()
        };
        let [new, loose, old] = [How::New, How::New.next(), How::Old].map(ends);
        assert!(!new.gone && new.ropes.0 == new.ropes.1 && !loose.gone && loose.pulls.1 > new.pulls.1);
        assert!(old.gone && (20.0..32.0).contains(&old.wind.value()));
    }
}
