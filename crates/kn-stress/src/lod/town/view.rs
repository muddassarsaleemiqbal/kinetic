//! The town as somebody watching it sees it, for the level of detail lab (`kn-lab-lod`): its streets, its breakers, the
//! vehicles on its posts and the arcs burning; and the two things they can do to it, stand somewhere and bring a line
//! down.

use kn_net::ac::Breaker;

use super::{GridTown, POST, SPAN, Strike, cadence, place};
use crate::scenes::grid::BUSES;

/// A street: its ends, east and north, m, and how it stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StreetView {
    /// Its ends.
    pub ends: [(f64, f64); 2],
    /// Whether its equivalent stands in for it.
    pub reduced: bool,
    /// Whether every breaker between it and its station is closed.
    pub live: bool,
}

/// A feeder's breaker: where it is, east and north, m, and whether it is closed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BreakerView {
    /// Where.
    pub at: (f64, f64),
    /// Closed.
    pub closed: bool,
}

/// What stands at a post.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PostKind {
    /// A car: whether it charges, and the ticks between two of its steps.
    Car {
        /// Charging.
        on: bool,
        /// Ticks.
        every: u64,
    },
    /// A genset: whether it is on the grid, and what it gives, W.
    Set {
        /// On the grid.
        joined: bool,
        /// W.
        output: f64,
    },
}

/// A vehicle at a post on a street.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Post {
    /// Where, east and north, m.
    pub at: (f64, f64),
    /// What.
    pub kind: PostKind,
}

/// A line flashed over and burning, east and north, m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc(pub (f64, f64));

impl GridTown {
    /// Half its width, m: its streets lie within it of the middle.
    #[must_use]
    pub const fn half(&self) -> f64 {
        self.half
    }

    /// Where the player is now, east and north, m.
    #[must_use]
    pub fn player_now(&self) -> (f64, f64) {
        self.player(crate::time_of(self.reading.steps, self.stage.dt))
    }

    /// Stands the player at `at`, east and north, m, or sends them back on their drive.
    pub const fn stand(&mut self, at: Option<(f64, f64)>) {
        self.stood = at;
    }

    /// Flashes the line nearest `at` over on the next step, across all three phases if `bolted`, or one phase to earth.
    pub fn flash_over(&mut self, at: (f64, f64), bolted: bool) {
        let far = |f: (f64, f64)| libm::hypot(f.0 - at.0, f.1 - at.1);
        let nearest = self.flashes.iter().enumerate().min_by(|(_, a), (_, b)| far(a.at).total_cmp(&far(b.at)));
        self.asked = nearest.map(|(flash, _)| Strike { flash, bolted });
    }

    /// Its streets.
    #[must_use]
    pub fn streets(&self) -> Vec<StreetView> {
        let closed = self.closed();
        let view = |(k, s): (usize, &super::Street)| {
            let [head, middle] = closed.get(s.feeder).copied().unwrap_or([false; 2]);
            StreetView { ends: s.ends, reduced: s.reduced(), live: head && (k % 2 == 0 || middle) }
        };
        self.streets.iter().enumerate().map(view).collect()
    }

    /// Its feeders' breakers.
    #[must_use]
    pub fn breakers(&self) -> Vec<BreakerView> {
        let mut out = Vec::new();
        for (pair, closed) in self.streets.chunks(2).zip(self.closed()) {
            for (street, closed) in pair.iter().zip(closed) {
                let (east, north) = street.ends[0];
                out.push(BreakerView { at: (east - 0.5 * SPAN, north), closed });
            }
        }
        out
    }

    /// The vehicles at its posts.
    #[must_use]
    pub fn posts(&self) -> Vec<Post> {
        let player = self.player_now();
        let cars = self.cars.iter().map(|c| {
            let every = cadence(self.tiers, c.at, player);
            Post { at: c.at, kind: PostKind::Car { on: c.on, every } }
        });
        let net = self.stage.ac.get(self.grid.net).map(|c| &c.net);
        let sets = self.sets.iter().filter_map(|s| {
            let (east, north) = self.streets.get(s.street)?.ends[0];
            let at = place((east - SPAN, north), POST);
            let joined = net.is_some_and(|n| s.closed(n));
            Some(Post { at, kind: PostKind::Set { joined, output: s.power() } })
        });
        cars.chain(sets).collect()
    }

    /// The arcs burning now.
    #[must_use]
    pub fn arcs(&self) -> Vec<Arc> {
        self.burning.iter().filter_map(|&(k, _)| Some(Arc(self.flashes.get(k)?.at))).collect()
    }

    /// Whether each feeder's breakers are closed: its head's and its middle's.
    fn closed(&self) -> Vec<[bool; 2]> {
        let net = self.stage.ac.get(self.grid.net).map(|c| &c.net);
        let shut = |b| net.and_then(|n| n.get::<Breaker>(b)).is_some_and(Breaker::closed);
        self.grid.feeders.iter().map(|f| f.breakers.map(shut)).collect()
    }
}

const _: () = assert!(POST < BUSES / 2, "the posts are on their feeder's first street");
