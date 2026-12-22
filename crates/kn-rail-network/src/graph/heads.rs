//! What lies on an edge's rail heads (`rail.md` §3.1): water, crushed leaves and sand, kept every [`CELL`] along it.
//!
//! The weather and the season lay the film, sanders sand it, and each wheelset that passes takes some of all three with it,
//! so the axles behind the first find better rail and a train finds the last one's sand.
//!
//! The grease on each rail's gauge face is kept beside it ([`Heads::grease`]): a bar by the track lays it, and the flanges that rub there carry
//! it on. Where a flange and a rail roll together their two films come out of the contact split in half, as a film between two
//! rollers does (Greener & Middleman 1975, *Ind. Eng. Chem. Fundam.* 14(1): between equal rollers the split is even), so a wheel round its circumference and
//! the rail it runs along come toward the same film, and grease travels down the line from flange to rail to flange.

use kn_units::{Kilograms, Meters};
use serde::{Deserialize, Serialize};

use super::network::{EdgeId, Side};

/// The length of head kept as one, m.
const CELL: f64 = 2.0;
/// The sand on a metre of rail that all but `1/e` covers it, kg: 2 g. A nozzle's 1 kg a minute lays 1.7 g a metre at
/// 36 km/h (`rail.md` §3.1's 0.5 to 1.5 kg a minute).
const COVERS: f64 = 0.002;
/// The share of the water, of the leaf film and of the sand that a passing axle takes off. Choices of this design: a
/// leaf film outlasts a train, water comes off in a few tens of axles, and sand is crushed and blown away in a few.
const SCRUBBED: [f64; 3] = [0.05, 0.01, 0.4];

/// The share of the grease between them that a flange and a rail lose each time they rub, squeezed out below and burnt off (a choice of this
/// design: a greased curve stays so for some hundred axles).
const LOST: f64 = 0.01;
/// A wheel's circumference, over which its flange's film is spread, m: a 0.92 m wheel's.
const ROUND: f64 = 2.9;

/// What covers a rail head, each a share of it from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Film {
    /// Wet with rain, dew or melted frost.
    pub water: f64,
    /// Under crushed leaves.
    pub leaves: f64,
    /// Sanded.
    pub sand: f64,
}

/// An edge's rail heads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Heads {
    pub(super) edge: EdgeId,
    length: f64,
    cells: Vec<Film>,
    /// How much of the inner and the outer rail's gauge face lies under grease, each cell's share from 0 to 1; empty where none was laid.
    #[serde(default)]
    grease: Vec<[f64; 2]>,
}

#[expect(clippy::as_conversions, clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a bounded count")]
fn index(cells: f64) -> usize {
    cells.clamp(0.0, 1e9) as usize
}

impl Heads {
    /// The clean, dry heads of `edge`, `length` long.
    pub(super) fn new(edge: EdgeId, length: Meters) -> Self {
        let cells = index(libm::ceil(length.value() / CELL)).max(1);
        Self { edge, length: length.value(), cells: vec![Film::default(); cells], grease: Vec::new() }
    }

    fn cell(&self, station: Meters) -> usize {
        index(station.value() / CELL).min(self.cells.len().saturating_sub(1))
    }

    /// What covers the heads at `station`.
    #[must_use]
    pub fn at(&self, station: Meters) -> Film {
        self.cells.get(self.cell(station)).copied().unwrap_or_default()
    }

    /// Lets `lay` change the film of every stretch from `from` to `to`, given the station of its middle: rain, dew, a
    /// wood's leaves.
    pub fn lay(&mut self, from: Meters, to: Meters, mut lay: impl FnMut(Meters, &mut Film)) {
        let (first, last) = (self.cell(from), self.cell(to));
        let stretch = self.cells.iter_mut().skip(first).take(last.saturating_sub(first) + 1);
        let mut middle = (libm::floor(from.value().clamp(0.0, self.length) / CELL) + 0.5) * CELL;
        for film in stretch {
            lay(Meters::new(middle), film);
            let share = |v: f64| if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.0 };
            *film = Film { water: share(film.water), leaves: share(film.leaves), sand: share(film.sand) };
            middle += CELL;
        }
    }

    /// Lays `sand` on one rail's head at `station`.
    pub fn sand(&mut self, station: Meters, sand: Kilograms) {
        let k = self.cell(station);
        if let Some(film) = self.cells.get_mut(k)
            && sand.value() > 0.0
        {
            film.sand = 1.0 - (1.0 - film.sand) * libm::exp(-sand.value() / (COVERS * CELL));
        }
    }

    /// An axle has run `travel` over the head at `station`: it takes its share of what lies there.
    pub fn scrub(&mut self, station: Meters, travel: Meters) {
        let k = self.cell(station);
        let part = (travel.value().abs() / CELL).min(1.0);
        if let Some(film) = self.cells.get_mut(k) {
            let left = |share: f64| libm::exp(part * libm::log(1.0 - share));
            let [water, leaves, sand] = SCRUBBED.map(left);
            *film = Film { water: film.water * water, leaves: film.leaves * leaves, sand: film.sand * sand };
        }
    }

    /// How much of the gauge face of the rail on `side` lies under grease at `station`, 0 to 1.
    #[must_use]
    pub fn grease(&self, side: Side, station: Meters) -> f64 {
        let k = self.cell(station);
        self.grease.get(k).map_or(0.0, |g| on(side, g))
    }

    /// Greases the gauge face of the rail on `side` at `station`, `share` of it, 0 to 1: what a bar by the track pumps out as an axle passes.
    pub fn lubricate(&mut self, side: Side, station: Meters, share: f64) {
        if share.is_nan() || share <= 0.0 {
            return;
        }
        let (k, cells) = (self.cell(station), self.cells.len());
        self.grease.resize(cells, [0.0; 2]);
        if let Some(face) = self.grease.get_mut(k) {
            let laid = on(side, face).max(share.min(1.0));
            put(side, face, laid);
        }
    }

    /// A flange under `carried` of grease, 0 to 1, has rubbed `travel` along the rail on `side` at `station`: the two films even out, and what
    /// is left on the flange is given back.
    pub fn rub(&mut self, side: Side, station: Meters, travel: Meters, carried: f64) -> f64 {
        let (k, cells) = (self.cell(station), self.cells.len());
        if carried > 0.0 {
            self.grease.resize(cells, [0.0; 2]);
        }
        let Some(face) = self.grease.get_mut(k) else { return carried };
        let run = travel.value().abs().min(CELL);
        let there = on(side, face);
        let passes = 0.5 * (there - carried);
        put(side, face, ((there - passes * run / CELL) * (1.0 - LOST * run / CELL)).clamp(0.0, 1.0));
        ((carried + passes * run / ROUND) * (1.0 - LOST * run / ROUND)).clamp(0.0, 1.0)
    }
}

/// The face on `side` of the inner's and the outer's.
const fn on(side: Side, [inner, outer]: &[f64; 2]) -> f64 {
    match side {
        Side::Inner => *inner,
        Side::Outer => *outer,
    }
}

/// Sets that face to `share`.
const fn put(side: Side, [inner, outer]: &mut [f64; 2], share: f64) {
    match side {
        Side::Inner => *inner = share,
        Side::Outer => *outer = share,
    }
}
