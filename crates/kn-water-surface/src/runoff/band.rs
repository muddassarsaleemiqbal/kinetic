//! A step over a band of rows. Its stages (the slopes, the fluxes they give, what those would leave, the same again from
//! there, and the whole nanometres poured) each want the rows beside the one they fill, so they follow one another down the
//! band a row or two apart, and each finds what it wants still at hand. A band works out a few rows of its neighbours' again
//! rather than wait for them.

use wide::f64x4;

use super::faces::{Asks, Ends, Faces, Row, Slopes, asks, faces, slopes};
use super::pour::{Laden, Sent};
use super::push::{Round, add_up, lean, over, settle, share};
use super::reach::{Crossing, Part};
use super::ring::{KEPT, Ring};
use super::sheet::{Sheet, Water, block, blocks};
use super::window::Edges;

/// The rows before a band's own that its first one takes something from, stage by stage; and as many after.
const LEAD: usize = 4;

/// The rows each stage has filled of late.
#[derive(Clone, Debug)]
pub(super) struct Rings {
    /// The slopes of the water as it stands, the fluxes they give, and the water as those would leave it.
    slopes: Ring<Slopes>,
    first: Ring<Faces>,
    then: Ring<Water>,
    /// The slopes of that, and the mean of the fluxes they give and the first.
    again: Ring<Slopes>,
    mean: Ring<Faces>,
    /// The whole nanometres through the faces, and how much each cell is asked for by them.
    asks: Ring<Asks>,
    asked: Ring<f64x4>,
    /// Whether some cell of each row kept is asked for more than it holds.
    over: [bool; KEPT],
}

impl Rings {
    /// Rings of rows of `wide` blocks.
    pub(super) fn new(wide: usize) -> Self {
        Self {
            slopes: Ring::new(wide),
            first: Ring::new(wide),
            then: Ring::new(wide),
            again: Ring::new(wide),
            mean: Ring::new(wide),
            asks: Ring::new(wide),
            asked: Ring::new(wide),
            over: [false; KEPT],
        }
    }
}

/// What a band moved out of its cells: the water over the window's sides, nm on one cell, and the soil with its water.
#[derive(Clone, Debug, Default)]
pub(super) struct Moves {
    pub(super) lost: u64,
    pub(super) sent: Vec<Sent>,
    /// What went through the faces before and after its part's rows, where another part of the window takes that up.
    pub(super) crossed: [Option<Crossing>; 2],
}

/// A step over a part of a sheet.
#[derive(Clone, Copy, Debug)]
pub(super) struct Band<'a> {
    pub(super) sheet: &'a Sheet,
    pub(super) edges: Edges,
    pub(super) part: &'a Part,
    pub(super) laden: Laden<'a>,
}

/// The row before `r`: before the first, one that is nowhere.
const fn before(r: usize) -> usize {
    r.wrapping_sub(1)
}

/// The rows of `ring` from the one before `r` to the second after it.
fn round<T: Copy + Default>(ring: &Ring<T>, r: usize) -> [&[T]; 4] {
    [ring.row(before(r)), ring.row(r), ring.row(r + 1), ring.row(r + 2)]
}

impl Band<'_> {
    /// Moves the water of the rows of cells from `from` on, as many as `water` and their velocities, `moving`, hold.
    pub(super) fn run(&self, rings: &mut Rings, from: usize, water: &mut [u32], moving: &mut [[f64; 2]]) -> Moves {
        let nx = self.sheet.grid.size[0].max(1);
        let mut moves = Moves::default();
        let mut own = water.chunks_mut(nx).zip(moving.chunks_mut(nx));
        let top = from.saturating_sub(LEAD);
        for lead in top.. {
            self.first(rings, lead, from);
            self.second(rings, lead, from);
            let Some(r) = lead.checked_sub(LEAD).filter(|r| r + 1 >= from) else { continue };
            let cells = [self.sheet.row(r), self.sheet.row(r + 1)];
            // Few rows are asked for more than they hold.
            if [r, r + 1].into_iter().any(|r| rings.over.get(r % KEPT).is_some_and(|&over| over)) {
                share(rings.asks.kept(r), cells, [rings.asked.row(r), rings.asked.row(r + 1)]);
            }
            if r < from {
                self.crossing(rings, r, &mut moves);
                continue;
            }
            let Some(own) = own.next() else { break };
            self.settle(rings, r, own, &mut moves);
            self.crossing(rings, r, &mut moves);
        }
        moves
    }

    /// Notes what goes through the faces of row `r` to the next, where that is another part's, and sends the soil that goes
    /// with what comes out of there.
    fn crossing(&self, rings: &Rings, r: usize, moves: &mut Moves) {
        let (rows, last) = (&self.part.rows, self.sheet.grid.size[1]);
        let which = if r + 1 == rows.start && r > 0 && self.part.meets[0].is_none() {
            0
        } else if r + 1 == rows.end && r < last && self.part.meets[1].is_none() {
            1
        } else {
            return;
        };
        let (faces, asks) = (rings.mean.row(r), rings.asks.row(r));
        let along: Vec<Asks> = asks.iter().map(|a| Asks { z: a.z, ..Asks::default() }).collect();
        // The row past it, and those faces as that row has them.
        let (past, round) = if which == 0 {
            (r, Round { own: &along, before: &[] })
        } else {
            (r + 1, Round { own: &[], before: &along })
        };
        self.laden.sends(&round, (self.sheet.row(past), self.sheet.on(past)), past, &mut moves.sent);
        let flux = faces.iter().map(|f| f.z).collect();
        if let Some(crossed) = moves.crossed.get_mut(which) {
            *crossed = Some(Crossing { flux, nm: asks.iter().map(|a| a.z).collect() });
        }
    }

    /// Puts what is known already of row `r` of `faces`, those to the next row where another part's begin, in its place.
    fn meet(&self, faces: &mut Ring<Faces>, r: usize, filled: &[u64]) {
        let Some(meet) = self.part.at(r) else { return };
        let faces = faces.kept(r);
        for i in blocks(filled) {
            if let Some(faces) = faces.get_mut(i) {
                faces.z = meet.flux.get(i).copied().unwrap_or(super::flow::Flux::NONE);
            }
        }
    }

    /// The sides row `r` of faces meets, and the cells of its own row and the next that are in the sheet.
    fn ends(&self, r: usize) -> (Ends, (&[u64], &[u64])) {
        (Ends { edges: self.edges, grid: self.sheet.grid, r }, (self.sheet.on(r), self.sheet.on(r + 1)))
    }

    /// The second of four rows of faces' own rows of cells, with the one before it and the two after.
    fn rows<'a>(&'a self, water: [&'a [Water]; 4], slopes: &'a Ring<Slopes>, r: usize) -> [Row<'a>; 4] {
        let ([a, b, c, d], [e, f, g, h]) = (water, round(slopes, r));
        let row = |r: usize, water: &'a [Water], slopes: &'a [Slopes]| Row { cells: self.sheet.row(r), water, slopes };
        [row(before(r), a, e), row(r, b, f), row(r + 1, c, g), row(r + 2, d, h)]
    }

    /// The first fluxes and what they would leave, for the rows that come to be done when the slopes of row `lead` are, in a
    /// band from row `from`.
    fn first(&self, rings: &mut Rings, lead: usize, from: usize) {
        let standing = [before(lead), lead, lead + 1].map(|r| self.sheet.water(r));
        slopes(rings.slopes.fresh(lead, self.sheet.on(lead)), standing, self.sheet.on(lead));
        let Some(r) = lead.checked_sub(1).filter(|r| r + LEAD >= from) else { return };
        let (ends, on) = self.ends(r);
        let water = [before(r), r, r + 1, r + 2].map(|r| self.sheet.water(r));
        let filled = if r == 0 { on.1 } else { on.0 };
        faces(rings.first.fresh(r, filled), &self.rows(water, &rings.slopes, r), on, ends, None);
        self.meet(&mut rings.first, r, filled);
        let round = Round { own: rings.first.row(r), before: rings.first.row(before(r)) };
        lean(rings.then.fresh(r, on.0), (self.sheet.water(r), self.sheet.row(r), on.0), &round, self.part.step);
        // Beside the part's own rows the water is as it was handed over.
        if self.part.past(r) {
            let (then, stands) = (rings.then.kept(r), self.sheet.water(r));
            for i in blocks(on.0) {
                if let Some(then) = then.get_mut(i) {
                    *then = *block(stands, i);
                }
            }
        }
    }

    /// The second fluxes, their mean with the first and what they ask of each cell, for the rows that come to be done then.
    fn second(&self, rings: &mut Rings, lead: usize, from: usize) {
        let Some(r) = lead.checked_sub(2).filter(|r| r + 2 >= from) else { return };
        let [left @ .., _] = round(&rings.then, r);
        slopes(rings.again.fresh(r, self.sheet.on(r)), left, self.sheet.on(r));
        let Some(r) = lead.checked_sub(3).filter(|r| r + 2 >= from) else { return };
        let (ends, on) = self.ends(r);
        let first = Some(rings.first.row(r));
        let filled = if r == 0 { on.1 } else { on.0 };
        faces(rings.mean.fresh(r, filled), &self.rows(round(&rings.then, r), &rings.again, r), on, ends, first);
        self.meet(&mut rings.mean, r, filled);
        asks(rings.asks.fresh(r, filled), rings.mean.row(r), on, ends, self.part.step.r);
        if self.part.at(r).is_some() {
            // What goes through there has gone.
            rings.asks.kept(r).iter_mut().for_each(|asks| asks.z = f64x4::ZERO);
        }
        let round = Round { own: rings.asks.row(r), before: rings.asks.row(before(r)) };
        let over = add_up(rings.asked.fresh(r, on.0), (self.sheet.row(r), on.0), &round);
        if let Some(of_row) = rings.over.get_mut(r % KEPT) {
            *of_row = over;
        }
    }

    /// Pours row `r`'s water into its `own` cells.
    fn settle(&self, rings: &Rings, r: usize, own: (&mut [u32], &mut [[f64; 2]]), moves: &mut Moves) {
        let (sheet, grid) = (self.sheet, self.sheet.grid);
        let (cells, on) = (sheet.row(r), sheet.on(r));
        let asks = Round { own: rings.asks.row(r), before: rings.asks.row(before(r)) };
        let faces = Round { own: rings.mean.row(r), before: rings.mean.row(before(r)) };
        moves.lost +=
            settle((sheet.water(r), cells, on), (&faces, &asks, self.part.step), |i| self.part.late(r, i), own, grid);
        if r == 1 {
            moves.lost += over(asks.before);
        }
        if r == grid.size[1] {
            moves.lost += over(asks.own);
        }
        self.laden.sends(&asks, (cells, on), r, &mut moves.sent);
    }
}
