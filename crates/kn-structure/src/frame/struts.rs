//! Struts of a frame that buckle and go on carrying less (`damage-wear-structure.md` §3.2, STR-10): a lattice's
//! chords and laces, each a pin-ended column of its own length.
//!
//! A strut that passes its buckling resistance `N_b` (EN 1993-1-1 §6.3.1) kinks at its middle and bows. Its two halves
//! then turn about a plastic hinge there, so bowed by `w` it has shortened by `δ = 2 w² / L` and carries `M_p / w`, never
//! more than `N_b` (Horne, *Plastic Theory of Structures*, 1971, ch. 7; [`crate::Column::after_buckling`]). In the frame the
//! shortening is one more load case on the same factors, as a plastic hinge's turn is (`plastic`): the beam's own axial
//! stiffness times a unit shortening put at its nodes, which takes `S` newtons a metre off the strut's push and moves
//! the rest of it into the members around. So a buckled strut settles where the frame's line meets its falling curve,
//!
//! ```text
//! N_e − S δ = M_p / √(δ L / 2)
//! ```
//!
//! `N_e` the push it would have had whole. The right side is convex in `δ`, so the last crossing is the only stable
//! rest; where the line never meets the curve again the frame around cannot hold the load without the strut and it
//! goes on closing. Several buckled struts are settled one after another over their joint influences until none moves
//! (Gauss and Seidel's iteration, which converges for the positive definite `S`; Golub and Van Loan, *Matrix
//! Computations*, 4th ed. 2013, §11.2), then the most overloaded whole strut buckles, one at a time, each judged on the
//! loads the last one left. A bow stays: a strut unloaded keeps its shortening.

use kn_math::{DVec3, det};
use kn_units::{Meters, Newtons};

use super::{Element, Frame, Load, Scratch};
use crate::{Column, Curve, JointLoad};

/// Settling passes over the buckled struts before the frame is judged to be coming down.
const PASSES: usize = 2_000;
/// The largest move left in a pass, as a share of the largest shortening.
const SETTLED: f64 = 1e-10;
/// A strut folded this share of its length short is no strut: the lattice has come down.
const FOLDED: f64 = 0.1;
/// How far past its resistance a whole strut may be pushed before it buckles: the solve's rounding.
const OVER: f64 = 1e-9;

/// A strut: which of the frame's beams it is, its column and the curve it buckles on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strut {
    /// The beam's index.
    pub beam: usize,
    /// Its column, its length the beam's own between nodes.
    pub column: Column,
    /// Its buckling curve.
    pub curve: Curve,
}

/// One buckled strut.
#[derive(Clone, Debug)]
struct Buckled {
    /// Its place among the struts.
    strut: usize,
    /// How far it has shortened by bowing, m.
    short: f64,
    /// Every beam's load for a metre of that shortening.
    response: Vec<JointLoad>,
}

/// A frame's struts and those that have buckled.
#[derive(Clone, Debug, Default)]
pub struct Struts {
    struts: Vec<Strut>,
    buckled: Vec<Buckled>,
}

/// A beam load's push along the beam, N: compression positive.
fn push(load: Option<&JointLoad>) -> f64 {
    load.map_or(0.0, |l| l.force.x)
}

impl Strut {
    /// The push it buckles at, N.
    fn resistance(&self) -> f64 {
        self.column.resistance(self.curve).value()
    }

    /// How far it is bowed when it has shortened by `short`, m.
    fn bow(&self, short: f64) -> f64 {
        det::sqrt(det::max(short, 0.0) * self.column.length.value() / 2.0)
    }

    /// The push it carries shortened by `short`, N.
    fn carries(&self, short: f64) -> f64 {
        self.column.after_buckling(Meters::new(self.bow(short)), Newtons::new(self.resistance())).value()
    }

    /// Where it rests, m of shortening: whole it would be pushed `whole` newtons, and each metre takes `stiffness`
    /// off; no less than `kept`. `None` where it never rests.
    fn rest(&self, whole: f64, stiffness: f64, kept: f64) -> Option<f64> {
        let over = |short: f64| whole - stiffness * short - self.carries(short);
        if over(kept) <= 0.0 {
            return Some(kept);
        }
        // Past here the frame takes it all: the last crossing lies before.
        let end = whole / stiffness;
        if !end.is_finite() || stiffness <= 0.0 {
            return None;
        }
        // `over` is concave past the plateau and falls below nought by `end`: one crossing from above, bisected.
        let (mut low, mut high) = (kept, det::max(end, kept));
        for _ in 0..200 {
            let middle = 0.5 * (low + high);
            if over(middle) > 0.0 {
                low = middle;
            } else {
                high = middle;
            }
        }
        Some(high)
    }
}

impl Struts {
    /// `struts`, all straight.
    #[must_use]
    pub const fn new(struts: Vec<Strut>) -> Self {
        Self { struts, buckled: Vec::new() }
    }

    /// Strut `i`'s beam in the frame.
    #[must_use]
    pub fn beam(&self, i: usize) -> Option<usize> {
        self.struts.get(i).map(|s| s.beam)
    }

    /// The buckled struts: their place among the struts and how far each is bowed at its middle, in the order they went.
    pub fn bows(&self) -> impl Iterator<Item = (usize, Meters)> + '_ {
        self.buckled.iter().filter_map(|b| Some((b.strut, Meters::new(self.struts.get(b.strut)?.bow(b.short)))))
    }

    /// `frame`, whose struts these are, under `loads` (balanced, or its inertia relief added): every beam's load once
    /// each overloaded strut has buckled and shed what its neighbours can take. `None` when they cannot: the frame
    /// comes down.
    pub fn settle(&mut self, frame: &Frame, loads: &[Load], scratch: &mut Scratch) -> Option<Vec<JointLoad>> {
        let (whole, _) = frame.member_loads(loads, (DVec3::ZERO, DVec3::ZERO), scratch);
        loop {
            self.rest(&whole)?;
            let now = self.carried(&whole);
            let mut worst: Option<(usize, f64)> = None;
            for (i, s) in self.struts.iter().enumerate() {
                let used = push(now.get(s.beam)) / s.resistance();
                if used > 1.0 + OVER && worst.is_none_or(|(_, w)| used > w) && !self.has_buckled(i) {
                    worst = Some((i, used));
                }
            }
            let Some((strut, _)) = worst else { return Some(now) };
            let response = frame.shortened(self.struts.get(strut)?.beam, scratch)?;
            self.buckled.push(Buckled { strut, short: 0.0, response });
        }
    }

    /// Where `frame`'s nodes are under `loads` with the struts as they last settled: each one's displacement, m, its
    /// first node held still.
    #[must_use]
    pub fn shape(&self, frame: &Frame, loads: &[Load], scratch: &mut Scratch) -> Option<Vec<DVec3>> {
        let mut all = loads.to_vec();
        for b in &self.buckled {
            let beam = self.struts.get(b.strut)?.beam;
            all.extend(frame.shortening(beam)?.map(|l| Load { force: l.force * b.short, ..l }));
        }
        Some(frame.displacements(&[all], scratch)?.first()?.iter().map(|(u, _)| *u).collect())
    }

    /// Whether strut `i` has buckled.
    #[must_use]
    pub fn has_buckled(&self, i: usize) -> bool {
        self.buckled.iter().any(|b| b.strut == i)
    }

    /// Every beam's load: `whole`, less what the buckled struts' shortening moves.
    fn carried(&self, whole: &[JointLoad]) -> Vec<JointLoad> {
        let mut out = whole.to_vec();
        for b in &self.buckled {
            for (l, r) in out.iter_mut().zip(&b.response) {
                l.force += r.force * b.short;
                l.moment += r.moment * b.short;
            }
        }
        out
    }

    /// Settles the buckled struts among themselves, `whole` the loads with none of them shortened.
    fn rest(&mut self, whole: &[JointLoad]) -> Option<()> {
        for _ in 0..PASSES {
            let mut moved = 0.0_f64;
            let mut most = 0.0_f64;
            for i in 0..self.buckled.len() {
                let own = self.buckled.get(i)?;
                let strut = *self.struts.get(own.strut)?;
                let stiffness = -push(own.response.get(strut.beam));
                let others: f64 = self
                    .buckled
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i)
                    .map(|(_, b)| push(b.response.get(strut.beam)) * b.short)
                    .sum();
                let before = own.short;
                let after = strut.rest(push(whole.get(strut.beam)) + others, stiffness, before)?;
                if after > FOLDED * strut.column.length.value() {
                    return None;
                }
                moved = det::max(moved, after - before);
                most = det::max(most, after);
                if let Some(b) = self.buckled.get_mut(i) {
                    b.short = after;
                }
            }
            if moved <= SETTLED * most {
                return Some(());
            }
        }
        None
    }
}

impl Frame {
    /// The nodal loads that make beam `beam` a metre shorter in itself: an initial strain's equivalent loads (McGuire,
    /// Gallagher and Ziemian 2000, §6.6), its own axial stiffness pulling its ends together.
    fn shortening(&self, beam: usize) -> Option<[Load; 2]> {
        let e = self.elements.get(beam)?;
        let pull = e.rotation * DVec3::X * e.along();
        let still = DVec3::ZERO;
        Some([Load { node: e.a, force: pull, moment: still }, Load { node: e.b, force: -pull, moment: still }])
    }

    /// Every beam's load for that shortening: one back-solve.
    fn shortened(&self, beam: usize, scratch: &mut Scratch) -> Option<Vec<JointLoad>> {
        let loads = self.shortening(beam)?;
        let (mut out, _) = self.member_loads(&loads, (DVec3::ZERO, DVec3::ZERO), scratch);
        // The beam's own load is its stiffness on the motion less the shortening it was given.
        out.get_mut(beam)?.force.x -= self.elements.get(beam)?.along();
        Some(out)
    }
}

impl Element {
    /// Its stiffness along itself, `E A / L`, N/m.
    fn along(&self) -> f64 {
        let [[ff, _], _] = self.aa;
        ff.x_axis.x
    }
}

#[cfg(test)]
mod tests;
