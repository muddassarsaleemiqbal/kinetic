//! Contacts their own joints wedge, taken a little at a time (#43, decisions §560 and §639).
//!
//! A contact can press where the joints of the machine it is on all but hold it: a part on two pins against a corner whose
//! normal passes a hair from both pins' axes, or two links folded onto each other over a short third. The push that stops
//! such a part is its momentum times the machine's lever over that hair, where friction at the same point stops it with a
//! push of its weight's size. Taken in turn, the normal row stopped the part first, with 2e7 N on 0.2 kg, and the friction
//! rows then cancelled that push's own slip: a pair of forces that hold each other and nothing else, as a wedge's do. It is
//! an answer to the rows, and stays; but as the links turn it no longer cancels, or a weld nearby breaks, and it gives the
//! chain energy nothing had: 1.5 kJ to one worth 12 J (seed 200468), 12 kJ to 48 kg of loose links (200328).
//!
//! So such a row is taken to answer an impulse at least a share ([`JAMMED`], [`FOLDED`]) as much as the mass it would part, moved freely, would:
//! its update is that much short in one turn (under-relaxed: Golub and Van Loan, *Matrix Computations*, 4th ed., section
//! 11.2), and the friction, whose rows answer as they ever did, takes its share first. Where a push that large is truly
//! needed, a toggle's, the turns go on to it: only the way there changes, not what the rows ask for.
//!
//! What a contact would part is the whole tree from the world it hangs in, or the lighter side of a tree from the other
//! between two of its own links. A free tree against anything else answers with at least its whole mass's share already
//! (its rigid motion is among those the push may choose), and is left alone, as is every row not wedged.

use kn_articulation::{Parent, Tree};

use crate::part::Part;
use crate::rows::{Row, Side, row_trees};
use crate::view::View;

/// The least share of what the mass a contact would part answers an impulse with that its row is taken to: for a tree
/// against what is fixed, and between two links of one tree. The second is larger because the mass it is a share of is the
/// lighter side's alone, near the links' own.
const JAMMED: f64 = 1e-3;
const FOLDED: f64 = 0.1;

impl Part<'_> {
    /// The least a contact row is taken to answer an impulse, 1/kg (module documentation).
    pub(super) fn jammed(&self, row: &Row) -> f64 {
        let least = |tree: usize| {
            let t = self.tree(tree)?;
            let mut links = row.sides.iter().filter_map(|s| match *s {
                Side::Body { tree: of, link, .. } if of == tree => Some(link),
                _ => None,
            });
            let (share, mass) = match (links.next()?, links.next()) {
                (a, Some(b)) if a != b => (FOLDED, parted(t, a, b)?),
                _ if t.is_free() => return None,
                _ => (JAMMED, t.links.iter().map(|l| l.mass).sum::<f64>()),
            };
            (mass > 0.0).then_some(share / mass)
        };
        row_trees(row).into_iter().flatten().filter_map(least).sum()
    }
}

/// The mass a contact between links `a` and `b` of `t` parts from the rest, kg: the lighter side of the tree cut between
/// them.
fn parted(t: &Tree, a: usize, b: usize) -> Option<f64> {
    let top = t.common_ancestor(a, b)?;
    // The mass beyond the link under `top` on the way to `x`.
    let branch = |x: usize| {
        let mut at = x;
        while let Some(Parent::Link(p)) = t.links.get(at).map(|l| l.parent)
            && p != top
        {
            at = p;
        }
        t.links.iter().enumerate().filter(|&(l, _)| t.above(at, l)).map(|(_, l)| l.mass).sum::<f64>()
    };
    let (beyond, other) = if a == top {
        (branch(b), None)
    } else if b == top {
        (branch(a), None)
    } else {
        (branch(a), Some(branch(b)))
    };
    let other = other.or_else(|| t.is_free().then(|| t.links.iter().map(|l| l.mass).sum::<f64>() - beyond));
    let lighter = other.map_or(beyond, |o| kn_math::det::min(beyond, o));
    (lighter > 0.0).then_some(lighter)
}
