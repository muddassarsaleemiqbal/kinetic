//! A network's linear interior reduced in place (`lod-networks.md` §3, §6.1, §7.2): its elements parked out of the
//! solve and a Kron block's Norton equivalent standing in for them on the boundary, then, on promotion or when the
//! boundary leaves the band the reduction was made in (a fault, a load thrown), the interior's potentials restored
//! exactly and its elements returned.
//!
//! Each element's linearisation at the present potentials, `f ≈ J v − I` with `I = J v₀ − f₀`, is stamped into the
//! interior's matrix, so for the linear, time-invariant elements a reduction is for (cables, resistors, laminar pipes,
//! conduction) it is exact. An element that holds state (a capacitor, a volume) is not one: it waits while parked.

use kn_net_core::{Element, Network, Node, Norton, NortonEquivalent, Scalar};
use kn_sparse::SolveError;

use crate::KronBlock;

/// A reduced interior on a network.
pub struct Reduction<S: Scalar> {
    block: KronBlock<S>,
    /// The network's nodes in the block's local order.
    nodes: Vec<Node>,
    /// The interior's linearised injections, in the local order.
    injections: Vec<S>,
    /// The elements parked.
    elements: Vec<usize>,
    /// The equivalent standing in for them, on the boundary and the reference, by its element index.
    norton: usize,
    /// The boundary's potentials when it was made.
    made_at: Vec<S>,
    /// Across each parked element, the drop between its first kept terminal and each other one, when it was made.
    across: Vec<(Node, Node, S)>,
}

impl<S: Scalar> Reduction<S>
where
    Norton<S>: Element<S>,
{
    /// Reduces `elements` on `net`: the nodes only they touch (not the reference) are eliminated as far as
    /// [`crate::MOST_DEGREE`] allows, and the elements are parked behind one Norton equivalent on the nodes kept.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if the interior cannot be factorised.
    pub fn attach(net: &mut Network<S>, elements: &[usize]) -> Result<Self, SolveError> {
        let mut elements = elements.to_vec();
        elements.sort_unstable();
        elements.dedup();
        let inside = |g: &usize| elements.binary_search(g).is_ok();
        let mut nodes: Vec<Node> =
            elements.iter().flat_map(|&g| net.terminals(g).to_vec()).filter(|n| n.index() != 0).collect();
        nodes.sort_unstable_by_key(|n| n.index());
        nodes.dedup();
        let local = |n: Node| nodes.binary_search_by_key(&n.index(), |m| m.index()).ok();
        // A node another element touches stays on the boundary.
        let mut outside = vec![false; nodes.len()];
        for g in (0..net.element_count()).filter(|g| !inside(g) && !net.is_parked(*g)) {
            for &t in net.terminals(g) {
                if let Some(k) = local(t)
                    && let Some(o) = outside.get_mut(k)
                {
                    *o = true;
                }
            }
        }
        let (mut entries, mut injections) = (Vec::new(), vec![S::ZERO; nodes.len()]);
        let (mut flows, mut jac) = (Vec::new(), Vec::new());
        for &g in &elements {
            net.element_linearisation(g, &mut flows, &mut jac);
            let terms = net.terminals(g).to_vec();
            let n = terms.len();
            let v: Vec<S> = terms.iter().map(|&t| net.potential(t)).collect();
            for (i, &ti) in terms.iter().enumerate() {
                let Some(r) = local(ti) else { continue };
                let mut linear = S::ZERO;
                for (j, &tj) in terms.iter().enumerate() {
                    let y = jac.get(i * n + j).copied().unwrap_or(S::ZERO);
                    linear += y * v.get(j).copied().unwrap_or(S::ZERO);
                    if let Some(c) = local(tj) {
                        entries.push((r, c, y));
                    }
                }
                if let Some(slot) = injections.get_mut(r) {
                    *slot += linear - flows.get(i).copied().unwrap_or(S::ZERO);
                }
            }
        }
        let candidates: Vec<usize> = (0..nodes.len()).filter(|&k| !outside.get(k).copied().unwrap_or(true)).collect();
        let block = KronBlock::new(nodes.len(), &entries, &candidates)?;
        let reduced = block.injection(&injections);
        let m = block.boundary().len();
        let mut equivalent = NortonEquivalent::open(m + 1);
        for &(r, c, y) in block.reduced() {
            equivalent.add_admittance(r, c, y);
        }
        for (i, &c) in reduced.iter().enumerate() {
            equivalent.add_source(i, m, c);
        }
        let mut terminals: Vec<Node> = block.boundary().iter().filter_map(|&k| nodes.get(k).copied()).collect();
        terminals.push(Node::REFERENCE);
        let mut device = Norton::new(&terminals);
        device.set(equivalent);
        let _ = net.add(device);
        let norton = net.element_count() - 1;
        for &g in &elements {
            net.park(g, true);
        }
        let made_at = terminals.iter().take(m).map(|&t| net.potential(t)).collect();
        let kept = |n: &Node| n.index() == 0 || terminals.contains(n);
        let mut across = Vec::new();
        for &g in &elements {
            let mut ends = net.terminals(g).iter().copied().filter(|n| kept(n));
            if let Some(first) = ends.next() {
                for other in ends.filter(|&n| n != first) {
                    across.push((first, other, net.potential(first) - net.potential(other)));
                }
            }
        }
        Ok(Self { block, nodes, injections, elements, norton, made_at, across })
    }

    /// The nodes eliminated.
    #[must_use]
    pub fn eliminated(&self) -> usize {
        self.block.interior().len()
    }

    /// Whether every boundary potential, and the drop across each parked element between the nodes it keeps, is
    /// still within `share` of what it was when the reduction was made (one near nought within `share` of a
    /// thousandth of the largest potential): outside, a fault, a thrown load or a valve coming off its seat has moved
    /// it, and the interior should return (`lod-networks.md` §3.3's validity band). The drops matter for an element
    /// that switches on a small difference of large potentials, as a check valve does.
    #[must_use]
    pub fn holds(&self, net: &Network<S>, share: f64) -> bool {
        let scale = self.made_at.iter().map(|v| v.magnitude()).fold(0.0, f64::max);
        let within = |now: S, was: S| (now - was).magnitude() <= share * was.magnitude().max(scale * 1e-3);
        self.block
            .boundary()
            .iter()
            .zip(&self.made_at)
            .all(|(&k, &was)| within(self.nodes.get(k).map_or(S::ZERO, |&n| net.potential(n)), was))
            && self.across.iter().all(|&(a, b, was)| within(net.potential(a) - net.potential(b), was))
    }

    /// Returns the interior: its potentials restored exactly from the boundary's, its elements back in the solve and
    /// the equivalent parked.
    pub fn detach(self, net: &mut Network<S>) {
        let boundary: Vec<S> =
            self.block.boundary().iter().map(|&k| self.nodes.get(k).map_or(S::ZERO, |&n| net.potential(n))).collect();
        let all = self.block.restore(&boundary, &self.injections);
        for &k in self.block.interior() {
            if let (Some(&node), Some(&v)) = (self.nodes.get(k), all.get(k)) {
                net.set_potential(node, v);
            }
        }
        for &g in &self.elements {
            net.park(g, false);
        }
        net.park(self.norton, true);
    }
}
