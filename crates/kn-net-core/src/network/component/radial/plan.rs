//! The forest a part's branches make, found once a topology: each tree's root, every node's parent, the order the
//! trees are eliminated in, and which nodes a nonlinear branch makes the Newton iterations visit.

use kn_math::UnionFind;

use crate::Scalar;
use crate::element::{Branch, Element};

/// The most terminals an element of a radial part may have: its flows and Jacobian are evaluated on the stack.
pub(super) const MOST_TERMINALS: usize = 4;

/// One declared branch of an element, placed in its part's forest.
#[derive(Clone, Copy, Debug)]
pub(super) enum Edge {
    /// A pair between local node `child` and its parent: the element's terminal on the parent's side and on the
    /// child's.
    Up { child: usize, parent_side: usize, child_side: usize },
    /// A flow from local node `node` into the element at its terminal `t`: a shunt, or a pair to the reference.
    Shunt { node: usize, t: usize },
    /// A branch whose every terminal is the reference.
    Ground,
}

/// An element's declared branches as its evaluations are checked against them (`solve.rs`): the Jacobian entries that
/// lie between two branches (bit `r · n + c`), each pair's terminals and each shunt's.
#[derive(Clone, Copy, Debug)]
pub(super) struct Shape {
    pub(super) n: usize,
    pub(super) between: u16,
    pub(super) pairs: [(usize, usize); MOST_TERMINALS / 2],
    pub(super) pair_count: usize,
    pub(super) shunts: [usize; MOST_TERMINALS],
    pub(super) shunt_count: usize,
}

impl Shape {
    fn new(n: usize, group: &[u8; MOST_TERMINALS], declared: &[Branch]) -> Option<Self> {
        let mut shape = Self {
            n,
            between: 0,
            pairs: [(0, 0); MOST_TERMINALS / 2],
            pair_count: 0,
            shunts: [0; MOST_TERMINALS],
            shunt_count: 0,
        };
        for r in 0..n {
            for c in 0..n {
                if group.get(r)? != group.get(c)? {
                    shape.between |= 1 << (r * n + c);
                }
            }
        }
        for branch in declared {
            match *branch {
                Branch::Pair(a, b) => {
                    *shape.pairs.get_mut(shape.pair_count)? = (a, b);
                    shape.pair_count += 1;
                }
                Branch::Shunt(a) => {
                    *shape.shunts.get_mut(shape.shunt_count)? = a;
                    shape.shunt_count += 1;
                }
            }
        }
        Some(shape)
    }
}

/// A pair as declared, before the forest's parents orient it.
enum Raw {
    Pair { nodes: (usize, usize), terminals: (usize, usize) },
    Placed(Edge),
}

/// A radial part's forest.
pub(crate) struct Plan {
    /// Each local node's parent, 0 for a tree's root; index 0 (the reference) unused.
    pub(super) parent: Vec<usize>,
    /// Every node, each after all of its children: reduced in this order, back-substituted in its reverse.
    pub(super) order: Vec<usize>,
    /// The nodes with a nonlinear branch at or below them, in the same order, and each node's flag.
    pub(super) dirty_order: Vec<usize>,
    /// Clean nodes in reverse `order` (roots first), for settling clean subtrees without scanning dirty nodes.
    pub(super) clean_settle: Vec<usize>,
    pub(super) dirty: Vec<bool>,
    /// Each element's edges: element `k`'s are `edges[spans[k]..spans[k + 1]]`.
    pub(super) edges: Vec<Edge>,
    pub(super) spans: Vec<usize>,
    /// Each element's branches as its evaluations are checked against them.
    pub(super) shapes: Vec<Shape>,
    /// The linear and nonlinear elements (by their index in the part), and the nodes nonlinear terminals are on.
    pub(super) linear: Vec<usize>,
    pub(super) nonlinear: Vec<usize>,
    pub(super) touched: Vec<usize>,
}

/// The forest of a part of `count` local nodes, if every element declares its branches ([`Branch`]) on at most
/// [`MOST_TERMINALS`] terminals and the pairs between nodes other than the reference make no loop (parallel pairs
/// between the same two nodes are one branch, and are no loop). `None` otherwise: the general solver's alone.
pub(crate) fn plan<S: Scalar>(
    count: usize,
    elements: &[usize],
    all: &[Box<dyn Element<S>>],
    terms: &[Vec<usize>],
    nonlinear: &[bool],
) -> Option<Plan> {
    let (mut raw, mut spans, mut shapes) = (Vec::new(), vec![0], Vec::new());
    let mut links: Vec<(usize, usize)> = Vec::new();
    for (&g, t) in elements.iter().zip(terms) {
        let declared = all.get(g)?.branches();
        if declared.is_empty() || t.len() > MOST_TERMINALS {
            return None;
        }
        let mut group = [u8::MAX; MOST_TERMINALS];
        for (index, branch) in declared.iter().enumerate() {
            let index = u8::try_from(index).ok()?;
            let (a, b) = match *branch {
                Branch::Pair(a, b) => (a, Some(b)),
                Branch::Shunt(a) => (a, None),
            };
            for end in core::iter::once(a).chain(b) {
                let slot = group.get_mut(end).filter(|_| end < t.len())?;
                if *slot != u8::MAX {
                    return None;
                }
                *slot = index;
            }
            let node = |i: usize| t.get(i).copied();
            raw.push(match (node(a)?, b) {
                (0, None) => Raw::Placed(Edge::Ground),
                (na, None) => Raw::Placed(Edge::Shunt { node: na, t: a }),
                (na, Some(b)) => match (na, node(b)?) {
                    (0, 0) => Raw::Placed(Edge::Ground),
                    (0, nb) => Raw::Placed(Edge::Shunt { node: nb, t: b }),
                    (na, 0) => Raw::Placed(Edge::Shunt { node: na, t: a }),
                    (na, nb) if na == nb => return None,
                    (na, nb) => {
                        links.push((na.min(nb), na.max(nb)));
                        Raw::Pair { nodes: (na, nb), terminals: (a, b) }
                    }
                },
            });
        }
        if group.iter().take(t.len()).any(|&g| g == u8::MAX) {
            return None;
        }
        shapes.push(Shape::new(t.len(), &group, declared)?);
        spans.push(raw.len());
    }
    let (parent, order) = forest(count, &mut links)?;
    let edges = raw
        .into_iter()
        .map(|r| match r {
            Raw::Placed(e) => Some(e),
            Raw::Pair { nodes: (na, nb), terminals: (a, b) } => {
                if parent.get(nb) == Some(&na) {
                    Some(Edge::Up { child: nb, parent_side: a, child_side: b })
                } else if parent.get(na) == Some(&nb) {
                    Some(Edge::Up { child: na, parent_side: b, child_side: a })
                } else {
                    None
                }
            }
        })
        .collect::<Option<Vec<_>>>()?;
    let linear: Vec<usize> = (0..elements.len()).filter(|&k| !nonlinear.get(k).copied().unwrap_or(false)).collect();
    let nonlinear: Vec<usize> = (0..elements.len()).filter(|&k| nonlinear.get(k).copied().unwrap_or(false)).collect();
    let mut dirty = vec![false; count + 1];
    let mut touched = Vec::new();
    for &k in &nonlinear {
        let (from, to) = (spans.get(k).copied()?, spans.get(k + 1).copied()?);
        for e in edges.get(from..to)? {
            let node = match *e {
                Edge::Up { child, .. } => child,
                Edge::Shunt { node, .. } => node,
                Edge::Ground => continue,
            };
            *dirty.get_mut(node)? = true;
        }
        touched.extend(terms.get(k)?.iter().copied().filter(|&n| n != 0));
    }
    touched.sort_unstable();
    touched.dedup();
    // Children come before their parents in `order`, so a node's flag is final when it is passed up.
    for &u in &order {
        let p = parent.get(u).copied()?;
        if p != 0 && dirty.get(u).copied()? {
            *dirty.get_mut(p)? = true;
        }
    }
    let dirty_order = order.iter().copied().filter(|&u| dirty.get(u).copied().unwrap_or(false)).collect();
    let clean_settle = order.iter().rev().copied().filter(|&u| !dirty.get(u).copied().unwrap_or(true)).collect();
    Some(Plan { parent, order, dirty_order, clean_settle, dirty, edges, spans, shapes, linear, nonlinear, touched })
}

/// Each node's parent and the reduction order of the forest `links` (pairs of local nodes, sorted and deduplicated
/// here) makes over nodes `1..=count`, or `None` if they make a loop. Each tree is rooted at its node with the most
/// branches (the lowest such): a harness's bus, so a rectifier's path to its root is short.
fn forest(count: usize, links: &mut Vec<(usize, usize)>) -> Option<(Vec<usize>, Vec<usize>)> {
    links.sort_unstable();
    links.dedup();
    let mut sets = UnionFind::new(count + 1);
    let mut degree = vec![0_usize; count + 1];
    for &(a, b) in links.iter() {
        if sets.find(a) == sets.find(b) {
            return None;
        }
        sets.join(a, b);
        *degree.get_mut(a)? += 1;
        *degree.get_mut(b)? += 1;
    }
    // Neighbours, compressed by row.
    let mut start = vec![0_usize; count + 2];
    for (u, &d) in degree.iter().enumerate() {
        *start.get_mut(u + 1)? = start.get(u)? + d;
    }
    let mut fill = start.clone();
    let mut next = vec![0_usize; 2 * links.len()];
    for &(a, b) in links.iter() {
        for (u, v) in [(a, b), (b, a)] {
            let at = fill.get_mut(u)?;
            *next.get_mut(*at)? = v;
            *at += 1;
        }
    }
    let mut best = vec![usize::MAX; count + 1];
    for u in 1..=count {
        let r = sets.find(u);
        let b = best.get_mut(r)?;
        if *b == usize::MAX || degree.get(u)? > degree.get(*b)? {
            *b = u;
        }
    }
    let mut parent = vec![0_usize; count + 1];
    let mut seen = vec![false; count + 1];
    let mut bfs = Vec::with_capacity(count);
    for u in 1..=count {
        let root = best.get(sets.find(u)).copied()?;
        if root != u {
            continue;
        }
        *seen.get_mut(root)? = true;
        let first = bfs.len();
        bfs.push(root);
        let mut head = first;
        while let Some(&w) = bfs.get(head) {
            head += 1;
            for &v in next.get(start.get(w).copied()?..start.get(w + 1).copied()?)? {
                let s = seen.get_mut(v)?;
                if !*s {
                    *s = true;
                    *parent.get_mut(v)? = w;
                    bfs.push(v);
                }
            }
        }
    }
    if bfs.len() != count {
        return None;
    }
    bfs.reverse();
    Some((parent, bfs))
}
