//! A frame held still at some of its nodes: the share of a load each beam carries where the beams close loops
//! through those supports (a beam welded to the tops of two columns welded to the ground), by the direct stiffness
//! method with the held nodes' motion removed (McGuire, Gallagher & Ziemian, *Matrix Structural Analysis*, 2nd ed.,
//! 2000, chapters 4 and 5). Unlike [`super::Frame`], which takes a free body and balances it by its inertia relief,
//! the loads here are given whole, inertia and all, and the held nodes take what the beams pass them.

use kn_math::DVec3;
use kn_sparse::{Lu, SolveError, minimum_degree};

use super::{Beam, Element, Load};

/// What a beam puts on the node at its end `b`: a force and a moment about that node's point (N, N·m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EndLoad {
    /// Its force (N).
    pub force: DVec3,
    /// Its moment about the node's point (N·m).
    pub moment: DVec3,
}

/// Each beam's load on its end `b`'s node, for nodes at `points` joined by `beams`, with `loads` applied at the
/// nodes, the nodes where `held` is true held still; every vector in one frame. With no node held, node 0 is held,
/// and the loads must balance (its reaction is then zero).
///
/// # Errors
///
/// [`SolveError::Singular`] when a beam has no length or names no node, or a node free to move is joined to no held
/// node through the beams.
pub fn held_end_loads(
    points: &[DVec3],
    held: &[bool],
    beams: &[Beam],
    loads: &[Load],
) -> Result<Vec<EndLoad>, SolveError> {
    let at = |i: usize| points.get(i).copied();
    let elements: Vec<Element> = beams
        .iter()
        .map(|b| at(b.a).zip(at(b.b)).and_then(|(pa, pb)| Element::new(b, pa, pb)).ok_or(SolveError::Singular))
        .collect::<Result<_, _>>()?;
    let none_held = !held.iter().take(points.len()).any(|&h| h);
    let is_held = |i: usize| if none_held { i == 0 } else { held.get(i).copied().unwrap_or(false) };
    // Each free node's index among the unknowns' nodes.
    let mut index = vec![None; points.len()];
    let mut free = 0;
    for (i, slot) in index.iter_mut().enumerate() {
        if !is_held(i) {
            *slot = Some(free);
            free += 1;
        }
    }
    let first = |n: usize| index.get(n).copied().flatten().map(|k| 6 * k);
    let mut u = vec![0.0; 6 * free];
    if free > 0 {
        let mut pairs = Vec::with_capacity(elements.len() * 144);
        let mut joined = Vec::with_capacity(elements.len());
        for e in &elements {
            for (p, q) in [(e.a, e.a), (e.a, e.b), (e.b, e.a), (e.b, e.b)] {
                if let (Some(fp), Some(fq)) = (first(p), first(q)) {
                    pairs.extend((0..6).flat_map(|i| (0..6).map(move |j| (fp + i, fq + j))));
                }
            }
            if let (Some(fa), Some(fb)) = (first(e.a), first(e.b)) {
                joined.push((fa / 6, fb / 6));
            }
        }
        let order = minimum_degree(free, &joined).into_iter().flat_map(|k| (0..6).map(move |i| 6 * k + i)).collect();
        let mut lu = Lu::ordered(order, &pairs);
        for e in &elements {
            for (p, q) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                let (np, nq) = (if p == 0 { e.a } else { e.b }, if q == 0 { e.a } else { e.b });
                let (Some(fp), Some(fq)) = (first(np), first(nq)) else { continue };
                for (bi, row) in e.global(p, q).iter().enumerate() {
                    for (bj, block) in row.iter().enumerate() {
                        for (j, col) in block.to_cols_array_2d().iter().enumerate() {
                            for (i, &v) in col.iter().enumerate() {
                                lu.add(fp + 3 * bi + i, fq + 3 * bj + j, v);
                            }
                        }
                    }
                }
            }
        }
        lu.factor()?;
        for l in loads {
            let Some(k) = first(l.node) else { continue };
            for (i, v) in l.force.to_array().into_iter().chain(l.moment.to_array()).enumerate() {
                if let Some(slot) = u.get_mut(k + i) {
                    *slot += v;
                }
            }
        }
        lu.solve(&mut u);
        if u.iter().any(|v| !v.is_finite()) {
            return Err(SolveError::Singular);
        }
    }
    let motion = |n: usize| -> (DVec3, DVec3) {
        let Some(k) = first(n) else { return (DVec3::ZERO, DVec3::ZERO) };
        let v = |i: usize| u.get(k + i).copied().unwrap_or(0.0);
        (DVec3::new(v(0), v(1), v(2)), DVec3::new(v(3), v(4), v(5)))
    };
    Ok(elements
        .iter()
        .map(|e| {
            let ((ua, ta), (ub, tb)) = (motion(e.a), motion(e.b));
            let [[aff, afm], [amf, amm]] = e.global(1, 0);
            let [[bff, bfm], [bmf, bmm]] = e.global(1, 1);
            // End b's force and moment on the beam; the beam puts their opposite on the node.
            let f = aff * ua + afm * ta + bff * ub + bfm * tb;
            let m = amf * ua + amm * ta + bmf * ub + bmm * tb;
            EndLoad { force: -f, moment: -m }
        })
        .collect())
}
