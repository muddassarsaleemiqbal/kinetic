//! The elimination tree's own order of a large matrix.

use super::pattern;

/// `order` (`order[k]` the unknown eliminated `k`-th) rearranged so that every subtree of its elimination tree is
/// eliminated in one unbroken run, each row after its children: a postorder, which has the same fill and the same
/// arithmetic but for the order of a row's subtractions (Liu, *The role of elimination trees in sparse
/// factorization*, SIAM J. Matrix Anal. Appl. 11(1), 1990, section 5). A row's factors then lie beside those it is
/// eliminated by, and separate branches are separate runs of rows.
pub(super) fn postordered(order: &[usize], pairs: &[(usize, usize)]) -> Vec<usize> {
    let n = order.len();
    let mut pos = vec![usize::MAX; n];
    for (k, &i) in order.iter().enumerate() {
        if let Some(p) = pos.get_mut(i) {
            *p = k;
        }
    }
    let (row_start, cols, diag) = pattern::fill(n, pairs, &pos);
    // Each row's children in the tree, the rows with no parent under `n`.
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); n + 1];
    for (k, (&d, &end)) in diag.iter().zip(row_start.iter().skip(1)).enumerate() {
        let parent = if d + 1 < end { cols.get(d + 1).copied().unwrap_or(n) } else { n };
        if let Some(c) = children.get_mut(parent) {
            c.push(k);
        }
    }
    // Depth first, each row before its children and the later children first: the postorder backwards.
    let mut back = Vec::with_capacity(n);
    let mut stack: Vec<usize> = children.get(n).cloned().unwrap_or_default();
    while let Some(k) = stack.pop() {
        back.push(k);
        stack.extend(children.get(k).map_or(&[][..], Vec::as_slice));
    }
    back.iter().rev().filter_map(|&k| order.get(k).copied()).collect()
}
