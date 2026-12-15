//! The order the sweeps take the contacts in: grouped by colour, so that no two contacts of a colour move the same
//! body (greedy colouring of the contact graph, as parallel and vectorised impulse solvers do: Tonge, Benevolenski &
//! Voroshilov, "Mass splitting for jitter-free parallel rigid body simulation", *ACM TOG* 31(4), 2012, §3). A sweep is
//! still Gauss-Seidel, colour after colour; within a colour no contact reads what another writes, so the processor
//! overlaps them instead of waiting on each one's result in turn.

/// The colours tracked; a contact that finds all of them taken joins the last, whose contacts then run in turn as
/// before.
const COLOURS: usize = 64;

/// Fills `order` with the contacts' indices, colour by colour and in their own order within a colour. `slots` gives
/// each contact's two velocity slots, `fixed` the slot that never moves (it joins no colour), and `masks` is scratch
/// for the colours each slot already has.
pub(super) fn order(
    slots: impl ExactSizeIterator<Item = (usize, usize)> + Clone,
    fixed: usize,
    masks: &mut Vec<u64>,
    colours: &mut Vec<usize>,
    order: &mut Vec<usize>,
) {
    masks.clear();
    masks.resize(fixed + 1, 0);
    colours.clear();
    let mask_of = |masks: &[u64], s: usize| if s == fixed { 0 } else { masks.get(s).copied().unwrap_or(0) };
    for (sa, sb) in slots.clone() {
        let taken = mask_of(masks, sa) | mask_of(masks, sb);
        let c = usize::try_from(taken.trailing_ones()).map_or(COLOURS - 1, |c| c.min(COLOURS - 1));
        let bit = 1_u64 << c;
        for s in [sa, sb] {
            if s != fixed
                && let Some(m) = masks.get_mut(s)
            {
                *m |= bit;
            }
        }
        colours.push(c);
    }
    // A counting sort: each colour's first place is the count of the colours before it.
    let mut start = [0_usize; COLOURS + 1];
    for &c in colours.iter() {
        if let Some(n) = start.get_mut(c + 1) {
            *n += 1;
        }
    }
    let mut before = 0;
    for n in &mut start {
        *n += before;
        before = *n;
    }
    order.clear();
    order.resize(colours.len(), 0);
    for (i, &c) in colours.iter().enumerate() {
        if let Some(at) = start.get_mut(c)
            && let Some(slot) = order.get_mut(*at)
        {
            *slot = i;
            *at += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A chain of contacts 0-1, 1-2, 2-3, 3-4 and one on the fixed slot 5 against 4: the chain alternates two colours
    /// (0-1 and 2-3 first, then 1-2 and 3-4), and the fixed slot links nothing, so 4-5, whose body 4 has only the
    /// second colour, joins the first.
    #[test]
    fn a_chain_takes_two_colours() {
        let slots = [(0, 1), (1, 2), (2, 3), (3, 4), (5, 4)];
        let (mut masks, mut colours, mut out) = (Vec::new(), Vec::new(), Vec::new());
        order(slots.iter().copied(), 5, &mut masks, &mut colours, &mut out);
        assert_eq!(colours, vec![0, 1, 0, 1, 0]);
        assert_eq!(out, vec![0, 2, 4, 1, 3]);
    }
}
