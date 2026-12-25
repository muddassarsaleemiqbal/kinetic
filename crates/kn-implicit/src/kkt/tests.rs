//! The factor and its solves against the whole matrix, against themselves in part, and split among threads.
#![expect(clippy::as_conversions, reason = "test arithmetic on small counts")]

use super::{Factor, Pattern};

#[test]
fn kkt_solve_matches() {
    // A chain: bodies 0..24, rows 24..48 (row k joins bodies k-1 and k; row 24 joins body 0 only).
    let nb = 24;
    let mut dims = vec![6; nb];
    let mut edges = Vec::new();
    let mut sign = vec![1.0; nb];
    for k in 0..nb {
        dims.push(6);
        sign.push(-1.0);
        if k > 0 {
            edges.push((nb + k, k - 1));
        }
        edges.push((nb + k, k));
    }
    let p = Pattern::new(dims.clone(), &edges);
    let mut f = Factor::new(&p, sign);
    let mut seed = 1_u64;
    let mut rnd = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5
    };
    let n = p.unknowns;
    let mut dense = vec![vec![0.0; n]; n];
    for g in 0..dims.len() {
        let o = p.offset[g];
        for r in 0..6 {
            let v = if g < nb { 1.0 + 1000.0 * (g as f64) } else { -1e-6 };
            f.a[p.diag[g]][r * 6 + r] = v;
            dense[o + r][o + r] = v;
        }
    }
    for (e, &(rg, b)) in edges.iter().enumerate() {
        let (slot, tr) = p.edge[e];
        for r in 0..6 {
            for c in 0..6 {
                let v = rnd();
                if tr {
                    f.a[slot][c * 6 + r] = v;
                } else {
                    f.a[slot][r * 6 + c] = v;
                }
                dense[p.offset[rg] + r][p.offset[b] + c] = v;
                dense[p.offset[b] + c][p.offset[rg] + r] = v;
            }
        }
    }
    let rhs: Vec<f64> = (0..n).map(|_| rnd()).collect();
    let mut x = rhs.clone();
    f.factor(&p, true);
    f.solve_kept(&p, &mut x);
    let res: f64 = (0..n).map(|i| ((0..n).map(|j| dense[i][j] * x[j]).sum::<f64>() - rhs[i]).abs()).fold(0.0, f64::max);
    let size: f64 = x.iter().map(|v| v.abs()).fold(0.0, f64::max);
    eprintln!("kkt residual {res:.3e} (x up to {size:.3e}) order {:?}", p.order);
    assert!(res < 1e-6 * size.max(1.0));
    // Passes that change a body's block and a row group's: redoing only their columns' paths to the root gives a
    // full factorisation's answer bit for bit, pass after pass, and redoes fewer than every column; and the kept
    // solve, which makes again only the forward values on the changed paths and below a changed right side (§77),
    // gives the whole solve's bit for bit.
    let mut changes = [(2, 7, 0.25), (nb + 3, 0, -1e-6), (0, 0, 5.0)].into_iter();
    let mut moved = rhs.clone();
    for pass in 0..2 {
        for (g, at, by) in changes.by_ref().take(2) {
            f.touch(p.diag[g]);
            f.a[p.diag[g]][at] += by;
        }
        let redone = f.refactor(&p);
        let mut part = rhs.clone();
        f.solve(&p, &mut part);
        let mut whole = f.clone();
        whole.factor(&p, false);
        let mut full = rhs.clone();
        whole.solve(&p, &mut full);
        eprintln!("partial redid {redone:?} of {} columns", p.order.len());
        assert!(redone.is_some_and(|r| r < p.order.len()));
        assert_eq!(part, full);
        if pass == 1 {
            // A pass that changes no block, only a right side: only that row's path is made again.
            assert_eq!(f.refactor(&p), Some(0));
            moved[p.offset[p.order[0]] + 2] += 0.5;
        }
        let mut kept = moved.clone();
        f.solve_kept(&p, &mut kept);
        let mut again = moved.clone();
        whole.solve(&p, &mut again);
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&kept), bits(&again), "pass {pass}: the kept solve differs from the whole one");
    }
    split_solves_match((&p, &mut f), &edges, &rhs);
}

/// Split across three threads' shares, the slots and the unknowns in another order: the same factorisation and solves bit for bit.
fn split_solves_match((p, f): (&Pattern, &mut Factor), edges: &[(usize, usize)], rhs: &[f64]) {
    let dims = &p.dims;
    let mut q = p.clone();
    q.split(3);
    assert!(!q.shares.is_empty());
    let mut g3 = Factor::new(&q, f.sign.clone());
    for g in 0..dims.len() {
        g3.a[q.diag[g]] = f.a[p.diag[g]];
    }
    for e in 0..edges.len() {
        g3.a[q.edge[e].0] = f.a[p.edge[e].0];
    }
    f.factor(p, true);
    g3.factor(&q, true);
    // The unknowns stand in another order there: share by share, then what is above them all.
    let as_in = |to: &Pattern, from: &Pattern, x: &[f64]| {
        let mut out = vec![0.0; x.len()];
        for (g, &d) in dims.iter().enumerate() {
            out[to.offset[g]..to.offset[g] + d].copy_from_slice(&x[from.offset[g]..from.offset[g] + d]);
        }
        out
    };
    let (mut one, mut three) = (rhs.to_vec(), as_in(&q, p, rhs));
    f.solve(p, &mut one);
    g3.solve(&q, &mut three);
    assert_eq!(one, as_in(p, &q, &three));
    three = as_in(&q, p, rhs);
    g3.forward_apart(&q, &mut three);
    g3.backward_apart(&q, &mut three);
    assert_eq!(one, as_in(p, &q, &three), "the shares solve otherwise side by side than in turn");
}
