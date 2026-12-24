//! The tied solve against hand calculations (review of round 7, findings 1 and 4).

use super::{Tie, record_slides, tied};
use crate::block::{Block, Terms};
use crate::rows::{Kind, NO_FAST, Owner, Row, Side};

const ROPE: Terms = Terms { r: 0.0, lo: 0.0, hi: f64::INFINITY, soft: 0.0 };

/// Three spans over two rims slipping the same way, after a free row of something else: `x₂ = x₁ + 100`, `x₃ = x₂ +
/// 400`. With `M` the identity the rope's whole length `w₁ + w₂ + w₃ = 0` gives `3 x₁ + 600 + b₁ + b₂ + b₃ = 0`. Before
/// the fix the third span followed unknown 0 (the unrelated row) by 400 alone.
#[test]
fn a_chain_of_ties_carries_every_offset_to_its_first_span() {
    let n = 4;
    let mut m = vec![0.0; n * n];
    for i in 0..n {
        m[i * n + i] = 1.0;
    }
    let base = [2.0, -1500.0, 0.0, 0.0];
    let free = Terms { r: 0.0, lo: f64::NEG_INFINITY, hi: f64::INFINITY, soft: 0.0 };
    let terms = [free, ROPE, ROPE, ROPE];
    let ties =
        [Tie { slack: 1, tight: 2, offset: 100.0, rubs: 0.0 }, Tie { slack: 2, tight: 3, offset: 400.0, rubs: 0.0 }];
    let out = tied(&m, &base, (&terms, &[1.0; 4]), &[0.0; 4], n, &ties);
    let x = &out.x;
    assert!((x[0] + 2.0).abs() < 1e-9, "{x:?}");
    assert!((x[2] - x[1] - 100.0).abs() < 1e-9, "{x:?}");
    assert!((x[3] - x[2] - 400.0).abs() < 1e-9, "{x:?}");
    // 3 x₁ + 600 − 1500 = 0.
    assert!((x[1] - 300.0).abs() < 1e-6, "{x:?}");
    assert!(out.free.iter().all(|&f| f));
}

fn rope_row(segment: usize) -> Row {
    Row {
        sides: [Side::Still; 3],
        kind: Kind::Rope { beta: 1.0, gamma: 0.0, slide: 0.0, reached: None, start: 0.0 },
        owner: Owner::Rope { rope: 0, segment },
        c: 0.0,
        mass: 0.0,
        share: 1.0,
        fast: NO_FAST,
        lambda: 0.0,
        held: 0.0,
    }
}

fn slides(rows: &[Row]) -> Vec<f64> {
    rows.iter()
        .map(|r| match r.kind {
            Kind::Rope { slide, .. } => slide,
            _ => f64::NAN,
        })
        .collect()
}

/// Review finding 4: one tie, `M` the identity, no impulse before, the slack span's condition already met by 1 m/s
/// and the tight one's exactly: the rope is slack, both impulses stay zero at their bound, and no rope slides (before,
/// the slack row's whole residual, 1 m/s, was recorded as sliding).
#[test]
fn a_tie_at_its_bound_records_no_slide() {
    let n = 2;
    let m = [1.0, 0.0, 0.0, 1.0];
    let base = [1.0, 0.0];
    let ties = [Tie { slack: 0, tight: 1, offset: 0.0, rubs: 0.0 }];
    let out = tied(&m, &base, (&[ROPE, ROPE], &[1.0; 2]), &[0.0; 2], n, &ties);
    assert_eq!(out.x, vec![0.0, 0.0]);
    let mut rows = vec![rope_row(0), rope_row(1)];
    let block = Block {
        rows: vec![0, 1],
        a: m.to_vec(),
        free: vec![1.0; 2],
        entries: Vec::new(),
        pieces: Vec::new(),
        reduced: None,
        spans: Vec::new(),
        parts: Vec::new(),
        kept: super::Kept::default(),
        near: None,
    };
    record_slides(&mut rows, &block, (&m, &base), &out, &ties);
    assert_eq!(slides(&rows), vec![0.0, 0.0]);
}

/// A chain's slides: rope that leaves the first span crosses every rim after it, so the second rim passes on what
/// left the first span and what left the second. `M` the identity, offsets 0: `w = b + x`, every `x` the same `y =
/// −Σb / 3 = 1`; into the second span slides `−(w₁ + w₂) = −(0 − 4)` = 4, into the third `−w₂` = 4.
#[test]
fn a_chain_of_ties_passes_each_rims_slide_on() {
    let n = 3;
    let mut m = vec![0.0; n * n];
    for i in 0..n {
        m[i * n + i] = 1.0;
    }
    let base = [3.0, -1.0, -5.0];
    let ties = [Tie { slack: 0, tight: 1, offset: 0.0, rubs: 0.0 }, Tie { slack: 1, tight: 2, offset: 0.0, rubs: 0.0 }];
    let out = tied(&m, &base, (&[ROPE; 3], &[1.0; 3]), &[0.0; 3], n, &ties);
    assert!(out.x.iter().all(|&x| (x - 1.0).abs() < 1e-9), "{:?}", out.x);
    let mut rows = vec![rope_row(0), rope_row(1), rope_row(2)];
    let block = Block {
        rows: vec![0, 1, 2],
        a: m.clone(),
        free: vec![1.0; 3],
        entries: Vec::new(),
        pieces: Vec::new(),
        reduced: None,
        spans: Vec::new(),
        parts: Vec::new(),
        kept: super::Kept::default(),
        near: None,
    };
    record_slides(&mut rows, &block, (&m, &base), &out, &ties);
    let s = slides(&rows);
    assert!(s[0] == 0.0 && (s[1] - 4.0).abs() < 1e-9 && (s[2] - 4.0).abs() < 1e-9, "{s:?}");
}

/// A span slack to both its rims (both slip outwards, away from it): each rim's slide is the rope that leaves it
/// for its own tight span, `−w`, kept on that span's row. `M` the identity, offsets 0: `y = −Σb / 3 = 1`; out to the
/// first span `−(−2 + 1)` = 1, out to the third `−(−4 + 1)` = 3.
#[test]
fn a_span_slack_to_both_its_rims_keeps_each_rims_slide() {
    let n = 3;
    let mut m = vec![0.0; n * n];
    for i in 0..n {
        m[i * n + i] = 1.0;
    }
    let base = [-2.0, 3.0, -4.0];
    let ties = [Tie { slack: 1, tight: 0, offset: 0.0, rubs: 0.0 }, Tie { slack: 1, tight: 2, offset: 0.0, rubs: 0.0 }];
    let out = tied(&m, &base, (&[ROPE; 3], &[1.0; 3]), &[0.0; 3], n, &ties);
    assert!(out.x.iter().all(|&x| (x - 1.0).abs() < 1e-9), "{:?}", out.x);
    let mut rows = vec![rope_row(0), rope_row(1), rope_row(2)];
    let block = Block {
        rows: vec![0, 1, 2],
        a: m.clone(),
        free: vec![1.0; 3],
        entries: Vec::new(),
        pieces: Vec::new(),
        reduced: None,
        spans: Vec::new(),
        parts: Vec::new(),
        kept: super::Kept::default(),
        near: None,
    };
    record_slides(&mut rows, &block, (&m, &base), &out, &ties);
    let s = slides(&rows);
    assert!((s[0] - 1.0).abs() < 1e-9 && s[1] == 0.0 && (s[2] - 3.0).abs() < 1e-9, "{s:?}");
}
