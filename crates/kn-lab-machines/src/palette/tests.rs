//! The palette: a lit white reads white, and the states are told apart at a glance.

use bevy::color::{Laba, Srgba};

use super::{BED, MARK, STEEL, Tone, block, text, white_on_flat};

/// CIE ΔE76 between two sRGB colours.
fn delta_e(a: [f32; 3], b: [f32; 3]) -> f32 {
    let lab = |c: [f32; 3]| Laba::from(Srgba::rgb(c[0], c[1], c[2]));
    let (p, q) = (lab(a), lab(b));
    100.0 * ((p.lightness - q.lightness).powi(2) + (p.a - q.a).powi(2) + (p.b - q.b).powi(2)).sqrt()
}

const TONES: [Tone; 4] = [Tone::Plain, Tone::Good, Tone::Busy, Tone::Bad];

#[test]
fn a_white_surface_in_full_sun_reads_white() {
    assert!((white_on_flat() - 1.0).abs() < 1e-4, "{}", white_on_flat());
}

#[test]
fn the_states_differ_by_at_least_twenty_on_blocks_and_text() {
    // ΔE76 of 10 is seen at a glance; the states should be told apart across a bench, so twice that.
    for paint in [block, text] {
        for (i, a) in TONES.iter().enumerate() {
            for b in TONES.iter().skip(i + 1) {
                let d = delta_e(paint(*a), paint(*b));
                assert!(d >= 20.0, "{a:?} and {b:?} differ by only {d:.1}");
            }
        }
    }
    for t in TONES {
        assert!(delta_e(block(t), BED) >= 10.0, "{t:?} on the bed");
    }
    assert!(delta_e(STEEL, MARK) >= 50.0);
}
