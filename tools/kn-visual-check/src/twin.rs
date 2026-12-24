//! The far twin (CK-10): the same clip of the same bench, once with the lab at the world's origin and once 60 km away.
//! The lab moves by whole steps of the anchor's grid, so the two are the same: where they are not, something was placed in
//! single precision before the camera's place was taken from it, which shakes as the camera moves.
//!
//! And the culling twin (CK-8): once as ever and once with everything drawn, in view or not. Where they are not the same,
//! something in view was left out.
//!
//! A stray pixel is neither. 60 km out a place in double precision is rounded at 7 picometres, which can turn the last bit
//! of the single one drawn; and drawing more draws what is in view in another order, so that a pixel where two surfaces
//! cross can come out as the other's. So too the last level of a pixel's mean over its samples, as in the still test.

use crate::cluster::patches;
use crate::fault::{Fault, Kind};
use crate::frame::{Frame, apart};
use crate::still::{LAST_BIT, gather};

/// The fewest pixels in one place that something out of place or left out shows as.
const LEAST: usize = 4;

/// The places where `twin` differs from `clip`, frame by frame, as faults of `kind`.
#[must_use]
pub fn differs(clip: &[Frame], twin: &[Frame], kind: Kind) -> Vec<Fault> {
    let mut found = Vec::new();
    for (k, (a, b)) in clip.iter().zip(twin).enumerate() {
        if a.pixels == b.pixels {
            continue;
        }
        let marks: Vec<u8> = a
            .pixels
            .iter()
            .zip(&b.pixels)
            .map(|(p, q)| apart(*p, *q))
            .map(|d| if d > LAST_BIT { d } else { 0 })
            .collect();
        for p in patches(&marks, a.size).into_iter().filter(|p| p.pixels >= LEAST) {
            gather(&mut found, Fault::new(kind, k, p));
        }
    }
    found
}
