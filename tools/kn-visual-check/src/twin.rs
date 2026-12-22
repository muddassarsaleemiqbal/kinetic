//! The far twin (CK-10): the same clip of the same bench, once with the lab at the world's origin and once 60 km away.
//! The lab moves by whole steps of the anchor's grid, so the two are the same bit for bit: where they are not, something
//! was placed in single precision before the camera's place was taken from it, which shakes as the camera moves.
//!
//! And the culling twin (CK-8): once as ever and once with everything drawn, in view or not. Where they are not the same,
//! something in view was left out. Drawing more also draws what is in view in another order, and a pixel where two
//! surfaces meet can then come out one level off: that is not something left out.

use crate::cluster::patches;
use crate::fault::{Fault, Kind};
use crate::frame::{Frame, apart};
use crate::still::gather;

/// What another order may change a pixel of the culling twin by, levels.
const ORDER: u8 = 1;

/// The places where `twin` differs from `clip`, frame by frame, as faults of `kind`.
#[must_use]
pub fn differs(clip: &[Frame], twin: &[Frame], kind: Kind) -> Vec<Fault> {
    let mut found = Vec::new();
    let least = if kind == Kind::Culled { ORDER } else { 0 };
    for (k, (a, b)) in clip.iter().zip(twin).enumerate() {
        if a.pixels == b.pixels {
            continue;
        }
        let off = |(p, q): (&_, &_)| Some(apart(*p, *q)).filter(|d| *d > least).unwrap_or_default();
        let marks: Vec<u8> = a.pixels.iter().zip(&b.pixels).map(off).collect();
        for p in patches(&marks, a.size) {
            gather(&mut found, Fault::new(kind, k, p));
        }
    }
    found
}
