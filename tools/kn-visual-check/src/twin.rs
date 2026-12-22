//! The far twin (CK-10): the same clip of the same bench, once with the lab at the world's origin and once 60 km away.
//! The lab moves by whole steps of the anchor's grid, so the two are the same bit for bit: where they are not, something
//! was placed in single precision before the camera's place was taken from it, which shakes as the camera moves.
//!
//! And the culling twin (CK-8): once as ever and once with everything drawn, in view or not. Where they are not the same,
//! something in view was left out. Drawing more also draws what is in view in another order, and a pixel where two
//! surfaces cross can then come out as the other's: a stray pixel is not something left out.

use crate::cluster::patches;
use crate::fault::{Fault, Kind};
use crate::frame::{Frame, apart};
use crate::still::gather;

/// The fewest pixels in one place that something the culling left out shows as.
const LEFT_OUT: usize = 4;

/// The places where `twin` differs from `clip`, frame by frame, as faults of `kind`.
#[must_use]
pub fn differs(clip: &[Frame], twin: &[Frame], kind: Kind) -> Vec<Fault> {
    let mut found = Vec::new();
    let least = if kind == Kind::Culled { LEFT_OUT } else { 1 };
    for (k, (a, b)) in clip.iter().zip(twin).enumerate() {
        if a.pixels == b.pixels {
            continue;
        }
        let marks: Vec<u8> = a.pixels.iter().zip(&b.pixels).map(|(p, q)| apart(*p, *q)).collect();
        for p in patches(&marks, a.size).into_iter().filter(|p| p.pixels >= least) {
            gather(&mut found, Fault::new(kind, k, p));
        }
    }
    found
}
