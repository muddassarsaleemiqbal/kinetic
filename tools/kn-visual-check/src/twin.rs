//! The far twin (CK-10): the same clip of the same bench, once with the lab at the world's origin and once 60 km away.
//! The lab moves by whole steps of the anchor's grid, so the two are the same bit for bit: where they are not, something
//! was placed in single precision before the camera's place was taken from it, which shakes as the camera moves.

use crate::cluster::patches;
use crate::fault::{Fault, Kind};
use crate::frame::{Frame, apart};
use crate::still::gather;

/// The places where `far` differs from `near`, frame by frame.
#[must_use]
pub fn differs(near: &[Frame], far: &[Frame]) -> Vec<Fault> {
    let mut found = Vec::new();
    for (k, (a, b)) in near.iter().zip(far).enumerate() {
        if a.pixels == b.pixels {
            continue;
        }
        let marks: Vec<u8> = a.pixels.iter().zip(&b.pixels).map(|(p, q)| apart(*p, *q)).collect();
        for p in patches(&marks, a.size) {
            gather(&mut found, Fault::new(Kind::Far, k, p));
        }
    }
    found
}
