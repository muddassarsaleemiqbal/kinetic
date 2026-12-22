//! The still test (CK-1): a held scene from an unmoving camera gives the same frame every time. Nothing that could make
//! two such frames differ (a temporal filter, noise) is in the renderer yet, so any difference is a fault but one of a
//! single level in 256: the last bit of an edge's mean over its samples, summed in the order their triangles happened to
//! be drawn, which no eye sees and which came up on a pixel or two of a held scene of the fleet's thousands of parts.

use crate::cluster::{patches, round};
use crate::fault::{Fault, Kind};
use crate::frame::{Frame, apart};

/// The most two frames of a held scene may differ by, levels.
const LAST_BIT: u8 = 1;

/// Every place that changes from one frame of `clip` to the next, on the frame it changes most.
#[must_use]
pub fn unsteady(clip: &[Frame]) -> Vec<Fault> {
    let mut found: Vec<Fault> = Vec::new();
    for (k, pair) in clip.windows(2).enumerate() {
        let [a, b] = pair else { continue };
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
        for p in patches(&marks, b.size) {
            gather(&mut found, Fault::new(Kind::Unsteady, k + 1, p));
        }
    }
    found
}

/// Adds `fault` to those already `found`: one of the same kind in the same place is the same fault on another frame,
/// and is told by the frame it is worst on.
pub(crate) fn gather(found: &mut Vec<Fault>, fault: Fault) {
    let Some(same) = found.iter_mut().find(|f| f.kind == fault.kind && f.meets(&fault)) else {
        found.push(fault);
        return;
    };
    let (frames, seen) = (same.frames + usize::from(same.frame != fault.frame), round(same.seen, fault.seen));
    if fault.pixels * usize::from(fault.levels) > same.pixels * usize::from(same.levels) {
        *same = fault;
    }
    (same.frames, same.seen) = (frames, seen);
}
