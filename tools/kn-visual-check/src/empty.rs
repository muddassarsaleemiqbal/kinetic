//! A bench that shows nothing: a camera that looks past its scene, or stands so far off that it is a speck. Nothing in
//! such a picture can flicker, so every other check passes it.

use std::collections::HashMap;

use crate::fault::{Fault, Kind};
use crate::frame::Frame;

/// The least share of a picture that has to show something else than its background.
const LEAST: f64 = 0.01;

/// `frame`, number `at` of a clip, if all but a speck of it is one colour, the sky's.
#[must_use]
pub fn empty(frame: &Frame, at: usize) -> Option<Fault> {
    let mut counts: HashMap<[u8; 3], usize> = HashMap::new();
    for p in &frame.pixels {
        *counts.entry(*p).or_default() += 1;
    }
    let all = frame.pixels.len();
    let drawn = all - counts.values().copied().max().unwrap_or(0);
    let share = |n: usize| f64::from(u32::try_from(n).unwrap_or(u32::MAX));
    let area = [0, 0, frame.size.0, frame.size.1];
    (share(drawn) < LEAST * share(all)).then_some(Fault {
        kind: Kind::Empty,
        frame: at,
        frames: 1,
        area,
        seen: area,
        pixels: drawn,
        levels: 255,
    })
}
