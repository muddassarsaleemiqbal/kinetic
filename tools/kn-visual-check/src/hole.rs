//! Specks of pure black (CK-9 on frames): what a value that is not a number leaves on the screen once it is written to
//! eight bits. Nothing a lab draws under its sun and sky light is exactly black, and a speck with bright pixels all
//! round it is no shadow. Counting such values in each pass on the GPU itself comes with the renderer's passes (2.08a).

use crate::cluster::{Patch, patches};
use crate::fault::{Fault, Kind};
use crate::frame::Frame;

/// The most pixels a speck has; more is a dark thing.
const MOST: usize = 256;
/// How bright every pixel round it is at least, in its brightest channel.
const ROUND: u8 = 40;

/// The black specks on frame `at` of a clip.
#[must_use]
pub fn holes(frame: &Frame, at: usize) -> Vec<Fault> {
    let marks: Vec<u8> = frame.pixels.iter().map(|p| u8::from(*p == [0; 3])).collect();
    let alone = |[l, t, r, b]: [usize; 4]| {
        let (l, t, r, b) = (l.saturating_sub(2), t.saturating_sub(2), r + 1, b + 1);
        let ring =
            (t..=b).flat_map(|y| (l..=r).map(move |x| (x, y))).filter(|&(x, y)| x == l || x == r || y == t || y == b);
        ring.filter_map(|(x, y)| frame.at(x, y)).all(|p| p.iter().any(|c| *c >= ROUND))
    };
    let specks = patches(&marks, frame.size).into_iter().filter(|p| p.pixels <= MOST && alone(p.area));
    specks.map(|p| Fault::new(Kind::Hole, at, Patch { levels: 255, ..p })).collect()
}
