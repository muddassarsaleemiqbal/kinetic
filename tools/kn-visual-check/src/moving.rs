//! Clips in which something moves (CK-2): the glide, a held scene the camera slides past, and the running bench.
//!
//! A pixel is **new** against another frame when, wherever its surroundings moved to, that frame has nothing like it
//! there: its colour lies outside the range of the nine pixels round the place it would have moved from. Comparing with
//! a range, as a temporal filter clips its history, lets an edge pass over a pixel by a fraction without being taken
//! for something new. The motion of each 8 x 8 block is searched for, as a video coder does.
//!
//! - New against both the frame before and the frame after: it was there for one frame only, a **flash**. So is what the
//!   frame after has again and the frame before had, but not this one. Frame after frame of them in one place is a
//!   **boil**, two surfaces in one plane.
//! - Stripes a pixel wide hide inside that range. So on the glide each block with any contrast is also laid over the
//!   block it fits best in either neighbour, and one that fits neither frame after frame is a boil too, unless the two
//!   neighbours differ by as much as both together: then it only passes from the one to the other, as what is seen
//!   through a narrow slot does while the camera slides by.
//! - New against the frame before and there from then on, or in the frame before and never after: a **step**, where it is
//!   wider than what a moving edge can uncover or cover in a frame, which is the most any two things move apart.
//! - On a running bench things turn and fly, so only a flash that leaves the picture as it was before counts.

use rayon::prelude::*;

use crate::cluster::patches;
use crate::fault::{Fault, Kind};
use crate::frame::{Frame, apart};
use crate::still::gather;

/// A block's side, pixels, and how far it is searched for, across and up and down.
const BLOCK: usize = 8;
const REACH: i32 = 24;
/// What a pixel that would have come from past the frame's edge costs a motion, levels: so much that no motion is
/// chosen for leading out of the picture.
const PAST: u32 = 100;
/// How far up or down it is searched for on the glide, whose camera slides and turns level: anything that seems to move
/// further that way is a pattern taken for its neighbour.
const LEVEL: i32 = 2;
/// How far outside the range a pixel must be to be new, levels: the first game's measure of a dot.
const NEW: u8 = 25;
/// How far two frames may be apart and still show the same thing, levels.
const SAME: u8 = 8;
/// The least pixels of a flash over a held scene, of one on a bench that runs, where a thing that shakes by a pixel as
/// another passes behind it shows as much for a frame, and of a step.
const FLASH: usize = 5;
const BRIEF: usize = 16;
const STEP: usize = 16;
/// The least side of a square a step fills, pixels, and how much more than the most two things move apart it is.
const SIDE: usize = 6;
const SPARE: i32 = 4;
/// Frames in one place that make a boil of flashes.
const BOIL: usize = 4;
/// How far a block may be on average from the one it fits best, levels: an edge of the strongest contrast half a pixel
/// off leaves 16.
const FIT: u32 = 20;
/// The least pixels of a patch that fits nowhere: three blocks.
const PATCH: usize = 192;

/// How a clip was filmed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    /// Everything held; the camera slides and turns.
    Glide,
    /// The bench runs; the camera stands.
    Running,
}

/// Everything that does not belong in `clip`.
#[must_use]
pub fn faults(clip: &[Frame], motion: Motion) -> Vec<Fault> {
    let ranges: Vec<Range> = clip.par_iter().map(Range::of).collect();
    let pair = |k: usize| Some((clip.get(k)?, ranges.get(k)?));
    // What each frame has that the one before and the one after have not.
    let rise = if motion == Motion::Glide { LEVEL } else { REACH };
    let novel = |k: usize, other: usize| {
        let ((frame, _), (against, range)) = (pair(k)?, pair(other)?);
        Some(news(frame, against, range, rise))
    };
    let each: Vec<[Option<News>; 2]> = (0..clip.len())
        .into_par_iter()
        .map(|k| [k.checked_sub(1).and_then(|before| novel(k, before)), novel(k, k + 1)])
        .collect();
    // What a frame has again that the one before it had not and the one before that had.
    let again = |k: usize| {
        let back = &each.get(k)?.first()?.as_ref()?.marks;
        if back.iter().filter(|l| **l > 0).count() < FLASH {
            return None;
        }
        let before = novel(k, k.checked_sub(2)?)?.marks;
        Some(back.iter().zip(&before).map(|(b, n)| if *n > 0 { 0 } else { *b }).collect::<Vec<u8>>())
    };
    let returned: Vec<Option<Vec<u8>>> = (0..clip.len()).into_par_iter().map(again).collect();
    // On a running bench only what leaves the picture as it was counts.
    let settle = |k: usize, marks: &mut Vec<u8>| {
        if motion == Motion::Running
            && let (Some(last), Some(next)) = (k.checked_sub(1).and_then(|b| clip.get(b)), clip.get(k + 1))
        {
            for (m, (p, q)) in marks.iter_mut().zip(last.pixels.iter().zip(&next.pixels)) {
                *m = if apart(*p, *q) <= SAME { *m } else { 0 };
            }
        }
    };
    let flash = if motion == Motion::Glide { FLASH } else { BRIEF };
    let mut found = Vec::new();
    // What was there for the frame before alone.
    let mut flashed: Vec<u8> = Vec::new();
    for (k, news) in each.iter().enumerate() {
        let (Some(frame), [Some(before), Some(after)]) = (clip.get(k), news) else { continue };
        let mut marks: Vec<u8> = before.marks.iter().zip(&after.marks).map(|(a, b)| *a.min(b)).collect();
        settle(k, &mut marks);
        add(&mut found, Kind::Flash, k, &solid(&marks, frame.size.0, 2), frame.size, flash);
        if let Some(mut gone) = returned.get(k + 1).cloned().flatten() {
            settle(k, &mut gone);
            // Two things that part open a gap between them that was not there: it is no wider than they moved.
            let apart = each.get(k + 1).and_then(|[back, _]| back.as_ref()).map_or(0, |news| news.apart);
            let side = usize::try_from(apart).unwrap_or(SIDE).clamp(2, SIDE);
            add(&mut found, Kind::Flash, k, &solid(&gone, frame.size.0, side), frame.size, flash);
        }
        if motion == Motion::Glide {
            // What came with this frame, and what the frame before had last.
            let gone = k.checked_sub(1).and_then(|b| each.get(b)).and_then(|[_, after]| after.as_ref());
            for (news, once) in [(Some(before), &marks), (gone, &flashed)] {
                let Some(news) = news else { continue };
                let once = |i: usize| once.get(i).is_some_and(|m| *m > 0);
                let lasting: Vec<u8> =
                    news.marks.iter().enumerate().map(|(i, b)| if once(i) { 0 } else { *b }).collect();
                let side = usize::try_from(news.apart + SPARE).unwrap_or(SIDE).max(SIDE);
                add(&mut found, Kind::Step, k, &solid(&lasting, frame.size.0, side), frame.size, STEP);
            }
        }
        flashed = marks;
    }
    if motion == Motion::Glide {
        let unfit: Vec<Vec<u8>> = (0..clip.len())
            .into_par_iter()
            .map(|k| match (k.checked_sub(1).and_then(|b| clip.get(b)), clip.get(k), clip.get(k + 1)) {
                (Some(last), Some(frame), Some(next)) => restless(frame, [last, next]),
                _ => Vec::new(),
            })
            .collect();
        let mut boils = Vec::new();
        for (k, marks) in unfit.iter().enumerate() {
            let size = clip.get(k).map_or((0, 0), |f| f.size);
            add(&mut boils, Kind::Boil, k, marks, size, PATCH);
        }
        found.extend(boils.into_iter().filter(|b| b.frames >= BOIL));
    }
    for f in found.iter_mut().filter(|f| f.kind == Kind::Flash && f.frames >= BOIL) {
        f.kind = Kind::Boil;
    }
    let boils: Vec<Fault> = found.iter().filter(|f| f.kind == Kind::Boil).copied().collect();
    // What else is seen inside a boil is part of it.
    let inside = |f: &Fault| boils.iter().any(|b| b.meets(f));
    found.retain(|f| f.kind == Kind::Boil || !inside(f));
    found
}

fn add(found: &mut Vec<Fault>, kind: Kind, frame: usize, marks: &[u8], size: (usize, usize), least: usize) {
    for p in patches(marks, size).into_iter().filter(|p| p.pixels >= least) {
        gather(found, Fault::new(kind, frame, p));
    }
}

/// `marks` without those that are not in a full square of `side`. A face seen edge on is a line of pixels some samples
/// hit and some miss, and it comes and goes as the camera slides: that is the next step's work (MS-19), not a mesh that
/// flickers.
fn solid(marks: &[u8], width: usize, side: usize) -> Vec<u8> {
    // How many marked pixels run on from each, to the right; then how many such rows, long enough, stand below.
    let mut run = vec![0_usize; marks.len()];
    let mut kept = vec![0; marks.len()];
    for at in (0..marks.len()).rev() {
        let next = if (at + 1) % width.max(1) == 0 { 0 } else { run.get(at + 1).copied().unwrap_or(0) };
        if let (Some(r), Some(m)) = (run.get_mut(at), marks.get(at)) {
            *r = if *m > 0 { next + 1 } else { 0 };
        }
    }
    for at in 0..marks.len() {
        if (0..side).all(|row| run.get(at + row * width).is_some_and(|r| *r >= side)) {
            for i in (0..side).flat_map(|row| (0..side).map(move |c| at + row * width + c)) {
                if let (Some(k), Some(m)) = (kept.get_mut(i), marks.get(i)) {
                    *k = *m;
                }
            }
        }
    }
    kept
}

/// The least and the greatest of each pixel's nine, a channel each.
struct Range {
    size: (usize, usize),
    ends: Vec<[[u8; 3]; 2]>,
}

impl Range {
    fn of(frame: &Frame) -> Self {
        let (w, _) = frame.size;
        let join = |a: [[u8; 3]; 2], b: [[u8; 3]; 2]| {
            let ([al, ah], [bl, bh]) = (a, b);
            [each(al, bl, u8::min), each(ah, bh, u8::max)]
        };
        let own: Vec<[[u8; 3]; 2]> = frame.pixels.iter().map(|p| [*p, *p]).collect();
        let near = |v: &[[[u8; 3]; 2]], step: usize, edge: &dyn Fn(usize) -> (bool, bool)| {
            let one = |i: usize| {
                let mut r = v.get(i).copied().unwrap_or([[0; 3]; 2]);
                let (less, more) = edge(i);
                for n in [less.then(|| i.checked_sub(step)).flatten(), more.then_some(i + step)].into_iter().flatten() {
                    r = v.get(n).map_or(r, |b| join(r, *b));
                }
                r
            };
            (0..v.len()).map(one).collect::<Vec<_>>()
        };
        let along = near(&own, 1, &|i| (i % w.max(1) > 0, i % w.max(1) + 1 < w));
        let ends = near(&along, w, &|_| (true, true));
        Self { size: frame.size, ends }
    }

    /// How far `p` is outside the range at (`x`, `y`), levels; nothing past the frame's edge is known, so nothing there
    /// is outside it.
    fn outside(&self, p: [u8; 3], x: i32, y: i32) -> u8 {
        let (Ok(x), Ok(y)) = (usize::try_from(x), usize::try_from(y)) else { return 0 };
        if x >= self.size.0 || y >= self.size.1 {
            return 0;
        }
        let Some([lo, hi]) = self.ends.get(y * self.size.0 + x) else { return 0 };
        let beyond = |((p, l), h): ((&u8, &u8), &u8)| l.saturating_sub(*p).max(p.saturating_sub(*h));
        p.iter().zip(lo).zip(hi).map(beyond).max().unwrap_or(0)
    }
}

fn each(a: [u8; 3], b: [u8; 3], f: impl Fn(u8, u8) -> u8) -> [u8; 3] {
    let ([a0, a1, a2], [b0, b1, b2]) = (a, b);
    [f(a0, b0), f(a1, b1), f(a2, b2)]
}

/// A block's pixels: their places and colours.
fn block(frame: &Frame, bx: usize, by: usize) -> impl Iterator<Item = (usize, usize, [u8; 3])> + '_ {
    let places = (by * BLOCK..(by + 1) * BLOCK).flat_map(move |y| (bx * BLOCK..(bx + 1) * BLOCK).map(move |x| (x, y)));
    places.filter_map(|(x, y)| frame.at(x, y).map(|p| (x, y, p)))
}

fn signed(n: usize) -> i32 {
    i32::try_from(n).unwrap_or(i32::MAX)
}

/// How badly the block fits `range` moved by `by`: the sum of what is outside past [`SAME`], given up past `most`.
fn misfit(frame: &Frame, range: &Range, (bx, by): (usize, usize), (dx, dy): (i32, i32), most: u32) -> u32 {
    let mut sum = 0;
    for (x, y, p) in block(frame, bx, by) {
        let (x, y) = (signed(x) + dx, signed(y) + dy);
        let known = (0..signed(range.size.0)).contains(&x) && (0..signed(range.size.1)).contains(&y);
        sum += if known { u32::from(range.outside(p, x, y).saturating_sub(SAME)) } else { PAST };
        if sum >= most {
            return most;
        }
    }
    sum
}

/// Where the block came from: the motion that fits best, `hints` tried first and then rings outward.
fn moved(frame: &Frame, range: &Range, at: (usize, usize), hints: &[(i32, i32)], rise: i32) -> ((i32, i32), u32) {
    let mut best = ((0, 0), misfit(frame, range, at, (0, 0), u32::MAX));
    let rings = (1..=REACH).flat_map(|r| {
        let sides = (-r..=r).flat_map(move |k| [(k, -r), (k, r), (-r, k), (r, k)]);
        sides.filter(move |(_, dy)| dy.abs() <= rise).collect::<Vec<_>>()
    });
    for by in hints.iter().copied().chain(rings) {
        if best.1 == 0 {
            break;
        }
        let m = misfit(frame, range, at, by, best.1);
        if m < best.1 {
            best = (by, m);
        }
    }
    best
}

/// What a frame has that another has not.
struct News {
    /// How new each pixel is, levels past [`NEW`], 0 where it is not.
    marks: Vec<u8>,
    /// The most any two things in the frame moved apart, across, pixels.
    apart: i32,
}

/// What `frame` has that `other`, whose range is `range`, has not.
fn news(frame: &Frame, other: &Frame, range: &Range, rise: i32) -> News {
    let (w, h) = frame.size;
    let mut marks = vec![0; frame.pixels.len()];
    if frame.pixels == other.pixels {
        return News { marks, apart: 0 };
    }
    let (across, down) = (w.div_ceil(BLOCK), h.div_ceil(BLOCK));
    let mut ways_of: Vec<((i32, i32), u32)> = Vec::with_capacity(across * down);
    for i in 0..across * down {
        let (bx, by) = (i % across, i / across);
        let near = [i.checked_sub(1), i.checked_sub(across), i.checked_sub(across + 1)];
        let hints: Vec<(i32, i32)> =
            near.into_iter().flatten().filter_map(|n| ways_of.get(n)).filter(|m| m.1 == 0).map(|m| m.0).collect();
        ways_of.push(moved(frame, range, (bx, by), &hints, rise));
    }
    for (i, _) in ways_of.iter().enumerate().filter(|(_, m)| m.1 > 0) {
        // Two things that move apart can share a block: a pixel is new only if none of the motions round it fits.
        let (bx, by) = (i % across, i / across);
        let mut ways: Vec<(i32, i32)> = Vec::new();
        for ny in by.saturating_sub(2)..(by + 3).min(down) {
            for nx in bx.saturating_sub(2)..(bx + 3).min(across) {
                if let Some((way, _)) = ways_of.get(ny * across + nx).filter(|m| !ways.contains(&m.0)) {
                    ways.push(*way);
                }
            }
        }
        for (x, y, p) in block(frame, bx, by) {
            let least = ways.iter().map(|(dx, dy)| range.outside(p, signed(x) + dx, signed(y) + dy)).min();
            if let Some(mark) = marks.get_mut(y * w + x) {
                *mark = least.filter(|l| *l >= NEW).unwrap_or(0);
            }
        }
    }
    // Only motions several blocks share: one alone is a pattern taken for its neighbour.
    let shared = |across: i32| ways_of.iter().filter(|((dx, _), off)| *off == 0 && *dx == across).count() >= 3;
    let moves: Vec<i32> = (-REACH..=REACH).filter(|dx| *dx == 0 || shared(*dx)).collect();
    News { marks, apart: moves.last().zip(moves.first()).map_or(0, |(a, b)| a - b) }
}

/// The blocks of `frame` that have contrast, fit neither of its `neighbours` within the glide's reach and are not on the
/// way from the one to the other, each pixel marked by how far off the better of the two is on average.
fn restless(frame: &Frame, neighbours: [&Frame; 2]) -> Vec<u8> {
    let (w, h) = frame.size;
    let across = w.div_ceil(BLOCK);
    let mut marks = vec![0; frame.pixels.len()];
    for i in 0..across * h.div_ceil(BLOCK) {
        let at = (i % across, i / across);
        let first = block(frame, at.0, at.1).next().map_or([0; 3], |(.., p)| p);
        if block(frame, at.0, at.1).all(|(.., p)| apart(p, first) < NEW) {
            continue;
        }
        let [last, next] = neighbours.map(|n| (n, fit(frame, n, at)));
        let off = last.1.1.min(next.1.1);
        if off < FIT || passing(frame, at, last, next) {
            continue;
        }
        for (x, y, _) in block(frame, at.0, at.1) {
            if let Some(mark) = marks.get_mut(y * w + x) {
                *mark = u8::try_from(off).unwrap_or(u8::MAX);
            }
        }
    }
    marks
}

/// The pixel of `other` a block's (`x`, `y`) came from; none past the frame's edge.
fn from(other: &Frame, (x, y): (usize, usize), (dx, dy): (i32, i32)) -> Option<[u8; 3]> {
    other.at(usize::try_from(signed(x) + dx).ok()?, usize::try_from(signed(y) + dy).ok()?)
}

/// A neighbour, with where the block fits it best and how far off it is there.
type Fitted<'a> = (&'a Frame, ((i32, i32), u32));

/// Whether the block is on the way from what it was in `last` to what it is in `next`: then the two differ by the sum of
/// what each differs from it. Patterns that have nothing to do with each other differ by no more than it does.
fn passing(frame: &Frame, (bx, by): (usize, usize), last: Fitted, next: Fitted) -> bool {
    let ((last, (back, a)), (next, (on, b))) = (last, next);
    let all = u32::try_from(BLOCK * BLOCK).unwrap_or(1);
    let pairs = block(frame, bx, by).filter_map(|(x, y, _)| Some((from(last, (x, y), back)?, from(next, (x, y), on)?)));
    let across: u32 = pairs.map(|(p, q)| u32::from(apart(p, q))).sum::<u32>() / all;
    4 * across > 3 * (a + b)
}

/// Where the block fits `other` best and how far from it it is there on average, levels, places off the frame fitting.
fn fit(frame: &Frame, other: &Frame, (bx, by): (usize, usize)) -> ((i32, i32), u32) {
    let mut best = ((0, 0), u32::MAX);
    let all = u32::try_from(BLOCK * BLOCK).unwrap_or(1);
    for dx in (0..=REACH).flat_map(|r| if r == 0 { vec![0] } else { vec![-r, r] }) {
        for dy in -LEVEL..=LEVEL {
            let mut sum = 0;
            for (x, y, p) in block(frame, bx, by) {
                sum += from(other, (x, y), (dx, dy)).map_or(0, |q| u32::from(apart(p, q)));
                if sum >= best.1 {
                    break;
                }
            }
            if sum < best.1 {
                best = ((dx, dy), sum);
            }
            if best.1 < FIT * all / 4 {
                return (best.0, best.1 / all);
            }
        }
    }
    (best.0, best.1 / all)
}
