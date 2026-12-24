//! Each detector on a small film made by hand: the fault it is for, and the same scene without it.

#![expect(clippy::as_conversions, reason = "painting a level that was rounded within a byte")]

use crate::fault::Kind;
use crate::frame::Frame;
use crate::moving::{Motion, faults};
use crate::{empty, hole, still, twin};

const SIZE: (usize, usize) = (96, 64);
const GROUND: [u8; 3] = [120, 130, 110];
const BLOCK: [u8; 3] = [200, 90, 60];

/// A box from (`x`, `y`), `w` by `h`, painted on `frame`; its left and right edges cover the fraction of a pixel they
/// reach, as multisampling draws them.
fn paint(frame: &mut Frame, (x, y): (f64, usize), (w, h): (f64, usize), colour: [u8; 3]) {
    for row in y..y + h {
        for col in 0..SIZE.0 {
            let c = f64::from(u16::try_from(col).unwrap());
            let cover = ((c + 1.0).min(x + w) - c.max(x)).clamp(0.0, 1.0);
            let p = &mut frame.pixels[row * SIZE.0 + col];
            for (p, c) in p.iter_mut().zip(colour) {
                *p = (f64::from(*p) * (1.0 - cover) + f64::from(c) * cover).round() as u8;
            }
        }
    }
}

/// Twelve frames of a camera sliding past a post before a wall: the post near, the wall far, both by fractions of a
/// pixel.
fn glide() -> Vec<Frame> {
    let one = |k: u32| {
        let mut f = Frame::plain(SIZE, GROUND);
        paint(&mut f, (50.0 - 0.7 * f64::from(k), 10), (24.0, 30), [90, 90, 160]);
        paint(&mut f, (60.0 - 2.3 * f64::from(k), 5), (3.0, 50), BLOCK);
        f
    };
    (0..12).map(one).collect()
}

fn kinds(clip: &[Frame], motion: Motion) -> Vec<(Kind, usize)> {
    faults(clip, motion).iter().map(|f| (f.kind, f.frame)).collect()
}

#[test]
fn a_camera_sliding_past_a_still_scene_is_clean() {
    assert_eq!(kinds(&glide(), Motion::Glide), []);
}

/// A post goes by before a thinner one of its own colour, 4.6 pixels a frame against 2, as the two of a roller's cab do: the one behind comes out at its side,
/// and the wall is seen between them all at once, as it was beside them two frames ago.
#[test]
fn a_post_passing_before_its_like_is_clean() {
    let one = |k: u32| {
        let (mut f, k) = (Frame::plain(SIZE, [108, 80, 57]), f64::from(k));
        paint(&mut f, (0.0, 0), (74.0 - 4.6 * k, 64), [148, 117, 45]);
        paint(&mut f, (82.7 - 2.0 * k, 5), (2.5, 59), [41, 43, 46]);
        paint(&mut f, (74.0 - 4.6 * k, 0), (16.4, 64), [41, 43, 46]);
        f
    };
    let clip: Vec<Frame> = (0..10).map(one).collect();
    assert_eq!(kinds(&clip, Motion::Glide), []);
}

#[test]
fn a_mesh_gone_for_a_frame_is_a_flash_moving_or_not() {
    let mut clip = glide();
    clip[5] = {
        let mut f = Frame::plain(SIZE, GROUND);
        paint(&mut f, (50.0 - 3.5, 10), (24.0, 30), [90, 90, 160]);
        f
    };
    // The wall seen where the post was is nothing new; what is wrong is that the post went.
    let mut held = vec![Frame::plain(SIZE, GROUND); 9];
    paint(&mut held[4], (30.0, 20), (6.0, 6), BLOCK);
    assert_eq!(kinds(&held, Motion::Running), [(Kind::Flash, 4)]);
    assert_eq!(kinds(&held, Motion::Glide), [(Kind::Flash, 4)]);
    assert!(kinds(&clip, Motion::Glide).iter().any(|(k, _)| matches!(k, Kind::Flash | Kind::Step)));
}

#[test]
fn stripes_that_change_every_frame_boil_and_a_thing_that_appears_steps() {
    let mut fight = glide();
    for (k, f) in fight.iter_mut().enumerate() {
        for row in (0..24).filter(|r| (r * r * 31 + k * k * 17 + r * k * 13) % 11 < 4) {
            paint(f, (0.0, 30 + row), (28.0, 1), [20, 20, 25]);
        }
    }
    assert!(kinds(&fight, Motion::Glide).iter().any(|k| k.0 == Kind::Boil));
    let mut pop = glide();
    for f in &mut pop[7..] {
        paint(f, (4.0, 40), (12.0, 12), BLOCK);
    }
    let found = kinds(&pop, Motion::Glide);
    assert_eq!(found, [(Kind::Step, 7)]);
}

#[test]
fn a_held_scene_stands_still_and_a_black_speck_is_a_hole() {
    let mut clip = vec![glide().remove(0); 6];
    assert_eq!((still::unsteady(&clip), hole::holes(&clip[0], 0)), (vec![], vec![]));
    clip[3].pixels[20 * SIZE.0 + 70][1] += 1;
    assert_eq!(still::unsteady(&clip), vec![]);
    // A sample on the line where two solids cross: a lone pixel by no more than a sample's share is let off, two together, a stronger one or a fourth are not.
    let first = clip[3].pixels[20 * SIZE.0 + 70][1] - 1;
    let shift = |clip: &mut Vec<Frame>, at: usize, by: u8| clip[3].pixels[20 * SIZE.0 + at][1] = first + by;
    let told = |clip: &[Frame]| {
        still::unsteady(clip).iter().map(|f| (f.kind, f.pixels, f.levels, f.frames)).collect::<Vec<_>>()
    };
    shift(&mut clip, 70, 14);
    assert_eq!(told(&clip), []);
    shift(&mut clip, 70, 17);
    assert_eq!(told(&clip), [(Kind::Unsteady, 1, 17, 2)]);
    shift(&mut clip, 70, 14);
    shift(&mut clip, 71, 14);
    assert_eq!(told(&clip), [(Kind::Unsteady, 2, 14, 2)]);
    clip[3] = clip[2].clone();
    for at in [30, 50, 70, 90] {
        clip[3].pixels[20 * SIZE.0 + at][1] = clip[2].pixels[20 * SIZE.0 + at][1].wrapping_add(9);
    }
    assert_eq!(told(&clip).len(), 4);
    // Of a clip four times as long, in as many pictures as places, they are.
    let mut long: Vec<Frame> = (0..32).map(|_| clip[2].clone()).collect();
    for (k, at) in [30, 50, 70, 90].into_iter().enumerate() {
        long[8 * k + 3].pixels[20 * SIZE.0 + at][1] = clip[2].pixels[20 * SIZE.0 + at][1].wrapping_add(9);
    }
    assert_eq!(told(&long), []);
    clip[3] = clip[2].clone();
    paint(&mut clip[0], (10.0, 50), (3.0, 3), [0; 3]);
    assert_eq!(hole::holes(&clip[0], 0).iter().map(|f| (f.kind, f.pixels)).collect::<Vec<_>>(), [(Kind::Hole, 9)]);
}

#[test]
fn a_stray_pixel_of_a_twin_is_not_a_fault() {
    let clip = glide();
    let twin = |wide: usize| {
        let mut twin = clip.clone();
        for p in &mut twin[2].pixels[20 * SIZE.0 + 70..20 * SIZE.0 + 70 + wide] {
            p[1] = p[1].wrapping_add(9);
        }
        twin
    };
    for kind in [Kind::Culled, Kind::Far] {
        let kinds = |wide| twin::differs(&clip, &twin(wide), kind).iter().map(|f| f.kind).collect::<Vec<_>>();
        assert_eq!((kinds(1), kinds(4)), (vec![], vec![kind]));
    }
}

/// A seam on a turning laser's head, 60 km out: one pixel a sample off, two by two levels, and one beside them by a mean's last level, which counts for nothing.
#[test]
fn a_last_level_makes_no_place_of_stray_pixels() {
    let clip = glide();
    let twin = |last: u8| {
        let mut twin = clip.clone();
        for (x, y, by) in [(70, 20, 7), (71, 20, last), (70, 21, 2), (70, 22, 2)] {
            let p = &mut twin[2].pixels[y * SIZE.0 + x];
            p[1] = p[1].wrapping_add(by);
        }
        twin::differs(&clip, &twin, Kind::Far).len()
    };
    assert_eq!((twin(1), twin(2)), (0, 1));
}

#[test]
fn a_far_twin_is_the_same_and_a_shaken_block_shows() {
    let near = glide();
    assert_eq!(twin::differs(&near, &near.clone(), Kind::Far), []);
    let shaken: Vec<Frame> = (0..12)
        .map(|k| {
            let mut f = near[k].clone();
            paint(&mut f, (80.0 + if k % 2 == 1 { 0.5 } else { 0.0 }, 10), (10.0, 20), BLOCK);
            f
        })
        .collect();
    let steady: Vec<Frame> = near
        .iter()
        .map(|f| {
            let mut f = f.clone();
            paint(&mut f, (80.0, 10), (10.0, 20), BLOCK);
            f
        })
        .collect();
    assert_eq!(twin::differs(&steady, &shaken, Kind::Far).iter().map(|f| f.kind).collect::<Vec<_>>(), [Kind::Far]);
}

/// The sky with a speck in it is an empty picture; a scene, or one box a tenth of its width, is not.
#[test]
fn a_picture_of_nothing_is_told() {
    let mut sky = Frame { size: SIZE, pixels: vec![[140, 172, 209]; SIZE.0 * SIZE.1] };
    paint(&mut sky, (40.0, 40), (5.0, 6), BLOCK);
    assert_eq!(empty::empty(&sky, 0).map(|f| (f.kind, f.pixels)), Some((Kind::Empty, 30)));
    paint(&mut sky, (40.0, 40), (10.0, 10), BLOCK);
    assert!(empty::empty(&sky, 0).is_none() && empty::empty(&glide()[0], 0).is_none());
}
