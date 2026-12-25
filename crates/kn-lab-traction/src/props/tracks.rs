//! Bench 3's tracks, which the solver has as rows and no bodies: each road wheel on its shoes, coloured by its load, the
//! shoes' grousers running back under it as its sprocket turns; the top run running forward, hanging over its two carrier rollers by its sag, red and swung out from the end it came off; the idler; and
//! beside each wheel a bar as tall as its load, [`BAR`] for the mean of them, clear of the machine over the tracks.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_shell::draw::f32_of;
use kn_stress::traction::bench::crawl::{Crawl, End, Frame, Side};

use super::{Form, Prop};

/// A bar's height for the mean load, m.
const BAR: f64 = 0.4;
/// Pieces a span of the top run is drawn in, and the spans its carrier rollers part it into.
const PIECES: u8 = 6;
const SPANS: u8 = 3;
/// The grousers of a track's run on the ground, each a bar this long, m.
const GROUSERS: u8 = 24;
const GROUSER: f64 = 0.04;
/// The share of a top run's piece that is shoe: the gap between it and the next shows it running.
const SHOE: f64 = 0.86;
/// A track's shoes, a road wheel's radius, and how far a track that is off lies beside its wheel, m.
const THICK: f64 = 0.05;
const ROLLER: f64 = 0.16;
const ASIDE: f64 = 0.35;
/// The bars from the shoes' outer edge, m.
const GAP: f64 = 0.12;
const STEEL: [u8; 3] = [92, 88, 86];
const CHAIN: [u8; 3] = [64, 62, 60];
const OFF: [u8; 3] = [208, 52, 40];

/// The tracks of `rig`: a machine's, always as many.
pub(super) fn props(rig: &Crawl) -> Vec<Prop> {
    let Some(frame) = rig.frame() else { return Vec::new() };
    let r = rig.reading();
    let mean = r.loads.iter().sum::<f64>() / f64::from(u32::try_from(r.loads.len()).unwrap_or(1).max(1));
    let mut out = Vec::new();
    let each = r.loads.len().div_ceil(2).max(1);
    let sides = r.sides.iter().zip(frame.turned).zip(r.loads.chunks(each)).zip([-frame.gauge, frame.gauge]);
    for (((side, turned), loads), z) in sides {
        // A track that is off its wheels, or snapped, does not go round with its sprocket.
        let ran = if side.off.is_some() || side.snapped { 0.0 } else { turned * frame.radius };
        for k in (0..GROUSERS).map(f64::from) {
            let x = (k * frame.run / f64::from(GROUSERS) + ran).rem_euclid(frame.run) - 0.5 * frame.run;
            // A little deeper than the shoes and over them, and narrower: no two faces in one plane.
            out.push(frame.block(CHAIN, [GROUSER, 1.4 * THICK, 0.96 * frame.width], [x, 0.5 * THICK, z], 0.0));
        }
        let cell = frame.run / f64::from(u32::try_from(each).unwrap_or(1));
        for (k, &load) in (0u32..).zip(loads) {
            let x = (f64::from(k) + 0.5) * cell - 0.5 * frame.run;
            let share = if mean > 0.0 { load / mean } else { 0.0 };
            out.push(frame.block(heat(share), [0.92 * cell, THICK, frame.width], [x, 0.5 * THICK, z], 0.0));
            // Narrower than the sprocket and the idler, which the end wheels reach into: their faces are not in one plane.
            out.push(frame.drum([ROLLER, 0.44 * frame.width], [x, THICK + ROLLER, z], ran / ROLLER));
            let high = BAR * share;
            let foot = 2.0 * frame.radius + 0.15 + 0.5 * high;
            out.push(frame.block(
                heat(share),
                [0.1, high, 0.1],
                [x, foot, z + z.signum() * (0.5 * frame.width + GAP)],
                0.0,
            ));
        }
        out.push(frame.drum([frame.radius, 0.5 * frame.width], [0.5 * frame.run, frame.radius, z], ran / frame.radius));
        top(&mut out, &frame, side, (z, ran));
    }
    out
}

/// The top run at `z`, from its sprocket to its idler, its track run `ran` m round.
fn top(out: &mut Vec<Prop>, frame: &Frame, side: &Side, (z, ran): (f64, f64)) {
    let pieces = f64::from(SPANS) * f64::from(PIECES);
    let out_by = |s: f64| match side.off {
        None => 0.0,
        Some(End::Idler) => z.signum() * ASIDE * s,
        Some(End::Sprocket) => z.signum() * ASIDE * (1.0 - s),
    };
    // A span hangs as a parabola, by its sag at its middle.
    let at = |k: f64| {
        let along = (k / f64::from(PIECES)).fract();
        let s = k / pieces;
        [frame.run * (s - 0.5), 2.0 * frame.radius - 4.0 * side.sag * along * (1.0 - along), z + out_by(s)]
    };
    let rgb = if side.off.is_some() { OFF } else { CHAIN };
    // It runs the other way than the ground run: the last piece goes in at one end as it comes out at the other.
    let gone = -ran * pieces / frame.run;
    for k in (0..SPANS * PIECES).map(|k| (f64::from(k) + gone).rem_euclid(pieces)) {
        let ([x0, y0, z0], [x1, y1, z1]) = (at(k), at((k + SHOE).min(pieces - 1e-3)));
        let (dx, dy) = (x1 - x0, y1 - y0);
        let middle = [0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)];
        out.push(frame.block(rgb, [libm::hypot(dx, dy), THICK, frame.width], middle, libm::atan2(dy, dx)));
    }
}

/// Placing a track's parts: `at` along the hull, over the tracks' bottom and across, m.
trait Placing {
    /// A box of `size`, its nose raised by `pitch`.
    fn block(&self, rgb: [u8; 3], size: [f64; 3], at: [f64; 3], pitch: f64) -> Prop;
    /// A steel drum of a radius and a width, across the hull, `turned` about it, rad.
    fn drum(&self, size: [f64; 2], at: [f64; 3], turned: f64) -> Prop;
}

impl Placing for Frame {
    fn block(&self, rgb: [u8; 3], size: [f64; 3], at: [f64; 3], pitch: f64) -> Prop {
        let turn = Quat::from_rotation_z(f32_of(pitch));
        Prop { form: Form::Block, rgb, place: place(self, size, at, turn) }
    }

    fn drum(&self, [radius, wide]: [f64; 2], at: [f64; 3], turned: f64) -> Prop {
        let turn = Quat::from_rotation_z(f32_of(turned.rem_euclid(core::f64::consts::TAU)));
        Prop { form: Form::Drum, rgb: STEEL, place: place(self, [radius, radius, wide], at, turn) }
    }
}

fn place(frame: &Frame, size: [f64; 3], [x, y, z]: [f64; 3], turn: Quat) -> Placed {
    let at = frame.pose.transform_point(DVec3::new(x, frame.bottom + y, z));
    let turned = frame.pose.rotation * turn.as_dquat().normalize();
    Placed::at(at).turned(turned).scaled(Vec3::from_array(size.map(f32_of)))
}

/// The colour of a load `share` times the mean: blue for none, through yellow at the mean, to red at twice it. In small steps, so that
/// a load that sways a little does not make its shoe flash from one colour to the next and back.
fn heat(share: f64) -> [u8; 3] {
    const COLOURS: [[u8; 3]; 7] =
        [[52, 96, 190], [70, 150, 190], [110, 184, 130], [226, 200, 70], [236, 160, 52], [232, 104, 44], [208, 52, 40]];
    /// Steps from one of them to the next.
    const FINE: u16 = 12;
    let at = libm::round(share.clamp(0.0, 2.0) * 3.0 * f64::from(FINE));
    let step = (0..6 * FINE).find(|&k| f64::from(k) >= at).unwrap_or(6 * FINE);
    let (near, on) = (usize::from(step / FINE), step % FINE);
    let colour = |k: usize| COLOURS.get(k).or(COLOURS.last()).copied().unwrap_or_default();
    let mut out = colour(near);
    for (c, to) in out.iter_mut().zip(colour(near + 1)) {
        let mixed = (u16::from(*c) * (FINE - on) + u16::from(to) * on) / FINE;
        *c = u8::try_from(mixed).unwrap_or(*c);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::heat;

    /// The colours it is made of where it always had them, and between two loads a hundredth apart no more than a shade: a tenth of the
    /// way from one of them to the next.
    #[test]
    fn a_load_that_sways_a_little_does_not_flash() {
        assert_eq!([0.0, 1.0, 2.0, 3.0].map(heat), [[52, 96, 190], [226, 200, 70], [208, 52, 40], [208, 52, 40]]);
        for k in 0..200 {
            let [a, b] = [k, k + 1].map(|k| heat(0.01 * f64::from(k)));
            assert!(a.iter().zip(b).all(|(a, b)| a.abs_diff(b) <= 11), "{a:?} then {b:?} at {k}");
        }
    }
}
