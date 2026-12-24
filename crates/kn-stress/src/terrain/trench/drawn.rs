//! What a drawing shows of T1's ideal excavator: the solver has a bucket that ideal rows move and a box that stands by
//! it, and nothing between them. The arm that would hold the one from the other is drawn as such a machine's must stand
//! to do so, with its rams as long as that takes, on a house slewed to face its bucket over tracks that have gone as far
//! as the box has.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{BodyId, Pose};
use kn_terrain_soil::SoilKind;

use super::{BUCKET, STAND};
use crate::seen::{Crawling, Moving, Piece};

/// The boom from its foot to its elbow, and the stick from there to the bucket's pin, m: a 20 t excavator's (data sheets
/// of the class give 5.7 and 2.9).
const BOOM: f64 = 5.7;
const STICK: f64 = 2.9;
/// The boom's foot above the middle of the box and ahead of the slewing axis, m.
const FOOT: [f64; 2] = [1.3, 0.7];
/// How far the boom's bend stands off the straight line between its ends, m, and the stick's tail past the elbow.
const BEND: f64 = 0.8;
const TAIL: f64 = 0.7;
/// How far over its bucket the pin is that it hangs on, m.
const HANGS: f64 = 0.12;
/// The tracks' run, sprocket, gauge, shoes, underside from the box's middle (a centimetre in the ground), and wheels.
const RUN: f64 = 3.3;
const SPROCKET: f64 = 0.35;
const GAUGE: f64 = 1.2;
const SHOE: [f64; 2] = [0.6, 0.19];
const UNDER: f64 = -0.51;
const WHEELS: u32 = 8;

/// Draws the machine whose box is `body`, at `stand`, with its bucket at `bucket`.
pub(super) fn show(body: BodyId, stand: &Pose, bucket: &Pose, out: &mut Moving) {
    let turned = [-(stand.position.x - STAND) / SPROCKET; 2];
    let (run, radius, gauge, shoe, bottom, wheels) = (RUN, SPROCKET, GAUGE, SHOE, UNDER, WHEELS);
    let sprockets = Vec::new();
    out.tracks.push(Crawling { hull: body, sprockets, turned, run, radius, gauge, shoe, bottom, wheels });
    over(stand, bucket, out);
}

/// Draws the house and the arm of a machine that stands at `stand`, half a metre over the ground, with nothing in its solver between it and its
/// bucket at `bucket`.
pub(crate) fn over(stand: &Pose, bucket: &Pose, out: &mut Moving) {
    let pin = bucket.transform_point(DVec3::new(0.0, 0.5 * BUCKET.y + HANGS, 0.0));
    let ahead = (pin - stand.position).with_y(0.0).normalize_or(DVec3::NEG_X);
    house(&Pose::new(stand.position, facing(ahead)), out);
    arm(stand.position + DVec3::Y * FOOT[0] + ahead * FOOT[1], pin, ahead, out);
}

/// The bucket at `on`, a shell round the solver's box, with its teeth on its lip, its ears up to the pin it hangs on and the one a link turns
/// it by, and `soil` in it: its kind and how deep it lies, m.
pub(super) fn bucket(on: &Pose, ears: Option<[DVec3; 2]>, (soil, deep): (SoilKind, f64), out: &mut Moving) {
    let [x, y, z] = (0.5 * BUCKET).to_array();
    let at = |a: f64, b: f64| DVec3::new(a, b, 0.0);
    let plate = Piece::Painted;
    let [floor, heel, back, top] = [at(x, 0.02 - y), at(0.12 - x, 0.02 - y), at(-x, 0.02), at(0.06 - x, y)];
    for ends in [[floor, heel], [heel, back], [back, top]] {
        out.beam(on, plate, (ends, DVec3::Z), [0.045, 2.0 * z - 0.05]);
    }
    for side in [-z, z] {
        for (long, low) in [(0.92, 0.0), (0.84, 0.2), (0.76, 0.4)] {
            out.blocks(on, &[(plate, [long, 0.2, 0.04], [0.5 * long - x + 0.01, low + 0.1 - y, side])]);
        }
        // The cutter on its front edge.
        out.beam(
            on,
            Piece::Steel,
            ([at(x - 0.02, 0.0 - y), at(0.3 * x + 0.1, y)].map(|p| p.with_z(side)), DVec3::Z),
            [0.09, 0.055],
        );
    }
    for k in [-2.0, -1.0, 0.0, 1.0, 2.0] {
        out.blocks(on, &[(Piece::Steel, [0.2, 0.05, 0.08], [x + 0.03, 0.02 - y, k * 0.22])]);
    }
    let [pin, ear] = ears.unwrap_or([at(0.0, y + HANGS), at(-0.3, y + 0.05)]);
    let lid = at(0.17 - x, y - 0.01);
    out.blocks(on, &[(plate, [0.36, 0.05, 2.0 * z - 0.02], [lid.x, lid.y, 0.0])]);
    for side in [-0.25, 0.25] {
        for (ends, deep) in [([lid, pin], 0.3), ([lid, ear], 0.2), ([ear, pin], 0.12)] {
            out.beam(on, plate, (ends.map(|p| p.with_z(side)), DVec3::Z), [deep, 0.05]);
        }
        out.round(on, Piece::Steel, [0.075, 0.22], (pin.with_z(side), DVec3::Z));
    }
    out.round(on, Piece::Steel, [0.56, 0.08], (ear, DVec3::Z));
    if deep > 0.01 {
        let deep = deep.min(2.0 * y + 0.1);
        out.blocks(
            on,
            &[(Piece::Soil(soil), [2.0 * x - 0.14, deep, 2.0 * z - 0.08], [-0.02, 0.04 - y + 0.5 * deep, 0.0])],
        );
    }
}

/// The frame whose own `x` points along `ahead`, level.
fn facing(ahead: DVec3) -> DQuat {
    DQuat::from_mat3(&DMat3::from_cols(ahead, DVec3::Y, ahead.cross(DVec3::Y)))
}

/// The house on its ring, its engine's hood and counterweight behind and its cab at the left.
pub(crate) fn house(on: &Pose, out: &mut Moving) {
    out.blocks(
        on,
        &[
            (Piece::Steel, [1.3, 0.3, 1.3], [0.0, 0.55, 0.0]),
            (Piece::Painted, [3.1, 0.34, 2.5], [-0.55, 0.8, 0.0]),
            (Piece::Painted, [1.7, 0.8, 2.36], [-1.1, 1.3, 0.0]),
            (Piece::Steel, [0.6, 0.96, 2.6], [-2.2, 1.19, 0.0]),
            (Piece::Painted, [1.5, 1.6, 0.9], [0.2, 1.7, -0.76]),
            (Piece::Glass, [1.3, 0.7, 0.93], [0.25, 2.0, -0.76]),
            (Piece::Glass, [0.1, 1.2, 0.76], [0.92, 1.8, -0.76]),
        ],
    );
}

/// The boom from `foot` and the stick to `pin`, in the upright plane along `ahead`, and their three rams.
fn arm(foot: DVec3, pin: DVec3, ahead: DVec3, out: &mut Moving) {
    let way = pin - foot;
    let apart = way.length().max(BOOM - STICK + 0.01);
    // Farther than it reaches only while the box is still on its way to the next segment: it is drawn as much longer.
    let longer = (apart / (BOOM + STICK - 0.01)).max(1.0);
    let (boom, stick) = (BOOM * longer, STICK * longer);
    let line = way.normalize_or(ahead);
    let up = (DVec3::Y - line * line.y).normalize_or(ahead);
    let cos = ((boom * boom + apart * apart - stick * stick) / (2.0 * boom * apart)).clamp(-1.0, 1.0);
    let rise = (1.0 - cos * cos).sqrt();
    let elbow = foot + (line * cos + up * rise) * boom;
    let over = |a: DVec3, b: DVec3| {
        let along = (b - a).normalize_or(ahead);
        (DVec3::Y - along * along.y).normalize_or(ahead)
    };
    let bend = foot.lerp(elbow, 0.45) + over(foot, elbow) * BEND;
    let along = (pin - elbow).normalize_or(DVec3::NEG_Y);
    let tail = elbow - along * TAIL;
    let side = ahead.cross(DVec3::Y);
    let beam = |a: DVec3, b: DVec3, [deep, wide]: [f64; 2]| {
        let x = (b - a).normalize_or(ahead);
        let turn = DQuat::from_mat3(&DMat3::from_cols(x, side.cross(x), side));
        (Piece::Painted, DVec3::new((b - a).length() + 0.5 * deep, deep, wide), Pose::new(0.5 * (a + b), turn))
    };
    out.pieces.extend([beam(foot, bend, [0.62, 0.46]), beam(bend, elbow, [0.5, 0.43]), beam(tail, pin, [0.44, 0.36])]);
    // The stick's face towards the machine, on which the bucket's ram lies.
    let face = {
        let n = side.cross(along);
        if n.dot(up) > 0.0 { n } else { -n }
    };
    for z in [-0.34, 0.34] {
        ram(foot + ahead * 0.35 - DVec3::Y * 0.55 + side * z, bend + side * z, [0.17, 1.9], out);
    }
    ram(bend + over(bend, elbow) * 0.42, tail + face * 0.1, [0.19, 2.1], out);
    ram(tail + face * 0.45, pin - along * 0.35 + face * 0.4, [0.15, 1.7], out);
}

/// A ram between its pins, its barrel `thick` across and `long`, its rod about as long as that and so far into it as the pins are near.
fn ram(foot: DVec3, head: DVec3, [thick, long]: [f64; 2], out: &mut Moving) {
    let way = head - foot;
    let (x, whole) = (way.normalize_or(DVec3::X), way.length());
    let turn = DQuat::from_rotation_arc(DVec3::X, x);
    let long = long.min(0.95 * whole);
    let rod = (long - 0.04).max(whole - long + 0.05);
    out.pieces.push((Piece::Barrel, DVec3::new(long, thick, thick), Pose::new(foot + x * (0.5 * long), turn)));
    let thin = 0.6 * thick;
    out.pieces.push((Piece::Plunger, DVec3::new(rod, thin, thin), Pose::new(head - x * (0.5 * rod), turn)));
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Wherever the bucket goes in its pass, the arm's stick ends at the bucket's pin and every ram is longer than its
    /// barrel.
    #[test]
    fn the_arm_holds_the_bucket_wherever_it_goes() {
        let site = crate::terrain::trench::scene(1);
        let (body, _) = (site.world.bodies().next().unwrap(), ());
        let stand = Pose::at(DVec3::new(STAND, 0.5, 0.0));
        for at in [[-0.5, 1.8, -0.5], [-0.5, -2.2, 0.5], [2.0, -2.2, 0.5], [1.25, 1.8, 3.5], [1.25, 3.3, -3.5]] {
            let mut out = Moving::default();
            let bucket = Pose::at(DVec3::from_array(at));
            show(body, &stand, &bucket, &mut out);
            let beams: Vec<_> = out.pieces.iter().filter(|p| p.0 == Piece::Painted).collect();
            let near = beams
                .iter()
                .map(|(_, s, p)| {
                    p.transform_point(DVec3::X * (0.5 * s.x - 0.11)).distance(DVec3::from_array(at) + DVec3::Y * 0.42)
                })
                .fold(f64::MAX, f64::min);
            assert!(near < 1e-6, "{at:?}: {near}");
            let of = |what| out.pieces.iter().filter(move |p| p.0 == what).map(|p| p.1.x).collect::<Vec<f64>>();
            for (barrel, plunger) in of(Piece::Barrel).into_iter().zip(of(Piece::Plunger)) {
                assert!(plunger > 0.55 * barrel && barrel > 1.0, "{at:?}: {barrel} {plunger}");
            }
        }
    }
}
