//! What the benches' tools hang in: the solver has a tool and the rows that move it, and a drawing shows the frame, the rams and the motors that
//! such rows stand for. Each stands on flat ground at height 0, and every ram is as long as where the tool is makes it.
//!
//! The sizes are of no make: what holds these loads with room to spare.

use kn_couple_terrain::Load;
use kn_math::{DQuat, DVec3};
use kn_physics::Pose;
use kn_terrain_soil::SoilKind;

use crate::seen::{Moving, Piece, Rod};

/// How far apart the uprights of a slide stand from its middle, m, and how thick each is.
const SLIDE: f64 = 0.24;
const UPRIGHT: f64 = 0.1;
/// The side plates' outsides from a bucket's middle, m, and where its stub axles' bearings are.
const SIDES: f64 = 0.5;
const BEARINGS: f64 = 0.95;

/// The stand of a bucket at `bucket` that hangs `high` when it is still: a slide either side, each carried by a ram, and between them a rotary
/// actuator on the one and a bearing on the other, whose stub axles turn it.
pub(super) fn tipping(bucket: &Pose, high: f64, out: &mut Moving) {
    let middle = bucket.position;
    let level = Pose::at(middle);
    let floor = Pose::at(middle.with_y(0.0));
    let tall = high + 0.6;
    for (side, motor) in [(-1.0, false), (1.0, true)] {
        let z = side * BEARINGS;
        for x in [-SLIDE, SLIDE] {
            out.blocks(&floor, &[(Piece::Steel, [UPRIGHT, tall, UPRIGHT], [x, 0.5 * tall, z])]);
        }
        out.blocks(
            &floor,
            &[
                (Piece::Steel, [1.1, 0.1, 0.5], [0.0, 0.02, z]),
                (Piece::Steel, [2.0 * SLIDE + 0.2, 0.12, 0.16], [0.0, tall, z]),
            ],
        );
        // The slide's block, and its shoes round the uprights.
        out.blocks(
            &level,
            &[
                (Piece::Painted, [2.0 * SLIDE - UPRIGHT - 0.02, 0.36, 0.2], [0.0, 0.0, z]),
                (Piece::Steel, [2.0 * SLIDE + 0.18, 0.07, 0.17], [0.0, 0.1, z]),
                (Piece::Steel, [2.0 * SLIDE + 0.18, 0.07, 0.17], [0.0, -0.1, z]),
            ],
        );
        let foot = floor.position + DVec3::new(0.0, 0.06, z);
        let eye = middle + DVec3::new(0.0, -0.17, z);
        out.ram([foot, eye], [high - 0.4, 0.13]);
        // The stub axle and its flange go round with the bucket; the axle begins inside its flange.
        let long = BEARINGS - SIDES;
        let at = DVec3::Z * (side * (SIDES + 0.01 + 0.5 * long));
        out.round(bucket, Piece::Plunger, [long, 0.09], (at, DVec3::Z));
        out.blocks(bucket, &[(Piece::Steel, [0.3, 0.16, 0.05], [0.0, 0.0, side * (SIDES + 0.015)])]);
        if motor {
            out.round(&level, Piece::Barrel, [0.4, 0.3], (DVec3::Z * (z + 0.28), DVec3::Z));
            out.round(&level, Piece::Barrel, [0.06, 0.36], (DVec3::Z * (z + 0.13), DVec3::Z));
        }
    }
}

/// The soil that lies on the floor of a box at `on`, as deep as it is over `area` (along x and z, m), from `floor` up in the box's frame.
pub(super) fn laden(on: &Pose, load: &Load, area: [f64; 2], floor: f64, out: &mut Moving) {
    let soil = load.soil();
    let kind = SoilKind::ALL.into_iter().max_by_key(|&k| soil.ticks(k)).unwrap_or(SoilKind::Loam);
    let [long, wide] = area;
    let deep = soil.mass().value() / (kind.params().loose_density.value() * long * wide);
    // A finger of it is in the floor's plate, where an empty one's rest of it is not seen.
    let size = DVec3::new(long, deep + 0.01, wide);
    let at = Pose::at(DVec3::Y * (floor + 0.5 * size.y - 0.012));
    out.pieces.push((Piece::Soil(kind), size, on.compose(&at)));
}

/// The frame over a pad of `size` whose top's middle is at `top`: two uprights and a beam held down by anchors, and the ram that presses it.
pub(super) fn pressing(top: DVec3, [long, wide]: [f64; 2], out: &mut Moving) {
    let big = long > 0.4;
    let (high, thick) = if big { (2.4, 0.24) } else { (1.1, 0.1) };
    let on = Pose::at(top.with_y(0.0));
    let aside = 0.5 * wide + 0.25 + 0.5 * thick;
    for z in [-aside, aside] {
        out.blocks(
            &on,
            &[
                (Piece::Painted, [thick, high, thick], [0.0, 0.5 * high, z]),
                (Piece::Steel, [4.0 * thick, 0.06, 2.0 * thick], [0.0, 0.01, z]),
            ],
        );
        for x in [-1.5 * thick, 1.5 * thick] {
            let anchor = [0.7 * thick, 0.5 * thick];
            out.round(&on, Piece::Barrel, anchor, (DVec3::new(x, 0.04 + 0.2 * thick, z), DVec3::Y));
        }
    }
    let beam = [1.2 * thick, 1.3 * thick, 2.0 * aside + 1.6 * thick];
    out.blocks(&on, &[(Piece::Painted, beam, [0.0, high, 0.0])]);
    let foot = on.position + DVec3::Y * (high - 0.6 * thick);
    out.ram([foot, top + DVec3::Y * 0.02], [high - 0.6 * thick - 0.15, 0.9 * thick]);
    out.blocks(&Pose::at(top), &[(Piece::Steel, [1.2 * thick, 0.05, 1.2 * thick], [0.0, 0.02, 0.0])]);
}

/// The rail that a plate drawn along +x from `from` hangs from, `top` the top of what is on it: a trolley that a ram draws, and the ram on the
/// trolley that presses the plate.
pub(super) fn drawing(top: DVec3, from: f64, out: &mut Moving) {
    const HIGH: f64 = 1.1;
    let on = Pose::at(DVec3::new(from, 0.0, top.z));
    for x in [-0.55, 1.05] {
        out.blocks(
            &on,
            &[
                (Piece::Painted, [0.1, HIGH, 0.1], [x, 0.5 * HIGH, 0.0]),
                (Piece::Steel, [0.3, 0.06, 0.6], [x, 0.01, 0.0]),
            ],
        );
    }
    out.blocks(&on, &[(Piece::Steel, [1.8, 0.12, 0.09], [0.25, HIGH + 0.05, 0.0])]);
    let trolley = Pose::at(DVec3::new(top.x, HIGH - 0.08, top.z));
    out.blocks(
        &trolley,
        &[
            (Piece::Painted, [0.26, 0.12, 0.16], [0.0, 0.0, 0.0]),
            (Piece::Steel, [0.2, 0.2, 0.02], [0.0, 0.12, 0.06]),
            (Piece::Steel, [0.2, 0.2, 0.02], [0.0, 0.12, -0.06]),
        ],
    );
    // In snow the plate goes down by more than a single rod's stroke.
    let press = [trolley.position - DVec3::Y * 0.05, top + DVec3::Y * 0.02];
    out.telescopic(press, 0.5, ([0.07, 0.056, 0.042, 0.028], 0.3));
    let post = DVec3::new(from + 1.01, HIGH - 0.08, top.z);
    out.ram([post, trolley.position + DVec3::X * 0.12], [0.52, 0.07]);
}

/// The legs of a hopper of `side` at `at` with a slot `wide`, and its gate, `open` from 0 to 1, on its ram.
pub(super) fn hanging(at: DVec3, side: f64, (wide, open): (f64, f64), out: &mut Moving) {
    let on = Pose::at(at);
    let half = 0.5 * side;
    let out_z = half + 0.05;
    for z in [-out_z, out_z] {
        for x in [-half, half] {
            let tall = at.y + half + 0.1;
            out.blocks(
                &on,
                &[
                    (Piece::Steel, [0.12, tall, 0.12], [x, 0.5 * tall - at.y, z]),
                    (Piece::Steel, [0.3, 0.06, 0.3], [x, 0.01 - at.y, z]),
                ],
            );
        }
        // What its walls hang on, and the gate's rail.
        out.blocks(
            &on,
            &[
                (Piece::Painted, [side + 0.3, 0.14, 0.09], [0.0, 0.3, z]),
                (Piece::Steel, [side + 0.6, 0.05, 0.07], [0.2, -half - 0.055, z]),
            ],
        );
    }
    let gate = wide + 0.12;
    let slid = open * gate;
    let y = -half - 0.025;
    out.blocks(
        &on,
        &[
            (Piece::Steel, [gate, 0.02, side + 0.06], [slid, y, 0.0]),
            (Piece::Steel, [0.06, 0.09, 0.16], [slid + 0.5 * gate, y - 0.03, 0.0]),
            (Piece::Painted, [0.1, 0.16, side + 0.2], [1.94, y - 0.03, 0.0]),
        ],
    );
    for z in [-out_z, out_z] {
        out.blocks(&on, &[(Piece::Steel, [1.5, 0.06, 0.06], [1.2, y - 0.09, z])]);
    }
    let foot = at + DVec3::new(1.9, y - 0.03, 0.0);
    let eye = at + DVec3::new(slid + 0.5 * gate + 0.02, y - 0.03, 0.0);
    // Shut, its ram is all the way out.
    out.ram([foot, eye], [0.95, 0.1]);
}

/// The hammer that strikes a hopper's wall whose outside's middle is at `at` and faces `away`: `since` its last blow, s, held by a bar from
/// the legs `side` apart.
pub(super) fn striking(at: DVec3, away: DVec3, since: f64, side: f64, out: &mut Moving) {
    // On the wall at its blow, drawn back a hand's width in a third of a second, and back at the wall at the next.
    let back = 0.12 * (since / 0.3).min(1.0);
    let head = at + away * (0.03 + back);
    let turn = DQuat::from_rotation_arc(DVec3::X, away);
    out.pieces.push((Piece::Steel, DVec3::new(0.06, 0.14, 0.14), Pose::new(head, turn)));
    out.ram([at + away * 0.6, head + away * 0.02], [0.4, 0.1]);
    let holder = at + away * 0.6;
    out.blocks(&Pose::at(holder), &[(Piece::Painted, [0.12, 0.12, side + 0.2], [0.0, 0.0, 0.0])]);
}

/// The gantry over a trench whose box hangs at `holds`, the hoist's drum having wound `drawn` m of its rope in.
pub(super) fn hoisting(holds: [DVec3; 2], middle: DVec3, drawn: f64, out: &mut Moving) {
    const HIGH: f64 = 5.6;
    const LEGS: f64 = 4.2;
    const DRUM: f64 = 0.16;
    let on = Pose::at(middle.with_y(0.0));
    for x in [-LEGS, LEGS] {
        for z in [-0.9, 0.9] {
            let leg = [DVec3::new(x, 0.0, z), DVec3::new(x, HIGH, 0.12 * z)];
            out.beam(&on, Piece::Painted, (leg, DVec3::X), [0.18, 0.18]);
            out.blocks(&on, &[(Piece::Steel, [0.5, 0.08, 0.5], [x, 0.02, z])]);
        }
    }
    out.blocks(&on, &[(Piece::Painted, [2.0 * LEGS + 0.5, 0.36, 0.22], [0.0, HIGH, 0.0])]);
    // The drum under the beam between its cheeks, its rope down its near side to the hook; its motor at one end.
    let hub = DVec3::new(0.0, HIGH - 0.5, -DRUM);
    out.blocks(
        &on,
        &[
            (Piece::Steel, [0.05, 0.62, 0.3], [-0.34, HIGH - 0.45, -DRUM]),
            (Piece::Steel, [0.05, 0.62, 0.3], [0.34, HIGH - 0.45, -DRUM]),
        ],
    );
    out.round(&on, Piece::Plunger, [0.66, 2.0 * DRUM], (hub, DVec3::X));
    out.round(&on, Piece::Barrel, [0.5, 0.26], (hub + DVec3::X * 0.62, DVec3::X));
    let turned = DQuat::from_rotation_x(-drawn / DRUM);
    for about in [0.0, core::f64::consts::FRAC_PI_2] {
        let spoke = turned * DQuat::from_rotation_x(about);
        out.block(&on, (Piece::Painted, [0.03, 0.46, 0.07]), hub - DVec3::X * 0.38, spoke);
    }
    let ring = 0.5 * (holds[0] + holds[1]) + DVec3::Y * 0.9;
    let hook = ring.with_z(middle.z);
    out.blocks(&Pose::at(hook), &[(Piece::Painted, [0.16, 0.3, 0.12], [0.0, 0.15, 0.0])]);
    out.rods.push((Rod::Line, [hook + DVec3::Y * 0.28, DVec3::new(hook.x, HIGH - 0.5, middle.z)], 0.024));
    for hold in holds {
        out.rods.push((Rod::Line, [hold - DVec3::Y * 0.03, hook + DVec3::Y * 0.02], 0.02));
    }
}
