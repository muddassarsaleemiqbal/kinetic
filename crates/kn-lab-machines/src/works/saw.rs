//! The chainsaw's works, seen from its left side: the body with its two handles, the clutch drum on the crank, the
//! bar, and the chain running round the sprocket and the nose into a log. Drawn three times life size, as the bench
//! draws its motors, so the chain can be followed.

use core::f64::consts::FRAC_PI_2;

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::works::{IRON, Pulley, RUBBER, STEEL, Works};
use kn_stress::machines::chainsaw::Chainsaw;

use super::{BEHIND, Turns};

/// How much larger than life it is drawn.
const BIG: f64 = 3.0;
/// The saw's body, m, and the handle over it.
const BODY: DVec3 = DVec3::new(0.30, 0.26, 0.20);
const HANDLE: DVec3 = DVec3::new(0.34, 0.03, 0.22);
/// The bar: how far the nose stands from the sprocket, m, how deep the bar is, and the radii the chain runs on at
/// the sprocket and round the nose.
const BAR: (f64, f64, f64, f64) = (0.45, 0.055, 0.0106, 0.020);
/// The log: how wide it lies across the bar, how high it stands, and how long it is, m.
const LOG: DVec3 = DVec3::new(0.40, 0.25, 0.30);
/// Where the log's near face stands from the sprocket, m.
const ALONG: f64 = 0.16;
/// How far before the log's near face the saw's own plane lies, m, so the bar can be seen against it.
const PLANE: f64 = 0.03;
/// The wood, the kerf's shadow and the saw's own orange.
const WOOD: kn_shell::Paint = kn_shell::Paint { rgb: [146, 110, 68], metal: false };
const SHELL: kn_shell::Paint = kn_shell::Paint { rgb: [214, 108, 32], metal: false };
const KERF: kn_shell::Paint = kn_shell::Paint { rgb: [74, 54, 34], metal: false };

/// Draws them.
pub(super) fn show(out: &mut Works, saw: &Chainsaw, turns: &Turns) {
    let r = saw.reading();
    let (long, deep, sprocket, nose) = BAR;
    // The log sits on the floor; the bar lies on its top face and goes down into it as the cut deepens.
    let log = DVec3::new(BIG * (ALONG + 0.5 * LOG.x), BIG * 0.5 * LOG.y, BEHIND - BIG * 0.5 * LOG.z);
    out.put(Shape::cuboid(BIG * LOG), WOOD, Placed::at(log));
    // The cut it has made, drawn on the log's near face: a slot as deep as the log, scaled to how deep it is.
    let share = (r.cut.0 / LOG.y).clamp(0.0, 1.0);
    let slot = Placed::at(DVec3::new(log.x, BIG * LOG.y * (1.0 - 0.5 * share), BEHIND + 0.01));
    let there = if r.cut.0 > 1e-3 { 1.0 } else { 0.0 };
    let shape = Shape::cuboid(DVec3::new(BIG * LOG.x, BIG * LOG.y, 0.01));
    out.put(shape, KERF, slot.scaled(DVec3::new(there, share * there, there).as_vec3()));
    let front = BEHIND + BIG * PLANE;
    let top = BIG * (LOG.y + 0.5 * deep) - BIG * r.cut.0;
    let hand = DVec3::new(-BIG * 0.3, top + BIG * 0.2, front);
    let up = DQuat::from_rotation_z(r.kick.0 * core::f64::consts::PI / 180.0);
    let turn = |p: DVec3| hand + up * (p - hand);
    let sprocket_at = DVec3::new(0.0, top, front);
    // The body behind the sprocket, its handle over it, and the rear grip.
    let body = turn(sprocket_at + BIG * DVec3::new(-0.5 * BODY.x - 0.02, 0.04, 0.0));
    out.put(Shape::cuboid(BIG * BODY), SHELL, Placed::at(body).turned(up));
    out.put(
        Shape::cuboid(BIG * HANDLE),
        IRON,
        Placed::at(body + up * DVec3::Y * BIG * 0.5 * (BODY.y + HANDLE.y)).turned(up),
    );
    out.rope(&[turn(hand), body], BIG * 0.025);
    // The clutch drum on the crank, on the body's bar side.
    let axis = up * DQuat::from_rotation_y(FRAC_PI_2);
    let drum = Placed::at(turn(sprocket_at + BIG * DVec3::new(-0.03, 0.0, 0.10))).turned(axis);
    out.shaft((BIG * 0.04, BIG * 0.027), STEEL, &drum, turns.of(0));
    // The bar, and the chain round it.
    let bar = turn(sprocket_at + up * DVec3::X * BIG * 0.5 * long);
    out.put(Shape::cuboid(BIG * DVec3::new(long, deep, 0.008)), IRON, Placed::at(bar).turned(up));
    let frame = Placed::at(turn(sprocket_at)).turned(up);
    out.belt(
        &[Pulley::new((0.0, 0.0), BIG * sprocket), Pulley::new((BIG * long, 0.0), BIG * nose)],
        &frame,
        // Out along the top of the bar and back along its foot, as the drum turns.
        (-BIG * r.rolled, -BIG * r.chain),
        BIG * 0.020,
    );
    // The chips the cutters throw out of the kerf, while they are cutting.
    let there = if r.cutting && r.chain > 1.0 { 1.0 } else { 0.0 };
    let chip = Placed::at(turn(sprocket_at + BIG * DVec3::new(0.1, -0.5 * deep, 0.06))).turned(up);
    out.put(Shape::cuboid(BIG * DVec3::new(0.10, 0.015, 0.03)), RUBBER, chip.scaled(DVec3::splat(there).as_vec3()));
}
