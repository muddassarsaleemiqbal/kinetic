//! A boom loaded until its root yields and breaks (plan 1.25, the owner's check): a 3 m steel cantilever, 80 mm deep
//! and 50 mm wide, its root welded to a post and held as a member, with a hopper welded to its tip into which a 0.15 m
//! steel block (26.5 kg) is set down every 1.2 s. Each block adds about 0.78 kN m at the root (σ = M c / I, `I = b h³/12`):
//! the empty boom and hopper stand at about 194 MPa (41 % of ultimate), the root yields at 355 MPa after about eleven
//! blocks and breaks at its ultimate, 470 MPa, after about nineteen. Stepped headless on the world it read 41 % empty,
//! yielded with the twelfth block and broke with the nineteenth, at 22.8 s. The feeder stops once it breaks.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Shape};

use super::structures::Cantilever;
use crate::look::Look;
use crate::sim::Lab;

/// The block's side, m.
const BLOCK: f64 = 0.15;
/// World steps between blocks: 1.2 s at the core's 240 Hz.
const EVERY: u32 = 288;
/// The hopper's floor, square, m, and its walls' height and thickness.
const FLOOR: f64 = 0.8;
const WALL: [f64; 2] = [0.3, 0.02];
/// The floor plate's thickness, m.
const PLATE: f64 = 0.03;

/// A boom being loaded: its root, where blocks drop, and how many have.
pub(crate) struct Feeder {
    /// The boom's root joint.
    pub(crate) root: JointId,
    /// The hopper's floor, woken with each block so the boom feels it at once.
    floor: BodyId,
    /// Where a block of the first layer rests on the hopper's floor.
    over: DVec3,
    /// Steps until the next block.
    countdown: u32,
    /// Blocks dropped so far.
    pub(crate) dropped: u32,
}

impl Feeder {
    /// The mass of one block, kg.
    pub(crate) fn block_kg() -> f64 {
        BLOCK * BLOCK * BLOCK * Material::STEEL.density.value()
    }
}

/// Builds the boom, its hopper and its feeder at `at`.
pub(super) fn boom_to_failure(lab: &mut Lab, at: DVec3) {
    let beam = Cantilever { length: 3.0, section: [0.05, 0.08], material: Material::STEEL, tip: 0.1 };
    let Some((root, boom, tip)) = beam.build(lab, at) else { return };
    let Some(floor) = hopper(lab, boom, tip, beam.section[1]) else { return };
    // A block's centre resting on the floor's top face.
    let over = lab.world.pose(floor).map_or(tip, |p| p.position) + DVec3::new(0.0, PLATE / 2.0 + BLOCK / 2.0, 0.0);
    lab.readouts.feeders.push(Feeder { root, floor, over, countdown: EVERY, dropped: 0 });
}

/// The hopper: a floor plate sitting on the boom's end, welded to it, and four walls welded to the floor. Returns the
/// floor.
fn hopper(lab: &mut Lab, boom: BodyId, tip: DVec3, depth: f64) -> Option<BodyId> {
    let steel = |size: DVec3, at: DVec3| BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at));
    let centre = tip + DVec3::new(0.0, depth / 2.0 + PLATE / 2.0, 0.0);
    let floor = lab.add(steel(DVec3::new(FLOOR, PLATE, FLOOR), centre), Look::Plain)?;
    let weld = |on_parent: DVec3, on_child: DVec3| JointDesc::new(JointKind::Fixed, on_parent, on_child, DVec3::X);
    // On the boom: its end's top face; on the floor: its underside.
    let length = tip.x - lab.world.pose(boom).map_or(tip.x, |p| p.position.x);
    lab.world
        .add_joint(boom, floor, &weld(DVec3::new(length, depth / 2.0, 0.0), DVec3::new(0.0, -PLATE / 2.0, 0.0)))
        .ok()?;
    let [h, t] = WALL;
    let edge = FLOOR / 2.0 - t / 2.0;
    // The long walls run the floor's whole length; the short ones fit between them, so no two walls touch.
    let walls = [
        (DVec3::new(FLOOR, h, t), DVec3::new(0.0, 0.0, edge)),
        (DVec3::new(FLOOR, h, t), DVec3::new(0.0, 0.0, -edge)),
        (DVec3::new(t, h, FLOOR - 3.0 * t), DVec3::new(edge, 0.0, 0.0)),
        (DVec3::new(t, h, FLOOR - 3.0 * t), DVec3::new(-edge, 0.0, 0.0)),
    ];
    for (size, offset) in walls {
        let rise = DVec3::new(0.0, PLATE / 2.0 + h / 2.0, 0.0);
        let wall = lab.add(steel(size, centre + offset + rise), Look::Plain)?;
        lab.world.add_joint(floor, wall, &weld(offset + rise, DVec3::ZERO)).ok()?;
    }
    Some(floor)
}

/// Sets the next block down in each hopper whose boom still stands, once its countdown runs out: called after each
/// world step. Blocks are set down at rest on a 4 × 4 grid over the floor, a layer at a time, so the load builds
/// evenly; a block dropped even 0.45 m broke the boom at once (a rigid contact stops it within one step).
pub(crate) fn feed(lab: &mut Lab) {
    let mut drops = Vec::new();
    for f in &mut lab.readouts.feeders {
        if lab.world.is_broken(f.root) {
            continue;
        }
        f.countdown = f.countdown.saturating_sub(1);
        if f.countdown > 0 {
            continue;
        }
        f.countdown = EVERY;
        let cell = |k: u32| (f64::from(k % 4) - 1.5) * 0.18;
        let layer = f64::from(f.dropped / 16) * BLOCK;
        drops.push((f.floor, f.over + DVec3::new(cell(f.dropped), layer, cell(f.dropped / 4 % 4))));
        f.dropped += 1;
    }
    for (floor, at) in drops {
        let block = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(BLOCK)), Material::STEEL, Pose::at(at));
        if let Some(block) = lab.add(block, Look::Plain) {
            lab.world.wake(block);
        }
        lab.world.wake(floor);
    }
}
