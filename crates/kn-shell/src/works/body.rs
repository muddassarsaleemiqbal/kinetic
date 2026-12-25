//! What stands on a machine's bodies: blocks and rods fixed to one, and the wheels, the fan and the steering wheel by which its turning shows.

use kn_body::Pose;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::{Crank, IRON, RUBBER, STEEL, Spin, Throw, VEIL, Works};
use crate::{Paint, Placed};

/// A lugged tyre's lugs: how many, and how tall, m.
const LUGS: u32 = 22;
const TALL: f64 = 0.035;

/// Where a body is and how it turns, for what is fixed to it.
#[derive(Clone, Copy, Debug)]
pub struct Held {
    /// Where it is.
    pub pose: Pose,
    /// Its spin, rad/s.
    pub whirl: DVec3,
}

impl Held {
    /// A place in it, turned by `turn` there.
    #[must_use]
    pub fn at(&self, p: DVec3, turn: DQuat) -> Placed {
        let there = self.pose.compose(&Pose::new(p, turn));
        Placed::of(&there).whirling_about(self.whirl, self.pose.position)
    }

    /// A place in it, along it.
    #[must_use]
    pub fn along(&self, x: f64, y: f64, z: f64) -> Placed {
        self.at(DVec3::new(x, y, z), DQuat::IDENTITY)
    }
}

/// A rod `long` along `x`.
#[must_use]
pub const fn rod(long: f64, radius: f64) -> Shape {
    Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(radius) }
}

/// From along `x` to along `z`.
#[must_use]
pub fn across() -> DQuat {
    DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2)
}

/// A six in line that fires 1-5-3-6-2-4, of `bore`, `stroke`, a `rod` and cylinders `pitch` apart, m.
#[must_use]
pub fn six([bore, stroke, rod, pitch]: [f64; 4]) -> Crank {
    let third = core::f64::consts::TAU / 3.0;
    let throws = [0.0, 2.0, 1.0, 1.0, 2.0, 0.0].into_iter().zip([0.0, 4.0, 2.0, 5.0, 1.0, 3.0]).enumerate();
    let throws = throws.map(|(k, (turn, fires))| Throw {
        along: pitch * (f64::from(u32::try_from(k).unwrap_or(0)) - 2.5),
        bank: 0.0,
        turn: third * turn,
        fires: third * fires,
    });
    Crank { bore, stroke, rod, throws: throws.collect() }
}

impl Works {
    /// A block `size` with its middle at `p` on `on`.
    pub fn block(&mut self, on: &Held, size: [f64; 3], p: [f64; 3], paint: Paint) {
        self.put(Shape::cuboid(DVec3::from_array(size)), paint, on.at(DVec3::from_array(p), DQuat::IDENTITY));
    }

    /// A cooling fan of six blades about its place's `x`.
    pub fn fan(&mut self, at: &Placed, spin: Spin) {
        self.shaft((0.08, 0.09), IRON, at, spin);
        let turned = at.rotation * DQuat::from_rotation_x(spin.angle);
        let whirl = at.rotation * DVec3::X * spin.rate;
        for k in 0..6u32 {
            let way = turned * DQuat::from_rotation_x(core::f64::consts::FRAC_PI_3 * f64::from(k));
            let p = at.position + way * (DVec3::Y * 0.21);
            let blade = way * DQuat::from_rotation_y(0.6);
            self.put(
                Shape::cuboid(DVec3::new(0.012, 0.26, 0.11)),
                STEEL,
                Placed::at(p).turned(blade).whirling_about(whirl, at.position),
            );
        }
    }

    /// A wheel `on` its body, about its `z`: its lugged tyre of `radius` and `wide`, m, its rim in `paint` and the nuts on it.
    pub fn lugged(&mut self, on: &Held, [radius, wide]: [f64; 2], paint: Paint) {
        self.put(rod(wide, radius - TALL), RUBBER, on.at(DVec3::ZERO, across()));
        self.put(rod(1.02 * wide, 0.42 * radius), paint, on.at(DVec3::ZERO, across()));
        let step = core::f64::consts::TAU / f64::from(LUGS);
        for k in 0..LUGS {
            let turn = DQuat::from_rotation_z(step * f64::from(k));
            // Slanted, one from either side.
            let side = if k % 2 == 0 { 1.0 } else { -1.0 };
            // A little past the tyre's radius, so that a foot of it stands in the ground: short of it, a tyre that gives by as much would
            // lay it in one plane with the ground.
            let p = turn * DVec3::new(0.0, radius - 0.5 * TALL + 0.006, side * 0.24 * wide);
            let slant = turn * DQuat::from_rotation_y(side * 0.5);
            self.put(Shape::cuboid(DVec3::new(0.09, TALL, 0.52 * wide)), RUBBER, on.at(p, slant));
            if k % 3 == 0 {
                let p = turn * (DVec3::Y * (0.24 * radius));
                self.put(rod(1.08 * wide, 0.025), STEEL, on.at(p, across()));
            }
        }
    }

    /// A steering wheel `on` its body, about its `y`: a rim of eight pieces with one in `paint`, its spokes and its column.
    pub fn helm(&mut self, on: &Held, paint: Paint) {
        for k in 0..8u32 {
            let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_4 * f64::from(k));
            let paint = if k == 0 { paint } else { VEIL };
            // Neighbours run one through the other: every second one is flatter.
            let flat = if k % 2 == 0 { 0.035 } else { 0.03 };
            self.put(Shape::cuboid(DVec3::new(0.035, flat, 0.17)), paint, on.at(turn * (DVec3::X * 0.19), turn));
        }
        self.block(on, [0.38, 0.02, 0.04], [0.0, 0.0, 0.0], IRON);
        let down = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        self.put(rod(0.5, 0.03), IRON, on.at(DVec3::Y * -0.26, down));
    }
}
