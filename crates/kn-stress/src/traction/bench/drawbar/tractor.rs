//! The tractor: a frame on four driven wheels on their tyres, with a row at its drawbar for the loading car's pull.
//!
//! An estimate of VH-04's 120 kW class, none of its figures one maker's: 9 t with its tyres three quarters full of
//! liquid, 40 % of it on the front axle at rest (as makers ballast a four-wheel drive with a smaller front axle), a
//! 2.6 m wheelbase and its drawbar 0.5 m up, the height of the Nebraska tests'. It has no steering: it runs straight.

use kn_couple_traction::GroundTyre;
use kn_math::DVec3;
use kn_physics::{
    BodyId, Drive, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, Pose, RowSide, Settings, World,
};
use kn_tyre::patch::rolling_radius;
use kn_tyre::size::{Designation, Generated};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Pascals};

use crate::traction::crawler::{body, box_inertia};

/// The whole tractor's mass, kg.
pub(super) const MASS: f64 = 9_000.0;
/// The frame's size, m.
const FRAME: DVec3 = DVec3::new(4.0, 1.2, 1.2);
/// The wheelbase and the track, m.
const BASE: f64 = 2.6;
const TRACK: f64 = 1.9;
/// The share of its weight on the front axle at rest.
const FRONT: f64 = 0.4;
/// Its centre's height, m.
const HEIGHT: f64 = 1.0;
/// The drawbar's hitch point: how far behind the rear axle and how high, m.
const DRAWBAR: [f64; 2] = [0.9, 0.5];
/// Its tyres, rear and front, and each wheel's mass with its liquid, kg (C4's tractor's, `plough/tractor.rs`).
const SIZES: [&str; 2] = ["650/65R38 157D", "540/65R28 142D"];
const WHEELS: [(f64, f64); 2] = [(350.0, 600.0), (200.0, 310.0)];
/// Each wheel's drive, N·m s/rad: an engine on its governor through a fixed gear, both axles geared together.
const MOTOR: f64 = 1.0e5;

/// The tractor.
pub(super) struct Tractor {
    pub(super) frame: BodyId,
    /// Rear left, rear right, front left, front right.
    pub(super) tyres: Vec<GroundTyre>,
    /// Their hubs, and the radius each rolls on at rest.
    hubs: Vec<(JointId, f64)>,
    drawbar: ExternalRowId,
}

impl Tractor {
    /// The tractor in a world of its own, its rear axle over the ground's origin `x`, at rest on tyres at `bar`,
    /// facing `+x`. `None` if a part cannot be built.
    pub(super) fn new(x: f64, bar: f64) -> Option<(World, Self)> {
        let mut world = World::new(Settings::default());
        let sizes = [size(SIZES[0])?, size(SIZES[1])?];
        let pressure = Pascals::from_bar(bar);
        let wheels: f64 = WHEELS.iter().map(|(a, b)| 2.0 * (a + b)).sum();
        let front: f64 = 2.0 * (WHEELS[1].0 + WHEELS[1].1);
        let m = MASS - wheels;
        // Moments about the rear axle put the frame's centre where the front axle carries its share.
        let ahead = (FRONT * MASS - front) * BASE / m;
        let pose = Pose::at(DVec3::new(x + ahead, HEIGHT, 0.0));
        let frame = body(&mut world, (m, FRAME), box_inertia(m, FRAME), pose, 1)?;
        let (mut tyres, mut hubs) = (Vec::new(), Vec::new());
        for (n, (k, side)) in (1u32..).zip([(0usize, -1.0), (0, 1.0), (1, -1.0), (1, 1.0)]) {
            let (size, (dry, liquid)) = (sizes.get(k)?, *WHEELS.get(k)?);
            let (r, w) = (size.free.value(), size.width.value());
            let share = if k == 0 { 1.0 - FRONT } else { FRONT };
            let sunk = sinks(size, pressure, 0.5 * share * MASS * kn_terrain_world::GRAVITY);
            let along = if k == 0 { -ahead } else { BASE - ahead };
            let place = DVec3::new(along, r - sunk - HEIGHT, 0.5 * side * TRACK);
            let rolls = rolling_radius(size.free, Meters::new(sunk), size.rim / 2.0, size.construction).value();
            // The dry wheel turns as a hoop at 0.8 of its radius; the liquid lies at the bottom.
            let spin = dry * 0.64 * r * r;
            let at = Pose::at(pose.position + place);
            let dims = (dry + liquid, DVec3::new(2.0 * r, 2.0 * r, w));
            let rim = body(&mut world, dims, [0.5 * spin, 0.5 * spin, spin], at, 1)?;
            let hinge = JointDesc::new(JointKind::Hinge { limits: None }, place, DVec3::ZERO, DVec3::Z);
            let hub = world.add_joint(frame, rim, &hinge).ok()?;
            tyres.push(GroundTyre::new(&mut world, (rim, hub, 100 + n), DVec3::Z, *size, pressure).ok()?);
            hubs.push((hub, rolls));
        }
        let side = RowSide::Body { body: frame, force: -DVec3::X, point: pose.position, moment: DVec3::ZERO };
        let drawbar =
            world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
        Some((world, Self { frame, tyres, hubs, drawbar }))
    }

    /// Holds each wheel to the turn that would carry the tractor at `speed` with nothing behind it, and pulls back on
    /// its drawbar with `pull` newtons, level. False where a part is gone.
    pub(super) fn drive(&self, world: &mut World, speed: f64, pull: f64) -> bool {
        for &(hub, rolls) in &self.hubs {
            let drive = Drive::Torque {
                torque: NewtonMeters::new(-MOTOR * speed / rolls),
                damping: NewtonMeterSecondsPerRadian::new(MOTOR),
            };
            world.set_joint_drive(hub, drive);
        }
        let Some(pose) = world.pose(self.frame) else { return false };
        let ahead = pose.rotation * DVec3::X;
        let back = DVec3::new(self.rear_axle(world) - DRAWBAR[0], DRAWBAR[1], 0.0);
        let point = DVec3::new(back.x, back.y, pose.position.z);
        let level = DVec3::new(-ahead.x, 0.0, -ahead.z).normalize_or(-DVec3::X);
        let side = [RowSide::Body { body: self.frame, force: level, point, moment: DVec3::ZERO }];
        // A rate no tractor backs at: the row gives its whole cap, a set force.
        world.set_external_row_sides(self.drawbar, &side)
            && world.set_external_row(self.drawbar, ExternalKind::Bounded { cap: pull, slope: 0.0, rate: 100.0 })
    }

    /// How fast its rear wheels turn forward, rad/s, the two averaged.
    pub(super) fn turning(&self, world: &World) -> f64 {
        let rate = |t: &GroundTyre| world.velocity(t.tyre().wheel()).map_or(0.0, |(_, w)| -w.z);
        0.5 * self.tyres.iter().take(2).map(rate).sum::<f64>()
    }

    /// Where the rear axle is along `x`, m.
    fn rear_axle(&self, world: &World) -> f64 {
        self.tyres.first().and_then(|t| world.pose(t.tyre().wheel())).map_or(0.0, |p| p.position.x)
    }
}

/// How far a tyre of `size` at `pressure` sinks on its air under `load` N, m.
fn sinks(size: &Generated, pressure: Pascals, load: f64) -> f64 {
    let (mut low, mut high) = (0.0, 0.5 * size.free.value());
    for _ in 0..40 {
        let mid = 0.5 * (low + high);
        if size.spring.force(Meters::new(mid), pressure).value() < load {
            low = mid;
        } else {
            high = mid;
        }
    }
    high
}

/// A tyre's generated size.
fn size(text: &str) -> Option<Generated> {
    Generated::from(&Designation::parse(text)?, None)
}
