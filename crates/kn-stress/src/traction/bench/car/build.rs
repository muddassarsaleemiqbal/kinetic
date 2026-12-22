//! A vehicle built from its design: a body on four sprung corners. Each corner's carrier slides up and down on its
//! spring and damper; a front corner's knuckle turns in it about a kingpin, held to the angle the driver steers by the
//! steering's stiffness; and the wheel turns on its hub.

use kn_couple_traction::{Road, Tyre};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, Drive, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose,
    Settings, Shape, World,
};
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian,
    NewtonSecondsPerMeter, Newtons, NewtonsPerMeter, Pascals,
};

use super::design::Design;
use super::driver::Bicycle;

/// The dampers' share of critical (Gillespie 1992, ch. 5: 0.2–0.4).
const DAMPED: f64 = 0.3;
/// A corner's travel either way from where it stands, m.
const TRAVEL: f64 = 0.12;
/// The air's density at 15 °C and sea level, kg/m³ (ISO 2533).
const AIR: f64 = 1.225;

/// One corner.
pub(super) struct Corner {
    pub tyre: Tyre,
    /// The hub the wheel turns on, the slide its carrier rides and, at the front, the kingpin.
    pub hub: JointId,
    pub slide: JointId,
    pub kingpin: Option<JointId>,
}

/// The vehicle: its corners front left, front right, rear left, rear right.
pub(super) struct Car {
    pub world: World,
    pub body: BodyId,
    pub corners: Vec<Corner>,
    pub design: Design,
    /// Where the whole vehicle's centre is in its body's frame, on its centre line under the body's centre.
    drop: DVec3,
}

struct Place {
    tilt: DQuat,
    speed: f64,
}

impl Place {
    fn pose(&self, local: DVec3) -> Pose {
        Pose { position: self.tilt * local, rotation: self.tilt }
    }
}

fn body(
    w: &mut World,
    (mass, size): (f64, DVec3),
    inertia: [f64; 3],
    pose: Pose,
    motion: [DVec3; 2],
) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props);
    [desc.velocity, desc.angular_velocity] = motion;
    let id = w.add_body(&desc).ok()?;
    w.set_group(id, 1);
    Some(id)
}

/// The road as a slab the body lands on if it rolls over; the tyres stand on the road by their own rows.
/// It ends just short of `edge` along `x`, where there is one, clear of what hangs there.
fn ground(world: &mut World, place: &Place, edge: Option<f64>) -> Option<()> {
    let shape = Shape::cuboid(DVec3::new(4e3, 1.0, 4e3));
    let pose = place.pose(DVec3::new(edge.map_or(0.0, |x| x - 0.1 - 2e3), -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(shape, Material::STEEL, pose)).ok().map(|_| ())
}

/// A cube whose steel would weigh `mass`, its side at least 40 mm.
fn lump(mass: f64) -> DVec3 {
    DVec3::splat(libm::cbrt(mass / 7_850.0).max(0.04))
}

impl Car {
    /// `design` standing at the origin on a road rising toward `+x` at `slope` radians, heading up it at `speed`, its
    /// tyres at their free radius on the road, which ends at `edge` where that is given. `None` if it cannot be built.
    pub fn new(design: Design, (slope, edge): (f64, Option<f64>), speed: f64) -> Option<Self> {
        let d = design;
        let mut world = World::new(Settings::default());
        let place = Place { tilt: DQuat::from_rotation_z(slope), speed };
        let [front, rear] = d.tyres;
        let size = |name| Generated::from(&Designation::parse(name)?, None);
        let sizes = [size(front)?, size(rear)?];
        let unsprung = 4.0 * d.corner.iter().sum::<f64>();
        let sprung = d.mass - unsprung;
        // The whole vehicle's centre where the design has it: the corners sit at their hubs, their two axles as far
        // ahead as behind, and the body makes up the rest.
        let hubs = 0.5 * (sizes[0].free.value() + sizes[1].free.value());
        let height = (d.mass * d.height - unsprung * hubs) / sprung;
        let forward = (d.front - 0.5) * d.wheelbase * d.mass / sprung;
        let [l, h, w] = d.size;
        let inertia = [h * h + w * w, l * l + w * w, l * l + h * h].map(|s| sprung * s / 12.0);
        let ahead = place.tilt * DVec3::X * speed;
        let centre = DVec3::new(forward, height, 0.0);
        ground(&mut world, &place, edge)?;
        let chassis =
            body(&mut world, (sprung, DVec3::new(l, h, w)), inertia, place.pose(centre), [ahead, DVec3::ZERO])?;
        let mut corners = Vec::new();
        for (axle, side) in [(0, -1.0), (0, 1.0), (1, -1.0), (1, 1.0)] {
            let size = sizes.get(axle)?;
            corners.push(corner(&mut world, (chassis, centre), (&d, size), (axle == 0, side), &place)?);
        }
        let drop = DVec3::new((d.front - 0.5) * d.wheelbase - forward, d.height - height, 0.0);
        Some(Self { world, body: chassis, corners, design, drop })
    }

    /// The angle Ackermann's linkage turns the front wheel on `side` to, the left (−1) or the right (1), at `steer`.
    fn linkage(&self, steer: f64, side: f64) -> f64 {
        let (l, half) = (self.design.wheelbase, 0.5 * self.design.track);
        // Left wheels stand at −z, and a left turn's centre lies that way.
        if steer.abs() < 1e-9 { 0.0 } else { libm::atan(l / (l / libm::tan(steer) + side * half)) }
    }

    /// What the front wheels put on the steering held at `steer`, N·m to the left at their kingpins, and its stiffness
    /// there, N·m/rad: how far they stand off where it holds them.
    pub fn felt(&self, steer: f64) -> (f64, f64) {
        let [stiffness, _] = self.design.steering;
        self.corners.iter().zip([-1.0, 1.0]).fold((0.0, 0.0), |(moment, stiff), (c, side)| {
            match c.kingpin.and_then(|pin| self.world.joint_motion(pin)) {
                Some(JointMotion::Turning { angle, .. }) => {
                    (moment + stiffness * (angle.value() - self.linkage(steer, side)), stiff + stiffness)
                }
                _ => (moment, stiff),
            }
        })
    }

    /// Holds the front wheels at `steer` radians to the left, the inner one more, as Ackermann's linkage does, against
    /// the steering's stiffness.
    pub fn steer(&mut self, steer: f64) {
        let [stiffness, _] = self.design.steering;
        for (c, side) in self.corners.iter().zip([-1.0, 1.0]) {
            let Some(pin) = c.kingpin else { continue };
            let angle = self.linkage(steer, side);
            let torque = NewtonMeters::new(stiffness * angle);
            let drive = Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(0.0) };
            self.world.set_joint_drive(pin, drive);
        }
    }

    /// The driven axles turned with `torque` between them, N·m, each wheel with half its axle's: open differentials.
    pub fn drive(&mut self, torque: f64) {
        for (pair, share) in self.corners.chunks(2).zip(self.design.driven) {
            for c in pair.iter().filter(|_| share > 0.0) {
                // Rolling ahead turns a wheel back about its own `z`.
                let torque = NewtonMeters::new(-0.5 * share * torque);
                let drive = Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(0.0) };
                self.world.set_joint_drive(c.hub, drive);
            }
        }
    }

    /// Still air's drag on the body, `½ ρ C_d A v²` against its way, through its middle.
    fn drag(&mut self) {
        let (Some((v, _)), Some(pose)) = (self.world.velocity(self.body), self.world.pose(self.body)) else { return };
        let force = v * (-0.5 * AIR * self.design.drag * v.length());
        self.world.apply_force(self.body, force, pose.position);
    }

    /// One step on the road each wheel stands on. False where a row could not be set.
    pub fn step<R: Road>(&mut self, road: impl Fn(&Tyre) -> R) -> bool {
        self.bars();
        self.drag();
        let mut fine = true;
        for c in &mut self.corners {
            let under = road(&c.tyre);
            fine &= c.tyre.prepare(&mut self.world, &under);
        }
        self.world.step();
        for c in &mut self.corners {
            c.tyre.finish(&self.world);
        }
        fine
    }

    /// Each axle's anti-roll bar: a couple on its two slides against the difference of their travels.
    fn bars(&mut self) {
        let track = self.design.track;
        for (pair, bar) in self.corners.chunks(2).zip(self.design.bars) {
            let [left, right] = pair else { continue };
            let travel = |c: &Corner| match self.world.joint_motion(c.slide) {
                Some(JointMotion::Sliding { travel, .. }) => travel.value(),
                _ => 0.0,
            };
            // A roll of `φ` parts the slides by `φ t`, and the bar's couple `K φ` is a force `K φ / t` at each.
            let force = bar * (travel(left) - travel(right)) / (track * track);
            for (joint, force) in [(left.slide, -force), (right.slide, force)] {
                let drive = Drive::Force { force: Newtons::new(force), damping: NewtonSecondsPerMeter::new(0.0) };
                self.world.set_joint_drive(joint, drive);
            }
        }
    }

    /// It as its driver has learnt it: each axle's tyres at the load they stand under.
    pub fn learnt(&self) -> Bicycle {
        let d = &self.design;
        let stiff = |n: usize, share: f64| {
            self.corners.get(n).map_or(0.0, |c| {
                let size = c.tyre.size();
                let load = Newtons::new(0.5 * share * d.mass * 9.806_65);
                2.0 * size.load.cornering_stiffness(load, Pascals::new(size.placard.value())).value()
            })
        };
        Bicycle {
            mass: d.mass,
            // About a uniform body of its wheelbase's length between its axles (Gillespie 1992: `m a b`).
            yaw: d.mass * d.front * (1.0 - d.front) * d.wheelbase * d.wheelbase,
            arms: [(1.0 - d.front) * d.wheelbase, d.front * d.wheelbase],
            stiff: [stiff(0, d.front), stiff(2, 1.0 - d.front)],
        }
    }

    /// Its pose, the whole vehicle's centre as the position.
    pub fn pose(&self) -> Pose {
        self.world
            .pose(self.body)
            .map_or(Pose::IDENTITY, |p| Pose { position: p.position + p.rotation * self.drop, ..p })
    }

    /// Its centre's velocity and its spin.
    pub fn motion(&self) -> [DVec3; 2] {
        let (v, w) = self.world.velocity(self.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let arm = self.world.pose(self.body).map_or(DVec3::ZERO, |p| p.rotation * self.drop);
        [v + w.cross(arm), w]
    }

    /// The rim speed of corner `n`'s wheel at its loaded rolling radius, m/s.
    pub fn rim(&self, n: usize) -> f64 {
        let Some(c) = self.corners.get(n) else { return 0.0 };
        let spin = match self.world.joint_motion(c.hub) {
            Some(JointMotion::Turning { rate, .. }) => -rate.value(),
            _ => 0.0,
        };
        let [down, _] = c.tyre.deflection();
        // A tyre rolls at about its free radius less a third of its deflection (Clark 1981; Pacejka 2012, §1.2.1).
        spin * (c.tyre.size().free.value() - down.value() / 3.0)
    }
}

/// One corner under the body, whose centre is `centre` from the vehicle's middle on the road.
fn corner(
    world: &mut World,
    (chassis, centre): (BodyId, DVec3),
    (d, size): (&Design, &Generated),
    (front, side): (bool, f64),
    place: &Place,
) -> Option<Corner> {
    let (share, x) = if front { (d.front, 0.5) } else { (1.0 - d.front, -0.5) };
    let r0 = size.free.value();
    let hub = DVec3::new(x * d.wheelbase, r0, side * 0.5 * d.track);
    let ahead = place.tilt * DVec3::X * place.speed;
    let (on, omega) = (0.5 * d.mass * share, core::f64::consts::TAU * d.ride);
    let k = on * omega * omega;
    let [knuckle, wheel] = d.corner;
    let still = |m: f64| [m * 0.01; 3];
    let weight = if front { 0.5 * knuckle } else { knuckle };
    let carrier = body(world, (weight, lump(weight)), still(weight), place.pose(hub), [ahead, DVec3::ZERO])?;
    // The spring carries its share of the weight where the vehicle stands: free, it is that much longer.
    let sag = 9.806_65 * (on - knuckle - wheel) / k;
    let slide = JointKind::Slider { limits: Some([Meters::new(sag - TRAVEL), Meters::new(sag + TRAVEL)]) };
    let spring = Compliance {
        linear_stiffness: NewtonsPerMeter::new(k),
        linear_damping: NewtonSecondsPerMeter::new(2.0 * DAMPED * libm::sqrt(k * on)),
        ..Compliance::default()
    };
    let joint = JointDesc::new(slide, hub - centre - DVec3::Y * sag, DVec3::ZERO, DVec3::Y).with_compliance(spring);
    let slide = world.add_joint(chassis, carrier, &joint).ok()?;
    let hinge = |axis| JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, axis);
    let (kingpin, holder) = if front {
        let [stiffness, trail] = d.steering;
        let held = body(world, (weight, lump(weight)), still(weight), place.pose(hub), [ahead, DVec3::ZERO])?;
        // Damped at three tenths of critical for the wheel, the tyre and the steering it turns with.
        let turned = wheel * r0 * r0 / 2.0 + weight * 0.02;
        let steering = Compliance {
            angular_stiffness: NewtonMetersPerRadian::new(stiffness),
            angular_damping: NewtonMeterSecondsPerRadian::new(2.0 * DAMPED * libm::sqrt(stiffness * turned)),
            ..Compliance::default()
        };
        let ahead_of = DVec3::X * trail;
        let mut pin = hinge(DVec3::Y).with_compliance(steering);
        (pin.anchor_parent, pin.anchor_child) = (ahead_of, ahead_of);
        (Some(world.add_joint(carrier, held, &pin).ok()?), held)
    } else {
        (None, carrier)
    };
    let (rim, wide) = (0.5 * r0, size.width.value());
    let turn = [wheel * r0 * r0 / 2.0, wheel * r0 * r0 / 2.0, wheel * r0 * r0 * 0.8];
    let rolling = [ahead, place.tilt * DVec3::Z * (-place.speed / r0)];
    let shape = DVec3::new(2.0 * rim, 2.0 * rim, wide);
    let turning = body(world, (wheel, shape), turn, place.pose(hub), rolling)?;
    let hub = world.add_joint(holder, turning, &hinge(DVec3::Z)).ok()?;
    let tyre = Tyre::new(world, (turning, hub), DVec3::Z, *size, size.placard).ok()?;
    Some(Corner { tyre, hub, slide, kingpin })
}
