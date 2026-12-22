//! Laying a link chain round its running gear: its bodies, its pins, its idler and the rows it will meet them through.

use core::f64::consts::PI;

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalKind, JointDesc, JointError, JointKind, MassProperties, Material, Pose,
    RowSide, Shape, World,
};
use kn_track::running::link_pins;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, Radians};

use super::gear::{Chain, Mount, Roller};
use super::{Bush, Grounded, LinkTrack, Rail, Riding, Seat, Wheel};

/// A row that holds nothing.
const IDLE_HOLD: ExternalKind = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };

/// Each link's heading in the track's plane between its `pins`, and how far it turns there from the link before: counted
/// on from that link's, not from the level again half-way round, since a pin reads how far its links are turned on each
/// other from their turns' difference.
fn turns(pins: &[[f64; 2]]) -> Vec<(f64, f64)> {
    let mut heading = 0.0;
    let ends = pins.iter().zip(pins.iter().cycle().skip(1));
    ends.map(|(a, b)| {
        let (x, y) = (b[0] - a[0], b[1] - a[1]);
        let (sin, cos) = (libm::sin(heading), libm::cos(heading));
        let on = libm::atan2(y * cos - x * sin, x * cos + y * sin);
        heading += on;
        (heading, on)
    })
    .collect()
}

/// The chain's speed round its loop at the sprocket's turn over the frame, clockwise: the way it drives forward.
fn running(world: &World, mount: &Mount, axes: DQuat, chain: &Chain) -> f64 {
    let turn = |b| world.velocity(b).map_or(DVec3::ZERO, |(_, w)| w);
    let aside = world.pose(mount.frame).map_or(DVec3::ZERO, |p| p.rotation * axes * DVec3::Z);
    (turn(mount.frame) - turn(mount.sprocket)).dot(aside) * chain.sprocket.round() * chain.link.pitch / (2.0 * PI)
}

/// The most a link folds in on the next, rad: past what any sprocket asks of it.
const WRAP: f64 = 1.5;

/// The track's axes in the frame's own frame: forward, up and to the side, `x × y`.
pub(super) fn axes(mount: &Mount) -> Option<DQuat> {
    let x = mount.heading.try_normalize()?;
    let y = (mount.up - x * x.dot(mount.up)).try_normalize()?;
    Some(DQuat::from_mat3(&DMat3::from_cols(x, y, x.cross(y))))
}

/// A body of `mass` with `inertia`, `size` across, at `pose`, moving with the frame, in the frame's collision group.
fn part(
    world: &mut World,
    (mass, inertia, size): (f64, [f64; 3], DVec3),
    pose: Pose,
    (velocity, angular_velocity): (DVec3, DVec3),
    group: u32,
) -> Result<BodyId, JointError> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let desc =
        BodyDesc { velocity, angular_velocity, ..BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props) };
    let id = world.add_body(&desc).map_err(|_| JointError::NoSuchBody)?;
    world.set_group(id, group);
    Ok(id)
}

impl LinkTrack {
    /// `chain` laid round its running gear on `mount`, still on the frame, its parts in collision group `group` (they
    /// meet each other through their rows, not their shapes), numbered `id` in the terrain's commits.
    ///
    /// # Errors
    ///
    /// The world's refusal of a body, a joint or a row, and [`JointError::BadExternalRow`] for running gear the chain
    /// cannot be laid round ([`kn_track::running::link_pins`]), or only bent back further than its shoes let it
    /// ([`super::Link::back`]).
    pub fn new(world: &mut World, mount: Mount, chain: &Chain, (group, id): (u32, u32)) -> Result<Self, JointError> {
        let bad = JointError::BadExternalRow;
        let frame = world.pose(mount.frame).ok_or(JointError::NoSuchBody)?;
        let (v, w) = world.velocity(mount.frame).ok_or(JointError::NoSuchBody)?;
        let axes = axes(&mount).ok_or(bad)?;
        let plane = Pose { position: frame.transform_point(mount.origin), rotation: frame.rotation * axes };
        let going = |at: DVec3| (v + w.cross(at - frame.position), w);
        let (pins, hub) = Self::laid(world, &mount, chain, plane).ok_or(bad)?;
        let link = chain.link;
        let width = chain.plate.width.value();
        let size = DVec3::new(link.pitch, link.sole + link.rail, width);
        let mut links = Vec::with_capacity(pins.len());
        let speed = running(world, &mount, axes, chain);
        // Shoes that meet before the chain is round cannot be laid: their pins would throw it apart.
        let turns = turns(&pins);
        if turns.iter().skip(1).any(|(_, on)| *on > link.back) {
            return Err(bad);
        }
        for ((a, b), (heading, on)) in pins.iter().zip(pins.iter().cycle().skip(1)).zip(turns) {
            let turn = DQuat::from_rotation_z(heading);
            let middle = DVec3::new(0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.0);
            let local = Pose { position: middle + turn * (DVec3::Y * link.centre), rotation: turn };
            let pose =
                Pose { position: plane.transform_point(local.position), rotation: plane.rotation * local.rotation };
            // It runs at the sprocket's speed, turning as the path does.
            let (v, w) = going(pose.position);
            let going =
                (v + pose.rotation * DVec3::X * speed, w + pose.rotation * DVec3::Z * (speed * on / link.pitch));
            links.push(part(world, (link.mass, link.inertia, size), pose, going, group)?);
        }
        let (front, rear) =
            (DVec3::new(0.5 * link.pitch, -link.centre, 0.0), DVec3::new(-0.5 * link.pitch, -link.centre, 0.0));
        let pins = Compliance { angular_damping: NewtonMeterSecondsPerRadian::new(link.pin), ..Compliance::default() };
        let hinge = JointDesc::new(
            JointKind::Hinge { limits: Some([Radians::new(-WRAP), Radians::new(link.back)]) },
            front,
            rear,
            DVec3::Z,
        )
        .with_compliance(pins);
        let mut joints = Vec::with_capacity(links.len());
        for (a, b) in links.iter().zip(links.iter().skip(1)) {
            joints.push(world.add_joint(*a, *b, &hinge)?);
        }
        let idler = Self::sprung(world, (&mount, axes), chain, (plane, going(plane.position), group))?;
        let on = |r: &Roller, body: BodyId, at: DVec3| Wheel { body, at, tread: r.tread, drag: r.drag };
        let wrap = |radius: f64| slots(0.6 * 2.0 * PI * radius / link.pitch);
        let mut wheels = vec![Riding::new(on(&chain.idler, idler.0, DVec3::ZERO), wrap(chain.idler.tread.radius))];
        for r in chain.carriers.iter().chain(&chain.rollers) {
            let at = mount.origin + axes * DVec3::new(r.at[0], r.at[1], 0.0);
            wheels.push(Riding::new(on(r, mount.frame, at), 3));
        }
        let bushes = vec![Bush::default(); slots(0.75 * chain.sprocket.round())];
        let run = (chain.idler.at[0] - hub[0]).abs() / link.pitch;
        let ground = vec![Grounded::default(); slots(run)];
        let hub = world.add_external_row(&[RowSide::Joint { joint: mount.hub, j: DVec3::X }], IDLE_HOLD)?;
        Ok(Self {
            mount: Mount { heading: axes * DVec3::X, up: axes * DVec3::Y, ..mount },
            link,
            plate: chain.plate,
            sprocket: Seat { teeth: chain.sprocket, bushes },
            links,
            joints,
            closing: [None; 2],
            wheels,
            idler,
            ground,
            prints: Vec::new(),
            hub,
            brake: 0.0,
            id,
            sub: 0,
        })
    }

    /// The pins in the track's plane, a pin in every gullet the chain wraps, and the sprocket's centre there.
    fn laid(world: &World, mount: &Mount, chain: &Chain, plane: Pose) -> Option<(Vec<[f64; 2]>, [f64; 2])> {
        let sprocket = world.pose(mount.sprocket)?;
        let out = plane.rotation.conjugate() * (sprocket.rotation * mount.gullet);
        let seat = [libm::atan2(out.y, out.x), 2.0 * PI / f64::from(chain.sprocket.teeth)];
        let top = chain.carriers.len() + 1;
        let centre = plane.rotation.conjugate() * (sprocket.position - plane.position);
        let hub = [centre.x, centre.y];
        Some((link_pins(&chain.circles(hub), top, (chain.link.pitch, chain.count), seat)?, hub))
    }

    /// The idler on its slider along the frame, its recoil spring pushing it forward against its stop.
    fn sprung(
        world: &mut World,
        (mount, axes): (&Mount, DQuat),
        chain: &Chain,
        (plane, going, group): (Pose, (DVec3, DVec3), u32),
    ) -> Result<(BodyId, kn_physics::JointId), JointError> {
        let at = DVec3::new(chain.idler.at[0], chain.idler.at[1], 0.0);
        let (m, r) = (chain.idler_mass, chain.idler.tread.radius);
        let pose = Pose { position: plane.transform_point(at), rotation: plane.rotation };
        let across = 0.25 * m * r * r;
        let size = DVec3::new(2.0 * r, 2.0 * r, 2.0 * chain.link.rails[0]);
        let body = part(world, (m, [across, across, 2.0 * across], size), pose, going, group)?;
        // The spring's rest lies its preload's travel ahead of the stop, so at the stop it pushes with its preload.
        let (k, preload) = (chain.recoil.stiffness, chain.recoil.preload);
        let ahead = if k.value() > 0.0 { preload.value() / k.value() } else { 0.0 };
        let limits = Some([Meters::new(-ahead - chain.recoil.stroke.value()), Meters::new(-ahead)]);
        let rest = mount.origin + axes * (at + DVec3::X * ahead);
        let stop = JointDesc {
            frame_parent: axes,
            frame_child: DQuat::IDENTITY,
            compliance: Compliance { linear_stiffness: k, ..Compliance::default() },
            ..JointDesc::new(JointKind::Slider { limits }, rest, DVec3::ZERO, DVec3::X)
        };
        let slider = world.add_joint(mount.frame, body, &stop)?;
        Ok((body, slider))
    }
}

/// `n` places and two to spare, whole.
fn slots(n: f64) -> usize {
    (0..1_000).find(|&k| f64::from(k) >= n).map_or(1_000, |k: u32| usize::try_from(k).unwrap_or(1_000)) + 2
}

impl Riding {
    fn new(wheel: Wheel, slots: usize) -> Self {
        Self { wheel, slots: vec![Rail::default(); slots] }
    }
}
