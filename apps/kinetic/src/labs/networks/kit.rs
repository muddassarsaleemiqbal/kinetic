//! What a bench is built from: the multibody world's bodies and joints, the props drawn around them, the
//! conductors the flow view draws, and the gauges. A bench describes them once; drawing them is `look`'s work.

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Shape, World};
use kn_units::Meters;

/// How a prop is painted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Paint {
    /// A fixed colour, matt or metallic.
    Rgb([u8; 3], bool),
    /// A lamp or flame: lit as brightly as the bench's glow `n` says (0 to 1), in this colour.
    Glow(u16, [u8; 3]),
    /// A fuse blade of this colour, its window darkened when the bench's fuse `n` has blown.
    Fuse(u16, [u8; 3]),
    /// A body whose temperature is the bench's heat `n`: tinted by it in the flow view.
    Heat(u16, [u8; 3]),
}

/// How a prop moves, beyond riding its body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Motion {
    /// It does not.
    Still,
    /// A lever turning about its local x axis by the bench's lever angle `n` (radians).
    Lever(u16),
}

/// Something drawn: a shape at a pose, riding a body if it has one.
#[derive(Clone, Copy, Debug)]
pub(super) struct Prop {
    /// Its shape.
    pub(super) shape: Shape,
    /// Its pose: in the world, or in its body's frame when it rides one.
    pub(super) pose: Pose,
    /// The body it rides.
    pub(super) body: Option<BodyId>,
    /// Its paint.
    pub(super) paint: Paint,
    /// How it moves.
    pub(super) motion: Motion,
    /// What hovering over it reads, if anything.
    pub(super) probe: Option<u16>,
}

/// What a conductor carries, which sets its colours.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Carrier {
    /// Extra-low-voltage DC (12 and 48 V).
    DcLow,
    /// A high-voltage DC bank (480 V).
    DcHigh,
    /// One conductor of a three-phase system: 0, 1 and 2 are L1, L2 and L3; 3 is the neutral (IEC 60445).
    Ac(u8),
    /// Mineral hydraulic oil.
    Oil,
    /// Diesel fuel.
    Diesel,
    /// Glycol coolant.
    Coolant,
}

impl Carrier {
    /// Whether it carries a liquid (its particles move at the liquid's own speed).
    pub(super) fn liquid(self) -> bool {
        matches!(self, Self::Oil | Self::Diesel | Self::Coolant)
    }
}

/// A conductor: a cable or hose drawn along a path, its points in the world.
#[derive(Clone, Debug)]
pub(super) struct Wire {
    /// The path's points.
    pub(super) path: Vec<DVec3>,
    /// The points that ride a body: (point index, body, the point in the body's frame).
    pub(super) riders: Vec<(usize, BodyId, DVec3)>,
    /// Its drawn radius, in metres (the true outer radius).
    pub(super) radius: f64,
    /// What it carries.
    pub(super) carrier: Carrier,
    /// Its phase offset in the pattern (0 to 1), so a three-phase set's bands are staggered.
    pub(super) phase: f32,
    /// What hovering over it reads.
    pub(super) probe: u16,
}

/// A dial gauge: its needle at the bench's gauge value `index` (0 to 1 of full scale).
#[derive(Clone, Copy, Debug)]
pub(super) struct Gauge {
    /// The dial's centre.
    pub(super) at: DVec3,
    /// The way its face looks.
    pub(super) facing: DVec3,
    /// The dial's radius.
    pub(super) radius: f64,
    /// Its legend: the quantity and full scale, as printed on its face.
    pub(super) legend: &'static str,
    /// Which of the bench's gauge values it shows.
    pub(super) index: u16,
    /// What hovering over it reads.
    pub(super) probe: u16,
}

/// The values a bench's props and gauges show, read from its networks each frame.
#[derive(Clone, Debug, Default)]
pub(super) struct Cues {
    /// Each gauge's needle, 0 to 1 of full scale.
    pub(super) gauges: Vec<f64>,
    /// Each lamp's or flame's brightness, 0 to 1.
    pub(super) glows: Vec<f64>,
    /// Each fuse: blown or not.
    pub(super) fuses: Vec<bool>,
    /// Each lever's angle, in radians.
    pub(super) levers: Vec<f64>,
    /// Each heat-tinted body's temperature, in kelvin.
    pub(super) heats: Vec<f64>,
}

/// What a conductor shows in the flow view, read from the solver each step.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Flow {
    /// The pattern's speed along the path, m/s (negative: against it). A liquid's own mean velocity; for a
    /// cable, its current on the legend's scale.
    pub(super) speed: f64,
    /// Brightness, 0 to 1: a cable's voltage against its class, a hose's pressure against its scale.
    pub(super) bright: f64,
    /// Overload, 0 to 1: a cable's current past its rating.
    pub(super) overload: f64,
    /// Its temperature, in kelvin.
    pub(super) heat: f64,
}

/// A bench under construction: it adds bodies and joints to the world and collects what is drawn.
pub(super) struct Kit<'a> {
    /// The world.
    pub(super) world: &'a mut World,
    /// The bench's origin in the world.
    origin: DVec3,
    /// The props.
    pub(super) props: Vec<Prop>,
    /// The conductors.
    pub(super) wires: Vec<Wire>,
    /// The gauges.
    pub(super) gauges: Vec<Gauge>,
}

impl<'a> Kit<'a> {
    /// A bench at `origin`.
    pub(super) fn new(world: &'a mut World, origin: DVec3) -> Self {
        Self { world, origin, props: Vec::new(), wires: Vec::new(), gauges: Vec::new() }
    }

    /// A point given in the bench's frame, in the world.
    pub(super) fn at(&self, x: f64, y: f64, z: f64) -> DVec3 {
        self.origin + DVec3::new(x, y, z)
    }

    /// A prop standing still in the bench's frame.
    pub(super) fn prop(&mut self, shape: Shape, at: DVec3, paint: Paint, probe: Option<u16>) {
        let pose = Pose::at(self.origin + at);
        self.props.push(Prop { shape, pose, body: None, paint, motion: Motion::Still, probe });
    }

    /// A prop turned by `rotation`, standing still in the bench's frame.
    pub(super) fn turned(&mut self, shape: Shape, at: DVec3, rotation: DQuat, paint: Paint, probe: Option<u16>) {
        let pose = Pose::new(self.origin + at, rotation);
        self.props.push(Prop { shape, pose, body: None, paint, motion: Motion::Still, probe });
    }

    /// A lever: a prop turned about its local x axis by the bench's lever angle `n`.
    pub(super) fn lever(&mut self, shape: Shape, at: DVec3, n: u16, paint: Paint, probe: Option<u16>) {
        let pose = Pose::at(self.origin + at);
        self.props.push(Prop { shape, pose, body: None, paint, motion: Motion::Lever(n), probe });
    }

    /// A moving body of a shape and material, at `at` in the bench's frame turned by `rotation`, drawn in `paint`.
    pub(super) fn body(
        &mut self,
        shape: Shape,
        material: Material,
        at: DVec3,
        rotation: DQuat,
        paint: Paint,
        probe: Option<u16>,
    ) -> BodyId {
        let pose = Pose::new(self.origin + at, rotation);
        let body = self.world.add_body(&BodyDesc::dynamic(shape, material, pose));
        self.props.push(Prop { shape, pose: Pose::IDENTITY, body: Some(body), paint, motion: Motion::Still, probe });
        body
    }

    /// A prop riding a body, at `pose` in the body's frame.
    pub(super) fn rider(&mut self, body: BodyId, shape: Shape, pose: Pose, paint: Paint) {
        self.props.push(Prop { shape, pose, body: Some(body), paint, motion: Motion::Still, probe: None });
    }

    /// A joint between two bodies at a world point, its axis along a world direction, whatever the bodies' poses.
    pub(super) fn joint(
        &mut self,
        kind: JointKind,
        parent: BodyId,
        child: BodyId,
        at: DVec3,
        axis: DVec3,
    ) -> Option<JointId> {
        let desc = self.desc(kind, parent, child, at, axis)?;
        self.joint_desc(parent, child, &desc)
    }

    /// A joint's description between two bodies at a world point, its axis along a world direction.
    pub(super) fn desc(
        &self,
        kind: JointKind,
        parent: BodyId,
        child: BodyId,
        at: DVec3,
        axis: DVec3,
    ) -> Option<JointDesc> {
        let (pp, pc) = (self.world.pose(parent)?, self.world.pose(child)?);
        let frame = DQuat::from_rotation_arc(DVec3::X, axis.normalize_or(DVec3::X));
        let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        desc.anchor_parent = pp.inverse().transform_point(at);
        desc.frame_parent = pp.rotation.inverse() * frame;
        desc.anchor_child = pc.inverse().transform_point(at);
        desc.frame_child = pc.rotation.inverse() * frame;
        Some(desc)
    }

    /// A joint from its description.
    pub(super) fn joint_desc(&mut self, parent: BodyId, child: BodyId, desc: &JointDesc) -> Option<JointId> {
        self.world.add_joint(parent, child, desc).ok()
    }

    /// A conductor along points given in the bench's frame.
    pub(super) fn wire(&mut self, points: &[DVec3], radius: f64, carrier: Carrier, probe: u16) -> usize {
        self.wire_phased(points, radius, carrier, 0.0, probe)
    }

    /// A conductor whose pattern is offset by `phase` of its spacing.
    pub(super) fn wire_phased(
        &mut self,
        points: &[DVec3],
        radius: f64,
        carrier: Carrier,
        phase: f32,
        probe: u16,
    ) -> usize {
        let path = points.iter().map(|p| self.origin + *p).collect();
        self.wires.push(Wire { path, riders: Vec::new(), radius, carrier, phase, probe });
        self.wires.len() - 1
    }

    /// Makes point `index` of conductor `wire` ride `body`, where it now is.
    pub(super) fn ride(&mut self, wire: usize, index: usize, body: BodyId) {
        let Some(pose) = self.world.pose(body) else { return };
        let Some(w) = self.wires.get_mut(wire) else { return };
        if let Some(p) = w.path.get(index) {
            let local = pose.inverse().transform_point(*p);
            w.riders.push((index, body, local));
        }
    }

    /// A dial gauge at `at` (bench frame) facing `facing`.
    pub(super) fn gauge(&mut self, at: DVec3, facing: DVec3, legend: &'static str, index: u16, probe: u16) {
        self.gauges.push(Gauge { at: self.origin + at, facing, radius: 0.09, legend, index, probe });
    }
}

/// A box of full size `x × y × z` metres.
pub(super) fn cuboid(x: f64, y: f64, z: f64) -> Shape {
    Shape::cuboid(DVec3::new(x, y, z))
}

/// A cylinder along local x of `radius` and `length`.
pub(super) fn cylinder(radius: f64, length: f64) -> Shape {
    Shape::Cylinder { half_length: Meters::new(length / 2.0), radius: Meters::new(radius) }
}

/// A sphere.
pub(super) fn sphere(radius: f64) -> Shape {
    Shape::Sphere { radius: Meters::new(radius) }
}

/// A rotation turning local x onto `to`.
pub(super) fn along(to: DVec3) -> DQuat {
    DQuat::from_rotation_arc(DVec3::X, to.normalize_or(DVec3::X))
}

/// A vector from the bench's frame.
pub(super) const fn v(x: f64, y: f64, z: f64) -> DVec3 {
    DVec3::new(x, y, z)
}

/// A colour as the renderer's linear colour.
pub(super) fn colour([r, g, b]: [u8; 3]) -> Color {
    Color::srgb_u8(r, g, b)
}
