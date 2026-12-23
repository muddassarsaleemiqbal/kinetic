//! The telehandler put together: its frame on two axles, its boom, its forks and its feet.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, Ductility, ExternalKind, JointId, JointKind, Material, Member, Pose, RowSide, Section, Settings,
    Shape, World,
};
use kn_units::{KilogramsPerCubicMeter, Meters, Radians, Seconds};

use super::super::forklift::{HARDENED, PALLET, block, joint, pallet};
use super::{DT, G, Levers, Telehandler};

/// A box: its size, m, its mass, kg, and its middle, m, from the ground under its front axle.
type Boxed = (DVec3, f64, DVec3);
const FRAME: Boxed = (DVec3::new(4.2, 0.7, 1.0), 6_300.0, DVec3::new(-1.6, 0.95, 0.0));
const COUNTER: Boxed = (DVec3::new(0.4, 0.84, 2.0), 1_200.0, DVec3::new(-3.8, 1.0, 0.0));
/// An axle's beam, and its wheels: radius, width and mass, and how far either side they stand; and the wheelbase.
const BEAM: (DVec3, f64) = (DVec3::new(0.3, 0.3, 1.3), 600.0);
pub(super) const WHEEL: (f64, f64, f64) = (0.59, 0.46, 160.0);
const ASIDE: f64 = 0.95;
const BASE: f64 = 2.9;
/// Its front axle in the frame's own axes.
pub(super) const AXLE: DVec3 = DVec3::new(1.6, 0.59 - 0.95, 0.0);
/// The boom's foot, its three sections as they lie home, and the neck that hangs from the third's end.
const FOOT: DVec3 = DVec3::new(-3.0, 2.1, 0.0);
const SECTIONS: [Boxed; 3] = [
    (DVec3::new(5.0, 0.34, 0.30), 700.0, DVec3::new(-0.5, 2.1, 0.0)),
    (DVec3::new(4.9, 0.28, 0.24), 480.0, DVec3::new(-0.35, 2.1, 0.0)),
    (DVec3::new(4.8, 0.22, 0.19), 360.0, DVec3::new(-0.2, 2.1, 0.0)),
];
const NECK: Boxed = (DVec3::new(0.25, 1.2, 0.25), 90.0, DVec3::new(2.15, 1.5, 0.0));
/// Its lift ram's foot, in its frame's own axes, and its eye, in the boom's first section's; and where its chains run: the second section's head and the third's tail, in theirs.
pub(super) const RAM: [DVec3; 2] = [DVec3::new(-0.4, 0.0, 0.0), DVec3::new(-0.6, -0.2, 0.0)];
pub(super) const CHAIN: [DVec3; 2] = [DVec3::new(2.45, 0.15, 0.0), DVec3::new(-2.4, 0.15, 0.0)];
/// How far each moving section goes out, and how far the boom swings, rad.
pub(super) const OUT: f64 = 4.3;
pub(super) const SWINGS: [f64; 2] = [-0.06, 1.22];
/// The forks' hinge, their carriage, a fork, how far either side they stand, and their heel from the carriage's middle.
const HINGE: DVec3 = DVec3::new(2.28, 1.0, 0.0);
const CARRIAGE: Boxed = (DVec3::new(0.08, 0.6, 1.1), 250.0, DVec3::new(2.36, 1.1, 0.0));
pub(super) const FORK: DVec3 = DVec3::new(1.2, 0.05, 0.12);
const APART: f64 = 0.23;
pub(super) const HEEL: DVec3 = DVec3::new(0.04, -0.25, 0.0);
/// A foot: its size, mass and place, and how far it goes down.
const STAND: Boxed = (DVec3::new(0.35, 0.1, 0.35), 60.0, DVec3::new(0.95, 0.65, 0.95));
const DOWN: f64 = 0.72;

/// Where it works and what it lifts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Site {
    /// What is on its forks, kg, half a metre out from their heels; none for empty ones.
    pub load: f64,
    /// How steep the ground is, across it, degrees.
    pub slope: f64,
}

impl Default for Site {
    fn default() -> Self {
        Self { load: 2_000.0, slope: 0.0 }
    }
}

/// The load's middle from the forks' heels.
const LIES: f64 = 0.62;

/// The load that takes the weight off its rear wheels with its boom level and `out` m long past home, kg: every weight's moment about the front wheels, or about its feet if they are down.
#[must_use]
pub fn tips_at(out: f64, feet: bool) -> f64 {
    let over = if feet { STAND.2.x } else { 0.0 };
    let half = 0.5 * out;
    let [first, second, third] = SECTIONS;
    let forks = 2.0 * 7_850.0 * FORK.x * FORK.y * FORK.z;
    let heel = CARRIAGE.2.x + HEEL.x;
    let own = [
        (FRAME.1, FRAME.2.x),
        (COUNTER.1, COUNTER.2.x),
        (BEAM.1 + 2.0 * WHEEL.2, 0.0),
        (BEAM.1 + 2.0 * WHEEL.2, -BASE),
        (first.1, first.2.x),
        (second.1, second.2.x + half),
        (third.1, third.2.x + out),
        (NECK.1, NECK.2.x + out),
        (CARRIAGE.1, CARRIAGE.2.x + out),
        (forks, heel + 0.5 * FORK.x + out),
        (2.0 * STAND.1, STAND.2.x),
    ];
    own.iter().map(|(m, x)| m * (over - x)).sum::<f64>() / (heel + LIES + out - over)
}

/// A wheel on `holder` at `at`, and its hinge.
fn wheel(world: &mut World, holder: BodyId, at: DVec3) -> Option<(BodyId, JointId)> {
    let (r, w, m) = WHEEL;
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * w), radius: Meters::new(r) };
    let density = KilogramsPerCubicMeter::new(m / shape.volume().value());
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let desc = BodyDesc::dynamic(shape, Material { density, ..Material::RUBBER }, Pose::new(at, turn));
    let body = world.add_body(&desc).ok()?;
    let hinge = joint(world, (holder, body), JointKind::Hinge { limits: None }, at, DVec3::Z)?;
    Some((body, world.add_joint(holder, body, &hinge).ok()?))
}

const fn hinge([low, high]: [f64; 2]) -> JointKind {
    JointKind::Hinge { limits: Some([Radians::new(low), Radians::new(high)]) }
}

const fn slider(most: f64) -> JointKind {
    JointKind::Slider { limits: Some([Meters::new(-0.01), Meters::new(most)]) }
}

/// What is being put together: the world, its bodies so far.
struct Yard {
    world: World,
    own: Vec<BodyId>,
}

impl Yard {
    fn put(&mut self, (size, mass, at): Boxed, material: Material) -> Option<BodyId> {
        let body = block(&mut self.world, (size, mass), material, at)?;
        self.own.push(body);
        Some(body)
    }

    fn join(&mut self, pair: (BodyId, BodyId), kind: JointKind, at: DVec3, axis: DVec3) -> Option<JointId> {
        let desc = joint(&mut self.world, pair, kind, at, axis)?;
        self.world.add_joint(pair.0, pair.1, &desc).ok()
    }

    /// An axle at `x` that rocks on `frame` by `rocks`: its hinge and its wheels' hinges.
    fn axle(&mut self, frame: BodyId, x: f64, rocks: f64) -> Option<(JointId, [JointId; 2])> {
        let middle = DVec3::new(x, WHEEL.0, 0.0);
        let beam = self.put((BEAM.0, BEAM.1, middle), Material::STEEL)?;
        let rock = self.join((frame, beam), hinge([-rocks, rocks]), middle, DVec3::X)?;
        let mut hubs = Vec::new();
        for z in [-ASIDE, ASIDE] {
            let (body, hub) = wheel(&mut self.world, beam, middle + DVec3::Z * z)?;
            self.own.push(body);
            hubs.push(hub);
        }
        Some((rock, [*hubs.first()?, *hubs.get(1)?]))
    }

    /// The forks on their carriage at the neck's end; the carriage and its hinge.
    fn forks(&mut self, neck: BodyId) -> Option<(BodyId, JointId)> {
        let carriage = self.put(CARRIAGE, Material::STEEL)?;
        let tilts = self.join((neck, carriage), hinge([-1.6, 0.6]), HINGE, DVec3::Z)?;
        let section = Section::Rectangle { y: Meters::new(FORK.y), z: Meters::new(FORK.z) };
        for z in [-APART, APART] {
            let root = CARRIAGE.2 + HEEL + DVec3::Z * z;
            let mass = 7_850.0 * FORK.x * FORK.y * FORK.z;
            let fork = self.put((FORK, mass, root + DVec3::X * (0.5 * FORK.x)), HARDENED)?;
            let weld = joint(&mut self.world, (carriage, fork), JointKind::Fixed, root, DVec3::X)?;
            let weld = weld.with_member(Member { section, material: HARDENED });
            let weld = self.world.add_joint(carriage, fork, &weld).ok()?;
            let _ = self.world.set_joint_ductility(weld, Some(Ductility::S960));
        }
        Some((carriage, tilts))
    }
}

impl Telehandler {
    /// It standing on `site`, its boom level and home and its forks 85 cm up. `None` if a part cannot be built.
    #[must_use]
    pub fn new(site: Site) -> Option<Self> {
        let (s, c) = det::sin_cos(site.slope.to_radians());
        let gravity = DVec3::new(0.0, -G * c, G * s);
        let mut world = World::new(Settings { step: Seconds::new(DT), gravity, ..Settings::default() });
        let floor = Shape::cuboid(DVec3::new(120.0, 1.0, 60.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        let mut yard = Yard { world, own: Vec::new() };
        let steel = Material::STEEL;
        let frame = yard.put(FRAME, steel)?;
        let counter = yard.put(COUNTER, steel)?;
        yard.join((frame, counter), JointKind::Fixed, COUNTER.2, DVec3::X)?;
        let (sways, [a, b]) = yard.axle(frame, 0.0, 0.175)?;
        let (rocks, [c, d]) = yard.axle(frame, -BASE, 0.19)?;
        let [first, second, third] = SECTIONS;
        let first = yard.put(first, steel)?;
        let lifts = yard.join((frame, first), hinge(SWINGS), FOOT, DVec3::Z)?;
        let (at_second, at_third) = (second.2, third.2);
        let second = yard.put(second, steel)?;
        let grows = yard.join((first, second), slider(OUT), at_second, DVec3::X)?;
        let third = yard.put(third, steel)?;
        let follows = yard.join((second, third), slider(OUT), at_third, DVec3::X)?;
        let neck = yard.put(NECK, steel)?;
        yard.join((third, neck), JointKind::Fixed, NECK.2, DVec3::X)?;
        let (carriage, tilts) = yard.forks(neck)?;
        let mut feet = Vec::new();
        for z in [-1.0, 1.0] {
            let (size, mass, at) = STAND;
            let at = DVec3::new(at.x, at.y, z * at.z);
            let foot = yard.put((size, mass, at), steel)?;
            feet.push(yard.join((frame, foot), slider(DOWN), at, DVec3::NEG_Y)?);
        }
        let Yard { mut world, own } = yard;
        for (n, a) in own.iter().enumerate() {
            for b in own.iter().skip(n + 1) {
                world.ignore_contacts(*a, *b);
            }
        }
        let on = CARRIAGE.2 + HEEL + DVec3::new(LIES, 0.5 * FORK.y - 0.5 * PALLET.y + 0.022, 0.0);
        let load = if site.load > 0.0 { Some(pallet(&mut world, on, site.load - 25.0)?) } else { None };
        let side = |joint: JointId, j: f64| RowSide::Joint { joint, j: DVec3::X * j };
        let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let mut add = |sides: &[RowSide]| world.add_external_row(sides, still).ok();
        let rows = [
            add(&[side(lifts, 1.0)])?,
            add(&[side(grows, 1.0)])?,
            add(&[side(grows, 1.0), side(follows, -1.0)])?,
            add(&[side(lifts, 1.0), side(tilts, 1.0)])?,
            add(&[side(sways, 1.0)])?,
            add(&[side(*feet.first()?, 1.0)])?,
            add(&[side(*feet.get(1)?, 1.0)])?,
            add(&[side(a, 1.0)])?,
            add(&[side(b, 1.0)])?,
            add(&[side(c, 1.0)])?,
            add(&[side(d, 1.0)])?,
        ];
        let mut out = Self {
            world,
            frame,
            joints: [lifts, grows, follows, tilts, sways, rocks],
            boom: [first, second, third],
            carriage,
            pallet: load,
            rows,
            levers: Levers::default(),
            level: 0.0,
            bypassed: true,
            burst: false,
            open: [0.0; 2],
            cut_in: false,
            chain: 0.0,
            parted: false,
            rear: [0.0; 2],
            parks: 0.0,
        };
        let ahead = CARRIAGE.2.x + HEEL.x + LIES;
        out.settle(site.load * G * ahead / BASE);
        out.bypassed = false;
        Some(out)
    }
}
