//! Half the test crawler, one track and the weight on it, on a test bed that carries it along, across and round at set
//! rates and leaves it to heave and pitch: the same machine on the same ground in both tiers of the track.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_physics::{
    BodyId, Drive, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, MassProperties, Pose, RowSide, Settings,
    Shape, World,
};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use super::super::{Chain, LinkTrack, Mount};
use super::{COUNT, LINK, SOLE, SPACING, chain};
use crate::track_rows::tests::crawler::{HEIGHT, MASS, RUN, SPROCKET, body};
use crate::{Gear, GroundTrack, Run, Track};

/// The track, in one tier or the other.
pub enum Tier {
    Links(Box<LinkTrack>),
    Belt(Box<GroundTrack>),
    None,
}

pub struct Rig {
    pub world: World,
    pub terrain: Terrain,
    pub frame: BodyId,
    hub: JointId,
    pub track: Tier,
    /// The bed's rows on the frame: along, across, round the vertical, and roll.
    bed: [ExternalRowId; 4],
    /// The bed's hand under the frame.
    hand: ExternalRowId,
    chain: Chain,
    pub mount: Mount,
    gear: Gear,
    run: Run,
}

/// The bed's hold on the frame at `rate`.
const fn held(rate: f64) -> ExternalKind {
    ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate }
}

/// The belt's speed over the frame at a turn of the sprocket: the chain's mean, `z p / 2 π`, less than its pitch radius
/// `p / (2 sin(π / z))` by the polygon's ripple (ISO 606).
pub fn radius() -> f64 {
    10.5 * 0.19 / (2.0 * PI)
}

/// The frame's mass, kg, with or without the chain and its idler on their own bodies.
fn own(links: bool) -> MassProperties {
    let chain = chain();
    let own = 0.5 * MASS - SPROCKET - if links { chain.idler_mass + f64::from(COUNT) * LINK } else { 0.0 };
    let (l, h, w) = (4.0, 1.0, 1.5);
    let inertia = [own * (h * h + w * w) / 12.0, own * (l * l + w * w) / 12.0, own * (l * l + h * h) / 12.0];
    MassProperties {
        mass: Kilograms::new(own),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: Shape::cuboid(DVec3::new(l, h, w)).volume(),
    }
}

impl Rig {
    /// Half the crawler on `soil`, its soles touching the ground, on link chains or on the analytic belt.
    pub fn new(soil: &[(SoilKind, i64)], chain: Chain, links: bool) -> Self {
        let mut world = World::new(Settings::default());
        let centre = DVec3::Y * HEIGHT;
        let frame = body(&mut world, (0.5 * MASS, DVec3::new(4.0, 1.0, 1.5)), [1.0e4; 3], Pose::at(centre));
        assert!(world.set_mass(frame, own(links)));
        let at = DVec3::new(-0.5 * RUN, SOLE + chain.sprocket.radius + 0.05, 0.0);
        let spin = 0.5 * SPROCKET * chain.sprocket.radius * chain.sprocket.radius;
        let sprocket = body(&mut world, (SPROCKET, DVec3::new(0.6, 0.6, 0.1)), [spin; 3], Pose::at(at));
        let hinge = JointDesc::new(JointKind::Hinge { limits: None }, at - centre, DVec3::ZERO, DVec3::Z);
        let hub = world.add_joint(frame, sprocket, &hinge).unwrap();
        let mount = Mount { frame, origin: -centre, heading: DVec3::X, up: DVec3::Y, sprocket, hub, gullet: DVec3::X };
        let gear = Gear { frame, heading: DVec3::X, sprocket, hub, axle: DVec3::Z, radius: Meters::new(radius()) };
        let stations = chain.rollers.iter().map(|r| DVec3::new(r.at[0], -HEIGHT, 0.0)).collect();
        let run = Run { stations, length: Meters::new(7.0 * SPACING), plate: chain.plate };
        let track = if links {
            Tier::Links(Box::new(LinkTrack::new(&mut world, mount, &chain, (1, 1)).unwrap()))
        } else {
            let track = Track::new(&mut world, gear, &run).unwrap().on_links(Newtons::new(5.0e3));
            Tier::Belt(Box::new(GroundTrack::new(&mut world, track, 1).unwrap()))
        };
        // The bed holds the frame at the ground under its middle.
        let push = |force: DVec3| RowSide::Body { body: frame, force, point: DVec3::ZERO, moment: DVec3::ZERO };
        let turn = |moment: DVec3| RowSide::Body { body: frame, force: DVec3::ZERO, point: DVec3::ZERO, moment };
        let bed = [push(DVec3::X), push(DVec3::Z), turn(DVec3::Y), turn(DVec3::X)]
            .map(|side| world.add_external_row(&[side], held(0.0)).unwrap());
        let hand = world.add_external_row(&[push(DVec3::Y)], held(0.0)).unwrap();
        let terrain = Terrain::new(MacroMap::flat(0, Strata::new(soil)));
        Self { hand, world, terrain, frame, hub, track, bed, chain, mount, gear, run }
    }

    /// Switches the track to its other tier, the chain's mass with it.
    pub fn switch(&mut self) {
        let world = &mut self.world;
        let ground = self.terrain.world();
        let mut ruts = Vec::new();
        self.track = match core::mem::replace(&mut self.track, Tier::None) {
            Tier::Links(t) => {
                let (belt, left) = t.into_belt(world, ground, (self.gear, &self.run)).unwrap();
                ruts = left;
                assert!(world.set_mass(self.frame, own(false)));
                Tier::Belt(Box::new(belt))
            }
            Tier::Belt(t) => {
                assert!(world.set_mass(self.frame, own(true)));
                let links = LinkTrack::from_belt(world, &t, (self.mount, &self.chain), 1);
                Tier::Links(Box::new(links.unwrap()))
            }
            Tier::None => Tier::None,
        };
        let _ = self.terrain.step(ruts, &Weather::default(), Seconds::new(world.settings().step.value()));
    }

    /// Sets the machine down on its track over half a second.
    pub fn set_down(&mut self) {
        for k in 1..=120 {
            self.bear(0.5 + 0.5 * libm::cos(PI * f64::from(k) / 120.0));
            self.step();
        }
    }

    /// Bears `share` of the machine's weight under its frame, holding it from moving.
    pub fn bear(&mut self, share: f64) {
        let weight = 0.5 * MASS * self.world.settings().gravity.length();
        let hold = ExternalKind::Bounded { cap: share * weight, slope: 0.0, rate: 0.0 };
        assert!(self.world.set_external_row(self.hand, hold));
    }

    /// Carries the frame along at `along` m/s and round at `round` rad/s, the belt running at `belt` m/s over it.
    pub fn carry(&mut self, along: f64, round: f64, belt: f64) {
        for (row, rate) in self.bed.into_iter().zip([along, 0.0, round, 0.0]) {
            assert!(self.world.set_external_row(row, held(rate)));
        }
        let stiff = 1.0e6;
        let drive = Drive::Torque {
            torque: NewtonMeters::new(-stiff * belt / radius()),
            damping: NewtonMeterSecondsPerRadian::new(stiff),
        };
        self.world.set_joint_drive(self.hub, drive);
    }

    pub fn step(&mut self) {
        let ground = self.terrain.world();
        match &mut self.track {
            Tier::Links(t) => assert!(t.prepare(&mut self.world, ground)),
            Tier::Belt(t) => assert!(t.prepare(&mut self.world, ground)),
            Tier::None => {}
        }
        self.world.step();
        let commits = match &mut self.track {
            Tier::Links(t) => {
                t.finish(&self.world);
                t.commits(ground)
            }
            Tier::Belt(t) => {
                t.finish(&self.world);
                t.commits(&self.world, ground)
            }
            Tier::None => Vec::new(),
        };
        let _ = self.terrain.step(commits, &Weather::default(), Seconds::new(self.world.settings().step.value()));
    }

    /// The bed's forces on the frame over the last step: along, across, and its moment round the vertical.
    pub fn bed(&self) -> [f64; 3] {
        let [along, across, round, _] = self.bed.map(|r| self.world.external_row_force(r).unwrap());
        [along, across, round]
    }

    /// The ground's force on the track over the last step along it and up, and its mean sinkage.
    pub fn ground(&self) -> [f64; 3] {
        let (along, up, sunk): (f64, f64, Vec<f64>) = match &self.track {
            Tier::Links(t) => {
                let [along, _, up] = t.thrust().map(|f| f.value());
                (along, up, t.sinkage().into_iter().map(|(_, z)| z.value()).collect())
            }
            Tier::Belt(t) => {
                let along = t.track().forces().iter().map(|f| f[0].value()).sum();
                let up = t.track().loads().iter().map(|f| f.value()).sum();
                (along, up, t.sinkage().into_iter().map(|z| z.value()).collect())
            }
            Tier::None => (0.0, 0.0, Vec::new()),
        };
        [along, up, sunk.iter().copied().fold(0.0, f64::max)]
    }
}
