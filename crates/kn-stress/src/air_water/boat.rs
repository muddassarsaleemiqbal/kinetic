//! One boat of AW1: a hull on its own body, its shell's pressure and the water it carries
//! ([`kn_couple_air_water::HullBody`], with its radiation memory from its own sections), its calm-water resistance
//! from its own wetted particulars ([`kn_hydro::resist`]) or a planing bottom's lift and drag, one or two B-series screws each on its own
//! diesel ([`Drive`]), a rudder in each screw's wash on an autopilot ([`Rudders`]), its bottom panels' slams, and for the
//! flooding boats watertight compartments filling through a breach ([`kn_flood::Flooding`]) whose water weighs on
//! the hull. Its Kelvin wake is the fleet's ([`super::fleet`]).
//!
//! The boats are generic, not built vehicles (R1): the scene times the water's models on the design's counts
//! (about 128 triangles, 4–6 compartments, one or two screws), not a particular boat.

use std::sync::OnceLock;

use kn_couple_air_water::{Hold, HullBody, Jet, Swell};
use kn_engine::engine::EngineSpec;
use kn_engine::governor::Governor;
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::{BSeries, Ducted, Hull, HydroMesh, Immersion, Screw, Slamming, Water, propeller::slipstream};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, Burden, MassProperties, Material, Pose, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, PascalSeconds, Pascals, Seconds,
};

use super::drive::Drive;
use super::seen::{Seen, screw};
use super::shell::{compartments_at, shell, vee, weighed};
use super::steering::{Gear, Rudders};
use crate::machines::specs::{four_five, ten_four};

/// Sea water's density, kg/m³ (ITTC 2011, 15 °C).
pub const SEA: f64 = 1025.0;
/// Sea water's dynamic viscosity at 15 °C, Pa·s (ITTC 2011).
pub(super) const VISCOSITY: f64 = 1.188_3e-3;
/// Standard gravity, m/s².
pub const GRAVITY: f64 = 9.806_65;
/// The workboat's deadrise, rad (15°).
const DEADRISE: f64 = 0.261_799_39;
/// The breach's diameter, m: a 15 cm hole low in the bow compartment.
const BREACH: f64 = 0.15;

/// The least speed a bottom panel strikes the water at for a slam to be read, m/s, and how fast the gauge of the hardest falls away, 1/s.
const SLAM: (f64, f64) = (0.5, 1.0);

/// The two kinds of boat AW1 carries (`air-water.md` §5.1): their size, mass, engines and screws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Class {
    /// A 10 m planing workboat of 8 t with 15° of deadrise, two 0.6 m three-bladed screws each on a 4.5 L diesel, four compartments.
    Workboat,
    /// A 24 m trawler of 300 t, one 2.2 m four-bladed screw on a 10.4 L diesel, six compartments.
    Trawler,
}

impl Class {
    /// Its box: length (x), height (y) and beam (z), m.
    #[must_use]
    pub const fn size(self) -> DVec3 {
        match self {
            Self::Workboat => DVec3::new(10.0, 1.8, 3.2),
            Self::Trawler => DVec3::new(24.0, 4.0, 7.0),
        }
    }

    /// Its mass, kg.
    #[must_use]
    pub const fn mass(self) -> f64 {
        match self {
            Self::Workboat => 8_000.0,
            Self::Trawler => 300_000.0,
        }
    }

    /// Its box's centre from its centre of mass, m: a planing boat carries its weight aft of amidships.
    #[must_use]
    pub const fn amidships(self) -> DVec3 {
        match self {
            Self::Workboat => DVec3::new(0.8, 0.0, 0.0),
            Self::Trawler => DVec3::ZERO,
        }
    }

    /// Its centre of mass's height over still water, afloat and level, m.
    #[must_use]
    pub fn rides(self) -> f64 {
        static FLOATS: [OnceLock<f64>; 2] = [const { OnceLock::new() }; 2];
        let [workboat, trawler] = &FLOATS;
        let class = match self {
            Self::Workboat => workboat,
            Self::Trawler => trawler,
        };
        *class.get_or_init(|| -kn_hydro::waterline(&self.shell(), CubicMeters::new(self.mass() / SEA)).value())
    }

    /// Its hull's shell, about its centre of mass.
    #[must_use]
    pub fn shell(self) -> HydroMesh {
        match self {
            // 126 triangles.
            Self::Workboat => vee(self.size(), DEADRISE, 12, 0.5 * self.size() - self.amidships()),
            Self::Trawler => shell(self.size()),
        }
    }

    /// Its hull on `body`: how it makes waves is worked out for the first of a class, and its sisters are the same.
    fn hull(self, body: BodyId) -> HullBody {
        static HULLS: [OnceLock<HullBody>; 2] = [const { OnceLock::new() }; 2];
        let made = || {
            let sea = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
            let hull = HullBody::estimated(body, self.shell(), CubicMeters::new(self.mass() / SEA), sea);
            match self {
                Self::Workboat => hull.planing(PascalSeconds::new(VISCOSITY)),
                Self::Trawler => hull.keeled(PascalSeconds::new(VISCOSITY)),
            }
        };
        let [workboat, trawler] = &HULLS;
        let class = match self {
            Self::Workboat => workboat,
            Self::Trawler => trawler,
        };
        let mut hull = class.get_or_init(made).clone();
        hull.body = body;
        hull
    }

    /// Its screws: the workboat's open, of Wageningen's B-series; the trawler's in a nozzle, for its pull on a net.
    #[must_use]
    pub const fn screw(self) -> Screw {
        match self {
            Self::Workboat => {
                Screw::Open(BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.55, blades: 3 })
            }
            Self::Trawler => Screw::Ducted(Ducted { diameter: Meters::new(2.2), pitch_ratio: 0.9 }),
        }
    }

    /// Where its screws stand across the beam, m.
    const fn shafts(self) -> &'static [f64] {
        match self {
            Self::Workboat => &[-0.8, 0.8],
            Self::Trawler => &[0.0],
        }
    }

    /// Each screw's engine: about 130 kW at 2,200 rpm geared 2 to 1, or 250 kW at 1,900 rpm geared 10.5 to 1, so that the screw takes the
    /// engine's rated power near its rated speed; with the turning parts' inertia at the crank, kg·m² (estimates). `None` if it cannot be built.
    fn drive(self) -> Option<Drive> {
        const RPM: f64 = core::f64::consts::PI / 30.0;
        let governor = |rpm: f64, inertia: f64, most: f64| Some(Governor::placed(rpm * RPM, 0.05, inertia, most, 6.0));
        let (spec, gear, inertia): (EngineSpec, f64, f64) = match self {
            Self::Workboat => (four_five(governor(2_200.0, 1.8, 600.0))?, 2.0, 1.8),
            Self::Trawler => (ten_four(governor(1_900.0, 12.0, 1_300.0))?, 10.5, 12.0),
        };
        Drive::new(spec, self.screw(), gear, inertia)
    }

    /// Its steering gear: blades of DNV's least area for its length, beam and draught, `T L / 100 (1 + 25 (B / L)²)`; the trawler's as fast as
    /// SOLAS asks, the workboat's 15° a second (an estimate, as the helms' gains are).
    const fn gear(self) -> Gear {
        match self {
            Self::Workboat => Gear { blade: (0.4, 0.27), hard: 0.610_865, speed: 0.262, most: 600.0, helm: [1.5, 1.0] },
            Self::Trawler => {
                Gear { blade: (1.4, 0.93), hard: 0.610_865, speed: 0.040_5, most: 1.5e4, helm: [1.5, 5.0] }
            }
        }
    }

    /// How many watertight compartments it has.
    #[must_use]
    pub const fn compartments(self) -> u32 {
        match self {
            Self::Workboat => 4,
            Self::Trawler => 6,
        }
    }
}

/// The other boats' wakes under a boat, as the level plane nearest them over its waterplane: they lift it, pitch it and roll
/// it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Felt {
    /// Where its centre was, world.
    centre: DVec3,
    /// The rise there, m, and how it slopes along x and z.
    pub rise: f64,
    slope: DVec3,
    /// The water's velocity there, m/s.
    pub orbit: DVec3,
    /// How it turns along the hull, rad/s.
    pub turns: DVec3,
}

impl Felt {
    /// The wakes `wake` gives, height and velocity, under a waterplane `length` by `beam` at `pose`: read at four points as far
    /// from its middle as its own radii of gyration, `L / √12` and `B / √12`, so that the plane through them turns the hull
    /// as the plane nearest the whole surface would.
    pub fn read(pose: &Pose, (length, beam): (f64, f64), wake: impl Fn(DVec3) -> (f64, DVec3)) -> Self {
        let level = |v: DVec3| DVec3::new(v.x, 0.0, v.z).normalize_or_zero();
        let (ahead, aside) = (level(pose.rotation * DVec3::X), level(pose.rotation * DVec3::Z));
        let mut out = Self { centre: pose.position, ..Self::default() };
        for (axis, reach) in [(ahead, length / det::sqrt(12.0)), (aside, beam / det::sqrt(12.0))] {
            let [(up, on), (down, off)] = [reach, -reach].map(|d| wake(pose.position + axis * d));
            out.rise += 0.25 * (up + down);
            out.orbit += 0.25 * (on + off);
            out.slope += axis * ((up - down) / (2.0 * reach));
            if axis == ahead {
                out.turns = axis.cross(on - off) / (2.0 * reach);
            }
        }
        out
    }

    /// The rise at `p`, m.
    pub fn at(&self, p: DVec3) -> f64 {
        self.rise + self.slope.dot(p - self.centre)
    }
}

/// One boat.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Boat {
    /// Its kind.
    pub class: Class,
    /// Its hull in the water.
    pub hull: HullBody,
    /// Its compartments and breach, for a boat taking on water.
    pub hold: Option<Hold>,
    /// The other boats' wakes under it, read each 60 Hz frame.
    pub felt: Felt,
    /// Its engines and screws.
    pub drives: Vec<Drive>,
    /// Its rudders.
    pub rudders: Rudders,
    /// The course its autopilot holds, rad from x toward z.
    pub heading: f64,
    slamming: Slamming,
    /// Its hardest slam in the last second or so, Pa.
    pub slam: f64,
    /// Its screws' last thrust together, N.
    pub thrust: f64,
}

/// The water the boats float in.
#[must_use]
pub fn water() -> Water {
    Water {
        density: KilogramsPerCubicMeter::new(SEA),
        viscosity: PascalSeconds::new(VISCOSITY),
        gravity: MetersPerSecondSquared::new(GRAVITY),
    }
}

impl Boat {
    /// A boat of `class`, floating level at `at` heading `heading` (radians from x toward z), its
    /// compartments breached when `breached`.
    ///
    /// # Errors
    /// The world's refusal of its body.
    pub fn launch(
        world: &mut World,
        class: Class,
        at: DVec3,
        heading: f64,
        breached: bool,
    ) -> Result<Self, kn_physics::BodyError> {
        let (size, mass) = (class.size(), Kilograms::new(class.mass()));
        let rotation = DQuat::from_rotation_y(-heading);
        // A solid box's about its middle.
        let square = size * size;
        let inertia = [square.y + square.z, square.x + square.z, square.x + square.y]
            .map(|s| KilogramMetersSquared::new(class.mass() * s / 12.0));
        let own = MassProperties { mass, inertia, volume: CubicMeters::new(size.x * size.y * size.z) };
        let pose = Pose::new(at + DVec3::Y * class.rides(), rotation);
        let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::WOOD, pose).with_mass(own))?;
        if let Some(made) = weighed((size, class.amidships()), mass, DVec3::ZERO, inertia) {
            let _ = world.reshape(body, &made);
        }
        let hull = class.hull(body);
        let behind = DVec3::X * (0.5 * class.screw().diameter().value());
        let stocks: Vec<DVec3> = class.shafts().iter().map(|&z| screw_at(class, z) - behind).collect();
        Ok(Self {
            class,
            hull,
            hold: breached.then(|| Hold::new(breach(class))),
            felt: Felt::default(),
            drives: class.shafts().iter().filter_map(|_| class.drive()).collect(),
            rudders: Rudders::new(body, &stocks, class.gear()),
            heading,
            slamming: Slamming::default(),
            slam: 0.0,
            thrust: 0.0,
        })
    }

    /// Its body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.hull.body
    }

    /// Her hull's shell where she is in `world`, as triangles, to draw.
    #[must_use]
    pub fn faces(&self, world: &World) -> Vec<[DVec3; 3]> {
        let Some(pose) = world.pose(self.body()) else { return Vec::new() };
        self.hull.shell.triangles().map(|t| t.map(|v| pose.transform_point(v))).collect()
    }

    /// Puts the water's forces on the body for the coming step: the shell's pressure under `surface` with the
    /// waves' `swell`, the drag of the water it moves through, the screws' thrust, the rudders in their wash, and the flooded water's weight;
    /// runs its engines and steps the flooding over `dt`. Returns `false` for a body the world no longer moves.
    pub fn load(
        &mut self,
        world: &mut impl Burden,
        surface: &impl Fn(DVec3) -> Meters,
        swell: Swell,
        dt: Seconds,
    ) -> bool {
        let density = KilogramsPerCubicMeter::new(SEA);
        if !self.hull.load_in(world, density, surface, swell) {
            return false;
        }
        let body = self.body();
        let (Some(pose), Some((v, w))) = (world.pose(body), world.velocity(body)) else { return false };
        let ahead = pose.rotation * DVec3::X;
        let past = v - swell.orbit - swell.current;
        let way = MetersPerSecond::new(past.dot(ahead));
        let screws = (self.drives.len(), self.class.screw().diameter());
        let behind = self.hull.behind((density, MetersPerSecondSquared::new(GRAVITY)), way, screws);
        let inflow = behind.inflow(way);
        self.thrust = 0.0;
        let mut wash = Vec::with_capacity(self.drives.len());
        for (drive, &z) in self.drives.iter_mut().zip(self.class.shafts()) {
            let at = pose.position + pose.rotation * screw_at(self.class, z);
            let depth = surface(at).value() - at.y;
            let immersion = (depth > 0.0).then_some(Immersion {
                depth: Meters::new(depth),
                atmosphere: Pascals::new(101_325.0),
                vapour: Pascals::new(1_705.0),
                gravity: MetersPerSecondSquared::new(GRAVITY),
            });
            let Some(loads) = drive.run(inflow, immersion.as_ref(), dt.value()) else { continue };
            self.thrust += loads.thrust.value();
            world.apply_force(body, ahead * loads.thrust.value() * (1.0 - behind.deduction), at);
            let jet = slipstream(loads.thrust, inflow, drive.screw().diameter(), density);
            let gain = jet.speed.value() - det::max(inflow.value(), 0.0);
            wash.push(Jet { start: at, axis: -ahead, radius: jet.radius.value(), gain });
        }
        if !self.drives.is_empty() {
            let course = det::atan2(ahead.z, ahead.x);
            let off = det::atan2(det::sin(course - self.heading), det::cos(course - self.heading));
            self.rudders.steer(world, (off, w.y), surface, (swell.orbit + swell.current, &wash), dt.value());
        }
        let placed = (pose.position, pose.rotation);
        let least = MetersPerSecond::new(SLAM.0);
        let hits = self.slamming.step(&self.hull.shell, placed, (past, w), (density, surface), least);
        let hardest = hits.iter().map(|h| h.pressure.value()).fold(0.0, det::max);
        self.slam = det::max(self.slam * det::exp(-SLAM.1 * dt.value()), hardest);
        if let Some(hold) = &mut self.hold {
            let _ = hold.load(world, body, (density, surface(pose.position)), dt);
        }
        true
    }

    /// Its screws turning and its rudders.
    pub fn show(&self, world: &World, out: &mut Seen) {
        let Some(pose) = world.pose(self.body()) else { return };
        out.sweeps.extend(self.drives.iter().zip(self.class.shafts()).map(|(drive, &z)| {
            let (angle, rate) = drive.turning();
            screw(drive.screw(), pose.compose(&Pose::at(screw_at(self.class, z))), angle, rate)
        }));
        // With its screws gone it steers no more.
        if !self.drives.is_empty() {
            out.plates.extend(self.rudders.seen(world));
        }
    }

    /// Its particulars afloat, what its resistance and its wake go by.
    #[must_use]
    pub fn particulars(&self) -> Option<Hull> {
        self.hull.dragged?.hull
    }

    /// The water in its compartments, m³.
    #[must_use]
    pub fn flooded(&self) -> f64 {
        self.hold.as_ref().map_or(0.0, |h| h.flooding.water().value())
    }
}

/// The calm-water resistance of `hull` at `speed` m/s, viscous and wave-making, N.
pub(super) fn calm(hull: &Hull, speed: f64) -> [f64; 2] {
    let (speed, w) = (MetersPerSecond::new(speed), water());
    let form = kn_hydro::resist::form_factor(hull);
    let viscous = kn_hydro::resist::viscous(hull, &w, speed, form, 0.0).value();
    [viscous, kn_hydro::resist::wave_making(hull, &w, speed).value()]
}

/// Where `class`'s screw stands, `z` across the beam, about its centre of mass: under the transom.
fn screw_at(class: Class, z: f64) -> DVec3 {
    let (size, down) = (class.size(), 0.3 * class.screw().diameter().value());
    class.amidships() + DVec3::new(-0.5 * size.x, -0.5 * size.y - down, z)
}

/// `class`'s compartments, dry, with a breach to the sea low in the foremost.
fn breach(class: Class) -> Flooding {
    let size = class.size();
    let rooms: Vec<Compartment> = compartments_at(size, class.compartments(), class.amidships())
        .into_iter()
        .map(|s| Compartment::new(s, CubicMeters::new(0.0)))
        .collect();
    let bow = u32::try_from(rooms.len()).unwrap_or(1).saturating_sub(1);
    let fore = size.x * (0.5 - 0.5 / f64::from(class.compartments().max(1)));
    let hole = class.amidships() + DVec3::new(fore, -0.4 * size.y, 0.5 * size.z);
    let opening =
        Opening::round(hole, Meters::new(BREACH), [Room::Sea, Room::Compartment(usize::try_from(bow).unwrap_or(0))]);
    Flooding::new(rooms, vec![opening])
}
