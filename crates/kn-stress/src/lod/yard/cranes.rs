//! The site's cranes: scene A's thousand-part all-terrain crane each, lifting for a shift and parked for one, stepped as
//! scene A's is by the machine solver (`kn-implicit`).

use std::time::Instant;

use kn_couple_lod::TieredSpot;
use kn_fatigue::{Detail, HotSpot};
use kn_lod_core::SimLod;
use kn_lod_mech::{Locker, Pace};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{NewtonMeters, Pascals, Seconds};

use super::locks::{Locks, Standing};
use crate::implicit::scene::ImplicitIsland;
use crate::scenes::machine::Machine;
use crate::{DT_COUPLED, Hasher, time_of};

/// The first crane's place, and the next ones', m.
const FIRST: DVec3 = DVec3::new(25.0, 0.0, 400.0);
const APART: f64 = 45.0;
/// Ten to a row, the rows a site apart.
const ROW: u32 = 10;
const SITE: f64 = 500.0;
/// The floor under one, m square: past its load's reach either way.
const FLOOR: f64 = 60.0;
/// A shift's length, steps: 40 s of lifting, then as long parked while the next load is slung.
const SHIFT: u64 = 40 * 240;
/// Until its jacks are down, s (its operator's start), no crane is parked.
const SET_UP: f64 = 6.5;
/// Ticks between looks at its joints: 60 Hz.
const EVERY: u64 = 4;
/// Ticks between its steps while no gauge is on it: 120 Hz. Over a 45 s lift its boom's tip then stays within 0.14 m of where it is
/// at 240. At 60 it is no further off, but its oil peaks 1.6 times as high and the weld at its boom's foot is counted 4.6 times as tired.
const SLOW: u32 = 2;
/// The same once it has been parked for so many ticks, its valves shut and its joints held: 60 Hz, one a picture. Its boom's tip is
/// then within a millimetre of where it is at 120, its oil's pressure within 0.1 % and its weld as tired.
const RESTING: u32 = 4;
const RESTED: u64 = 4 * 240;
/// The stress at its boom foot's weld for each pascal in its lift cylinder: 120 MPa at 20 MPa of oil (an estimate); and the weld's category, Pa.
const FOOT: f64 = 6.0;
const WELD: Pascals = Pascals::new(71e6);

/// Where crane `k` stands.
pub(super) fn place(k: u32) -> DVec3 {
    FIRST + DVec3::new(APART * f64::from(k % ROW), 0.0, SITE * f64::from(k / ROW))
}

/// A crane on its piece of the quarry's floor.
pub(super) struct Crane {
    pub(super) island: ImplicitIsland,
    machine: Machine,
    pub(super) locks: Locks,
    pub(super) locker: Locker,
    /// Its bodies that can move, each with its shape and its number in the solver.
    movers: Vec<(BodyId, Shape, usize)>,
    /// Its number, which says which shifts it works.
    k: u32,
    /// Whether a gauge is on it, which keeps all its joints live.
    pub(super) gauged: bool,
    /// Whether it keeps its working pace while it is parked: what its resting one is held against.
    pub(super) keeps_pace: bool,
    /// Whether it is parked on its brakes.
    pub(super) parked: bool,
    /// Its boom foot's weld, counted in whichever tier it is.
    pub(super) foot: TieredSpot,
    joints: usize,
    /// Its own clock: with a gauge on it, it is stepped on every tick.
    pub(super) pace: Pace,
}

impl Crane {
    /// Crane `k`. `None` where a part of it cannot be built.
    pub(super) fn new(k: u32) -> Option<Self> {
        let at = place(k);
        let settings = Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() };
        let mut world = World::new(settings);
        let floor = Shape::cuboid(DVec3::new(FLOOR, 1.0, FLOOR));
        let pose = Pose::new(at - DVec3::Y * 0.5, DQuat::IDENTITY);
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, pose)).ok()?;
        let settings = kn_net::Settings { linear: true, secant: true, ..kn_net::Settings::default() };
        let (machine, coupled) = Machine::build_with(&mut world, (at, 1, 1, u64::from(k) + 1), settings)?;
        let joints: Vec<_> = world.joints().collect();
        let locks = Locks::new(&world);
        let movers = (0..).zip(world.bodies()).filter(|&(_, b)| world.mass(b).is_some());
        let movers = movers.filter_map(|(i, b)| Some((b, world.shape(b)?, i))).collect();
        let island = ImplicitIsland::given(&world, coupled, machine.counts);
        let locker = Locker::new(&joints);
        let foot = TieredSpot::new(HotSpot::new(Detail::welded(WELD)));
        let joints = joints.len();
        let pace = Pace::new(u64::from(k), 0);
        Some(Self {
            island,
            machine,
            locks,
            locker,
            movers,
            k,
            gauged: false,
            keeps_pace: false,
            parked: false,
            foot,
            joints,
            pace,
        })
    }

    /// Whether it has been parked for [`RESTED`]: from when its jacks were down, or its shift ended.
    fn rests(&self) -> bool {
        let at = self.pace.at();
        self.parked && at % SHIFT >= RESTED && time_of(at.saturating_sub(RESTED), DT_COUPLED) >= SET_UP
    }

    /// Whether it is lifting now, not parked.
    pub(super) const fn works(&self) -> bool {
        !self.parked
    }

    /// The site's step from tick `steps` on, where one of its own falls due at its end: its operator, its world and its oil;
    /// and the time its locks took, s.
    pub(super) fn step(&mut self, steps: u64) -> f64 {
        self.pace.every(match self.gauged {
            true => 1,
            false if !self.keeps_pace && self.rests() => RESTING,
            false => SLOW,
        });
        let from = self.pace.at();
        let now = steps + 1;
        let Some(h) = self.pace.due(now) else { return 0.0 };
        self.island.set_step(h.value());
        let t = time_of(from, DT_COUPLED);
        // Whether a look falls due in it.
        let looks = now.div_ceil(EVERY) > from.div_ceil(EVERY);
        // Odd ones work the first shift.
        let parked = t >= SET_UP && (u64::from(self.k) + from / SHIFT).is_multiple_of(2);
        let mut standing = Standing { island: &mut self.island, locks: &mut self.locks };
        if looks && parked != self.parked {
            for &(shaft, torque) in self.machine.brakes() {
                standing.brake(shaft, if parked { torque } else { NewtonMeters::ZERO });
            }
            self.parked = parked;
        }
        self.machine.operate(standing.island.net_mut(), t, !self.parked);
        let mut looked = 0.0;
        if looks && t >= SET_UP {
            let start = Instant::now();
            let worked = self.machine.worked(standing.island.net_mut());
            self.locker.work(&mut standing, |j| worked.contains(&j));
            let tier = if self.gauged { SimLod::Full } else { SimLod::Reduced };
            self.locker.look(&mut standing, tier, Seconds::new(4.0 * DT_COUPLED));
            looked = start.elapsed().as_secs_f64();
        }
        let _ = standing.island.carry_on();
        standing.let_go();
        if looks {
            self.foot.set_tier(if self.gauged { SimLod::Full } else { SimLod::Reduced });
            self.foot.sample(Some(Pascals::new(FOOT * self.lift_pressure())));
        }
        looked
    }

    /// The share of its life its boom foot's weld has had.
    pub(super) fn worn(&self) -> f64 {
        self.foot.spot().damage_with_residue()
    }

    /// Its joints locked, and all of them.
    pub(super) fn locked(&self) -> (usize, usize) {
        (self.locks.locked(), self.joints)
    }

    /// The pressure under its boom's lift cylinder's piston, Pa: what a gauge on its test point reads.
    pub(super) fn lift_pressure(&self) -> f64 {
        self.island.coupled().net.potential(self.machine.lift())
    }

    /// One if a body of it is nowhere.
    pub(super) fn faults(&self) -> u64 {
        u64::from(!self.island.is_sound())
    }

    /// Its bodies that can move, with their shapes and places.
    pub(super) fn movers(&self) -> impl Iterator<Item = (BodyId, Shape, Pose)> + '_ {
        self.movers.iter().map(|&(body, shape, i)| {
            let (at, turn) = self.island.solver().body_pose(i);
            (body, shape, Pose::new(at, turn))
        })
    }

    /// The lines its ropes lie on.
    pub(super) fn ropes(&self) -> Vec<Vec<DVec3>> {
        self.island.solver().rope_curves()
    }

    /// Its network's solves that failed and that did not settle.
    pub(super) fn solve_faults(&self) -> (u32, u32) {
        self.island.solve_faults()
    }

    /// Adds it to a hash.
    pub(super) fn mix(&self, h: &mut Hasher) {
        self.island.hash_into(h);
        h.u64(u64::from(self.gauged));
        h.u64(u64::from(self.parked));
        h.f64(self.worn());
    }
}
