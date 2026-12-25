//! The digger with a sorting grapple in its bucket's place, picking stones up and laying them in a row (decisions §897).
//!
//! Two jaws hang from a head, geared together at their pins, and one ram between their upper arms spreads those and shuts the jaws. Nothing else holds a stone:
//! it is carried by the jaws' push on its sides and their steel's friction, so it slips, turns or drops as they let it. The ram's port has a relief valve,
//! which is how hard the grapple can hold, and once its lever is let go the oil shut in behind the counterbalance valves goes on holding.

use std::sync::PoisonError;

use kn_couple_terrain::Boulders;
use kn_couple_traction::Laid;
use kn_math::{DQuat, DVec3};
use kn_physics::{Assembly, BodyDesc, BodyId, CouplingDesc, JointId, JointKind, Material, Part, Pose, Shape, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{MacroMap, World as Ground};
use kn_units::Radians;

use super::build::Frame;
use super::hung::{block, hung, teeth};
use super::machine::{Digger, Gauge};
use crate::Hasher;
use crate::machines::hydrostat::turning;
use crate::rig::Rig;
use crate::save::part;
use crate::scenes::machine::{Act, pinned};
use crate::terrain::Machine;
use crate::terrain::trench::{Carrier, STAND};

/// The head: its size, m, along the tool, along the arm's plane and across, how far from the arm's pin its middle is, and its mass, kg. All of the grapple's
/// figures are estimates of a 20 t digger's from makers' drawings (1.2 t, 1.9 m open at most).
const HEAD: (DVec3, f64, f64) = (DVec3::new(0.5, 0.6, 0.6), 0.35, 250.0);
/// The jaws' pins: how far down the tool, and how far off its line, m.
const PINS: [f64; 2] = [0.55, 0.28];
/// A jaw, m: its plate's length, thickness and width, and how far its lip turns in; and its upper arm's end from its pin, up the tool and outward.
const PLATE: DVec3 = DVec3::new(0.85, 0.05, 0.8);
const LIP: f64 = 0.12;
const ARM: [f64; 2] = [0.25, 0.30];
/// How far a jaw goes from plumb: shut, and open, rad.
const SWING: [f64; 2] = [-0.2, 0.6];
/// The ram: its bore, rod and stroke and its hoses, m.
const RAM: (f64, f64, f64, f64) = (0.09, 0.055, 0.50, 10.0);
/// How far below the arm's pin the lips are, near enough whatever the opening, m.
const LONG: f64 = PINS[0] + PLATE.x - 0.05;
/// How high over a stone he brings the lips, m; how fast he moves there and down, m/s.
const OVER: f64 = 1.0;
const MOVES: f64 = 1.0;
const LOWERS: f64 = 0.4;
/// How near is near enough, m.
const NEAR: f64 = 0.08;
/// How long the ram must stand still for him to take it that the jaws are on the stone, s, and how slow still is, m/s.
const STILL: (f64, f64) = (0.4, 0.004);
/// The share of the boom's load with the stone in the air under which he takes it to stand.
const STANDS: f64 = 0.3;
/// How far apart he lays the stones, m.
const APART: f64 = 1.2;

/// What he is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Doing {
    /// Going over the next stone, the jaws open, or waiting for one.
    #[default]
    Over,
    /// Down beside it.
    Down,
    /// Closing on it.
    Shuts,
    /// Up with it.
    Lifts,
    /// Over to its place in the row.
    Carries,
    /// Setting it down.
    Sets,
    /// Letting go.
    Opens,
    /// Up out of the way.
    Leaves,
}

impl Doing {
    /// What it is called on a panel.
    const fn name(self) -> &'static str {
        match self {
            Self::Over => "over the next stone",
            Self::Down => "down beside it",
            Self::Shuts => "closing on it",
            Self::Lifts => "lifting it",
            Self::Carries => "carrying it to its place",
            Self::Sets => "setting it down",
            Self::Opens => "letting go",
            Self::Leaves => "up out of the way",
        }
    }
}

/// The grapple's steel.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Tool {
    head: BodyId,
    jaws: [BodyId; 2],
    /// The first jaw's pin; the other's is geared to it.
    pin: JointId,
}

/// Where he is in the work.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Job {
    doing: Doing,
    since: f64,
    still: f64,
    /// The stone he is after, and where its middle was when he took hold of it.
    stone: Option<BodyId>,
    middle: DVec3,
    /// What the boom's rams push with the stone in the air, N, taken over a second.
    hangs: f64,
    /// Those he has laid in the row.
    laid: Vec<BodyId>,
}

/// A digger with a grapple.
pub struct Grabber {
    digger: Digger,
    tool: Tool,
    job: Job,
    /// Where the row begins; it goes on along x.
    row: DVec3,
}

/// A jaw on the side `side` of the tool (1 or −1), its pin at `pin` in `world` with the tool turned by `turn`, plumb.
fn jaw(world: &mut World, (pin, turn): (DVec3, DQuat), side: f64, id: u32) -> Option<BodyId> {
    let steel = Material::STEEL;
    let cuboid = |size: DVec3, x: f64, y: f64, turn: DQuat| {
        (Part { shape: Shape::cuboid(size), at: DVec3::new(x, side * y, 0.0), turn }, steel)
    };
    let level = DQuat::IDENTITY;
    let [up, out] = ARM;
    let arm = DVec3::new(libm::hypot(up, out), 0.06, 0.4);
    let parts = [
        cuboid(PLATE, 0.5 * PLATE.x, 0.5 * PLATE.y, level),
        cuboid(DVec3::new(PLATE.y, LIP, PLATE.z), PLATE.x - 0.5 * PLATE.y, -0.5 * LIP, level),
        cuboid(arm, -0.5 * up, 0.5 * out, DQuat::from_rotation_z(-side * libm::atan2(out, up))),
    ];
    let like = BodyDesc::dynamic(Shape::cuboid(PLATE), steel, Pose::new(pin, turn));
    let (body, _) = world.add_assembly(&Assembly::of(&parts)?, &like).ok()?;
    world.set_group(body, id);
    Some(body)
}

/// The grapple for a bucket's place at `at`, in collision group `id`, its jaws plumb; and its ram.
fn tool(world: &mut World, at: Pose, id: u32) -> Option<(Tool, Act)> {
    let hung = hung(at);
    let on = |x: f64, y: f64| hung.transform_point(DVec3::new(x, y, 0.0));
    let head = block(world, HEAD.0, HEAD.2, Pose::new(on(HEAD.1, 0.0), hung.rotation), id)?;
    let axis = hung.rotation * DVec3::Z;
    let [down, off] = PINS;
    let mut jaws = Vec::new();
    for side in [1.0, -1.0] {
        jaws.push(jaw(world, (on(down, side * off), hung.rotation), side, id)?);
    }
    let [one, two] = [*jaws.first()?, *jaws.get(1)?];
    let mut rig = Rig::new(world, id);
    let [shut, open] = SWING;
    let swings = |low: f64, high: f64| JointKind::Hinge { limits: Some([low, high].map(Radians::new)) };
    let pin = rig.joint(swings(shut, open), head, one, on(down, off), axis)?;
    let other = rig.joint(swings(-open, -shut), head, two, on(down, -off), axis)?;
    rig.world.add_coupling(&CouplingDesc { terms: vec![(pin, 1.0), (other, 1.0)] }).ok()?;
    let mut acts = Vec::new();
    let end = |side: f64| on(down - ARM[0], side * (off + ARM[1]));
    // Shut, the arms' ends are farthest apart: the ram is all but out there.
    let wide = |angle: f64| 2.0 * (off + ARM[1] * libm::cos(angle) - ARM[0] * libm::sin(angle));
    let out = RAM.2 - 0.01 - (wide(shut) - wide(0.0));
    pinned(&mut rig, &mut acts, (one, two), (end(1.0), end(-1.0), axis), RAM, out)?;
    Some((Tool { head, jaws: [one, two], pin }, acts.pop()?))
}

impl Grabber {
    /// One numbered `id` standing on `map` where T1's digger stands on its trench along `line`, laying its stones in a row from `row`; its instruments and
    /// levers, and its frame.
    pub(crate) fn new(
        world: &mut World,
        map: &MacroMap,
        (id, line): (u32, f64),
        row: DVec3,
    ) -> Option<(Self, Gauge, Frame)> {
        let made = core::cell::RefCell::new(None);
        let (mut digger, _) = Digger::new(world, map, (id, line), &|world, at| {
            let (tool, act) = tool(world, at, id)?;
            let body = tool.head;
            made.replace(Some((tool, act)));
            Some(body)
        })?;
        let (tool, act) = made.take()?;
        if !digger.oil().grips(&act) {
            return None;
        }
        let (gauge, frame) = digger.shares();
        Some((Self { digger, tool, job: Job::default(), row }, gauge, frame))
    }

    /// The point between the lips.
    fn lips(&self, world: &World) -> Option<DVec3> {
        let head = world.pose(self.tool.head)?;
        Some(head.transform_point(DVec3::X * (LONG - HEAD.1)))
    }

    /// Where the next stone of the row goes, on the ground.
    fn place(&self) -> DVec3 {
        let n = u32::try_from(self.job.laid.len()).unwrap_or(0);
        self.row + DVec3::X * (APART * f64::from(n))
    }

    /// His part of a step of `h` s: where he takes the grapple, and its lever.
    fn works(&mut self, world: &World, h: f64) -> f64 {
        let Some(lips) = self.lips(world) else { return 0.0 };
        self.job.since += h;
        let (angle, rate) = turning(world, self.tool.pin);
        let moves = rate.abs() * libm::hypot(ARM[0], ARM[1]) > STILL.1;
        self.job.still = if moves { 0.0 } else { self.job.still + h };
        // The stone's middle where he takes it, and in the row.
        let there = self.job.middle;
        let (to, high) = (self.place().with_y(there.y + 0.01), self.job.middle + DVec3::Y * OVER);
        let up = to + DVec3::Y * OVER;
        let (at, speed, lever) = match self.job.doing {
            Doing::Over => (high, MOVES, -1.0),
            Doing::Down => (there, LOWERS, -1.0),
            Doing::Shuts => (there, 0.0, 1.0),
            Doing::Lifts => (high, LOWERS, 0.3),
            Doing::Carries => (up, MOVES, 0.0),
            Doing::Sets => (to, LOWERS, 0.0),
            Doing::Opens => (to, 0.0, -1.0),
            Doing::Leaves => (up, MOVES, -1.0),
        };
        let there = (lips - at).length() < NEAR;
        let boom: f64 = self.digger.oil().forces().iter().take(2).sum();
        if self.job.doing == Doing::Carries {
            self.job.hangs += (boom - self.job.hangs) * h;
        }
        let next = match self.job.doing {
            Doing::Over if self.job.stone.is_some() && there && angle > SWING[1] - 0.1 => Doing::Down,
            Doing::Down if there => Doing::Shuts,
            Doing::Shuts if self.job.since > 0.5 && self.job.still > STILL.0 => Doing::Lifts,
            Doing::Lifts if there => Doing::Carries,
            Doing::Carries if there => Doing::Sets,
            // It stands on the ground once the arm carries it no more.
            Doing::Sets if there || boom < STANDS * self.job.hangs => Doing::Opens,
            Doing::Opens if angle > SWING[1] - 0.1 => Doing::Leaves,
            Doing::Leaves if there => {
                self.job.laid.extend(self.job.stone.take());
                Doing::Over
            }
            as_was => as_was,
        };
        if next != self.job.doing {
            (self.job.doing, self.job.since, self.job.still) = (next, 0.0, 0.0);
        }
        let idle = self.job.stone.is_none();
        self.digger.peck((teeth(at, LONG), if idle { 0.0 } else { speed }), None);
        lever
    }
}

impl Machine for Grabber {
    fn paved(&mut self, _: &mut World, laid: &Laid) {
        self.digger.paved(laid);
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        let own = self.works(world, h);
        let hands = self.digger.shares().0.lock().unwrap_or_else(PoisonError::into_inner).hands;
        self.digger.oil().jaws(hands.map_or(own, |h| h.pedal));
        self.digger.prepare(world, ground, STAND);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.digger.tell(world, ground));
        self.digger.rest(world);
    }

    fn breaks(&mut self, world: &mut World, stones: &mut Boulders) {
        let Some(lips) = self.lips(world) else { return };
        if self.job.stone.is_none() {
            let far = |at: DVec3| (at - lips).with_y(0.0).length();
            let next = stones
                .standing(world)
                .filter(|(b, ..)| !self.job.laid.contains(b))
                .min_by(|a, b| far(a.2).total_cmp(&far(b.2)));
            self.job.stone = next.map(|(b, ..)| b);
            self.job.middle = self.job.stone.and_then(|b| world.pose(b)).map_or(self.job.middle, |p| p.position);
        }
    }

    fn fill(&mut self, _: &mut World, _: u32, _: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        self.digger.show(world, out);
    }

    fn describe(&self) -> String {
        format!(
            "digger with a grapple: {}, {} stones laid; {}",
            self.job.doing.name(),
            self.job.laid.len(),
            self.digger.describe()
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.digger.save_state()?, &self.tool, &self.job), "a digger's grapple")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (digger, tool, job): (Vec<u8>, Tool, Job) = part::read(bytes, "a digger's grapple")?;
        self.digger.load_state(&digger)?;
        (self.tool, self.job) = (tool, job);
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        self.digger.hash(h);
        h.f64(self.job.since);
        h.f64(self.job.still);
    }
}
