//! The digger with a hydraulic breaker in its bucket's place, breaking the big stones that lie round it (`terrain.md` §3.9; decisions §896).
//!
//! Its chisel is a body of its own, free to slide a hand's breadth out of the housing. Set down on a stone it is pushed home, and only then does the breaker
//! strike ([`HydraulicHammer::press`](kn_net::fluid::HydraulicHammer::press)): so it has to be leaned on. Its operator lowers the arm until the boom's rams
//! carry nothing, and the arm's own weight stands on the stone, as a breaker's makers ask; more would lift the machine.
//!
//! The piston is thrown down by a push that the housing takes upward, so each blow gives the chisel its momentum and lifts the arm by as much, over the time
//! of the piston's fall. What a blow does to the stone is [`Boulders::peck`]'s: a stone that breaks lets the chisel through, and he goes on to the next.

use std::sync::PoisonError;

use kn_couple_terrain::{Boulders, Rest};
use kn_couple_traction::Laid;
use kn_math::DVec3;
use kn_net::fluid::BreakerSpec;
use kn_physics::{BodyId, JointDesc, JointId, JointKind, JointMotion, Pose, Shape, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{MacroMap, World as Ground};
use kn_units::{Joules, Meters};

use super::build::Frame;
use super::hung::{block, hung, teeth};
use super::machine::{Digger, Gauge, Hands};
use crate::Hasher;
use crate::save::part;
use crate::terrain::Machine;
use crate::terrain::trench::{Carrier, STAND};

/// The breaker, and where along its axis its housing begins and ends, from the arm's pin, m; the housing's width; its chisel's length, and how far that stands
/// out of the housing pushed home and slides out of it hanging (estimates of an 1,800 kg breaker's from makers' drawings).
const SPEC: BreakerSpec = BreakerSpec::HEAVY;
const HOUSING: [f64; 2] = [0.1, 1.8];
const WIDE: f64 = 0.5;
const CHISEL: f64 = 1.3;
const OUT: f64 = 0.65;
const SLIDES: f64 = 0.1;
/// Steel, kg/m³.
const STEEL: f64 = 7_850.0;
/// How far home the chisel must be for the piston to reach it, m.
const HOME: f64 = 0.03;
/// Its piston's speed as it strikes, m/s, and how long it falls, s (Giuffrida and Laforgia, "Modelling and simulation of a hydraulic breaker", Int. J. Fluid
/// Power 6(2), 2005: 9.3 m/s measured, and 3 strokes over that speed; this one's stroke 0.12 m, twice as large in every way).
const STRIKES: f64 = 9.3;
const FALLS: f64 = 0.04;
/// How high over a stone he brings the chisel, m, and how fast he moves it there and down, m/s.
const OVER: f64 = 0.5;
const MOVES: f64 = 1.0;
const LOWERS: f64 = 0.4;
/// How near over the stone's middle is good enough, m.
const NEAR: f64 = 0.1;
/// The boom's lever at most as he leans on the chisel, of its whole way.
const LEANS: f64 = 0.2;
/// How long he works one place, s, and how long he goes on with the chisel on nothing.
const PLACE: f64 = 30.0;
const NOTHING: f64 = 1.0;
/// The smallest stone he breaks, m: less goes in the bucket.
const WORTH: f64 = 0.4;

/// What he is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Doing {
    /// Going over the next stone, or waiting for one.
    #[default]
    Over,
    /// Setting the chisel down on it.
    Down,
    /// Breaking.
    Breaks,
    /// Up again.
    Up,
}

impl Doing {
    /// What it is called on a panel.
    const fn name(self) -> &'static str {
        match self {
            Self::Over => "over the next stone",
            Self::Down => "setting its chisel down",
            Self::Breaks => "breaking",
            Self::Up => "up again",
        }
    }
}

/// The breaker's steel.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Tool {
    housing: BodyId,
    chisel: BodyId,
    slide: JointId,
    /// The chisel on the ground.
    foot: Rest,
}

/// Where he is in the work.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Job {
    doing: Doing,
    /// The stone's top he is at, world, and whether there is a stone.
    top: DVec3,
    any: bool,
    /// How long he has been at this, s, and how long the chisel has stood on nothing.
    since: f64,
    idle: f64,
    /// The boom's rams' push with the breaker hanging, N.
    hangs: f64,
    /// The blows of the last step and each one's energy, J; and what is left of the last one's push on the housing: N, and s.
    blow: (u32, f64),
    kick: (f64, f64),
    /// All the blows that fell on a stone, all that did not, and the stones broken.
    tally: [u32; 3],
}

/// A digger with a breaker.
pub struct Pecker {
    digger: Digger,
    tool: Tool,
    job: Job,
}

/// The breaker for a bucket's place at `at`, in collision group `id`.
fn tool(world: &mut World, at: Pose, id: u32) -> Option<Tool> {
    let hung = hung(at);
    let on = |x: f64| Pose::new(hung.transform_point(DVec3::X * x), hung.rotation);
    let across = SPEC.tool.value() * 0.886;
    let steel = STEEL * across * across * CHISEL;
    let [from, to] = HOUSING;
    let housing =
        block(world, DVec3::new(to - from, WIDE, WIDE), SPEC.mass.value() - steel, on(0.5 * (from + to)), id)?;
    let size = DVec3::new(CHISEL, across, across);
    let middle = to + OUT - 0.5 * CHISEL;
    let chisel = block(world, size, steel, on(middle), id)?;
    let limits = Some([Meters::ZERO, Meters::new(SLIDES)]);
    let anchor = DVec3::X * (middle - 0.5 * (from + to));
    let slide = JointDesc::new(JointKind::Slider { limits }, anchor, DVec3::ZERO, DVec3::X);
    let slide = world.add_joint(housing, chisel, &slide).ok()?;
    let foot = Rest::new(chisel, Shape::cuboid(size), 0.6)?;
    Some(Tool { housing, chisel, slide, foot })
}

impl Tool {
    /// The chisel's point, and which way it strikes.
    fn point(&self, world: &World) -> Option<(DVec3, DVec3)> {
        let pose = world.pose(self.chisel)?;
        Some((pose.transform_point(DVec3::X * (0.5 * CHISEL)), pose.rotation * DVec3::X))
    }

    /// Whether the chisel is pushed home.
    fn home(&self, world: &World) -> bool {
        matches!(world.joint_motion(self.slide), Some(JointMotion::Sliding { travel, .. }) if travel.value() < HOME)
    }
}

impl Pecker {
    /// One numbered `id` standing on `map` where T1's digger stands on its trench along `line`; its instruments and levers, and its frame.
    pub(crate) fn new(world: &mut World, map: &MacroMap, (id, line): (u32, f64)) -> Option<(Self, Gauge, Frame)> {
        let made = core::cell::RefCell::new(None);
        let (mut digger, _) = Digger::new(world, map, (id, line), &|world, at| {
            let tool = tool(world, at, id)?;
            let body = tool.housing;
            made.replace(Some(tool));
            Some(body)
        })?;
        digger.fit(SPEC);
        let (gauge, frame) = digger.shares();
        Some((Self { digger, tool: made.take()?, job: Job::default() }, gauge, frame))
    }

    /// Where his bucket's teeth would be with the chisel's point `up` over the stone's top, the breaker plumb and its chisel pushed home.
    fn teeth(&self, up: f64) -> DVec3 {
        teeth(self.job.top + DVec3::Y * up, HOUSING[1] + OUT)
    }

    /// His part of a step of `h` s: where he takes the breaker, or how he leans on it.
    fn works(&mut self, world: &World, h: f64) {
        let Some((point, _)) = self.tool.point(world) else { return };
        let home = self.tool.home(world);
        self.job.since += h;
        let off = point - self.job.top;
        let beside = libm::hypot(off.x, off.z);
        let next = match self.job.doing {
            Doing::Over if self.job.any && beside < NEAR && (off.y - OVER + SLIDES).abs() < NEAR => Doing::Down,
            Doing::Down if home => Doing::Breaks,
            Doing::Down if self.job.since > 10.0 => Doing::Up,
            Doing::Breaks if self.job.since > PLACE || self.job.idle > NOTHING => Doing::Up,
            Doing::Up if self.job.since > 1.5 => Doing::Over,
            as_was => as_was,
        };
        if next != self.job.doing {
            (self.job.doing, self.job.since, self.job.idle) = (next, 0.0, 0.0);
            // The next stone is chosen as he looks round, coming up.
            self.job.any &= next != Doing::Up;
        }
        let rams = self.digger.oil().forces();
        let boom: f64 = rams.iter().take(2).sum();
        let felt = match self.job.doing {
            Doing::Down => {
                self.job.hangs = if home { self.job.hangs } else { boom };
                None
            }
            Doing::Breaks => {
                self.job.idle = if home { self.job.idle } else { self.job.idle + h };
                let lean = -LEANS * (boom / self.job.hangs.max(1.0)).clamp(-1.0, 1.0);
                Some(Hands { arm: [0.0, lean, 0.0, 0.0], ..Hands::default() })
            }
            Doing::Up => Some(Hands { arm: [0.0, 0.5, 0.0, 0.0], ..Hands::default() }),
            Doing::Over => None,
        };
        let (up, speed) = if self.job.doing == Doing::Down { (-0.2, LOWERS) } else { (OVER, MOVES) };
        let speed = if self.job.any { speed } else { 0.0 };
        self.digger.peck((self.teeth(up), speed), felt);
    }

    /// What the last blow has still to give: its momentum to the chisel at once, and the push that threw the piston to the housing.
    fn kick(&mut self, world: &mut World, h: f64) {
        let (Some((point, way)), Some(housing)) = (self.tool.point(world), world.pose(self.tool.housing)) else {
            return;
        };
        let (n, energy) = self.job.blow;
        if n > 0 {
            let given = f64::from(n) * 2.0 * energy / STRIKES;
            world.apply_force(self.tool.chisel, way * (given / h), point - way * CHISEL);
            self.job.kick = (given / FALLS, FALLS);
        }
        let (push, left) = self.job.kick;
        if left > 0.0 {
            world.apply_force(self.tool.housing, way * (-push * (left / h).min(1.0)), housing.position);
            self.job.kick.1 = left - h;
        }
    }
}

impl Machine for Pecker {
    fn paved(&mut self, _: &mut World, laid: &Laid) {
        self.digger.paved(laid);
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        self.works(world, h);
        let hands = self.digger.shares().0.lock().unwrap_or_else(PoisonError::into_inner).hands;
        let pedal = hands.map_or(self.job.doing == Doing::Breaks, |h| h.pedal > 0.0);
        let home = self.tool.home(world);
        self.digger.oil().hammers(pedal, home);
        self.digger.prepare(world, ground, STAND);
        let _ = self.tool.foot.prepare(world, ground);
        self.kick(world, h);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.digger.tell(world, ground));
        self.digger.rest(world);
        self.job.blow = self.digger.oil().hammer().map_or((0, 0.0), |b| (b.struck().0, b.struck().1.value()));
    }

    fn breaks(&mut self, world: &mut World, stones: &mut Boulders) {
        let Some((point, _)) = self.tool.point(world) else { return };
        for _ in 0..self.job.blow.0 {
            let (on, pieces) = stones.peck(world, point, (Joules::new(self.job.blow.1), SPEC.tool));
            let [hit, missed, broken] = &mut self.job.tally;
            *hit += u32::from(on);
            *missed += u32::from(!on);
            if !pieces.is_empty() {
                *broken += 1;
                (self.job.doing, self.job.since, self.job.any) = (Doing::Up, 0.0, false);
            }
        }
        if !self.job.any {
            // The nearest that is worth it.
            let far = |top: DVec3| (top - point).with_y(0.0).length();
            let next = stones
                .standing(world)
                .filter(|(_, size, _)| size.value() >= WORTH)
                .min_by(|a, b| far(a.2).total_cmp(&far(b.2)));
            if let Some((_, _, top)) = next {
                (self.job.top, self.job.any) = (top, true);
            }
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
        let ([hit, missed, broken], doing) = (self.job.tally, self.job.doing.name());
        format!(
            "digger with a breaker: {doing}, {hit} blows on stone, {missed} on none, {broken} stones broken; {}",
            self.digger.describe()
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.digger.save_state()?, &self.tool, self.job), "a digger's breaker")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (digger, tool, job): (Vec<u8>, Tool, Job) = part::read(bytes, "a digger's breaker")?;
        self.digger.load_state(&digger)?;
        (self.tool, self.job) = (tool, job);
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        self.digger.hash(h);
        self.job.tally.iter().for_each(|&n| h.u64(u64::from(n)));
        h.f64(self.job.since);
    }
}
