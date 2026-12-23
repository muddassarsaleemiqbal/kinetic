//! Logs that a flood brings down to a low bridge (`air-water-hydro.md` §2.5, bench 5): a river 12 m wide, and a deck on one pier in its middle a hand's breadth over the water. Each log is a body
//! in the stream ([`kn_couple_air_water::HullBody`]). The long ones come athwart, lodge on the pier and the banks, and stop those that come after. What holds logs back holds the water back too: it stands
//! up behind them until its own weight pushes them on as hard as the stream does. `act` takes the pier away, and the logs go through.

use kn_couple_air_water::{HullBody, Swell};
use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, PascalSeconds,
};
use kn_water_surface::{Raft, Stream};

use super::boat::GRAVITY;
use super::fleet::{PER_FRAME, STEPS};

/// The river: its width and depth, m, and how fast it runs in its middle, m/s.
const RIVER: [f64; 3] = [12.0, 2.0, 2.0];
/// Where the logs come in and go out, m along it.
const RUN: [f64; 2] = [-24.0, 18.0];
/// The deck's underside over the water, m, how thick it is and how wide along the river; the pier, along it and across.
const DECK: DVec3 = DVec3::new(4.0, 0.4, 0.35);
const PIER: [f64; 2] = [3.0, 0.8];
/// How many logs come, how often, s, how long they are, m, and how thick.
const LOGS: u32 = 24;
const EVERY: f64 = 2.5;
const LONG: [f64; 2] = [3.5, 8.0];
const THICK: [f64; 2] = [0.28, 0.44];
/// Wet spruce, kg/m³, water, and its viscosity, Pa·s.
const GREEN: f64 = 700.0;
const WATER: f64 = 1_000.0;
const VISCOUS: PascalSeconds = PascalSeconds::new(1.3e-3);
/// A round log's drag across the stream, and what of the stream's speed one leaves for the next that lies in its lee (an estimate for logs that touch).
const DRAG: f64 = 1.1;
const LEAVES: f64 = 0.6;
/// How far down the river that lee reaches, m.
const LEE: f64 = 3.0;
/// How quickly the water behind them finds its level, s.
const FILLS: f64 = 4.0;

/// A log in the river.
struct Log {
    hull: HullBody,
    /// Its length and its thickness, m.
    size: [f64; 2],
    /// Where it lies, which way, and how fast it goes, as the last frame left it.
    lies: (DVec3, DVec3, DVec3),
    /// What of the stream reaches it.
    share: f64,
}

/// The river, its bridge and its logs.
pub struct Logjam {
    world: World,
    logs: Vec<Log>,
    pier: bool,
    clock: u32,
    /// How many have come in, and how many have gone out below.
    sent: u32,
    gone: u32,
    /// How far the water stands up behind them, m, and what holds it, N.
    stands: f64,
    drags: f64,
}

/// How the river gets on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jam {
    /// How many logs have come, how many lie held, and how many have gone through.
    pub logs: [u32; 3],
    /// How far the water stands up behind them, m.
    pub stands: f64,
    /// What they hold of the stream's push, N, and what the design rule for a raft as big gives.
    pub drags: [f64; 2],
    /// Whether the bridge has its pier.
    pub pier: bool,
}

impl Default for Logjam {
    fn default() -> Self {
        Self::new(true)
    }
}

impl Logjam {
    /// The river's reach along `x` and across, m: from, how far.
    pub const REACH: ([f64; 2], [f64; 2]) = ([RUN[0] - 4.0, -0.5 * RIVER[0]], [RUN[1] - RUN[0] + 8.0, RIVER[0]]);

    /// The bridge, on its `pier` or without, before the first log comes.
    #[must_use]
    pub fn new(pier: bool) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let [wide, deep, _] = RIVER;
        let earth = Material { density: KilogramsPerCubicMeter::new(700.0), ..Material::CONCRETE };
        let (long, middle) = (RUN[1] - RUN[0] + 8.0, 0.5 * (RUN[0] + RUN[1]));
        let mut fixed = |size: DVec3, at: DVec3, of: Material| {
            let _ = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), of, Pose::at(at)));
        };
        for side in [-1.0, 1.0] {
            let bank = DVec3::new(long, deep + 0.6, 1.6);
            fixed(bank, DVec3::new(middle, 0.3 - 0.5 * deep, side * (0.5 * wide + 0.8)), earth);
        }
        fixed(DVec3::new(long, 1.0, wide), DVec3::new(middle, -deep - 0.5, 0.0), earth);
        let DVec3 { x: along, y: thick, z: over } = DECK;
        fixed(DVec3::new(along, thick, wide + 2.0), DVec3::new(0.0, over + 0.5 * thick, 0.0), Material::CONCRETE);
        if pier {
            let tall = deep + over;
            fixed(DVec3::new(PIER[0], tall, PIER[1]), DVec3::Y * (over - 0.5 * tall), Material::CONCRETE);
        }
        Self { world, logs: Vec::new(), pier, clock: 0, sent: 0, gone: 0, stands: 0.0, drags: 0.0 }
    }

    /// The same flood on the bridge without its pier, and with it again.
    pub fn act(&mut self) {
        *self = Self::new(!self.pier);
    }

    /// The next log, let go at the top of the reach: its size, its place and its heading follow from its number.
    fn send(&mut self) {
        let n = f64::from(self.sent);
        self.sent += 1;
        let pick = |by: f64| libm::fmod((n + 0.5) * by, 1.0);
        let [long, thick] = [(LONG, 0.618_034), (THICK, 0.414_214)].map(|([a, b], by)| a + (b - a) * pick(by));
        let turn = (pick(0.732_051) - 0.5) * 2.4;
        let clear = 0.5 * RIVER[0] - 0.5 * long * det::sin(turn).abs() - 0.3;
        let at = DVec3::new(RUN[0], 0.1, clear * (2.0 * pick(0.302_776) - 1.0));
        let shape = Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(0.5 * thick) };
        let wood = Material { density: KilogramsPerCubicMeter::new(GREEN), ..Material::WOOD };
        let mut desc = BodyDesc::dynamic(shape, wood, Pose::new(at, DQuat::from_rotation_y(turn)));
        desc.velocity = Self::stream(at);
        let Ok(body) = self.world.add_body(&desc) else { return };
        let volume = core::f64::consts::FRAC_PI_4 * thick * thick * long;
        let floating = CubicMeters::new(volume * GREEN / WATER);
        let water = (KilogramsPerCubicMeter::new(WATER), MetersPerSecondSquared::new(GRAVITY));
        let Some(shell) = round(long, thick) else { return };
        let hull = HullBody::estimated(body, shell, floating, water).dragged(VISCOUS);
        self.logs.push(Log { hull, size: [long, thick], lies: (at, DVec3::X, desc.velocity), share: 1.0 });
    }

    /// The river's own flow at `p`: fastest in its middle, by the seventh root of the way to the bank.
    fn stream(p: DVec3) -> DVec3 {
        let out = (1.0 - 2.0 * p.z.abs() / RIVER[0]).clamp(0.0, 1.0);
        DVec3::X * (RIVER[2] * det::pow(out, 1.0 / 7.0))
    }

    /// The water's height at `x`, m: it falls from what stands up behind the logs over the length of the bridge.
    #[must_use]
    pub fn surface(&self, x: f64) -> f64 {
        Self::level(self.stands, x)
    }

    fn level(stands: f64, x: f64) -> f64 {
        let t = ((x + 0.5 * PIER[0]) / PIER[0]).clamp(0.0, 1.0);
        stands * (1.0 - t * t * (3.0 - 2.0 * t))
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let seconds = f64::from(self.clock) / 60.0;
        if self.sent < LOGS && seconds >= EVERY * f64::from(self.sent) {
            self.send();
        }
        self.clock += 1;
        self.reads();
        let stands = self.stands;
        let surface = |p: DVec3| Meters::new(Self::level(stands, p.x));
        let dt = 1.0 / f64::from(STEPS);
        for _ in 0..PER_FRAME {
            for log in &mut self.logs {
                let share = log.share;
                let swell = Swell::under(&log.hull, &self.world, 0.0, |p| (0.0, Self::stream(p) * share));
                let _ = log.hull.load_in(&mut self.world, KilogramsPerCubicMeter::new(WATER), &surface, swell);
            }
            self.world.step();
            // The water that they hold back stands up until its weight pushes as hard as they drag: `ρ g W y Δy = F`.
            let [wide, deep, _] = RIVER;
            let goal = self.drags / (WATER * GRAVITY * wide * deep);
            self.stands += (goal - self.stands) * (dt / FILLS);
        }
        let world = &mut self.world;
        let before = self.logs.len();
        self.logs.retain(|log| {
            let through = world.pose(log.hull.body).is_none_or(|p| p.position.x > RUN[1]);
            if through {
                let _ = world.remove_body(log.hull.body);
            }
            !through
        });
        self.gone += u32::try_from(before - self.logs.len()).unwrap_or(0);
    }

    /// Where the logs lie, what of the stream reaches each past those above it, and what they hold of it.
    fn reads(&mut self) {
        for log in &mut self.logs {
            if let (Some(pose), Some((v, _))) = (self.world.pose(log.hull.body), self.world.velocity(log.hull.body)) {
                log.lies = (pose.position, pose.rotation * DVec3::X, v);
            }
        }
        // Each one's place along the river and what it takes up across it.
        let spans: Vec<(f64, f64, f64)> = self
            .logs
            .iter()
            .map(|log| (log.lies.0.x, log.lies.0.z, 0.5 * log.size[0] * log.lies.1.z.abs() + 0.5 * log.size[1]))
            .collect();
        self.drags = 0.0;
        for (log, &(x, z, half)) in self.logs.iter_mut().zip(&spans) {
            let lee = |&(above, middle, reach): &(f64, f64, f64)| {
                let near = x - above;
                if near <= 0.01 || near > LEE {
                    return 1.0;
                }
                let covers = ((z + half).min(middle + reach) - (z - half).max(middle - reach)).max(0.0) / (2.0 * half);
                1.0 - (1.0 - LEAVES) * covers * (1.0 - near / LEE)
            };
            log.share = spans.iter().map(lee).product();
            let past = (Self::stream(log.lies.0) * log.share - log.lies.2).x.max(0.0);
            self.drags += 0.5 * DRAG * WATER * past * past * 2.0 * half * log.size[1];
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Whether `body` is a log.
    #[must_use]
    pub fn is_log(&self, body: BodyId) -> bool {
        self.logs.iter().any(|log| log.hull.body == body)
    }

    /// How the river gets on.
    #[must_use]
    pub fn reading(&self) -> Jam {
        let held: Vec<&Log> = self.logs.iter().filter(|log| log.lies.2.x < 0.2 * RIVER[2]).collect();
        let out =
            |side: f64| held.iter().map(|l| side * l.lies.0.z + 0.5 * l.size[0] * l.lies.1.z.abs()).fold(0.0, f64::max);
        let raft = Raft {
            wide: Meters::new((out(1.0) + out(-1.0)).min(RIVER[0])),
            long: Meters::ZERO,
            thick: Meters::new(held.iter().map(|l| l.size[1]).fold(0.0, f64::max)),
        };
        let mean = MetersPerSecond::new(RIVER[2] * 7.0 / 8.0);
        let stream = Stream { depth: Meters::new(RIVER[1]), speed: mean, grain: Meters::new(0.002) };
        let rule: Newtons = raft.drags(&stream);
        Jam {
            logs: [self.sent, u32::try_from(held.len()).unwrap_or(0), self.gone],
            stands: self.stands,
            drags: [self.drags, rule.value()],
            pier: self.pier,
        }
    }
}

/// The shell of a log `long` and `thick` across, along its own x: ten staves.
fn round(long: f64, thick: f64) -> Option<HydroMesh> {
    const STAVES: usize = 10;
    let ring = |x: f64| {
        (0..10_u32).map(move |i| {
            let (sin, cos) = det::sin_cos(core::f64::consts::TAU * f64::from(i) / 10.0);
            DVec3::new(x, 0.5 * thick * cos, 0.5 * thick * sin)
        })
    };
    let vertices: Vec<DVec3> = ring(-0.5 * long).chain(ring(0.5 * long)).collect();
    let mut triangles = Vec::new();
    for i in 0..STAVES {
        let j = (i + 1) % STAVES;
        triangles.extend([[i, i + STAVES, j + STAVES], [i, j + STAVES, j]]);
    }
    for i in 1..STAVES - 1 {
        triangles.extend([[0, i, i + 1], [STAVES, STAVES + i + 1, STAVES + i]]);
    }
    let flipped = |t: &[usize; 3]| [t[0], t[2], t[1]];
    HydroMesh::new(vertices.clone(), triangles.clone())
        .or_else(|_| HydroMesh::new(vertices, triangles.iter().map(flipped).collect()))
        .ok()
}

#[cfg(test)]
mod tests {
    use super::{Jam, LOGS, Logjam};

    fn after(pier: bool, seconds: u32) -> Jam {
        let mut river = Logjam::new(pier);
        for f in 0..60 * seconds {
            river.frame();
            if f % 1_200 == 1_199 {
                println!("{:.3?}", river.reading());
            }
        }
        river.reading()
    }

    /// With a pier in its middle the bridge has stopped a good part of the logs, and the water stands up behind them; without one they have all gone under it.
    #[test]
    fn a_pier_stops_the_logs_and_the_logs_the_water() {
        let (with, without) = (after(true, 100), after(false, 100));
        assert!(with.logs[1] > LOGS / 3 && with.stands > 0.02, "{with:?}");
        assert!(without.logs[2] == LOGS && without.stands < 0.01, "{without:?}");
    }
}
