//! Coming alongside (`docs/catalogue/marine.md`, `mooring_fitting`): the 8 t workboat of [`super::boat`] set down onto a quay by a breeze, on three
//! air-filled fenders, and then on her lines.
//!
//! What her fenders take is her way and the water's that moves with her, so a boat that comes in at a walk's quarter lies quietly, and one that
//! comes in fast squeezes them flat and strikes the quay with her side. Made fast, she surges on her lines as a ship goes by, and lines left
//! slack let her gather way first, and the snatch at their end tears a cleat out of her deck.

use kn_couple_air_water::{Fender, Held, Line, Swell};
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{Meters, Newtons, Pascals, Seconds};

use super::boat::{Boat, Class, GRAVITY};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::seen::Seen;
use super::slipway::hull;

/// The quay's face, m from the middle of the basin, its height over the water and its length, m.
const QUAY: [f64; 3] = [6.0, 1.2, 40.0];
/// How fast she comes in: as she should, and too fast, m/s.
const COMES: [f64; 2] = [0.25, 2.2];
/// Her fenders: where along her they hang, m, how high, their diameter and length, m, and the air in them, Pa.
const ALONG: [f64; 3] = [-4.0, -0.5, 2.6];
const FENDER: ([f64; 3], f64) = ([-0.15, 0.2, 0.6], 1.4e4);
/// Her lines: 12 mm nylon, N, and what her deck holds a cleat with, N: screwed to a thin deck with no pad under it (estimate).
const LINES: [f64; 2] = [2.94e4, 9.0e3];
/// How far along the quay from her cleats her lines lead, m, and their slack hauled in by hand and left out, m.
const LEADS: f64 = 6.0;
const SLACK: [f64; 2] = [0.05, 1.5];
/// Her cleats, bow and stern, m.
const CLEATS: [DVec3; 2] = [DVec3::new(4.2, 0.85, 1.0), DVec3::new(-3.9, 0.85, 1.4)];
/// The breeze that sets her on: its push on her side, N.
const BREEZE: f64 = 250.0;
/// The passing ship's drawdown: how hard it moves the water along the quay, m/s, and for how long each way, s.
const SHIP: [f64; 2] = [1.1, 9.0];

/// What happens to her.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Berthing {
    /// She comes in as she should.
    #[default]
    Gently,
    /// She is made fast, and a ship goes by.
    Passed,
    /// The same on lines left slack.
    Slack,
    /// She comes in too fast.
    Fast,
}

/// How she lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Berthed {
    /// How far her side is off the quay, m, and how fast she closes, m/s.
    pub off: [f64; 2],
    /// How far each fender is squeezed, m.
    pub squeezed: [f64; 3],
    /// What each line pulls, N, the most it has, and how it is.
    pub lines: [([f64; 2], Held); 2],
    /// The hardest that her side has struck the quay, N.
    pub struck: f64,
    /// How far she has surged along the quay, m.
    pub surged: f64,
}

/// The bench.
pub struct Alongside {
    scene: Scene,
    boat: Option<Boat>,
    quay: Option<BodyId>,
    fenders: [Fender; 3],
    lines: Vec<(Line, [f64; 2])>,
    /// What happens to her.
    pub berthing: Berthing,
    since: f64,
    squeezed: [f64; 3],
    struck: f64,
}

impl Default for Alongside {
    fn default() -> Self {
        Self::new(Berthing::Gently)
    }
}

impl Alongside {
    /// Her about to come in, or made fast.
    #[must_use]
    pub fn new(berthing: Berthing) -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let [face, high, long] = QUAY;
        let wall = Shape::cuboid(DVec3::new(long, high + 4.0, 4.0));
        let at = Pose::at(DVec3::new(0.0, 0.5 * high - 2.0, face + 2.0));
        let quay = world.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, at)).ok();
        let class = Class::Workboat;
        let (half, stands) = (0.5 * class.size().z, FENDER.0[1]);
        let fast = matches!(berthing, Berthing::Passed | Berthing::Slack);
        let off = if fast { 0.9 * stands } else { stands + 1.2 };
        let mut boat = Boat::launch(world, class, DVec3::Z * (face - half - off), 0.0, false).ok();
        if let Some(boat) = &mut boat {
            boat.drives.clear();
            let comes = match berthing {
                Berthing::Gently => COMES[0],
                Berthing::Fast => COMES[1],
                _ => 0.0,
            };
            // Her own bows, not a box's corners.
            if let Some(made) = hull(world, boat.body()) {
                let _ = world.reshape(boat.body(), &made);
            }
            if let Some(pose) = world.pose(boat.body()) {
                let _ = world.teleport(boat.body(), pose, DVec3::Z * comes, DVec3::ZERO);
            }
        }
        let fenders = ALONG.map(|x| Fender {
            at: DVec3::new(x, FENDER.0[0], half),
            size: [FENDER.0[1], FENDER.0[2]].map(Meters::new),
            blown: Pascals::new(FENDER.1),
        });
        let lines = if fast {
            let place = boat.as_ref().and_then(|b| world.pose(b.body())).unwrap_or(Pose::at(DVec3::ZERO));
            let slack = if berthing == Berthing::Slack { SLACK[1] } else { SLACK[0] };
            CLEATS.into_iter().map(|cleat| (made(&place, cleat, slack), [0.0; 2])).collect()
        } else {
            Vec::new()
        };
        Self { scene, boat, quay, fenders, lines, berthing, since: 0.0, squeezed: [0.0; 3], struck: 0.0 }
    }

    /// The bench's one act: the next thing that happens to her.
    pub fn act(&mut self) {
        *self = Self::new(match self.berthing {
            Berthing::Gently => Berthing::Passed,
            Berthing::Passed => Berthing::Slack,
            Berthing::Slack => Berthing::Fast,
            Berthing::Fast => Berthing::Gently,
        });
    }

    /// The water along the quay as the ship goes by, ahead of her one way and along her side back: how fast it runs, m/s, and how it slopes
    /// that way to be driven so, `−U̇ / g`.
    fn drawn(&self) -> (f64, f64) {
        let [speed, long] = SHIP;
        let goes = matches!(self.berthing, Berthing::Passed | Berthing::Slack)
            && (2.0..2.0 + 2.0 * long).contains(&self.since);
        let phase = (self.since - 2.0) / long * core::f64::consts::PI;
        if goes {
            let quickens = speed * core::f64::consts::PI / long * det::cos(phase);
            (speed * det::sin(phase), -quickens / GRAVITY)
        } else {
            (0.0, 0.0)
        }
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        for _ in 0..PER_FRAME {
            let (runs, slope) = self.drawn();
            let swell = Swell { current: DVec3::X * runs, ..Swell::CALM };
            self.since += dt.value();
            let world = &mut self.scene.world;
            let Some(boat) = &mut self.boat else { return };
            let _ = boat.load(world, &|p: DVec3| Meters::new(slope * p.x), swell, dt);
            let body = boat.body();
            if let Some(pose) = world.pose(body) {
                world.apply_force(body, DVec3::Z * BREEZE, pose.position);
            }
            let wall = (DVec3::Z * QUAY[0], DVec3::NEG_Z);
            for (fender, squeezed) in self.fenders.iter().zip(&mut self.squeezed) {
                *squeezed = fender.press(world, body, wall).value();
            }
            for (line, pull) in &mut self.lines {
                let now = line.haul(world, body).value();
                *pull = [now, det::max(pull[1], now)];
            }
            let _ = self.scene.step();
            let mut touches = Vec::new();
            self.scene.world().touches(body, &mut touches);
            let hard: f64 = touches.iter().filter(|t| Some(t.other) == self.quay).map(|t| t.force.z.abs()).sum();
            self.struck = det::max(self.struck, hard);
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Her body, whose shell is drawn for it.
    #[must_use]
    pub fn body(&self) -> Option<BodyId> {
        self.boat.as_ref().map(Boat::body)
    }

    /// Her hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boat.as_ref().map(|b| b.faces(self.world())).unwrap_or_default()
    }

    /// Her fenders, as flat as they are squeezed, and her lines, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        let Some(pose) = self.body().and_then(|b| self.world().pose(b)) else { return out };
        for (fender, squeezed) in self.fenders.iter().zip(self.squeezed) {
            let [round, long] = fender.size.map(Meters::value);
            let thick = round - squeezed;
            let wide = thick + core::f64::consts::FRAC_PI_2 * squeezed;
            let at = Pose::at(fender.at + DVec3::Z * (0.5 * thick));
            out.plates.push((DVec3::new(wide, long, thick), pose.compose(&at)));
        }
        for (line, _) in self.lines.iter().filter(|(l, _)| l.state == Held::Whole) {
            let ends = [pose.transform_point(line.ends[0]), line.ends[1]];
            let way = ends[1] - ends[0];
            let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
            out.plates.push((DVec3::new(way.length(), 0.02, 0.02), Pose::new(0.5 * (ends[0] + ends[1]), turn)));
        }
        out
    }

    /// How she lies.
    #[must_use]
    pub fn lies(&self) -> Option<Berthed> {
        let body = self.body()?;
        let (pose, (v, _)) = (self.world().pose(body)?, self.world().velocity(body)?);
        let side = pose.transform_point(DVec3::Z * (0.5 * Class::Workboat.size().z));
        let mut lines = [([0.0; 2], Held::Whole); 2];
        for (out, (line, pull)) in lines.iter_mut().zip(&self.lines) {
            *out = (*pull, line.state);
        }
        Some(Berthed {
            off: [QUAY[0] - side.z, v.z],
            squeezed: self.squeezed,
            lines,
            struck: self.struck,
            surged: pose.position.x,
        })
    }
}

/// A line made fast from `cleat` on a boat at `place` to a bollard on the quay further out along it, with so much `slack` in it, m.
fn made(place: &Pose, cleat: DVec3, slack: f64) -> Line {
    let from = place.transform_point(cleat);
    let to = DVec3::new(from.x + LEADS * cleat.x.signum(), QUAY[1], QUAY[0] + 0.3);
    Line {
        ends: [cleat, to],
        length: Meters::new((to - from).length() + slack),
        holds: LINES.map(Newtons::new),
        state: Held::Whole,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fenders take a quarter of a metre a second and not nine times that; lines hauled in hold her as a ship goes by, and the same ones left slack let her snatch a cleat out.
    #[test]
    fn fenders_take_her_way_and_lines_hold_her() {
        let lies = |berthing, seconds: usize| {
            let mut quay = Alongside::new(berthing);
            (0..60 * seconds).for_each(|_| quay.frame());
            quay.lies().unwrap()
        };
        let whole = |b: &Berthed| b.lines.iter().all(|(_, held)| *held == Held::Whole);
        let gently = lies(Berthing::Gently, 24);
        assert!(gently.struck <= 0.0 && gently.off[0] < 0.8 && gently.off[1].abs() < 0.15, "{gently:?}");
        let passed = lies(Berthing::Passed, 24);
        assert!(whole(&passed) && passed.struck <= 0.0 && passed.surged.abs() < 1.5, "{passed:?}");
        assert!(passed.lines.iter().any(|([_, most], _)| *most > 1e3), "{passed:?}");
        let slack = lies(Berthing::Slack, 24);
        assert!(!whole(&slack), "{slack:?}");
        let fast = lies(Berthing::Fast, 4);
        assert!(fast.struck > 1e4, "{fast:?}");
    }
}
