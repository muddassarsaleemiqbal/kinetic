//! A wagon's leading wheelset pushed off its rails in a curve (Nadal 1908; `rail.md` §4).
//!
//! It is the leading wheelset of a loaded wagon's bogie with its quarter of the wagon on its boxes, held in yaw as its
//! bogie holds it: turned out of the curve by the angle of attack `a / R` a bogie of wheelbase `a` leads it into the
//! curve at while its trailing wheelset runs square to the rails (Heumann's free curving).
//! A whole wagon would not show Nadal's limit: C3's ride rigidly on their wheelsets, so tenths of a millimetre of
//! contact height move a hundred kilonewtons from one wheel to another, and `Y/Q` with them.

use core::f64::consts::TAU;

use kn_align::Piece;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail::derail::nadal;
use kn_rail_network::{EdgeEnd, EdgeId, End, Network};
use kn_units::{Meters, Radians, RadiansPerMeter};

use super::lone::{At, SET, lone};
use super::stock::{Stock, level};
use crate::traction::train::profile::{RADIUS as WHEEL, table};
use crate::traction::train::vehicle::WAGON;

/// The curve's radius and the straight before it, m.
const RADIUS: f64 = 150.0;
const LEAD: f64 = 40.0;
/// Its speed, m/s, and how hard its winch holds it there, N per m/s.
const SPEED: f64 = 5.0;
const WINCH: f64 = 1.0e5;
/// A key's push, N, and the most.
const PUSH: (f64, f64) = (20e3, 600e3);
/// The bogie's hold on it in yaw, N·m/rad and N·m·s/rad: an estimate, stiff enough to keep its angle of attack within
/// a milliradian and damped for the load it turns.
const HOLD: (f64, f64) = (1.0e8, 9.0e5);
/// The boxes' lever for that hold either side of the middle, m.
const ARM: f64 = 1.0;
/// The flange's angle (`rail.md` §2.1's S1002 and the bench's profiles).
const FLANGE: f64 = 70.0;
/// The sliding mean the standard assesses `Y/Q` over (EN 14363), m.
const MEAN: f64 = 2.0;

/// What it shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Its speed, m/s.
    pub speed: f64,
    /// The push on it outward at the rail heads' height, N.
    pub push: f64,
    /// The outer wheel's side force outward and load, N.
    pub wheel: (f64, f64),
    /// Its `Y/Q`, and the 2 m sliding mean.
    pub ratio: f64,
    /// The mean of it over its last 2 m.
    pub mean: f64,
    /// Nadal's limit for its flange.
    pub nadal: f64,
    /// Whether the gauge face is greased.
    pub greased: bool,
    /// Its angle of attack: how far it points out of the curve, rad.
    pub attack: f64,
    /// Whether it has derailed.
    pub derailed: bool,
}

/// The wheelset and its curve.
pub struct Climb {
    stock: Stock,
    curve: EdgeId,
    push: f64,
    greased: bool,
    /// The outer wheel's `Y/Q` over its last 2 m, a step's travel each.
    recent: Vec<(f64, f64)>,
}

impl Climb {
    /// The wheelset on the straight, rolling into the curve, unpushed on a dry gauge face. `None` if it cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        let lead = level(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(LEAD) }])?;
        let arc = Piece::Arc { length: Meters::new(TAU * RADIUS), curvature: RadiansPerMeter::new(1.0 / RADIUS) };
        let curve = level(&mut network, (LEAD, 0.0, 0.0), &[arc])?;
        let at = |edge, end| EdgeEnd { edge, end };
        // The straight runs into the circle, and the circle's end into its own beginning.
        network.join(at(lead, End::Finish), at(curve, End::Start));
        network.join(at(curve, End::Finish), at(curve, End::Start));
        let mut world = World::new(Settings::default());
        let at = At { edge: lead, station: 5.0, off: 0.0, speed: SPEED };
        let wheelset = lone(&mut world, (&network, &table), 0.25 * WAGON.mass() - SET, &at)?;
        let stock = Stock::new(world, network, table, vec![wheelset]);
        Some(Self { stock, curve, push: 0.0, greased: false, recent: Vec::new() })
    }

    /// The push a key harder or lighter.
    pub fn set_push(&mut self, harder: bool) {
        let (step, most) = PUSH;
        self.push = (self.push + if harder { step } else { -step }).clamp(0.0, most);
    }

    /// Greases the gauge face, or wipes it dry.
    pub fn grease(&mut self) {
        self.greased = !self.greased;
        let face = if self.greased { Railhead::FlangeLubricated } else { Railhead::FlangeDry };
        self.stock.flange = face.adhesion();
    }

    /// How far it points out of the curve, rad, and how fast it turns that way.
    fn attack(&self) -> Option<(f64, f64)> {
        let set = self.stock.sets().next()?;
        let [_, lateral, up] = self.stock.track(set)?;
        let body = self.stock.vehicles.first()?.body;
        let ahead = self.stock.world.pose(set.axle().body)?.rotation * DVec3::Z;
        // The axle's line stands square to the way it rolls: its tilt along the track is the yaw, positive outward.
        let tangent = up.cross(lateral);
        let turning = self.stock.world.velocity(body)?.1.dot(up);
        Some((ahead.dot(tangent) * ahead.dot(lateral).signum(), turning))
    }

    /// The winch, the push and the bogie's hold, while it is on its rails.
    fn load(&mut self) -> Option<()> {
        let set = self.stock.sets().next().filter(|s| !s.derailed())?;
        let [_, lateral, up] = self.stock.track(set)?;
        let tangent = up.cross(lateral);
        let body = self.stock.vehicles.first()?.body;
        let at = self.stock.world.pose(body)?.position;
        let v = self.stock.world.velocity(body)?.0;
        let (attack, turning) = self.attack()?;
        let curved = set.cursor().edge == self.curve;
        let asked = if curved { WAGON.spacing / RADIUS } else { 0.0 };
        let (stiff, damp) = HOLD;
        // The curve turns towards the track's lateral all the way round, so it turns with the curve at `v / R`.
        let round = if curved { -v.length() / RADIUS } else { 0.0 };
        let hold = stiff * (asked - attack) - damp * (turning - round);
        let world = &mut self.stock.world;
        world.apply_force(body, tangent * (WINCH * (SPEED - v.dot(tangent))), at);
        // Pushed at the rail heads' height, so that the push loads neither wheel more nor tips the wheelset over.
        world.apply_force(body, lateral * -self.push, at - up * WHEEL);
        let pull = tangent * (0.5 * hold / ARM);
        // Outward is to the track's right: the left box forward, the right one back.
        world.apply_force(body, pull, at + lateral * ARM);
        world.apply_force(body, -pull, at - lateral * ARM);
        Some(())
    }

    /// One step.
    pub fn step(&mut self) {
        let _ = self.load();
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        let travel = self.stock.front().1.value() * self.stock.world.settings().step.value();
        self.recent.push((travel, self.ratio().0));
        while self.recent.iter().map(|r| r.0).sum::<f64>() > MEAN {
            self.recent.remove(0);
        }
    }

    /// The outer wheel's `Y/Q`, and its force and load: nothing off the rails.
    fn ratio(&self) -> (f64, (f64, f64)) {
        let Some(set) = self.stock.sets().next().filter(|s| !s.derailed()) else { return (0.0, (0.0, 0.0)) };
        // Its outer wheel is the one on the track's right.
        let Some([_, w]) = self.stock.wheels(set) else { return (0.0, (0.0, 0.0)) };
        (if w.load > 0.0 { w.side / w.load } else { 0.0 }, (w.side, w.load))
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let (ratio, wheel) = self.ratio();
        let far: f64 = self.recent.iter().map(|r| r.0).sum();
        let sum: f64 = self.recent.iter().map(|r| r.0 * r.1).sum();
        Reading {
            speed: self.stock.front().1.value(),
            push: self.push,
            wheel,
            ratio,
            mean: if far > 0.0 { sum / far } else { 0.0 },
            nadal: nadal(Radians::new(FLANGE.to_radians()), self.stock.flange.friction),
            greased: self.greased,
            attack: self.attack().map_or(0.0, |a| a.0),
            derailed: self.stock.derailed() > 0,
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.stock.world
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.stock.axles()
    }

    /// The track, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.stock.network
    }

    /// Where it is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}
