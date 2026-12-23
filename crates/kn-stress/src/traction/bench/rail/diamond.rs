//! A wagon over a diamond crossing, two tracks that cross on the level (`rail.md` §6.2; [`kn_rail_network::Network::diamond`]).
//!
//! The wagon's own track bends round a 190 m curve through the crossing, so its outer wheels lead with their flanges along the rail that the other track breaks. Its check rails hold it by the backs
//! of its inner wheels, but the other track's flangeways go through them too. At 1 in 8 that leaves it on its own for less than half a metre before the obtuse crossing's nose; the flatter
//! the crossing, the longer.

use kn_align::Piece;
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail_network::{EdgeEnd, EdgeId, End, Network, Side};
use kn_units::{Meters, RadiansPerMeter};

use super::stock::{Stock, level};
use crate::traction::train::profile::{FLANGEWAY, table};
use crate::traction::train::vehicle::{Laid, WAGON, add};

/// The curve's radius, and the straight before it, its length to the crossing's middle and past it, and the other track's length either way, m.
const RADIUS: f64 = 190.0;
const ALONG: [f64; 3] = [30.0, 50.0, 110.0];
const OTHER: f64 = 90.0;
/// The wagon's speed, m/s: 40 km/h.
const SPEED: f64 = 40.0 / 3.6;
/// How near its route's end, m, or how slow, m/s, the wagon's run is over.
const OVER: (f64, f64) = (15.0, 1.0);

/// The angle the tracks cross at.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Angle {
    /// A right angle.
    Square,
    /// 1 in 8.
    #[default]
    Eighth,
    /// 1 in 20, flatter than any built with rails that stand still.
    Twentieth,
}

impl Angle {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Square => Self::Eighth,
            Self::Eighth => Self::Twentieth,
            Self::Twentieth => Self::Square,
        }
    }

    /// Radians.
    fn value(self) -> f64 {
        match self {
            Self::Square => core::f64::consts::FRAC_PI_2,
            Self::Eighth => libm::atan(1.0 / 8.0),
            Self::Twentieth => libm::atan(1.0 / 20.0),
        }
    }
}

/// What the wagon shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// Its speed, m/s.
    pub speed: f64,
    /// How far its leading wheelset is past the crossing's middle, m.
    pub past: f64,
    /// The hardest any wheel has struck a gap's far edge, m/s.
    pub knock: f64,
    /// How many wheelsets have derailed.
    pub derailed: usize,
    /// How many of them with a wheel on the wrong side of a nose.
    pub picked: usize,
    /// Whether its check rails are laid.
    pub checked: bool,
    /// The longest stretch of a gap that no check rail holds a wheelset over, m.
    pub alone: f64,
}

/// The wagon and its crossing.
pub struct Diamond {
    stock: Stock,
    track: EdgeId,
    angle: Angle,
    alone: f64,
    knock: f64,
}

impl Diamond {
    /// The wagon at 40 km/h, some 70 m before a crossing at `angle`. `None` if it cannot be built.
    #[must_use]
    pub fn new(angle: Angle) -> Option<Self> {
        let table = table()?;
        let mut network = Network::new();
        // The curve meets the crossing's middle, at the origin, along x.
        let [straight, before, after] = ALONG;
        let turned = before / RADIUS;
        let (sin, cos) = (libm::sin(turned), libm::cos(turned));
        let start = (-RADIUS * sin - straight * cos, RADIUS * (1.0 - cos) + straight * sin, -turned);
        let curvature = RadiansPerMeter::new(1.0 / RADIUS);
        let curve = Piece::Arc { length: Meters::new(before + after), curvature };
        let line = Piece::Line { length: Meters::new(straight) };
        let track = level(&mut network, start, &[line, curve])?;
        // The other track bends as much, or a flat crossing's rails would never part.
        let a = angle.value();
        let half = 0.5 * OTHER / RADIUS;
        let chord = 2.0 * RADIUS * libm::sin(half);
        let far = (-chord * libm::cos(a - half), -chord * libm::sin(a - half), a - 2.0 * half);
        let other = level(&mut network, far, &[Piece::Arc { length: Meters::new(2.0 * OTHER), curvature }])?;
        if !network.diamond(track, other, Meters::new(FLANGEWAY)) {
            return None;
        }
        for edge in [track, other] {
            for end in [End::Start, End::Finish] {
                network.buffer(EdgeEnd { edge, end });
            }
        }
        let mut world = World::new(Settings::default());
        let lift = table.at(Meters::new(0.0)).lift.value();
        let laid = Laid { network: &network, edge: track, mid: 0.5 * WAGON.length + 2.0, speed: SPEED, lift };
        let wagon = add(&mut world, &WAGON, &laid)?;
        let alone = alone(&network, track);
        Some(Self { stock: Stock::new(world, network, table, vec![wagon]), track, angle, alone, knock: 0.0 })
    }

    /// The angle the tracks cross at.
    #[must_use]
    pub const fn angle(&self) -> Angle {
        self.angle
    }

    /// Takes the check rails up.
    pub fn lift_checks(&mut self) {
        self.stock.network.lift_checks();
        self.alone = alone(&self.stock.network, self.track);
    }

    /// One step. True once its run is over: near the track's end, or stopped.
    pub fn step(&mut self) -> bool {
        let _ = self.stock.step(|_| Railhead::Dry.adhesion());
        self.knock = self.stock.sets().flat_map(|s| s.blows()).fold(self.knock, |k, b| k.max(b.value()));
        let (near, slow) = OVER;
        let long = self.stock.network.edge(self.track).map_or(0.0, |e| e.length().value());
        let front = self.stock.sets().next().map_or(long, |s| s.cursor().station.value());
        long - front < near || self.stock.front().1.value() < slow
    }

    /// What it shows.
    #[must_use]
    pub fn reading(&self) -> Reading {
        Reading {
            speed: self.stock.front().1.value(),
            past: self.stock.sets().next().map_or(0.0, |s| s.cursor().station.value() - ALONG[0] - ALONG[1]),
            knock: self.knock,
            derailed: self.stock.derailed(),
            picked: self.stock.sets().filter(|s| s.picked_nose()).count(),
            checked: !self.stock.network.checks().is_empty(),
            alone: self.alone,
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

    /// The tracks, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.stock.network
    }

    /// Where the wagon is.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        self.stock.front().0
    }
}

/// The longest stretch of any of `track`'s gaps with no check rail beside the other rail, m.
fn alone(network: &Network, track: EdgeId) -> f64 {
    let step = 0.005;
    let mut most = 0.0_f64;
    for gap in network.crossings().iter().filter(|g| g.edge == track) {
        let other = if gap.side == Side::Inner { Side::Outer } else { Side::Inner };
        let (mut at, mut run) = (gap.from.value(), 0.0);
        while at < gap.to.value() {
            let held = network.checks_at(track, Meters::new(at)).any(|c| c.side == other);
            run = if held { 0.0 } else { run + step };
            most = most.max(run);
            at += step;
        }
    }
    most
}
