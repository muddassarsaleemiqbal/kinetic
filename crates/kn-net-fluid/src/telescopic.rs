//! A telescopic ram: plungers one inside another, a tipper's bed on the last of them (`docs/catalogue/hydraulics.md`,
//! `cylinder_hydraulic`: "tipper 4-stage").
//!
//! One port, and oil under every stage at one pressure. The widest needs the least of it to move, so it goes first, and each
//! that follows pushes on a smaller area: for the same load the pressure steps up from stage to stage, and at the same flow the
//! ram goes faster. Let down, the narrowest comes in first. A load past what the relief gives on the next stage stops it where that
//! begins. Its load alone lets it down: it has no oil to pull with.
//!
//! Its oil is kept as a [`Cylinder`](crate::Cylinder)'s is. One stage takes over from another over a few millimetres, so
//! its area has no step in it.

use kn_units::{CubicMeters, Meters, Newtons, Pascals, SquareMeters};

use super::Fluid;
use super::compress::stored;
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// Over how much of its travel one stage takes over from another, m.
const HANDS_OVER: f64 = 4e-3;

/// A telescopic ram. Terminal: its port.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Telescopic {
    terminal: [Node; 1],
    /// Each stage's area, m², and where its travel ends, m, widest first.
    stages: Vec<[f64; 2]>,
    dead: f64,
    bulk: f64,
    rate: f64,
    travel: f64,
    /// The travel at the last commit: the step's start.
    start: f64,
    /// The oil it held at the last commit, m³ at gauge zero.
    oil: f64,
    primed: bool,
    pressure: f64,
}

impl Telescopic {
    /// Plungers of these diameters and strokes, widest first, on `fluid`; shut, it holds `dead`.
    #[must_use]
    pub fn new(port: Node, plungers: &[[Meters; 2]], dead: CubicMeters, fluid: Fluid) -> Self {
        let mut end = 0.0;
        let stages = plungers
            .iter()
            .map(|[wide, stroke]| {
                end += stroke.value();
                [0.25 * core::f64::consts::PI * wide.value() * wide.value(), end]
            })
            .collect();
        Self {
            terminal: [port],
            stages,
            dead: dead.value(),
            bulk: fluid.bulk_modulus.value(),
            rate: 0.0,
            travel: 0.0,
            start: 0.0,
            oil: 0.0,
            primed: false,
            pressure: 0.0,
        }
    }

    /// The area its oil pushes on at travel `x`, m², and the oil's room there, m³.
    fn at(&self, x: f64) -> (f64, f64) {
        let first = self.stages.first().map_or(0.0, |s| s[0]);
        let (mut area, mut room) = (first, self.dead + first * x);
        for pair in self.stages.windows(2) {
            let [[wide, end], [narrow, _]] = pair else { continue };
            // 0 before the change, 1 past it, and what that adds up to on the way.
            let u = (x - end) / HANDS_OVER + 0.5;
            let share = u.clamp(0.0, 1.0);
            let past = HANDS_OVER * (0.5 * share * share + (u - 1.0).max(0.0));
            area -= (wide - narrow) * share;
            room -= (wide - narrow) * past;
        }
        (area, room.max(0.01 * self.dead))
    }

    /// The oil a room holds at a pressure, and how much more for each pascal.
    fn held(&self, p: f64, room: f64) -> (f64, f64) {
        let (pressed, slope) = stored(p, room / self.bulk);
        (room + pressed, slope)
    }

    fn room_at_end(&self, dt: f64) -> f64 {
        self.at(self.start + self.rate * dt).1
    }

    /// How far it goes.
    #[must_use]
    pub fn stroke(&self) -> Meters {
        Meters::new(self.stages.last().map_or(0.0, |s| s[1]))
    }

    /// Which stage moves, the widest being the first.
    #[must_use]
    pub fn stage(&self) -> usize {
        1 + self
            .stages
            .iter()
            .take_while(|[_, end]| self.travel > *end)
            .count()
            .min(self.stages.len().saturating_sub(1))
    }

    /// The area its oil pushes on now.
    #[must_use]
    pub fn area(&self) -> SquareMeters {
        SquareMeters::new(self.at(self.travel).0)
    }

    /// Its pressure at the last commit.
    #[must_use]
    pub const fn pressure(&self) -> Pascals {
        Pascals::new(self.pressure)
    }

    /// What it pushes with.
    #[must_use]
    pub fn force(&self) -> Newtons {
        Newtons::new(self.pressure * self.at(self.start).0)
    }

    /// Its travel.
    #[must_use]
    pub const fn travel(&self) -> Meters {
        Meters::new(self.travel)
    }
}

impl Element<f64> for Telescopic {
    fn terminals(&self) -> &[Node] {
        &self.terminal
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn stores(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let dt = ctx.dt.value();
        let (now, slope) = self.held(at(v, 0), self.room_at_end(dt));
        shunt(flows, jac, 1, 0, (now - self.oil) / dt, slope / dt);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let room = self.room_at_end(ctx.dt.value());
        self.pressure = at(v, 0);
        self.oil = self.held(self.pressure, room).0;
        self.start = self.travel;
    }

    fn commit_linear(&mut self, ctx: &Ctx, from: &[f64], v: &[f64]) {
        let (held, slope) = self.held(at(from, 0), self.room_at_end(ctx.dt.value()));
        self.oil = held + slope * (at(v, 0) - at(from, 0));
        self.pressure = at(v, 0);
        self.start = self.travel;
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Linear)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        (self.rate, self.travel) = (rate, position);
        if !self.primed {
            self.primed = true;
            self.start = position;
            self.oil = self.held(self.pressure, self.at(position).1).0;
        }
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.travel)
    }

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        at(v, 0) * self.at(self.start).0
    }
}
