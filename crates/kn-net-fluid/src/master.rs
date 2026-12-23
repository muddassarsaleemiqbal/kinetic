//! A tandem master cylinder, a car's: one push rod, two pistons one behind the other in one bore, and a brake circuit in
//! front of each (Limpert, *Brake Design and Safety*, 3rd ed. 2011, ch. 5; Bosch, *Automotive Handbook*, 'Braking systems').
//!
//! The rod pushes the first piston, the liquid between the two pushes the second, and so both circuits stand at one
//! pressure, `F / A`. With one of them open the rod only finds it empty: the first piston goes on until it stands on the
//! second, or the second on the bore's end, and the circuit left still has all of `F / A`, from a pedal that sinks by that
//! much more. When both have to give more than their strokes hold, as to steam in the calipers, the pedal is on the floor
//! and there is no more to be had.
//!
//! Back at rest each circuit is open to its half of the reservoir through a port, which lets the hot fluid swell and makes
//! up what was lost; and a piston drawn back faster than its circuit follows draws from the reservoir past its cup. So a burst line
//! drains its half of it, and only its half.

use kn_units::{CubicMeters, Meters, Newtons, SquareMeters};

use kn_net_core::stamp::{add, at, shunt};
use kn_net_core::{Ctx, Element, Node};

/// What its pistons are drawn along the bore with, N s/m: the cups' drag and the foot's own.
const DRAG: f64 = 5e3;
/// How far a piston goes to cover its port, m, and what a port passes, uncovered, in m³/s for each pascal: a 0.7 mm
/// hole, about 2 mL/s at a tenth of a bar.
const PORT: f64 = 1.2e-3;
const PASSES: f64 = 2e-10;
/// The fluid's head over it in the reservoir, Pa (a hand's breadth or so), and what each half holds, m³.
const HEAD: f64 = 1.5e3;
const HOLDS: f64 = 1.2e-4;

/// A tandem master cylinder.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Master {
    terminals: [Node; 2],
    area: f64,
    /// Each piston's stroke, m.
    strokes: [f64; 2],
    /// What draws the pistons back, N.
    spring: f64,
    /// The push on its rod, N.
    push: f64,
    /// How far the first piston has come toward the second, and the second from its rest, m.
    travel: [f64; 2],
    /// What each circuit has taken from the reservoir, m³.
    taken: [f64; 2],
}

/// Its pistons' speeds toward one another and of the second, m/s, and how each answers the pressure before the first and
/// the second.
type Moves = [(f64, [f64; 2]); 2];

impl Master {
    /// One of bore area `area` before the `circuits` of its first and its second piston, whose strokes are `strokes`, `spring`
    /// drawing them back.
    #[must_use]
    pub const fn new(circuits: [Node; 2], area: SquareMeters, strokes: [Meters; 2], spring: Newtons) -> Self {
        let [first, second] = strokes;
        Self {
            terminals: circuits,
            area: area.value(),
            strokes: [first.value(), second.value()],
            spring: spring.value(),
            push: 0.0,
            travel: [0.0; 2],
            taken: [0.0; 2],
        }
    }

    /// Pushes its rod with `force`; it does not pull.
    pub fn press(&mut self, force: Newtons) {
        if force.value().is_finite() {
            self.push = force.value().max(0.0);
        }
    }

    /// How far its rod has gone in.
    #[must_use]
    pub fn moved(&self) -> Meters {
        let [first, second] = self.travel;
        Meters::new(first + second)
    }

    /// Whether both its pistons are as far as they go: the pedal is on the floor.
    #[must_use]
    pub fn is_down(&self) -> bool {
        self.travel.iter().zip(self.strokes).all(|(x, stroke)| *x >= 0.999 * stroke)
    }

    /// What each circuit has taken out of the reservoir since it was filled.
    #[must_use]
    pub const fn taken(&self) -> [CubicMeters; 2] {
        let [first, second] = self.taken;
        [CubicMeters::new(first), CubicMeters::new(second)]
    }

    /// Its pistons over `dt` with `p` before them. Free, each goes at the push it has left over the drag; at the end of
    /// its stroke, or back at its rest, it goes with what it stands on.
    fn moves(&self, [p, q]: [f64; 2], dt: f64) -> Moves {
        let (a, c) = (self.area, DRAG);
        let ([near, far], [first, second]) = (self.travel, self.strokes);
        let push = self.push - self.spring;
        // Free: the rod's piston at (F − A p) / c and the second at A (p − q) / c.
        let mut between = ((push - 2.0 * a * p + a * q) / c, [-2.0 * a / c, a / c]);
        let mut ahead = (a * (p - q) / c, [a / c, -a / c]);
        // The spring between them holds them apart by the first's stroke at rest.
        let ends = [-near / dt, (first - near) / dt];
        let held = between.0.clamp(ends[0], ends[1]);
        if held != between.0 {
            // Together: the push of both on what is before the second, c u₁ + c u₂ = F − A q.
            between = (held, [0.0; 2]);
            ahead = (0.5 * ((push - a * q) / c - held), [0.0, -0.5 * a / c]);
        }
        let stopped = ahead.0.clamp(-far / dt, (second - far) / dt);
        if stopped != ahead.0 {
            ahead = (stopped, [0.0; 2]);
            let alone = (push - a * p) / c - stopped;
            let held = alone.clamp(ends[0], ends[1]);
            between = (held, if held == alone { [-a / c, 0.0] } else { [0.0; 2] });
        }
        [between, ahead]
    }

    /// What each circuit's port lets back to the reservoir at `p`, m³/s, and by how much more for a pascal.
    fn port(&self, k: usize, p: f64) -> (f64, f64) {
        let travel = self.travel.get(k).copied().unwrap_or(0.0);
        // Uncovered at rest; and past the cup's lip whenever the circuit is under the air.
        let open = PASSES * (1.0 - travel / PORT).clamp(0.0, 1.0) + if p < 0.0 { PASSES } else { 0.0 };
        if p < HEAD && self.taken.get(k).is_some_and(|t| *t >= HOLDS) {
            return (0.0, 0.0);
        }
        (open * (p - HEAD), open)
    }
}

impl Element<f64> for Master {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let p = [at(v, 0), at(v, 1)];
        for (k, (speed, by)) in self.moves(p, ctx.dt.value()).into_iter().enumerate() {
            add(flows, k, -self.area * speed);
            for (j, d) in by.into_iter().enumerate() {
                add(jac, 2 * k + j, -self.area * d);
            }
            let (back, more) = self.port(k, at(v, k));
            shunt(flows, jac, 2, k, back, more);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        let p = [at(v, 0), at(v, 1)];
        let back = [self.port(0, at(v, 0)).0, self.port(1, at(v, 1)).0];
        let moves = self.moves(p, dt);
        for ((((x, taken), stroke), (speed, _)), back) in
            self.travel.iter_mut().zip(&mut self.taken).zip(self.strokes).zip(moves).zip(back)
        {
            *x = (*x + speed * dt).clamp(0.0, stroke);
            *taken -= back * dt;
        }
    }
}
