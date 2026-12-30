//! One cylinder's cycle worked out for all: a simpler tier of an engine nobody stands by (`docs/design/lod.md` §2, tier 1).
//!
//! In an engine that runs steadily every cylinder's cycle is the one before it over again, a sixth of two turns later. So the
//! cycle of one cylinder is integrated and those that fire after it take its pressures and its books, scaled by the charge they
//! trapped, until its own turn comes again. What a cylinder is asked for is worked out for each as ever (its charge, its fuel, when it
//! is lit), and where any of that is off by more than a small share, as in a load step, or the cylinder is worn otherwise, it is integrated
//! after all. The gas exchange is each cylinder's own, and what its books close on.

use super::condition::Condition;
use super::cylinder::Cylinder;
use crate::combustion::{Burn, Closed, EVO, Surroundings};

/// How far, as a share, a charge, a fuel or a speed may be off the worked cylinder's.
const OFF: f64 = 0.01;
/// How far, rad, a burn may be lit from where the worked one was: a fifth of a degree of crank.
const EARLY: f64 = 0.0035;

/// The cylinder that was worked out last.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Alike {
    trapped: Option<Worked<()>>,
    burnt: Option<Worked<(Burn, f64)>>,
}

/// A stage of a cycle as it was worked out: which cylinder's and which cycle, in what, asked what, and what it began and ended with.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Worked<Of> {
    cylinder: usize,
    cycle: i64,
    env: Surroundings,
    condition: Condition,
    of: Of,
    from: Closed,
    to: Closed,
}

/// Whether `a` is `b` within the share `OFF`.
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= OFF * b.abs()
}

/// Whether what a cylinder works in is as it was for another, but for its walls and its speed being a little off.
fn same(a: &Surroundings, b: &Surroundings) -> bool {
    let exact = (a.crankcase, a.leak, a.woschni, a.swept) == (b.crankcase, b.leak, b.woschni, b.swept);
    exact && a.vent.is_none() && b.vent.is_none() && near(a.omega, b.omega) && near(a.wall, b.wall)
}

/// Whether a burn of `a` J is the one of `b` J.
fn burns(a: &(Burn, f64), b: &(Burn, f64)) -> bool {
    let close = |x: f64, y: f64| (x - y).abs() < EARLY;
    let like = match (a.0, b.0) {
        (Burn::None, Burn::None) => true,
        (Burn::Spark { spark, duration, ron }, Burn::Spark { spark: s, duration: d, ron: r }) => {
            close(spark, s) && near(duration, d) && ron.to_bits() == r.to_bits()
        }
        (Burn::Diesel { soi, duration, aid, cooling }, Burn::Diesel { soi: s, duration: d, aid: e, cooling: c }) => {
            close(soi, s) && near(duration, d) && aid.to_bits() == e.to_bits() && (cooling - c).abs() < 1.0
        }
        _ => false,
    };
    like && near(a.1, b.1)
}

/// `c`, its amounts of gas `mass` times and its pressures `press` times what they were.
fn scaled(c: &Closed, mass: f64, press: f64) -> Closed {
    let warm = press / mass;
    Closed {
        mass: c.mass * mass,
        m_ivc: c.m_ivc * mass,
        blowby_mass: c.blowby_mass * mass,
        temperature: c.temperature * warm,
        t_ivc: c.t_ivc * warm,
        t_end: c.t_end * warm,
        t_max: c.t_max * warm,
        t_fresh: c.t_fresh * warm,
        p_ivc: c.p_ivc * press,
        p_max: c.p_max * press,
        available: c.available * press,
        released: c.released * press,
        wall: c.wall * press,
        blowby: c.blowby * press,
        work: c.work * press,
        ..*c
    }
}

/// Points `from` to `to` of `cycle` of `theirs` written over those of cycle `own.1` of `own.0`, their pressures `press` times as high.
fn copy(theirs: &Cylinder, cycle: i64, own: (&mut Cylinder, i64), [from, to]: [usize; 2], press: f64) -> bool {
    let (Some(a), Some(b)) = (theirs.traces.get(cycle), own.0.traces.slots.iter_mut().find(|t| t.cycle == own.1))
    else {
        return false;
    };
    let at = from..=to;
    if let (Some(a), Some(b)) = (a.p.get(at.clone()), b.p.get_mut(at.clone())) {
        b.iter_mut().zip(a).for_each(|(b, a)| *b = a * press);
    }
    if let (Some(a), Some(b)) = (a.work.get(at.clone()), b.work.get_mut(at)) {
        let (was, is) =
            (a.first().copied().unwrap_or(0.0), if from == 0 { 0.0 } else { b.first().copied().unwrap_or(0.0) });
        b.iter_mut().zip(a).for_each(|(b, a)| *b = is + press * (a - was));
    }
    true
}

impl Alike {
    /// The next cycle of cylinder `k`, trapped with `mass` at `temperature` in `env`, as the last one worked out was up to point `decide`:
    /// false where that was its own or another, and it is to be worked out.
    pub(super) fn trap(
        &self,
        (k, all): (usize, &mut [Cylinder]),
        (mass, temperature): (f64, f64),
        decide: usize,
        env: &Surroundings,
    ) -> bool {
        let Some(w) = self.trapped.as_ref().filter(|w| w.cylinder != k) else { return false };
        let Ok([c, theirs]) = all.get_disjoint_mut([k, w.cylinder]) else { return false };
        let alike = same(env, &w.env) && c.condition == w.condition;
        if !(alike && near(mass, w.from.mass) && near(temperature, w.from.temperature)) {
            return false;
        }
        let n = c.built + 1;
        let (more, press) = (mass / w.from.mass, mass * temperature / (w.from.mass * w.from.temperature));
        if c.traces.claim(n).is_none() || !copy(theirs, w.cycle, (c, n), [0, decide], press) {
            return false;
        }
        c.closed = scaled(&w.to, more, press);
        (c.built, c.fueled, c.rest) = (n, false, 0.0);
        true
    }

    /// Notes that cylinder `k`'s cycle was trapped with `mass` at `temperature` in `env` and worked out.
    pub(super) fn trapped(&mut self, (k, c): (usize, &Cylinder), (mass, temperature): (f64, f64), env: Surroundings) {
        let from = Closed { mass, temperature, ..Closed::default() };
        let (cycle, condition, to) = (c.built, c.condition, c.closed);
        self.trapped = Some(Worked { cylinder: k, cycle, env, condition, of: (), from, to });
    }

    /// Cylinder `k`'s built cycle burnt as `burn` asks (with its heat, J), as the last one worked out was, up to EVO; false as for
    /// [`Self::trap`].
    pub(super) fn burn(&self, (k, all): (usize, &mut [Cylinder]), burn: &(Burn, f64), env: &Surroundings) -> bool {
        let Some(w) = self.burnt.as_ref().filter(|w| w.cylinder != k) else { return false };
        let Ok([c, theirs]) = all.get_disjoint_mut([k, w.cylinder]) else { return false };
        let own = c.closed;
        let alike = same(env, &w.env) && c.condition == w.condition && own.index == w.from.index && burns(burn, &w.of);
        if !(alike && near(own.mass, w.from.mass) && near(own.temperature, w.from.temperature)) {
            return false;
        }
        let more = own.mass / w.from.mass;
        let press = own.mass * own.temperature / (w.from.mass * w.from.temperature);
        let n = c.built;
        if !copy(theirs, w.cycle, (c, n), [own.index, EVO], press) {
            return false;
        }
        // What the fuel gives is its own, to the joule: what the scaled work and walls leave of it goes out with the exhaust.
        let heat = if w.of.1 > 0.0 { burn.1 / w.of.1 } else { 1.0 };
        c.closed = Closed { released: w.to.released * heat, available: burn.1, ..scaled(&w.to, more, press) };
        true
    }

    /// Notes that cylinder `k`'s cycle went from `from` as `burn` asks in `env` and was worked out.
    pub(super) fn burnt(&mut self, (k, c): (usize, &Cylinder), from: Closed, of: (Burn, f64), env: Surroundings) {
        let (cycle, condition, to) = (c.built, c.condition, c.closed);
        self.burnt = Some(Worked { cylinder: k, cycle, env, condition, of, from, to });
    }
}
