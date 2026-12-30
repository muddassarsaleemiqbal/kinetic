//! One cylinder's held cycles and its two events: the trap at IVC and the fuel decision before TDC.

use super::condition::{Condition, Shares};
use crate::combustion::{Burn, Closed, EVO, Surroundings, Table, exchange};
use crate::crank::{Traces, i64_to_f64};
use crate::spec::Cycle;

/// The event due next in a step's window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Event {
    /// The next cycle's IVC: trap its charge.
    Trap,
    /// The built cycle's fuel decision: read the rack and integrate to the next IVC.
    Fuel,
}

/// A finished cycle's books, J and kg.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Finished {
    /// Fuel injected, kg.
    pub fuel: f64,
    /// Fresh air trapped, kg.
    pub air: f64,
    /// The fuel's heat, `m_f · LHV`, J.
    pub chemical: f64,
    /// Heat released, J.
    pub released: f64,
    /// Wall heat, J.
    pub wall: f64,
    /// Blow-by enthalpy, J.
    pub blowby: f64,
    /// Blow-by mass, kg.
    pub blowby_mass: f64,
    /// The whole cycle's indicated work (closed and pumping), J.
    pub work: f64,
    /// Exhaust enthalpy over the charge's, `Q − W − Q_wall − H_bb`, J.
    pub exhaust: f64,
    /// Exhaust mass, kg.
    pub exhaust_mass: f64,
    /// Peak pressure, Pa.
    pub p_max: f64,
    /// The hottest its unburned charge was once the burn had begun, K.
    pub t_fresh: f64,
    /// True if the end gas auto-ignited.
    pub knock: bool,
    /// The knock's intensity: its integral less one, none without knock.
    pub intensity: f64,
    /// Where the gas that leaked by went.
    pub leaked: Shares,
}

/// A cylinder.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Cylinder {
    /// Absolute crank angle of cycle 0's IVC, rad.
    pub start: f64,
    /// The current and next cycles' tables.
    pub traces: Traces,
    /// The cycle being built.
    pub closed: Closed,
    /// The newest cycle trapped.
    pub built: i64,
    /// True once the built cycle is integrated to its end.
    pub fueled: bool,
    /// The wall's temperature, K.
    pub wall: f64,
    /// Time the crank has stood near rest since this cylinder trapped its charge, s.
    pub rest: f64,
    /// What faults and wear have left of it.
    pub condition: Condition,
    /// Whether its valves are held shut over the cycle it is in (`resting`).
    #[serde(default)]
    pub rests: bool,
}

impl Cylinder {
    /// A cylinder whose cycle 0 starts at `start`, its walls at `wall`.
    pub fn new(start: f64, wall: f64) -> Self {
        Self {
            start,
            traces: Traces::new(0),
            closed: Closed::default(),
            built: 0,
            fueled: false,
            wall,
            rest: 0.0,
            condition: Condition::default(),
            rests: false,
        }
    }

    /// The absolute angle of cycle `n`'s IVC.
    pub fn ivc(&self, table: &Table, n: i64) -> f64 {
        self.start + table.period * i64_to_f64(n)
    }

    /// Moves the current cycle on to the one the committed angle `theta` lies in, while the next is held.
    pub fn commit(&mut self, table: &Table, theta: f64) {
        while self.built > self.traces.current && theta >= self.ivc(table, self.traces.current + 1) {
            self.traces.current += 1;
        }
    }

    /// The event due before the window's end `theta1`, if any; `decide` is the fuel decision's angle after IVC.
    pub fn due(&self, table: &Table, theta1: f64, decide: f64) -> Option<Event> {
        if !self.fueled {
            (theta1 >= self.ivc(table, self.built) + decide).then_some(Event::Fuel)
        } else if self.built == self.traces.current && theta1 >= self.ivc(table, self.built + 1) {
            Some(Event::Trap)
        } else {
            None
        }
    }

    /// Traps cycle `built + 1` (or cycle 0 when `first`) with `mass` at `temperature` and integrates it, motored, to
    /// point `decide`.
    pub fn trap(&mut self, table: &Table, mass: f64, temperature: f64, decide: usize, env: &Surroundings, first: bool) {
        let n = if first { self.traces.current } else { self.built + 1 };
        let Some(trace) = self.traces.claim(n) else { return };
        let mut closed = Closed::trap(table, mass, temperature, &mut trace.p, &mut trace.work);
        closed.advance(table, decide, Burn::None, 0.0, env, &mut trace.p, &mut trace.work);
        self.closed = closed;
        self.built = n;
        self.fueled = false;
        self.rest = 0.0;
    }

    /// Burns `burn` with `fuel` kg (of which `available` J is released at most) on to EVO, then fills the gas exchange
    /// at the manifolds' pressures; returns the cycle's books. One `copied` from another cylinder has burnt already ([`super::alike`]).
    #[expect(clippy::too_many_arguments, reason = "the fuel decision's whole input")]
    pub fn fuel(
        &mut self,
        table: &Table,
        cycle: Cycle,
        burn: Burn,
        fuel: (f64, f64, f64),
        env: &Surroundings,
        [p_exhaust, p_intake]: [f64; 2],
        copied: bool,
    ) -> Finished {
        let (mass, chemical, available) = fuel;
        let n = self.built;
        let Some(trace) = self.traces.slots.iter_mut().find(|t| t.cycle == n) else { return Finished::default() };
        let mut c = self.closed;
        if !copied {
            c.advance(table, EVO, burn, available, env, &mut trace.p, &mut trace.work);
        }
        exchange(table, cycle, p_exhaust, p_intake, &mut trace.p, &mut trace.work);
        let work = trace.total();
        self.closed = c;
        self.fueled = true;
        Finished {
            fuel: mass,
            air: c.m_ivc,
            chemical,
            released: c.released,
            wall: c.wall,
            blowby: c.blowby,
            blowby_mass: c.blowby_mass,
            work,
            exhaust: c.released - work - c.wall - c.blowby,
            exhaust_mass: c.m_ivc - c.blowby_mass + mass,
            p_max: c.p_max,
            t_fresh: c.t_fresh,
            knock: c.knock >= 1.0,
            intensity: (c.knock - 1.0).max(0.0),
            leaked: Shares::default(),
        }
    }
}
