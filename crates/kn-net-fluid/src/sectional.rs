//! A section of an open-centre sectional (bank) valve, as mobile machines use: ports C (the open-centre passage in),
//! N (the open-centre passage out, to the next section or the tank), P (the parallel pressure gallery), T (the tank
//! gallery), A and B.
//!
//! The pump's flow threads every section's open-centre passage, C to N, to the tank, so with every spool centred it
//! circulates at low pressure. A spool moved by `s` (−1 to 1) closes its section's passage by `|s|`, so the pump's
//! pressure rises until the gallery drives the actuator: P→A and B→T open by `s > 0`, P→B and A→T by `s < 0`
//! (Merritt, *Hydraulic Control Systems*, section 5.2, for each path as a metering orifice; Parker, *Mobile
//! Hydraulic Valves*, the open-centre parallel circuit). Its spool is a motor spool: in the centre A and B open to
//! the tank gallery, so no pressure is trapped in its lines, as a counterbalance valve on them needs (Sun Hydraulics,
//! *Counterbalance Valves*, technical tips: "the directional valve should have its A and B ports open to tank in
//! neutral"); [`SectionalValve::blocked`] is the other kind, a cylinder spool, which shuts them. A closed land leaks through its radial
//! clearance, 0.1 % of full area. The spool moves toward its
//! command at a finite rate (full stroke in 60 ms).
//!
//! The open-centre passage is its own bore, cored larger than the work ports: with every spool centred the pump's
//! whole flow threads it through each section in turn, so a bank's neutral drop is a few bar, not a work port's
//! metering drop a section (core stress gate, round 9: scene A's sections, their passage sized as their work ports,
//! idled the pumps at about 117 bar centred).
//!
//! A section may have a **fourth position** past the end of its work travel. [`SectionalValve::floating`]: a loader's lift, pushed on past
//! lower, opens both its ports to the tank and its passage again, so the bucket rides on the ground by its own weight. And
//! [`SectionalValve::regenerative`]: a bucket's dump, pushed on past dump, joins the rod end's oil to the pump's on its way to the cap, so
//! the rod runs out at `Q / (A_A − A_B)`, twice as fast or more, with only the rod's own area to push with (Merritt, section 5.2).
//!
//! A section may have a **load check** in its pressure bridge ([`SectionalValve::checked`]): as its spool cracks open, the gallery is still
//! below the load's pressure, and without the check the load falls back through the spool until the pump has caught up (Parker, *Mobile
//! Hydraulic Valves*, "load hold check").
//!
//! **Its oil pushes its spool shut.** Leaving a land at 69° the jets carry momentum along the spool, and the land they left lacks their pressure: each
//! open path pulls toward its closing with `F = 2 C_d C_v A Δp cos 69°`, 0.43 of the pressure drop on its opening (Merritt, section 5.6; von
//! Mises' angle). [`SectionalValve::flow_force`] is what a hand feels on its lever. On a solenoid
//! ([`SectionalValve::on_solenoid`]) with so many newtons and no more, that is its limit: past some `Q √Δp` it does not open all the way, or lets go,
//! which is the curve that every maker's sheet has for its small valves.
//!
//! The tank gallery is not the open-centre passage. A stack whose sections passed their return into the next one's
//! pressure port vented each motor spool into the oil driving the sections downstream (core stress gate, round 8).

use kn_units::{CubicMetersPerSecond, Newtons, SquareMeters};

use super::Fluid;
use super::orifice::{CD, VALVE_TRANSITION, orifice_flow};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The leak through a closed land, as a fraction of full area.
const LEAK: f64 = 1e-3;
/// Full stroke time, s.
const STROKE: f64 = 0.06;

/// A proportional spool's vents: the share of its travel they close over, and their area as a share of its work paths'
/// (notches; this crate's choice).
const NOTCH: [f64; 2] = [0.03, 0.1];
/// The least share of its flow its driver answers.
const STILL: f64 = 2e-3;
/// What a section's fourth position does, past the end of its work travel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Fourth {
    /// It has none.
    #[default]
    None,
    /// Past −1: both work ports stand open to the tank and the passage opens again, so what they hold follows the ground.
    Float,
    /// Past 1: B's oil joins the gallery's into A, so a rod runs out faster on the rod end's own oil and pushes less.
    Regenerative,
}

/// The leak through a cylinder spool's closed land: some 10 mL/min at 100 bar through a land of 50 mm² (a maker's sheet allows 5 to 20).
const SEALED: f64 = 4e-5;

/// `2 C_v cos 69°` over `2 C_d`: what a path's flow force is of `ρ Q²/A` (Merritt, section 5.6, with `C_v` 0.98).
const JET: f64 = 0.98 * 0.358_367_949_545_300_3 / CD;

/// A solenoid on a spool: its push held in, and its spring's against it at the centre and over a full stroke.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SpoolSolenoid {
    /// Its push.
    pub push: Newtons,
    /// Its centring spring's push at the centre and at the end of its stroke.
    pub spring: (Newtons, Newtons),
}

impl SpoolSolenoid {
    /// A size 6 valve's wet-pin DC solenoid (estimates of the class).
    pub const SIZE_6: Self = Self { push: Newtons::new(70.0), spring: (Newtons::new(20.0), Newtons::new(32.0)) };
}

/// Path terminal pairs: C→N, P→A, B→T, P→B, A→T.
const PATHS: [(usize, usize); 5] = [(0, 1), (2, 4), (5, 3), (2, 5), (4, 3)];

/// One section of an open-centre bank valve with a motor spool. Terminals: C, N, P, T, A, B.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SectionalValve {
    terminals: [Node; 6],
    area: SquareMeters,
    /// The open-centre passage's area fully open.
    centre: SquareMeters,
    fluid: Fluid,
    /// The travel its vents close over, and their area fully open as a share of the work paths'.
    vent: [f64; 2],
    /// The leak through a closed land, as a share of full area.
    #[serde(default = "motor_leak")]
    leak: f64,
    #[serde(default)]
    fourth: Fourth,
    /// Whether a load check keeps its ports' oil out of the gallery.
    #[serde(default)]
    checked: bool,
    /// What moves its spool, where that is not strong enough to be taken for granted.
    #[serde(default)]
    solenoid: Option<SpoolSolenoid>,
    spool: f64,
    /// The solenoids' command, −1 to 1: B, centre, A; −2 floats a section that can, 2 regenerates one that can.
    pub command: f64,
    flows: [f64; 5],
}

const fn motor_leak() -> f64 {
    LEAK
}

impl SectionalValve {
    /// A section whose work paths open to `area` and whose open-centre passage to `centre`, centred.
    #[must_use]
    pub fn new(terminals: [Node; 6], area: SquareMeters, centre: SquareMeters, fluid: Fluid) -> Self {
        let (vent, fourth) = ([1.0, 1.0], Fourth::None);
        Self {
            terminals,
            area,
            centre,
            fluid,
            vent,
            leak: LEAK,
            fourth,
            checked: false,
            solenoid: None,
            spool: 0.0,
            command: 0.0,
            flows: [0.0; 5],
        }
    }

    /// The section with a proportional spool: its vents are notches that close over the first [`NOTCH`] of its travel,
    /// so a part-open spool meters all it lets through to its actuator, where the switching spool above vents its
    /// pressure side's far line until it is nearly through its stroke.
    #[must_use]
    pub const fn proportional(self) -> Self {
        Self { vent: NOTCH, ..self }
    }

    /// The section with a cylinder spool: centred, it shuts both work ports off, so a loader's lift or a stabiliser stays where the lever
    /// was let go but for what leaks past its lands.
    #[must_use]
    pub const fn blocked(self) -> Self {
        Self { vent: [1.0, 0.0], leak: SEALED, ..self }
    }

    /// The section with a float position past −1, as a loader's lift has: both work ports open to the tank.
    #[must_use]
    pub const fn floating(self) -> Self {
        Self { fourth: Fourth::Float, ..self }
    }

    /// The section with a regenerative position past 1, as a dump cylinder's has: the oil that B sends out goes into A with the pump's, so
    /// the rod runs out at the pump's flow over its own area, and pushes with the pressure on that area alone.
    #[must_use]
    pub const fn regenerative(self) -> Self {
        Self { fourth: Fourth::Regenerative, ..self }
    }

    /// The section with a load check in its pressure bridge: no oil goes from a work port back into the gallery but past its seat.
    #[must_use]
    pub const fn checked(self) -> Self {
        Self { checked: true, ..self }
    }

    /// The section on `solenoid`: its spool goes only as far as that can push it.
    #[must_use]
    pub const fn on_solenoid(self, solenoid: SpoolSolenoid) -> Self {
        Self { solenoid: Some(solenoid), ..self }
    }

    /// Puts another in its place whose work paths open to `area`, on a solenoid or a lever, centred.
    pub const fn refit(&mut self, area: SquareMeters, solenoid: Option<SpoolSolenoid>) {
        (self.area, self.solenoid, self.spool) = (area, solenoid, 0.0);
    }

    /// The force of its oil on its spool at the last commit, toward its centre: every open path of its work ports.
    #[must_use]
    pub fn flow_force(&self) -> Newtons {
        let rho = self.fluid.density.value();
        let shut = 2.0 * self.leak * self.area.value();
        let paths = self.openings().into_iter().zip(self.flows).skip(1).filter(|(a, _)| *a > shut);
        Newtons::new(paths.map(|(a, q)| JET * rho * q * q / a).sum())
    }

    /// Where its solenoid takes its spool from here with `most` of travel to go: toward `target` by what it has over its spring and its oil.
    fn pulled(&self, s: SpoolSolenoid, target: f64, most: f64) -> f64 {
        let at = self.spool.abs();
        let spring = s.spring.0.value() + (s.spring.1.value() - s.spring.0.value()) * at;
        let on = target.abs() > 1e-9 && target * self.spool >= 0.0;
        let push = if on { s.push.value() } else { 0.0 };
        // At its centre its spring only holds it; the oil's own pull is against its opening.
        let net = push - spring - self.flow_force().value();
        let by = most * kn_math::det::clamp(net / s.push.value(), -1.0, 1.0);
        let to = kn_math::det::clamp(at + by, 0.0, 1.0);
        let way = if at > 0.0 { self.spool.signum() } else { target.signum() };
        way * if on { kn_math::det::min(to, kn_math::det::max(target.abs(), at)) } else { to }
    }

    /// How far it may go past the ends of its work travel: past −1 and past 1.
    const fn ends(&self) -> [f64; 2] {
        match self.fourth {
            Fourth::None => [-1.0, 1.0],
            Fourth::Float => [-2.0, 1.0],
            Fourth::Regenerative => [-1.0, 2.0],
        }
    }

    /// The command that opens a [`proportional`](Self::proportional) section's work paths to `share` of full, −1 to 1: past
    /// its notches' travel, over which its vents would let the line's oil back to the tank, as a proportional valve's driver
    /// steps its current over the spool's dead band.
    #[must_use]
    pub fn command_for(share: f64) -> f64 {
        let [travel, _] = NOTCH;
        let s = share.abs();
        if s > STILL { share.signum() * kn_math::det::max(s, travel) } else { 0.0 }
    }

    /// The open-centre passage's area that passes `flow` centred at a drop of `drop`, by the orifice law, which reads
    /// the drop's size alone (`Q = Cd A √(2 |Δp| / ρ)`; Merritt, *Hydraulic Control Systems*, 1967, section 3.2).
    #[must_use]
    pub fn centre_for(flow: CubicMetersPerSecond, drop: kn_units::Pascals, fluid: Fluid) -> SquareMeters {
        let speed = libm::sqrt(2.0 * libm::fabs(drop.value()) / fluid.density.value());
        SquareMeters::new(flow.value() / (super::orifice::CD * kn_math::det::max(speed, f64::MIN_POSITIVE)))
    }

    /// Each path's opening: C→N, P→A, B→T, P→B, A→T. The motor spool's A→T and B→T open toward the centre as its
    /// open-centre passage does, or over its notches' travel.
    fn openings(&self) -> [f64; 5] {
        let leak = self.leak;
        // How far it stands into its fourth position, 0 to 1, and where that leaves its work travel.
        let past = kn_math::det::max(self.spool.abs() - 1.0, 0.0);
        let s = kn_math::det::clamp(self.spool, -1.0, 1.0);
        let a = kn_math::det::max(s, 0.0);
        let b = kn_math::det::max(-s, 0.0);
        let centre = 1.0 - s.abs();
        let work = self.area.value();
        let [travel, share] = self.vent;
        let vent = share * kn_math::det::max(1.0 - s.abs() / travel, 0.0);
        let passage = self.centre.value();
        if past > 0.0 && matches!(self.fourth, Fourth::Float) {
            let [on, off] = [work * (1.0 + leak), work * (1.0 - past + leak)];
            return [passage * (past + leak), work * leak, work * (past + leak), off, on];
        }
        if past > 0.0 {
            let [on, off] = [work * (1.0 + leak), work * (1.0 - past + leak)];
            return [passage * leak, on, off, work * (past + leak), work * leak];
        }
        [
            passage * (centre + leak),
            work * (a + leak),
            work * (a + vent + leak),
            work * (b + leak),
            work * (b + vent + leak),
        ]
    }

    /// Path `k`'s flow and slope with `drop` over its opening `area`. Joining its rod end's oil to the gallery's, a regenerative section
    /// does so past its check.
    fn through(&self, k: usize, area: f64, drop: f64) -> (f64, f64) {
        let bridge = k == 1 || (k == 3 && self.spool <= 1.0);
        let shut = self.checked && bridge && drop < 0.0;
        let area = if shut { kn_math::det::min(area, self.area.value() * self.leak) } else { area };
        orifice_flow(area, drop, self.fluid.density.value(), VALVE_TRANSITION)
    }

    /// The spool's position, −1 to 1, and on to ±2 in a fourth position.
    #[must_use]
    pub fn spool(&self) -> f64 {
        self.spool
    }

    /// The flow C→N, P→A, B→T, P→B and A→T at the last commit.
    #[must_use]
    pub fn path_flows(&self) -> [CubicMetersPerSecond; 5] {
        self.flows.map(CubicMetersPerSecond::new)
    }
}

impl Element<f64> for SectionalValve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        for (k, (&(p, q), area)) in PATHS.iter().zip(self.openings()).enumerate() {
            let (f, g) = self.through(k, area, at(v, p) - at(v, q));
            between(flows, jac, 6, (p, q), f, g);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let mut flows = [0.0; 5];
        for (k, ((&(p, q), area), out)) in PATHS.iter().zip(self.openings()).zip(&mut flows).enumerate() {
            *out = self.through(k, area, at(v, p) - at(v, q)).0;
        }
        self.flows = flows;
        let [least, most] = self.ends();
        let target = kn_math::det::clamp(self.command, least, most);
        let most = ctx.dt.value() / STROKE;
        self.spool = match self.solenoid {
            Some(s) => self.pulled(s, target, most),
            None => self.spool + kn_math::det::max(kn_math::det::min(target - self.spool, most), -most),
        };
    }
}
