//! A tractor's power split with its hydraulic leg made of oil (`gearbox_power_split`, `machines-drivetrain.md` §4.5;
//! Renius, *Fundamentals of Tractor Design*, 2020, ch. 6): the engine turns a planetary set's carrier and a hydrostatic
//! pump, the pump's motor turns the sun, and the ring turns the wheels. `kn_drivetrain::gearbox::PowerSplit` is the same
//! box with its leg a ratio at a set efficiency; here the leg is [`kn_net_fluid::Hydrostat`], so its efficiency, its
//! creep, its reliefs and its heat are its units' own.
//!
//! With `k = z_r / z_s = 2` and the motor geared 3:1 up to the sun, the ring stands still at the pump's full stroke, runs
//! at one and a half times the engine's speed with the leg centred (all the power through the gears) and faster past
//! centre. The leg's motor is taken on the sun's own shaft, its gear folded into its displacement.
//!
//! With its [`Ranges`] the same leg drives the tractor from standing to road speed: the output runs from nothing to three times the engine's speed.

use core::f64::consts::PI;

use kn_drivetrain::Shaft;
use kn_drivetrain::gearbox::Planetary;
use kn_engine::engine::{Engine, Inputs};
use kn_net::fluid::{Hydrostat, HydrostatSpec, SwashSpec, SwashUnit};
use kn_units::CubicMetersPerRadian;

use super::ranges::Ranges;
use super::{DT, SET, engine, loop_spec, tank};
use crate::Coupled;
use crate::machines::stand::Stand;

/// The set's teeth, sun and ring, and its efficiency.
const TEETH: (f64, f64) = (30.0, 60.0);
const MESH: f64 = 0.985;
/// The leg's units, cc a turn each.
const UNIT: f64 = 160.0;
/// The motor's gear up to the sun, and the one of a split with ranges: its leg swings from one end to the other, so its motor has stroke left there
/// for what its leaks take.
const GEAR: f64 = 3.0;
pub(super) const RANGED: f64 = 3.4;
/// The tractor's mass as the ring's shaft feels it, kg·m² (8 t on 0.9 m wheels behind 25:1).
const INERTIA: f64 = 10.4;
/// The same as the output of a split with ranges feels it, behind 45:1.
const BEHIND: f64 = 3.2;
/// How the speed control trims the stroke: a share of full stroke for each share of the engine's speed it is off by, and
/// what it adds of that each second.
const TRIM: (f64, f64) = (0.2, 1.0);
/// How fast the control lets the ratio change, 1/s, and the share of the engine's set speed at which it lets it rise no
/// further, falling back below it as fast as it rose above: a box that kept on pulled its engine down for good (a
/// tractor's load-limit control; Renius, ch. 6).
const RAMP: f64 = 0.15;
/// The output's speed over the engine's that it can reach, alone and with its ranges.
const MOST: (f64, f64) = (2.9, 2.95);
const LUGGED: (f64, f64) = (0.9, 0.05);

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SplitReading {
    /// The engine's speed, rpm.
    pub engine: f64,
    /// The output's speed over the engine's.
    pub ratio: f64,
    /// The leg's stroke.
    pub stroke: f64,
    /// The power into the box from the engine's shaft and out of its ring, W.
    pub power: (f64, f64),
    /// The power the leg carries, W: its motor's shaft's, positive where it gives the sun power.
    pub leg: f64,
    /// The leg's heat, W.
    pub heat: f64,
    /// The range it is in, from 1, and whether both ranges' packs hold.
    pub range: (usize, bool),
    /// Whether its range's pack holds without slipping.
    pub holds: bool,
}

/// The split on its stand.
pub struct SplitRig {
    stand: Stand,
    oil: Coupled<f64>,
    engine: Engine,
    drive: Hydrostat,
    /// The engine's shaft (the carrier), the sun's and the output's, which is the ring's where it has no ranges.
    shafts: [Shaft; 3],
    ranges: Option<Ranges>,
    /// The sun's speed over the engine's with the leg's stroke full.
    gear: f64,
    /// The load on the output, N·m, against its forward turning (a hill's: it does not turn round with the ring).
    load: f64,
    /// The output's speed over the engine's it is asked for, what the box's control asks of its leg now on the way there
    /// ([`RAMP`]), and the trim that has built up, positive to go faster.
    asked: f64,
    ramped: f64,
    trim: f64,
    /// The heat that its gears and packs had made by the last step, J, and what they make now, W.
    made: f64,
    rubs: f64,
}

impl SplitRig {
    /// The split standing still under `load` N·m, its engine at its set speed.
    #[must_use]
    pub fn new(load: f64) -> Option<Self> {
        Self::laid(load, false)
    }

    /// The split with two ranges behind it, standing still likewise.
    #[must_use]
    pub fn ranged(load: f64) -> Option<Self> {
        Self::laid(load, true)
    }

    fn laid(load: f64, ranged: bool) -> Option<Self> {
        let gear = if ranged { RANGED } else { GEAR };
        let mut stand = Stand::new(DT)?;
        let engine = engine()?;
        let crank = stand.shaft(1.5, SET)?;
        let sun = stand.shaft(0.02, (1.0 + TEETH.1 / TEETH.0) * SET)?;
        let ring = stand.shaft(if ranged { 0.04 } else { INERTIA }, 0.0)?;
        let set = Planetary::new(&mut stand.line, (Some(sun), Some(ring), Some(crank)), TEETH, MESH);
        let _ = stand.line.add(set);
        let ranges = if ranged { Some(Ranges::new(&mut stand, [crank, sun, ring], BEHIND)?) } else { None };
        let (mut net, tank) = tank();
        let mut spec = loop_spec();
        spec.pump.displacement = CubicMetersPerRadian::from_cc_per_rev(UNIT);
        let motor = SwashSpec {
            displacement: CubicMetersPerRadian::from_cc_per_rev(UNIT / gear),
            rated_speed: spec.motor.rated_speed * gear,
            ..spec.motor
        };
        let drive = Hydrostat::new(&mut net, tank, &HydrostatSpec { motor, ..spec });
        let mut oil = Coupled::new(net);
        let (engine_joint, sun_joint) = (stand.joint(crank)?, stand.joint(sun)?);
        oil.link(engine_joint, drive.pump);
        oil.link(engine_joint, drive.charge);
        oil.link(sun_joint, drive.motor);
        let shafts = [crank, sun, ranges.as_ref().map_or(ring, |r| r.out)];
        let (asked, ramped, trim) = (0.0, 0.0, 0.0);
        let mut rig =
            Self { stand, oil, engine, drive, shafts, ranges, gear, load, asked, ramped, trim, made: 0.0, rubs: 0.0 };
        if let Some(p) = rig.oil.net.get_mut(rig.drive.pump) {
            *p = p.clone().at_stroke(3.0 / gear);
        }
        Some(rig)
    }

    /// Asks for the output's speed over the engine's.
    pub fn ask(&mut self, ratio: f64) {
        if ratio.is_finite() {
            self.asked = ratio.clamp(0.0, if self.ranges.is_some() { MOST.1 } else { MOST.0 });
        }
    }

    /// What it is asked for.
    #[must_use]
    pub const fn asked(&self) -> f64 {
        self.asked
    }

    /// The load on the output, N·m.
    #[must_use]
    pub const fn load(&self) -> f64 {
        self.load
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// Its sun's and its output's speeds, rad/s.
    #[must_use]
    pub fn turns(&self) -> [f64; 2] {
        let [_, sun, out] = self.shafts;
        [sun, out].map(|s| self.stand.motion(s).1)
    }

    /// Sets the load on the output, N·m.
    pub fn set_load(&mut self, load: f64) {
        self.load = if load.is_finite() { load } else { self.load };
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let [crank, _, out_shaft] = self.shafts;
        let (theta, omega) = self.stand.motion(crank);
        let out = self.engine.step(&Inputs::warm(theta, omega, DT, 1.0));
        self.stand.line.apply(crank, out.torque, out.damping);
        self.stand.line.apply(out_shaft, -self.load, 0.0);
        // By Willis `ω_ring = ((1 + k) − r_h) ω_engine / k`, `r_h` three times the stroke; the leg's creep under its
        // load is trimmed off.
        let k = TEETH.1 / TEETH.0;
        let spare = ((omega / SET - LUGGED.0) / LUGGED.1).clamp(-1.0, 1.0);
        if !self.ranges.as_ref().is_some_and(Ranges::meets) {
            self.ramped += (self.asked - self.ramped).clamp(-RAMP * DT, RAMP * spare * DT);
        }
        let now = self.stand.motion(out_shaft).1 / omega.max(0.1 * SET);
        let (sun, way, meets) = match &mut self.ranges {
            Some(r) => {
                self.ramped = r.within(self.ramped);
                r.shift(&mut self.stand, (now, self.asked));
                (r.sun(self.ramped), r.way(), r.meets())
            }
            None => ((1.0 + k) - k * self.ramped, -1.0, false),
        };
        // While both packs hold, the output is off by nothing that the leg could mend.
        let off = if meets { 0.0 } else { self.ramped - now };
        self.trim = (self.trim + TRIM.1 * off * DT).clamp(-0.3, 0.3);
        self.drive.drive(&mut self.oil.net, sun / self.gear + way * (self.trim + TRIM.0 * off));
        self.stand.step_with(core::slice::from_mut(&mut self.oil));
        let made = self.stand.line.heat();
        (self.rubs, self.made) = ((made - self.made) / DT, made);
    }

    /// Runs `seconds`.
    pub fn run(&mut self, seconds: f64) {
        let mut left = seconds;
        while left > 0.5 * DT {
            self.step();
            left -= DT;
        }
    }

    /// Its solves that failed or did not converge.
    #[must_use]
    pub const fn faults(&self) -> (u32, u32) {
        (self.oil.failures, self.oil.unconverged)
    }

    /// What it shows, at rest in its speed: the box's input is what its oil units and its carrier take, found from its
    /// losses and its output.
    #[must_use]
    pub fn reading(&self) -> SplitReading {
        let net = &self.oil.net;
        let [e, s, r] = self.shafts.map(|s| self.stand.motion(s).1);
        let out = self.load * r;
        let heat = self.drive.heat(net);
        let torque = |u| net.get(u).map_or(0.0, |u: &SwashUnit| u.torque().value());
        SplitReading {
            engine: e * 30.0 / PI,
            ratio: r / e,
            stroke: net.get(self.drive.pump).map_or(0.0, SwashUnit::stroke),
            power: (out + heat + self.rubs, out),
            leg: -torque(self.drive.motor) * s,
            heat,
            range: self.ranges.as_ref().map_or((1, false), |r| (r.range + 1, r.meets())),
            holds: self.ranges.as_ref().is_none_or(|r| r.holds(&self.stand)),
        }
    }
}
