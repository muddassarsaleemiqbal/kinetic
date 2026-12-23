//! The state one cylinder is in: what faults, wear and abuse have left of its spark, its injector, its rings, its
//! valves and its part of the head gasket, and what abuse goes on doing to it.
//!
//! Each number is physical, and reaches the cycle where it acts:
//! - **Spark:** a dead plug, coil or lead fires nothing; the fuel drawn in goes out unburnt (`machines-engines.md` §3.2).
//! - **Injector:** the share of the commanded fuel it delivers, and how well it breaks that up. A worn one dribbles: its
//!   burn is longer and leaves more unburnt and more soot.
//! - **Leaks:** holes out of the closed cylinder beside the rings' own gap: rings worn or broken (to the crankcase, with
//!   their oil), valves that no longer seat (to the ports) and a failed gasket (to the water jacket). All take their gas
//!   at the cylinder's own state, so compression, starting and power fall as they grow.
//! - **Oil down the valve guides:** worn stem seals let it down on the manifold's vacuum, so a petrol engine smokes blue on the overrun.
//! - **Water:** what a failed gasket lets into it, and what that does (`water`).
//!
//! What does it (each constant marked `estimate` is one; `docs/decisions.md` §608):
//! - **Overheating.** The hottest of the gas-side walls must stay under about 400 °C in cast iron and 300 °C in aluminium (Heywood,
//!   *Internal Combustion Engine Fundamentals*, 2nd ed., 2018, §12.1). Above that the deck yields and the gasket on it
//!   opens, a millimetre squared for every [`WARP`] kelvin-seconds. Hotter still, the pistons swell to their bores and grip
//!   them, until the engine stands; cooled down they let go.
//! - **Over-revving.** Past the valve gear's float speed the valves no longer follow their cams and close late: the charge
//!   trapped falls. A quarter past it they meet the pistons, and bend.
//! - **Its valves' seats.** Every closing beats a valve into its seat, by the square of the speed it lands at, and at a red heat an iron seat welds to it and is torn: lead in the petrol, or a hard ring
//!   pressed in, keeps them apart. A soft seat run hard without either goes back into the head by a millimetre in 16,000 km (the order that road tests of unleaded petrol found;
//!   McGeehan, Gilmore and Thompson, SAE 881688, 1988), a hard one by a two-hundredth of that (estimate). Past the clearance in its valve gear ([`LASH`]) the valve
//!   no longer shuts, and its cylinder leaks round it.
//! - **Knock.** Above an intensity of a half (the knock integral less one) it breaks the ring lands.

use core::f64::consts::PI;

use super::cylinder::Finished;
use super::spec::EngineSpec;

/// The hottest gas-side wall an iron engine stands, K (Heywood: 400 °C).
const IRON: f64 = 673.15;
/// The hottest an aluminium one stands, K (Heywood: 300 °C).
const ALUMINIUM: f64 = 573.15;
/// How far the deck between a cylinder's valves stands over the water beside the mean of all its walls, crown and valves
/// among them, which is what the engine keeps (estimate: it puts a petrol engine's deck at 280 °C at rated speed and full
/// load, a diesel's at 170).
const SPOT: f64 = 1.2;
/// How far past aluminium's limit the hottest spot stands when the piston, which is of it in either kind of engine, starts to grip its bore, and is fast in it, K (estimates).
const GRIPS: [f64; 2] = [40.0, 100.0];
/// The kelvin-seconds past that open the gasket by [`OPENED`] (estimate: 30 K over for a minute and a half).
const WARP: f64 = 2.7e3;
/// The gasket's opening for each [`WARP`], m².
const OPENED: f64 = 1e-6;
/// The mean piston speeds at which valves float, diesel and spark engines, m/s (estimates: a third past the usual rated
/// 11.5 and 17 m/s of Heywood's table 2.1).
const FLOAT: [f64; 2] = [15.0, 23.0];
/// The charge lost for each part of the float speed past it (estimate).
const LATE: f64 = 2.5;
/// How far past the float speed the valves meet the pistons, parts of it (estimate).
const MEET: f64 = 0.25;
/// What a bent valve leaves open, m² (a tenth of a millimetre round a 32 mm seat), for each cycle it is struck, and the
/// most it can.
const BENT: (f64, f64) = (1e-5, 1e-4);
/// How far each closing at its float speed beats a soft seat back, and a hard one, m, the valve gear's clearance, m, and a seat's girth, m.
const BEATS: [f64; 2] = [4.5e-10, 2.3e-12];
const LASH: f64 = 0.3e-3;
const GIRTH: f64 = 0.1;
/// The knock intensity that breaks nothing.
const HARMLESS: f64 = 0.5;
/// The knocking cycles at an intensity of one past [`HARMLESS`] that break the ring lands (estimate: a minute of a
/// four-stroke at 4,000 rpm).
const LANDS: f64 = 2_000.0;
/// The rings' gap once their lands are broken, over a new one's (estimate).
const BROKEN: f64 = 12.0;

/// One cylinder's state.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Condition {
    /// True while its spark plug fires.
    pub spark: bool,
    /// The share of the commanded fuel its injector delivers: 1 as built, 0 shut or cut off, over 1 leaking.
    pub injector: f64,
    /// How well that fuel is broken up, 1 as built to 0 a dribble.
    pub spray: f64,
    /// Its rings' gap over a new set's.
    pub rings: f64,
    /// What its valves leave open when shut, m².
    pub valves: f64,
    /// Its head gasket's opening to the water jacket, m².
    pub gasket: f64,
    /// How far knock has gone in breaking its ring lands, 0 to 1.
    pub lands: f64,
    /// Its valve stems' seals' leak over a new set's: they let oil down the guides on the manifold's vacuum.
    pub seals: f64,
    /// The coolant that stands on its piston, kg.
    pub pool: f64,
    /// How far its valves' seats have been beaten back into the head since their clearance was last set, m, and whether they are of soft iron.
    #[serde(default)]
    pub seats: f64,
    /// See above.
    #[serde(default)]
    pub soft: bool,
    /// How much shorter its connecting rod is than it was built, bent, m.
    pub rod: f64,
}

impl Default for Condition {
    fn default() -> Self {
        Self {
            spark: true,
            injector: 1.0,
            spray: 1.0,
            rings: 1.0,
            valves: 0.0,
            gasket: 0.0,
            lands: 0.0,
            seals: 1.0,
            pool: 0.0,
            seats: 0.0,
            soft: false,
            rod: 0.0,
        }
    }
}

/// Where a cylinder's leaking gas went, shares of it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Shares {
    /// Past the rings, to the crankcase.
    pub rings: f64,
    /// Through the gasket, to the water.
    pub gasket: f64,
}

impl Condition {
    /// The whole area its gas leaks by, m², with `new` the area past a new set of rings.
    pub(super) fn leak(&self, new: f64) -> f64 {
        new * self.rings.max(0.0) + self.valves.max(0.0) + self.stands_off() + self.gasket.max(0.0)
    }

    /// Where what leaks by [`Self::leak`] goes.
    pub(super) fn shares(&self, new: f64) -> Shares {
        let all = self.leak(new).max(1e-18);
        Shares { rings: new * self.rings.max(0.0) / all, gasket: self.gasket.max(0.0) / all }
    }

    /// What its seats have been beaten back past the clearance leaves open, m²: no more than a valve burnt through does.
    #[must_use]
    pub fn stands_off(&self) -> f64 {
        (GIRTH * (self.seats - LASH)).clamp(0.0, BENT.1)
    }

    /// `cycles` of its valves landing at `omega`, whose gear floats from `float`.
    pub fn land(&mut self, omega: f64, float: f64, cycles: f64) {
        let [soft, hard] = BEATS;
        let share = omega / float.max(1e-9);
        self.seats += if self.soft { soft } else { hard } * share * share * cycles;
    }

    /// A finished cycle's knock on its ring lands.
    pub(super) fn knocked(&mut self, f: &Finished) {
        if self.lands < 1.0 {
            self.lands += (f.intensity - HARMLESS).max(0.0) / LANDS;
            if self.lands >= 1.0 {
                self.rings *= BROKEN;
            }
        }
    }

    /// `dt` s with its walls at a mean of `wall` K, `water` behind them, where their hottest spot stands `limit`.
    pub(super) fn heated(&mut self, (wall, water): (f64, f64), limit: f64, dt: f64) {
        self.gasket += (water + SPOT * (wall - water) - limit).max(0.0) * dt / WARP * OPENED;
    }

    /// A cycle at `omega` of a valve gear that floats from `float`: bent past [`MEET`] beyond it.
    pub(super) fn revved(&mut self, omega: f64, float: f64) {
        self.land(omega, float, 1.0);
        if omega > (1.0 + MEET) * float {
            self.valves = (self.valves + BENT.0).min(BENT.1).max(self.valves);
        }
    }
}

/// How hard a piston grips its bore with its walls at a mean of `wall` K and `water` behind them, 0 to 1.
pub(super) fn grip(wall: f64, water: f64) -> f64 {
    let over = water + SPOT * (wall - water) - ALUMINIUM;
    ((over - GRIPS[0]) / (GRIPS[1] - GRIPS[0])).clamp(0.0, 1.0)
}

/// The share of its charge a cylinder still traps at `omega` with valves that float from `float`.
pub(super) fn closing(omega: f64, float: f64) -> f64 {
    (1.0 - LATE * (omega / float.max(1e-9) - 1.0)).clamp(0.0, 1.0)
}

impl EngineSpec {
    /// The hottest its gas-side walls may be, K: a diesel's iron, a spark engine's aluminium.
    #[must_use]
    pub const fn hottest_wall(&self) -> f64 {
        if self.fuel.is_diesel() { IRON } else { ALUMINIUM }
    }

    /// The crank speed at which its valves float, rad/s.
    #[must_use]
    pub fn float_speed(&self) -> f64 {
        let [diesel, spark] = FLOAT;
        PI * if self.fuel.is_diesel() { diesel } else { spark } / self.geometry.stroke.max(1e-6)
    }
}
