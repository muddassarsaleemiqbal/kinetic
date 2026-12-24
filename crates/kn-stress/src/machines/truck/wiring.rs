//! The truck's 24 V wiring, as far as its eddy-current retarder needs it (`machines-drivetrain.md` §3.2, "drawing real excitation current from the 24 V bus"): two 90 A·h batteries in a
//! row, the alternator on the engine's belt, what a truck always burns, and the retarder's coils behind their chopper.
//!
//! The coils' field, and so the root of the torque, goes as their current. The control gives them `u I₀` by the share of the time it has them on the bus, and
//! no more than the bus drives through them all the time, `V / R`: `R` climbs with their own heat, so a long hill leaves less of the retarder, and an alternator turned slowly in a high
//! gear leaves the batteries to feed it.

use kn_couple_machines::PackLink;
use kn_net::dc::{Alternator, Resistor, Saturation};
use kn_net::{Domain, Handle, Network, Node, PortMotion};
use kn_storage::pack::Pack;
use kn_units::{Amps, Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts};

use super::super::specs::starting_battery;

/// What the truck burns as it runs, Ω: 10 A.
const LAMPS: f64 = 2.8;
/// The coils: A at full field, Ω at 20 °C, their copper's heat, J/K, and what the rotors' wind takes from them, W/K standing and for each rad/s (estimates
/// of a 700 N·m retarder's, whose makers ask for some 100 A at 24 V).
const COILS: (f64, f64, f64, [f64; 2]) = (95.0, 0.22, 5e3, [6.0, 0.10]);
/// The alternator's turns for one of the crank's.
const PULLEY: f64 = 3.6;
/// The middle of the engine's speeds, rad/s.
const MIDDLE: f64 = 180.0;
/// The air's temperature, K, copper's resistance's rise, 1/K (IEC 60028), and the coils' circuit while nothing asks for them, Ω.
const AIR: f64 = 293.15;
const COPPER: f64 = 0.003_93;
const OPEN: f64 = 1e6;

/// The wiring.
pub(super) struct Wiring {
    net: Network<f64>,
    /// The two batteries, and how each is on the bus.
    batteries: [(Pack, PackLink); 2],
    live: Node,
    alternator: Handle<Alternator>,
    coils: Handle<Resistor>,
    /// The coils' temperature, K, their current, A, and how far the alternator has turned, rad.
    hot: f64,
    amps: f64,
    turned: f64,
}

impl Wiring {
    /// Charged, and nothing on but the lamps. `None` if a battery cannot be built.
    pub(super) fn new() -> Option<Self> {
        let mut net = Network::<f64>::default();
        let live = net.node(Domain::Electric);
        let middle = net.node(Domain::Electric);
        let batteries = [
            (starting_battery(20.0)?, PackLink::new(&mut net, live, middle)),
            (starting_battery(20.0)?, PackLink::new(&mut net, middle, Node::REFERENCE)),
        ];
        net.add(Resistor::new(live, Node::REFERENCE, Ohms::new(LAMPS)));
        let coils = net.add(Resistor::new(live, Node::REFERENCE, Ohms::new(OPEN)));
        let field = Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 };
        let alternator = Alternator::new(
            (live, Node::REFERENCE),
            VoltSecondsPerRadian::new(0.33),
            (Ohms::new(0.08), Henries::new(6.5e-4), 6),
            (Ohms::new(8.0), Henries::new(0.8), field),
        );
        let alternator = net.add(alternator.holding(Volts::new(28.4)));
        Some(Self { net, batteries, live, alternator, coils, hot: AIR, amps: 0.0, turned: 0.0 })
    }
    /// A step of `dt` with the engine at `engine` and the retarder's rotors at `rotors` rad/s, its control asking for the share `asked` of the full field: the share the
    /// coils have.
    pub(super) fn step(&mut self, (engine, rotors): (f64, f64), asked: f64, dt: f64) -> f64 {
        let (full, cold, heat, [still, wind]) = COILS;
        let resists = cold * (1.0 + COPPER * (self.hot - AIR));
        let bus = self.bus();
        // On the bus for a share `d` of the time they carry `d V / R`, and take `d` of that from it.
        let on = if asked > 0.0 && bus > 0.0 { (asked * full * resists / bus).min(1.0) } else { 0.0 };
        if let Some(c) = self.net.get_mut(self.coils) {
            c.set_resistance(Ohms::new((resists / (on * on).max(1e-9)).min(OPEN)));
        }
        let rate = PULLEY * engine;
        self.turned += rate * dt;
        let turning = PortMotion::Turning { angle: Radians::new(self.turned), rate: RadiansPerSecond::new(rate) };
        self.net.set_motion(self.alternator, turning);
        for (pack, link) in &mut self.batteries {
            link.before(&mut self.net, pack, Seconds::new(dt));
        }
        let _ = self.net.step(Seconds::new(dt));
        for (pack, link) in &mut self.batteries {
            let _ = link.after(&self.net, pack, Seconds::new(dt));
        }
        self.amps = on * self.bus() / resists;
        self.hot += dt * (self.amps * self.amps * resists - (still + wind * rotors.abs()) * (self.hot - AIR)) / heat;
        self.amps / full
    }

    /// The torque its alternator puts on the crank, N·m: against it.
    pub(super) fn drags(&self) -> f64 {
        self.net.get(self.alternator).map_or(0.0, |a| PULLEY * a.torque().value())
    }

    fn bus(&self) -> f64 {
        self.net.potential(self.live)
    }

    /// Runs its alternator `hours` more at the middle of its engine's speeds, for its brushes; or, with none, fits new ones.
    pub(super) fn wear(&mut self, hours: f64) {
        if let Some(a) = self.net.get_mut(self.alternator) {
            a.wear_brushes(RadiansPerSecond::new(PULLEY * MIDDLE), Seconds::new(3_600.0 * hours));
        }
    }

    /// Runs the batteries down to `share` of their charge.
    pub(super) fn flatten(&mut self, share: f64) {
        for (pack, _) in &mut self.batteries {
            let spec = pack.spec().clone();
            for cell in pack.cells_mut() {
                cell.set_state_of_charge(&spec, share);
            }
        }
    }

    /// What it shows now.
    pub(super) fn reading(&self) -> WiringReading {
        let given = self.net.get(self.alternator).map_or(0.0, |a| a.current().value());
        let left = self.batteries[0].0.cells().first().map_or(0.0, kn_storage::cell::Cell::state_of_charge);
        let brushes = self.net.get(self.alternator).map_or(0.0, Alternator::brushes_worn);
        WiringReading { brushes, bus: self.bus(), given, coils: self.amps, hot: self.hot - 273.15, left }
    }
}

/// The truck's wiring.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WiringReading {
    /// Its bus, V.
    pub bus: f64,
    /// What its alternator gives, and the current in its retarder's coils, A.
    pub given: f64,
    /// See above.
    pub coils: f64,
    /// The coils' temperature, °C, and what is left in its batteries, 0 to 1.
    pub hot: f64,
    /// See above.
    pub left: f64,
    /// The share of its alternator's brushes gone.
    pub brushes: f64,
}
