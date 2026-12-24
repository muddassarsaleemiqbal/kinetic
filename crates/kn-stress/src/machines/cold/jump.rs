//! Jump leads from another car's battery onto a cold diesel's (`docs/catalogue/tools.md`, `jump_leads`): stout ones, a petrol station's thin ones, and the right ones the wrong
//! way round, which the diesel's own alternator meets with its diodes and its main fuse. Or a start module of supercapacitors on the stout ones
//! ([`SupercapString`]), which gives its current however cold it is and is empty after a few tries; its cells are not all alike, and a clamp on each keeps the least of them from its
//! limit.

use kn_couple_machines::{Clipped, LeadSpec, Leads, PackLink, reach, strikes};
use kn_net::dc::{Diode, Fuse};
use kn_net::{Domain, Handle, Network, Node};
use kn_storage::pack::Pack;
use kn_storage::supercap::{Balancer, SupercapSpec, SupercapString};
use kn_units::{Amps, Farads, Kelvin, Meters, Ohms, Seconds, Volts};

use super::super::specs::starting_battery;

/// The donor's battery, which it drove here with, °C.
const DRIVEN: f64 = 10.0;
/// The alternator's main fuse, A, its three pairs of diodes as one, A of saturation current, and their ideality: a pair in a row.
const MAIN: f64 = 150.0;
const DIODES: (f64, f64) = (3e-9, 3.6);
/// How far the last clamp is from the battery's vents: on its post, and on the block.
const LAST: [f64; 2] = [0.06, 0.6];

/// The start module: six 3,000 F cells in a row, 500 F and 2 mΩ at 16 V, as a truck's is, and what it was charged to, V a cell (Zubieta and Bonert's cell scaled,
/// decision §188, its resistance with its bars').
const MODULE: (SupercapSpec, f64) = (
    SupercapSpec {
        c0: Farads::new(2000.0),
        kv: 400.0,
        esr: Ohms::new(0.35e-3),
        leak: Ohms::new(500.0),
        rated: Volts::new(2.7),
        series: 6,
    },
    2.5,
);
/// What each of its cells holds of that, as they come from a batch, and the clamp's voltage and its current, A.
const CELLS: [f64; 6] = [1.0, 0.98, 1.02, 0.90, 1.01, 0.99];
const CLAMP: (f64, f64) = (2.7, 1.0);

/// The leads that somebody brings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Help {
    /// None.
    #[default]
    None,
    /// 25 mm² ones.
    Stout,
    /// 10 mm² ones.
    Thin,
    /// The 25 mm² ones crossed.
    Crossed,
    /// The 25 mm² ones from a start module of supercapacitors.
    Module,
}

impl Help {
    /// The next kind.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::None => Self::Thin,
            Self::Thin => Self::Stout,
            Self::Stout => Self::Crossed,
            Self::Crossed => Self::Module,
            Self::Module => Self::None,
        }
    }
}

/// What the leads do.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Jumping {
    /// Which they are.
    pub help: Help,
    /// What goes out of the donor, A, and what its battery stands at, V.
    pub amps: f64,
    /// See `amps`.
    pub donor: f64,
    /// What both leads lose, V, and how warm their copper is, °C.
    pub lost: f64,
    /// See `lost`.
    pub celsius: f64,
    /// The least and the most that a cell of the start module stands at, V.
    pub cells: (f64, f64),
    /// Whether their jackets have run.
    pub ran: bool,
    /// Whether the last clamp sparked as it went on, and whether that would have lit the battery's gas on its post, and on the block.
    pub sparked: bool,
    /// See `sparked`.
    pub lights: [bool; 2],
    /// The most that has gone through the alternator's diodes, A, and whether its main fuse has blown.
    pub diodes: f64,
    /// See `diodes`.
    pub blown: bool,
}

/// The other car, its leads, and the diesel's alternator standing still.
pub(super) struct Donor {
    pack: Pack,
    module: SupercapString,
    link: PackLink,
    leads: Leads,
    fuse: Handle<Fuse>,
    diodes: Handle<Diode>,
    now: Jumping,
}

impl Donor {
    /// One whose leads go to `live`, the diesel's plus as its engine sees it, and its earth.
    pub(super) fn new(net: &mut Network<f64>, live: Node, air: Kelvin) -> Option<Self> {
        let [plus, minus, behind] = [(); 3].map(|()| net.node(Domain::Electric));
        let link = PackLink::new(net, plus, minus);
        let leads = Leads::new(net, [plus, minus], [live, Node::REFERENCE], air);
        let fuse = net.add(Fuse::cartridge(behind, live, Amps::new(MAIN)));
        let (saturation, ideality) = DIODES;
        let diodes = net.add(Diode::new(Node::REFERENCE, behind, Amps::new(saturation), ideality));
        let (spec, each) = MODULE;
        let (at, most) = CLAMP;
        let clamps = Balancer::Clamps(Volts::new(at), Amps::new(most));
        let mut module = SupercapString::new(spec, &CELLS, Volts::new(each), clamps);
        module.set_temperature(air);
        Some(Self { pack: starting_battery(DRIVEN)?, module, link, leads, fuse, diodes, now: Jumping::default() })
    }

    /// Clips `help` on, the flat battery standing at `flat` and gassing by `gas`, m³/s.
    pub(super) fn clip(
        &mut self,
        net: &mut Network<f64>,
        help: Help,
        flat: Volts,
        gas: kn_units::CubicMetersPerSecond,
    ) {
        let (spec, clipped) = match help {
            Help::None => (LeadSpec::STOUT, Clipped::Off),
            Help::Stout | Help::Module => (LeadSpec::STOUT, Clipped::Rightly),
            Help::Thin => (LeadSpec::THIN, Clipped::Rightly),
            Help::Crossed => (LeadSpec::STOUT, Clipped::Crossed),
        };
        self.leads.clip(net, spec, clipped);
        let own = if help == Help::Module {
            self.module.volts().value()
        } else {
            self.pack.companion(Seconds::new(1.0)).map_or(0.0, |(e, _)| e.value())
        };
        let across = match clipped {
            Clipped::Off => 0.0,
            Clipped::Rightly => own - flat.value(),
            Clipped::Crossed => own + flat.value(),
        };
        let sparked = strikes(Volts::new(across));
        let lights = LAST.map(|far| sparked && reach(gas) > Meters::new(far));
        self.now = Jumping { help, sparked, lights, blown: self.now.blown, ..Jumping::default() };
    }

    pub(super) fn before(&mut self, net: &mut Network<f64>, dt: Seconds) {
        if self.now.help == Help::Module {
            self.link.stamp(net, Some(self.module.companion(dt)));
        } else {
            self.link.before(net, &mut self.pack, dt);
        }
    }

    pub(super) fn after(&mut self, net: &mut Network<f64>, dt: Seconds) {
        let donor = if self.now.help == Help::Module {
            self.module.advance(self.link.current(net), dt)
        } else {
            self.link.after(net, &mut self.pack, dt).voltage
        };
        self.leads.step(net, dt);
        let r = &mut self.now;
        r.amps = self.leads.current(net).value();
        r.donor = donor.value();
        let (least, most) = self.module.spread();
        r.cells = (least.value(), most.value());
        r.lost = self.leads.loses(net).0.value();
        r.celsius = self.leads.copper().to_celsius();
        r.ran = self.leads.ran();
        r.diodes = kn_math::det::max(r.diodes, net.get(self.diodes).map_or(0.0, |d| d.current().value()));
        r.blown = net.get(self.fuse).is_some_and(Fuse::blown);
    }

    pub(super) const fn now(&self) -> Jumping {
        self.now
    }
}
