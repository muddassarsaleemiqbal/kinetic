//! Jump leads from another car's battery onto a cold diesel's (`docs/catalogue/tools.md`, `jump_leads`): stout ones, a petrol station's thin ones, and the right ones the wrong
//! way round, which the diesel's own alternator meets with its diodes and its main fuse.

use kn_couple_machines::{Clipped, LeadSpec, Leads, PackLink, reach, strikes};
use kn_net::dc::{Diode, Fuse};
use kn_net::{Domain, Handle, Network, Node};
use kn_storage::pack::Pack;
use kn_units::{Amps, Kelvin, Meters, Seconds, Volts};

use super::super::specs::starting_battery;

/// The donor's battery, which it drove here with, °C.
const DRIVEN: f64 = 10.0;
/// The alternator's main fuse, A, its three pairs of diodes as one, A of saturation current, and their ideality: a pair in a row.
const MAIN: f64 = 150.0;
const DIODES: (f64, f64) = (3e-9, 3.6);
/// How far the last clamp is from the battery's vents: on its post, and on the block.
const LAST: [f64; 2] = [0.06, 0.6];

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
}

impl Help {
    /// The next kind.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::None => Self::Thin,
            Self::Thin => Self::Stout,
            Self::Stout => Self::Crossed,
            Self::Crossed => Self::None,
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
        Some(Self { pack: starting_battery(DRIVEN)?, link, leads, fuse, diodes, now: Jumping::default() })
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
            Help::Stout => (LeadSpec::STOUT, Clipped::Rightly),
            Help::Thin => (LeadSpec::THIN, Clipped::Rightly),
            Help::Crossed => (LeadSpec::STOUT, Clipped::Crossed),
        };
        self.leads.clip(net, spec, clipped);
        let own = self.pack.companion(Seconds::new(1.0)).map_or(0.0, |(e, _)| e.value());
        let across = match clipped {
            Clipped::Off => 0.0,
            Clipped::Rightly => own - flat.value(),
            Clipped::Crossed => own + flat.value(),
        };
        let sparked = strikes(Volts::new(across));
        let lights = LAST.map(|far| sparked && reach(gas) > Meters::new(far));
        self.now = Jumping { help, sparked, lights, blown: self.now.blown, ..Jumping::default() };
    }

    pub(super) fn before(&self, net: &mut Network<f64>, dt: Seconds) {
        self.link.before(net, &self.pack, dt);
    }

    pub(super) fn after(&mut self, net: &mut Network<f64>, dt: Seconds) {
        let donor = self.link.after(net, &mut self.pack, dt);
        self.leads.step(net, dt);
        let r = &mut self.now;
        r.amps = self.leads.current(net).value();
        r.donor = donor.voltage.value();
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
