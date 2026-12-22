//! A hydraulic circuit's oil kept clean, or not (`damage-wear-wear-faults.md` §2.6): its tank's dirt, the strainer its pumps draw
//! through, the filter its oil comes back through with a bypass valve round it, and the pumps the dirt grinds open.
//!
//! Nothing here says that a pump is worn out. The dirt stirred into the tank goes through the pumps at the tank's own concentration
//! ([`Dirt`]) and opens their gaps ([`PumpWear`]), which leak in the network. The filter takes out what goes through its element, and as
//! it loads it holds the oil back until the bypass valve lets that by, dirt and all; so a circuit cleans itself of a handful of dust in a
//! minute or two, and once its filter is full it does not. What harm sharp dust does, it does on its first passes under pressure: standing at idle until the
//! filter has it costs nothing. A rag over the strainer pulls a vacuum at the pumps, and they starve
//! ([`Pump::drawing`]) and pit.

use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Leak, Pump, Relief};
use kn_units::{CubicMeters, CubicMetersPerSecond, Kilograms, Pascals, Seconds};
use kn_wear::{Dirt, Filter, PumpWear};

/// The drop over a clean strainer at its rated flow, bar.
const STRAINER: f64 = 0.04;
/// The drop at which a filter's red button comes up, as a share of its bypass valve's (makers set it a little under).
const BUTTON: f64 = 0.8;

/// A tank, its strainer and return filter, and the pumps between them.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct OilCare {
    /// The dirt in the tank.
    pub dirt: Dirt,
    /// The return filter's element.
    pub filter: Filter,
    /// The oil in the circuit, m³.
    oil: f64,
    /// The share of the strainer that something lies over.
    covered: f64,
    pumps: Vec<(Handle<Pump>, PumpWear)>,
    strainer: Handle<Leak>,
    element: Handle<Leak>,
    bypass: Option<Handle<Relief>>,
}

impl OilCare {
    /// Puts a strainer between `tank` and `suction`, and `filter` between `back` and the tank, for a circuit of `oil`.
    #[must_use]
    pub fn new(
        net: &mut Network<f64>,
        [tank, suction, back]: [Node; 3],
        filter: Filter,
        (oil, dirt): (CubicMeters, Dirt),
    ) -> Self {
        let strainer = net.add(Leak::new(tank, suction, filter.flow, Pascals::from_bar(STRAINER)));
        let element = net.add(Leak::new(back, tank, filter.flow, filter.clean));
        let bypass = filter.bypass.map(|at| net.add(Relief::new(back, tank, at, filter.flow)));
        Self { dirt, filter, oil: oil.value(), covered: 0.0, pumps: Vec::new(), strainer, element, bypass }
    }

    /// Has `pump`, which displaces `turn` in a turn, ground by what goes through it.
    pub fn watch(&mut self, pump: Handle<Pump>, turn: CubicMeters) {
        self.pumps.push((pump, PumpWear::new(turn)));
    }

    /// Puts `dust` into the tank.
    pub fn spill(&mut self, dust: Kilograms) {
        self.dirt.stir(dust, CubicMeters::new(self.oil));
    }

    /// Lays something over `share` of the strainer; 0 takes it off.
    pub fn cover(&mut self, net: &mut Network<f64>, share: f64) {
        self.covered = share.clamp(0.0, 1.0);
        if let Some(s) = net.get_mut(self.strainer) {
            s.set_open(1.0 - self.covered);
        }
    }

    /// How much of the strainer is covered.
    #[must_use]
    pub const fn covered(&self) -> f64 {
        self.covered
    }

    /// Fits a new filter element and new pumps, and fills the circuit with `oil`; the strainer is cleaned.
    pub fn service(&mut self, net: &mut Network<f64>, oil: Dirt) {
        self.dirt = oil;
        self.filter.renew();
        self.pumps.iter_mut().for_each(|(_, wear)| wear.renew());
        self.cover(net, 0.0);
        self.fit(net);
    }

    /// After a network step of `dt`: the dirt goes through the pumps and the filter, and both have the gaps and the drag it leaves them.
    pub fn sample(&mut self, net: &mut Network<f64>, dt: Seconds) {
        let through = |flow: CubicMetersPerSecond| CubicMeters::new(flow.value().abs() * dt.value());
        let mut passed = 0.0;
        for (handle, wear) in &mut self.pumps {
            let Some(pump) = net.get(*handle) else { continue };
            wear.grind(&self.dirt, through(pump.flow()), pump.rise());
            passed += through(pump.flow()).value();
            wear.pit(1.0 - pump.full(), pump.rise(), dt);
        }
        let flow = net.get(self.element).map_or(CubicMetersPerSecond::ZERO, Leak::flow);
        let brought = self.dirt.held().value() * through(flow).value();
        let kept = self.filter.trap(Kilograms::new(brought));
        self.dirt.take(kept, CubicMeters::new(self.oil));
        self.dirt.pass(passed / self.oil.max(1e-6));
        self.fit(net);
    }

    fn fit(&self, net: &mut Network<f64>) {
        for (handle, wear) in &self.pumps {
            if let Some(pump) = net.get_mut(*handle) {
                pump.set_wear(wear.leak());
            }
        }
        if let Some(element) = net.get_mut(self.element) {
            element.set_open(self.filter.open());
        }
    }

    /// How the pumps have worn, in the order they were given.
    pub fn wear(&self) -> impl Iterator<Item = &PumpWear> {
        self.pumps.iter().map(|(_, wear)| wear)
    }

    /// The drop over the filter, the share of the oil that goes round it, and whether its red button is up.
    #[must_use]
    pub fn drop(&self, net: &Network<f64>) -> (Pascals, f64, bool) {
        let element = net.get(self.element).map_or(0.0, |e| e.flow().value());
        let round = self.bypass.and_then(|b| net.get(b)).map_or(0.0, |b| b.flow().value());
        let conducts = net.get(self.element).map_or(0.0, Leak::conductance);
        let drop = if conducts > 0.0 { element / conducts } else { 0.0 };
        let up = self.filter.bypass.is_some_and(|at| drop > BUTTON * at.value());
        let all = element + round;
        (Pascals::new(drop), if all > 1e-9 { round / all } else { 0.0 }, up)
    }
}
