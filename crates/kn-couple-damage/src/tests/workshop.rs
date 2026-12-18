//! WR-13 at the module level: a pickup with four real faults (a blown fuse, a weeping brake hose, a clogged fuel
//! filter and worn pads) found only with tools, then Quick Service. A cracked weld stands in for the unrelated bent
//! wing until panels deform (plan 1.27); it must come through the service bit for bit.

use kn_fatigue::{Detail, HotSpot, Stage};
use kn_fault::{Inspect, Tool, inspect, quick_service};
use kn_net_core::{Domain, Handle, Network, Settings};
use kn_net_dc::{Battery, Fuse, Resistor, Switch};
use kn_units::{Amps, Coulombs, CubicMetersPerSecond, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Newtons};
use kn_units::{Ohms, PascalSeconds, Pascals, Seconds, SquareMeters};
use kn_wear::{Elastomer, Filter, Hose, Pad};

use crate::FuseSlot;

const STEP: Seconds = Seconds::new(1e-3);

/// The lamp circuit: a 12 V battery, a 10 A blade fuse, a 2 Ω lamp and a switchable chafed-wire short to ground.
struct Lamp {
    net: Network<f64>,
    fuse: Handle<Fuse>,
    lamp: Handle<Resistor>,
    short: Handle<Switch>,
}

impl Lamp {
    fn new() -> Self {
        let mut net = Network::<f64>::new(Settings::default());
        let reference = kn_net_core::Node::REFERENCE;
        let (positive, fed) = (net.node(Domain::Electric), net.node(Domain::Electric));
        net.add(Battery::lead_acid(positive, reference, 6, Ohms::new(5e-3), Coulombs::from_amp_hours(70.0)));
        let fuse = net.add(Fuse::blade(positive, fed, Amps::new(10.0)));
        let lamp = net.add(Resistor::new(fed, reference, Ohms::new(2.0)));
        let short = net.add(Switch::new(fed, reference));
        Self { net, fuse, lamp, short }
    }

    fn run(&mut self, steps: u32) {
        for _ in 0..steps {
            self.net.step(STEP).ok();
        }
    }

    fn lamp_current(&self) -> f64 {
        self.net.get(self.lamp).map_or(0.0, |lamp| lamp.current().value())
    }
}

fn clogged_fuel_filter() -> Filter {
    let (flow, viscosity) = (CubicMetersPerSecond::new(50e-6), PascalSeconds::new(3e-3));
    let mut filter =
        Filter::new(200.0, Kilograms::new(0.02), (Pascals::new(0.1e5), Pascals::new(0.8e5)), (flow, viscosity), None);
    let inlet = KilogramsPerCubicMeter::new(0.05);
    let step = Seconds::new(1.01 * 0.02 / (filter.efficiency() * 0.05 * 50e-6));
    filter.pass(flow, viscosity, inlet, step);
    filter
}

fn cracked_weld() -> HotSpot {
    let mut weld = HotSpot::new(Detail::welded(Pascals::new(80e6)));
    for cycle in 0..200_000_u32 {
        weld.sample(Pascals::new(if cycle % 2 == 0 { 200e6 } else { 0.0 }));
        if matches!(weld.stage(), Stage::Growing { .. }) {
            break;
        }
    }
    weld
}

#[test]
fn wr_13_four_faults_found_only_with_tools_and_quick_service_leaves_the_structure_alone() {
    let mut circuit = Lamp::new();
    if let Some(short) = circuit.net.get_mut(circuit.short) {
        short.closed = true;
    }
    circuit.run(5_000);
    if let Some(short) = circuit.net.get_mut(circuit.short) {
        short.closed = false;
    }
    let mut pads = Pad::organic(SquareMeters::new(5e-3), Meters::new(10e-3));
    pads.rub(Newtons::new(1e4), Meters::new(253_333.33), Kelvin::STANDARD_AMBIENT);
    let mut hose = Hose::braided(Pascals::new(150e5), SquareMeters::new(7e-6));
    hose.heat(Seconds::new(8_500.0 * 3600.0), Elastomer::Nitrile.limit());
    let mut filter = clogged_fuel_filter();
    let mut weld = cracked_weld();
    let (hose_was, weld_was) = (hose, weld.clone());

    let Some(fuse) = circuit.net.get_mut(circuit.fuse) else { panic!("the fuse") };
    let mut fuse = FuseSlot(fuse);
    {
        let parts: [&dyn Inspect; 5] = [&fuse, &hose, &filter, &pads, &weld];
        assert!(inspect(&parts, &[]).is_empty(), "no tool, no diagnosis");
        let by = |tool| inspect(&parts, &[tool]).iter().map(|fault| fault.part).collect::<Vec<_>>();
        assert_eq!(by(Tool::MULTIMETER), ["fuse"]);
        assert_eq!(by(Tool::TEST_GAUGE), ["hose", "filter element"]);
        assert_eq!(by(Tool::TORCH), ["fuse", "hose", "filter element", "brake pad", "weld"]);
    }

    let report = quick_service(&mut [&mut fuse, &mut hose, &mut filter, &mut pads, &mut weld]);
    let parts = |faults: &[kn_fault::Fault]| faults.iter().map(|fault| fault.part).collect::<Vec<_>>();
    assert_eq!(parts(&report.done), ["fuse", "filter element", "brake pad"]);
    assert_eq!(parts(&report.listed), ["hose", "weld"]);
    assert_eq!((hose, weld), (hose_was, weld_was), "the hose and the crack come through untouched");
    assert_eq!(pads.worn(), Meters::new(0.0));
    assert_eq!(filter.dirt(), Kilograms::new(0.0));

    circuit.run(100);
    let fed = circuit.lamp_current();
    assert!(fed > 5.5 && fed < 6.8, "the new fuse feeds the lamp {fed} A");
}
