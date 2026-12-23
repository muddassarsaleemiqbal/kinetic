//! A semi-trailer's air brakes and the two lines that work them (UN ECE Regulation 13, §5.1.3 and §5.2.2; `docs/catalogue/pneumatics.md`): the
//! red one, which fills the trailer's own tank from its tractor's, and the yellow one, whose pressure is the pedal's.
//!
//! Its emergency relay valve feeds its six chambers from the tank beside them up to what the yellow line asks. Where the red line has lost its
//! air, it gives them all the tank holds: a trailer that has parted from its tractor stops itself. And where the yellow line is the one torn, its tractor's
//! valve lets the red one's air out as soon as the pedal goes down, so that the driver has the trailer's brakes still, all of them.

use kn_couple_traction::SCam;
use kn_net::fluid::{AIR, BrakeChamber, Diaphragm, Receiver, Relay, Supply, Valve, Walls};
use kn_net::{Domain, Handle, Network, Node, Settings};
use kn_units::{
    CubicMeters, CubicMetersPerSecondPascal, Kelvin, KilogramsPerSecond, Meters, NewtonMeters, Newtons, Pascals,
    Seconds,
};

/// The tractor's air and the trailer's, bar over the atmosphere, and what the pedal gives hard down.
const FULL: f64 = 8.0;
const PEDAL: f64 = 7.0;
/// The tractor's tank and the trailer's, L, and a line's own, 12 m of 10 mm hose.
const TANKS: [f64; 2] = [60.0, 80.0];
const LINE: f64 = 0.9;
/// The tractor's compressor, kg/s.
const DELIVERY: f64 = 0.01;
/// The sonic conductances of a line's couplings, of the pedal's valve, of the relay's feed and of a torn hose, m³/(s·Pa), and their critical ratio.
const COUPLING: f64 = 0.7e-7;
const TREADLE: f64 = 0.9e-7;
const FEED: f64 = 3.0e-7;
const TORN: f64 = 1.6e-7;
const CRITICAL: f64 = 0.35;
/// The red line's pressure under which the relay valve takes it for lost, bar (Regulation 13 has the brakes on by 2 bar; valves are set
/// between 2 and 4.5).
const LOST: f64 = 3.5;
/// The brakes: 16.5 inch drums on 6 inch adjusters, and type 24 chambers.
const DRUM: (f64, f64) = (0.419, 0.152);
const CHAMBER: f64 = 24.0;

/// What has happened to its lines.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hoses {
    /// Both are whole.
    #[default]
    Whole,
    /// The red one, its supply, is torn.
    Supply,
    /// The yellow one, the pedal's, is torn.
    Control,
}

/// What its air does, bar over the atmosphere.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrailerAir {
    /// In its tank.
    pub tank: f64,
    /// In its red line and its yellow one.
    pub lines: [f64; 2],
    /// In its brakes' chambers.
    pub brakes: f64,
    /// Whether it brakes by itself, its supply lost.
    pub alone: bool,
}

/// The air from a tractor's tank to its trailer's brakes.
pub(super) struct Lines {
    net: Network<f64>,
    /// The pedal's valve onto the yellow line, the tractor's onto the red one, and the relay valve.
    treadle: Handle<Relay>,
    red: Handle<Relay>,
    relay: Handle<Relay>,
    fills: Handle<Valve>,
    nodes: [Node; 2],
    held: [Handle<Receiver>; 3],
    chambers: Vec<Handle<BrakeChamber>>,
    drum: SCam,
    hoses: Hoses,
}

fn sonic(c: f64) -> CubicMetersPerSecondPascal {
    CubicMetersPerSecondPascal::new(c)
}

impl Lines {
    /// To `wheels` brakes, charged, the pedal up.
    pub(super) fn new(wheels: usize) -> Self {
        let mut net = Network::<f64>::new(Settings::default());
        let around = Kelvin::STANDARD_AMBIENT;
        let mut volume = |litres: f64, bar: f64| {
            let node = net.node(Domain::Pneumatic);
            let r = Receiver::new(node, CubicMeters::new(litres * 1e-3), AIR, Walls::Isothermal, around);
            (node, net.add(r.charged(Pascals::from_bar(bar))))
        };
        let [tractor, tank] = TANKS.map(|litres| volume(litres, FULL));
        let (red, yellow) = (volume(LINE, FULL), volume(LINE, 0.0));
        let pipes = volume(LINE, 0.0).0;
        net.add(Supply::new(tractor.0, KilogramsPerSecond::new(DELIVERY)));
        let mut lap = |from: Node, to: Node, ports: f64, bar: f64| {
            let mut relay = Relay::new(from, to, (sonic(ports), sonic(1.5 * ports)), CRITICAL);
            relay.set_target(Pascals::from_bar(bar));
            net.add(relay)
        };
        let treadle = lap(tractor.0, yellow.0, TREADLE, 0.0);
        let supply = lap(tractor.0, red.0, COUPLING, FULL);
        let relay = lap(tank.0, pipes, FEED, 0.0);
        // The red line fills the tank through a check valve: the tank keeps its air when the line has lost its own.
        let fills = net.add(Valve::new(red.0, tank.0, sonic(COUPLING), CRITICAL));
        let size = Diaphragm::of_type(CHAMBER);
        let chambers =
            (0..wheels).map(|_| net.add(BrakeChamber::new(pipes, size, AIR, Walls::Isothermal, around))).collect();
        Self {
            net,
            treadle,
            red: supply,
            relay,
            fills,
            nodes: [red.0, yellow.0],
            held: [tank.1, red.1, yellow.1],
            chambers,
            drum: SCam::of_drum(Meters::new(DRUM.0), Meters::new(DRUM.1)),
            hoses: Hoses::Whole,
        }
    }

    /// Tears one of its hoses.
    pub(super) fn tear(&mut self, which: Hoses) {
        let [red, yellow] = self.nodes;
        let at = match which {
            Hoses::Whole => return,
            Hoses::Supply => red,
            Hoses::Control => yellow,
        };
        if self.hoses == Hoses::Whole {
            self.net.add(Valve::new(at, Node::REFERENCE, sonic(TORN), CRITICAL));
            self.hoses = which;
        }
    }

    fn bar(&self, held: Handle<Receiver>) -> f64 {
        self.net.get(held).map_or(0.0, |r| r.pressure().value() / 1e5)
    }

    /// What its air does.
    pub(super) fn reading(&self) -> TrailerAir {
        let [tank, red, yellow] = self.held.map(|h| self.bar(h));
        let brakes = self.chambers.first().and_then(|&c| self.net.get(c)).map_or(0.0, |c| c.pressure().value() / 1e5);
        TrailerAir { tank, lines: [red, yellow], brakes, alone: red < LOST }
    }

    /// Its valves by the pedal, `share` of the way down, and the air by `dt` seconds. False where its solve failed.
    pub(super) fn step(&mut self, share: f64, dt: f64) -> bool {
        let now = self.reading();
        let pedal = PEDAL * share.clamp(0.0, 1.0);
        // The tractor's valve feels that its yellow line does not follow the pedal, and lets the red one's air out.
        let torn = pedal > 1.0 && self.hoses == Hoses::Control && now.lines[1] < 0.5 * pedal;
        let asks = [
            (self.treadle, pedal),
            (self.red, if torn { 0.0 } else { FULL }),
            (self.relay, if now.alone { now.tank } else { now.lines[1] }),
        ];
        for (valve, bar) in asks {
            if let Some(v) = self.net.get_mut(valve) {
                v.set_target(Pascals::from_bar(bar));
            }
        }
        if let Some(check) = self.net.get_mut(self.fills) {
            check.set_opening(if now.lines[0] > now.tank { 1.0 } else { 0.0 });
        }
        self.net.step(Seconds::new(dt)).is_ok_and(|r| r.converged)
    }

    /// What brake `n` holds its wheel with.
    pub(super) fn torque(&self, n: usize) -> NewtonMeters {
        let push = self.chambers.get(n).and_then(|&c| self.net.get(c)).map_or(Newtons::ZERO, BrakeChamber::push);
        self.drum.torque(push)
    }
}
