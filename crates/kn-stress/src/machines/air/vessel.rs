//! The starting bottle's shell and the line's safety valve: what stands between a regulator that sticks and a burst.

use kn_corrosion::{Class, Finish, Metal, Surface};
use kn_couple_damage::RustedFit;
use kn_fire::burst::{Burst, FIRST_EARDRUM, Shell, WINDOWS};
use kn_net::fluid::{Receiver, SafetyValve, Valve};
use kn_net::{Handle, Network, Node};
use kn_units::{CubicMeters, CubicMetersPerSecondPascal, KilogramsPerSecond, Meters, Pascals, Seconds};

/// The bottle's outside diameter and wall, m, and its S235's tensile strength, Pa (EN 286-1's sizes for 100 l at 11 bar).
const SHELL: (f64, f64, f64) = (0.37, 3e-3, 360e6);
/// What the water in the bottom of one that is never drained takes off its wall there, m a year: an estimate, of the 0.1 to 0.5 mm a
/// year that wet steel with air over it pits at.
const RUSTS: f64 = 0.2e-3;
/// What the line's safety valve is set to, bar, and what it lets out, kg/s: all that the air end gives.
const SAFETY: (f64, f64) = (10.0, 0.21);
/// Its spindle, m across, the length of it in its guide, and its clearance there; its seat's area, m²; and how long no one tries it, s (five years).
const SPINDLE: [f64; 3] = [8e-3, 10e-3, 50e-6];
const SEAT: f64 = 3.1e-4;
const UNTRIED: f64 = 5.0 * 3.156e7;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bottled {
    /// How old it is, years undrained, its wall where it is thinnest, m, and the gauge pressure that holds, Pa.
    pub years: f64,
    /// See above.
    pub wall: f64,
    /// See above.
    pub holds: f64,
    /// Whether the safety valve blows, and whether its disc is stuck.
    pub blowing: bool,
    /// See above.
    pub seized: bool,
    /// The burst, if it has: the gauge pressure, Pa, the energy, J, how fast its shell flew, m/s, and how far off its blast breaks the first
    /// eardrums and windows, m.
    pub burst: Option<([f64; 3], [f64; 2])>,
}

/// The safety valve's spindle, new.
const fn spindle() -> RustedFit {
    let [across, wet, play] = SPINDLE;
    let m = Meters::new;
    let surface = Surface::new(Metal::CarbonSteel, Finish::Bare);
    RustedFit { across: m(across), wet: m(wet), play: m(play), surface }
}

/// The bottle's shell, the hole it leaves, and the valve.
pub(super) struct Vessel {
    shell: Shell,
    valve: Handle<SafetyValve>,
    line: Node,
    spindle: RustedFit,
    hole: Handle<Valve>,
    burst: Option<Burst>,
    years: f64,
}

impl Vessel {
    /// The shell of the bottle at `bottled`, which holds `volume`, m³, and the valve on `line`.
    pub(super) fn new(net: &mut Network<f64>, (line, bottled): (Node, Node), volume: f64) -> Self {
        let (diameter, wall, strength) = SHELL;
        let (set, passes) = SAFETY;
        let valve = SafetyValve::passing(line, Pascals::from_bar(set), KilogramsPerSecond::new(passes));
        let valve = net.add(valve);
        // Split from end to end it is empty at once.
        let hole = net.add(Valve::new(bottled, Node::REFERENCE, CubicMetersPerSecondPascal::new(2e-5), 0.35));
        if let Some(h) = net.get_mut(hole) {
            h.set_opening(0.0);
        }
        let shell = Shell {
            diameter: Meters::new(diameter),
            wall: Meters::new(wall),
            volume: CubicMeters::new(volume),
            strength: Pascals::new(strength),
            lost: Meters::new(0.0),
        };
        Self { shell, valve, line, spindle: spindle(), hole, burst: None, years: 0.0 }
    }

    /// `years` more with no one draining it.
    pub(super) fn rust(&mut self, years: f64) {
        self.years += years;
        self.shell.lost = Meters::new((RUSTS * self.years).min(self.shell.wall.value()));
    }

    /// Five years in which no one lifts the safety valve by its ring, its spindle rusting in the line's damp; or a new one. Says whether it is stuck now.
    pub(super) fn seize(&mut self, net: &mut Network<f64>) -> bool {
        if self.spindle.filled() > 0.0 {
            self.spindle = spindle();
        } else {
            self.spindle.stand(Seconds::new(UNTRIED), Class::C3);
        }
        self.sticks(net)
    }

    /// Whether its spindle's rust holds the valve shut against the pressure over what it is set to.
    fn sticks(&self, net: &mut Network<f64>) -> bool {
        let over = net.potential(self.line) - Pascals::from_bar(SAFETY.0).value();
        let stuck = self.spindle.holds().value() > SEAT * over.max(0.0);
        if let Some(v) = net.get_mut(self.valve) {
            v.seized = stuck;
        }
        stuck
    }

    /// After each step: whether the bottle has just burst.
    pub(super) fn step(&mut self, net: &mut Network<f64>, bottle: Handle<Receiver>) -> bool {
        let _ = self.sticks(net);
        if self.burst.is_some() {
            return false;
        }
        self.burst = net.get(bottle).and_then(|b| self.shell.bursts(b.pressure()));
        if self.burst.is_some()
            && let Some(h) = net.get_mut(self.hole)
        {
            h.set_opening(1.0);
        }
        self.burst.is_some()
    }

    pub(super) fn reading(&self, net: &Network<f64>) -> Bottled {
        let valve = net.get(self.valve);
        let burst = self.burst.map(|b| {
            let far = [FIRST_EARDRUM, WINDOWS].map(|p| b.reaches(Pascals::new(p)).value());
            ([b.pressure.value(), b.energy.value(), b.thrown.value()], far)
        });
        Bottled {
            years: self.years,
            wall: (self.shell.wall - self.shell.lost).value(),
            holds: self.shell.holds().value(),
            blowing: valve.is_some_and(SafetyValve::open),
            seized: valve.is_some_and(|v| v.seized),
            burst,
        }
    }
}
