//! A door's electric window (`body.md` `window_regulator`): a motor on the vehicle's harness that turns a cable drum through a worm,
//! the cable that pulls the glass up and down in its channels, and the relays or the controller that switch the motor round.
//!
//! - **The glass** hangs in rubber channels that drag on it, more in the cold as the rubber stiffens, less wet. Between the motor and the glass
//!   the cable stretches: where the glass is held, by its end stop, by ice or by an arm, the cable goes on taking up force until the motor
//!   stalls. A worm cannot be driven from its far end, so a glass that is let go of stays where it is, and the cable stays taut.
//! - **Frozen**, the ice along its seals holds it by its shear strength, as it holds a wiper's rubber ([`crate::wiper`]). A thin glaze gives; a
//!   thick one stalls the motor, which draws several times what it runs at. Its own thermal cut-out opens after some seconds of that and closes
//!   again once it has cooled, half a minute on: the window seems dead, and then is not.
//! - **The cable** parts at its breaking load, a frayed one sooner; then the motor runs free and the glass drops as far as its channels let it.
//! - **Anti-trap**: a controller that reads the motor's current sends the glass back down when, short of shut, it pulls harder than it learnt
//!   to. UN ECE R21 §5.8 and FMVSS 118 S5 allow 100 N on a rod of 10 N/mm anywhere from 4 to 200 mm short of shut, and want it back down by
//!   as much as 125 mm. In hard frost the stiff channels alone can look like an arm, and the window will not shut.

use kn_math::det;
use kn_net::dc::{DcMotor, Fuse, Switch};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Henries, Kelvin, KilogramMetersSquared, Kilograms, KilogramsPerSquareMeter, Meters, NewtonMeters, Newtons,
    Ohms, Radians, RadiansPerSecond, Seconds, SquareMeters, VoltSecondsPerRadian,
};

use crate::screen::Screen;

const G: f64 = 9.806_65;
/// The motor, V·s/rad, Ω and H: 12 V turn it at 5,700 rev/min with nothing on it, and stall it at 27 A, as makers of lift motors give; and
/// its fuse.
const MOTOR: (VoltSecondsPerRadian, Ohms, Henries) =
    (VoltSecondsPerRadian::new(0.02), Ohms::new(0.45), Henries::new(2e-4));
const FUSED: Amps = Amps::new(25.0);
/// The motor's thermal cut-out: the current it bears for good, how slowly it warms and cools, s, and how far it cools before it closes again
/// (estimates: some 8 s stalled and 20 s to close, as makers of lift motors with one give).
const BEARS: Amps = Amps::new(13.0);
const WARMS: f64 = 30.0;
const CLOSES: f64 = 0.5;
/// The cable's stretch with its brackets and guides, N/m (an estimate: 1.6 mm wire rope half a metre long is 1.2e5 by itself), and what
/// 1.6 mm 7×7 cable parts at, N (MIL-DTL-83420: 480 lbf for 1/16 in).
const STRETCH: f64 = 5e4;
const PARTS: f64 = 2_135.0;
/// How much more the channels drag for each kelvin under 20 °C, and their share of the dry drag where a film of water lies on the glass:
/// estimates.
const STIFFENS: f64 = 0.03;
const WET: f64 = 0.6;
const FILM: f64 = 0.02;
/// The shear strength of ice on rubber, Pa, and the least ice that holds, kg/m²: the wiper's.
const HOLDS: f64 = 1e5;
const FROZEN: f64 = 0.1;
/// Where short of shut a controller watches for an arm, m, and how far it sends the glass back.
const WATCHED: [f64; 2] = [0.004, 0.200];
const BACK: f64 = 0.150;
/// How long it takes a pull over its limit before it acts, s: the current's own ripple is over in less.
const SURE: f64 = 0.004;

/// What the switch in the door asks for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Asks {
    /// Nobody's finger is on it.
    #[default]
    Rest,
    /// Shut it.
    Up,
    /// Open it.
    Down,
}

/// Something between the glass and the frame: how far short of shut the glass meets it, and how stiff it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Between {
    /// The opening at which the glass meets it.
    pub gap: Meters,
    /// Its stiffness, N/m.
    pub stiffness: f64,
}

/// A door's window.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Window {
    /// The glass.
    pub glass: Kilograms,
    /// How far it goes.
    pub travel: Meters,
    /// Its channels' drag at 20 °C, dry, and the area of rubber that ice can hold it by.
    pub drags: Newtons,
    /// See [`Window::drags`].
    pub seals: SquareMeters,
    /// The cable's drum.
    pub drum: Meters,
    /// The worm's ratio and the share of the torque that gets through it.
    pub ratio: f64,
    /// See [`Window::ratio`].
    pub efficiency: f64,
    /// The motor's inertia.
    pub inertia: KilogramMetersSquared,
    /// How much over what it learnt a controller lets the motor pull before it sends the glass back; none where plain relays switch it.
    pub limit: Option<Newtons>,
    /// The share of the cable's strands that hold, 0 to 1.
    pub strands: f64,
    /// The glass's height over its lowest place, and where the drum has the cable, m.
    height: f64,
    cable: f64,
    /// The motor's speed, rad/s, above zero raising it.
    speed: f64,
    held: bool,
    /// How long the motor has pulled too hard, s, and the height the controller is sending the glass back to.
    hard: f64,
    back: Option<f64>,
    /// Whether the switch must be let go of before it counts again.
    spent: bool,
    /// How warm its cut-out is, 1 where it opens, and whether it is open.
    warm: f64,
    cut: bool,
}

impl Window {
    /// A pickup's front door's, shut: 3.5 kg of 4 mm glass that goes 0.45 m, on a 73 to 1 worm, with an anti-trap controller.
    #[must_use]
    pub fn pickup() -> Self {
        Self {
            glass: Kilograms::new(3.5),
            travel: Meters::new(0.45),
            drags: Newtons::new(60.0),
            seals: SquareMeters::new(1.5 * 5e-3),
            drum: Meters::new(0.021),
            ratio: 73.0,
            efficiency: 0.3,
            inertia: KilogramMetersSquared::new(3e-5),
            limit: Some(Newtons::new(55.0)),
            strands: 1.0,
            height: 0.45,
            cable: 0.45,
            speed: 0.0,
            held: false,
            hard: 0.0,
            back: None,
            spent: false,
            warm: 0.0,
            cut: false,
        }
    }

    /// How far it is open.
    #[must_use]
    pub const fn open(&self) -> Meters {
        Meters::new(self.travel.value() - self.height)
    }

    /// The motor's speed, which its element on the harness is turned at.
    #[must_use]
    pub const fn motor(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speed)
    }

    /// Whether ice holds the glass.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.held
    }

    /// Whether the cable has parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.strands <= 0.0
    }

    /// Whether its motor's cut-out is open, so that it does nothing until it has cooled.
    #[must_use]
    pub const fn cut(&self) -> bool {
        self.cut
    }

    /// Its motor has drawn `amps` for `dt`: its cut-out warms or cools, and opens or closes.
    pub fn warms(&mut self, amps: Amps, dt: Seconds) {
        let share = amps.value() / BEARS.value();
        self.warm += (share * share - self.warm) * (dt.value() / WARMS).min(1.0);
        self.cut = self.warm > if self.cut { CLOSES } else { 1.0 };
    }

    /// The cable's pull on the glass, upward above zero.
    #[must_use]
    pub fn pull(&self) -> Newtons {
        Newtons::new(if self.parted() { 0.0 } else { STRETCH * (self.cable - self.height) })
    }

    /// The channels' drag in air at `air` on what lies on `screen`.
    fn drag(&self, screen: &Screen, air: Kelvin) -> f64 {
        let [water, ..] = screen.bears();
        let wet = if water.value() > FILM { WET } else { 1.0 };
        self.drags.value() * wet * (1.0 + STIFFENS * (293.15 - air.value()).max(0.0))
    }

    /// Which way the motor is to be switched while the switch asks `asks`: 1 up, −1 down, 0 off with its ends shorted.
    pub fn relay(&mut self, asks: Asks) -> i8 {
        if asks == Asks::Rest {
            self.spent = false;
        }
        if self.cut {
            return 0;
        }
        if let Some(to) = self.back {
            if self.height > to {
                return -1;
            }
            (self.back, self.spent) = (None, asks != Asks::Rest);
        }
        match asks {
            _ if self.spent => 0,
            Asks::Rest => 0,
            Asks::Up => 1,
            Asks::Down => -1,
        }
    }

    /// `dt` with the motor giving `torque` less `damping` for each rad/s it turns at, the glass under what lies on `screen` in air at `air`,
    /// and with something `between` it and the frame. Returns the force that is squeezed with.
    pub fn turn(
        &mut self,
        (torque, damping): (NewtonMeters, f64),
        (screen, air): (&Screen, Kelvin),
        between: Option<Between>,
        dt: Seconds,
    ) -> Newtons {
        let (dt, still) = (dt.value().max(0.0), self.speed == 0.0);
        // The motor against the cable's pull, which only ever holds it back: a worm is not driven from its far end.
        let arm = self.drum.value() / self.ratio;
        let pull = self.pull().value();
        let way = if self.speed == 0.0 { torque.value().signum() } else { self.speed.signum() };
        let against = way * pull > 0.0 && !self.parted();
        let through = if against { arm / self.efficiency } else { 0.0 };
        let stiff = if against { dt * dt * STRETCH * arm * through } else { 0.0 };
        let j = self.inertia.value();
        let next = (j * self.speed + dt * (torque.value() - pull * through)) / (j + dt * damping.max(0.0) + stiff);
        // Its load stops it and does not turn it round.
        self.speed = if next * way < 0.0 && torque.value() * way >= 0.0 { 0.0 } else { next };
        self.cable += self.speed * arm * dt;
        if self.parted() {
            self.cable = det::clamp(self.cable, 0.0, self.travel.value());
        }
        self.watch(pull, dt);
        self.slide((screen, still), air, between);
        if self.pull().value().abs() > PARTS * self.strands {
            self.strands = 0.0;
        }
        Newtons::new(self.squeezes(between))
    }

    /// What it squeezes what is `between` it and the frame with, N.
    fn squeezes(&self, between: Option<Between>) -> f64 {
        between.map_or(0.0, |b| b.stiffness * (b.gap.value() - self.open().value()).max(0.0))
    }

    /// The controller reads the motor's pull against what it learnt on a mild day.
    fn watch(&mut self, pull: f64, dt: f64) {
        let Some(limit) = self.limit else { return };
        let [near, far] = WATCHED;
        let open = self.open().value();
        let learnt = self.glass.value() * G + self.drags.value();
        let hard = self.speed > 0.0 && (near..=far).contains(&open) && pull > learnt + limit.value();
        self.hard = if hard { self.hard + dt } else { 0.0 };
        if self.hard >= SURE && self.back.is_none() {
            self.back = Some((self.height - BACK).max(0.0));
        }
    }

    /// The glass goes as far as the cable takes it against its weight, its channels and what is in its way; held by ice, not until that gives.
    /// Where it was `still` it freezes in.
    fn slide(&mut self, (screen, still): (&Screen, bool), air: Kelvin, between: Option<Between>) {
        let weight = self.glass.value() * G;
        let ([_, ice, frost, _], drag) = (screen.bears().map(KilogramsPerSquareMeter::value), self.drag(screen, air));
        self.held = ice + frost > FROZEN && (self.held || still);
        let pulled = self.pull().value() - weight;
        if self.held {
            if pulled.abs() <= HOLDS * self.seals.value() {
                return;
            }
            self.held = false;
        }
        let over = pulled - self.squeezes(between);
        if over.abs() <= drag {
            return;
        }
        let top = self.travel.value();
        let to = if self.parted() {
            // With nothing to hold it, it is down before one looks again.
            if over < 0.0 { 0.0 } else { self.height }
        } else {
            // Where the pull is just what holds it so.
            let holds = weight + drag * over.signum();
            let free = self.cable - holds / STRETCH;
            let meets = between.map_or(f64::MAX, |b| top - b.gap.value());
            match between {
                Some(b) if free > meets => {
                    (STRETCH * self.cable - holds + b.stiffness * meets) / (STRETCH + b.stiffness)
                }
                _ => free,
            }
        };
        self.height = det::clamp(to, 0.0, top);
    }
}

/// The window's part of the harness: its motor behind its fuse, on two changeover relays.
#[derive(Clone, Copy, Debug)]
pub struct Lifts {
    motor: Handle<DcMotor>,
    fuse: Handle<Fuse>,
    /// Each end of the motor to the battery and to the frame.
    ends: [[Handle<Switch>; 2]; 2],
}

impl Lifts {
    /// Puts it on `net` between `bus` and the frame, off, with both ends of its motor on the frame.
    pub fn lay(net: &mut Network<f64>, bus: Node) -> Self {
        let [fed, a, b] = [(); 3].map(|()| net.node(Domain::Electric));
        let (k, ohms, henries) = MOTOR;
        let fuse = net.add(Fuse::blade(bus, fed, FUSED));
        let motor = net.add(DcMotor::new(a, b, k, ohms, henries));
        let ends = [a, b].map(|end| {
            let mut frame = Switch::new(end, Node::REFERENCE);
            frame.closed = true;
            [net.add(Switch::new(fed, end)), net.add(frame)]
        });
        Self { motor, fuse, ends }
    }

    /// The relays for the coming step, as [`Window::relay`] has them.
    pub fn switch(&self, net: &mut Network<f64>, way: i8) {
        for ([fed, frame], on) in self.ends.into_iter().zip([way > 0, way < 0]) {
            for (switch, closed) in [(fed, on), (frame, !on)] {
                if net.get(switch).is_some_and(|s| s.closed != closed)
                    && let Some(s) = net.get_mut(switch)
                {
                    s.closed = closed;
                }
            }
        }
    }

    /// After the network's step of `dt`: the motor winds `window`, and is told how fast that lets it turn. Returns what it squeezes with.
    pub fn wind(
        &self,
        net: &mut Network<f64>,
        window: &mut Window,
        on: (&Screen, Kelvin),
        between: Option<Between>,
        dt: Seconds,
    ) -> Newtons {
        let gives = match net.drive(self.motor) {
            Some(PortDrive::Torque { torque, damping }) => (torque, damping.value()),
            _ => (NewtonMeters::new(0.0), 0.0),
        };
        let squeezed = window.turn(gives, on, between, dt);
        window.warms(self.draws(net), dt);
        net.set_motion(self.motor, PortMotion::Turning { angle: Radians::new(0.0), rate: window.motor() });
        squeezed
    }

    /// The current the motor draws.
    #[must_use]
    pub fn draws(&self, net: &Network<f64>) -> Amps {
        net.get(self.motor).map_or(Amps::ZERO, |m| Amps::new(m.current().value().abs()))
    }

    /// Whether its fuse has blown.
    #[must_use]
    pub fn blown(&self, net: &Network<f64>) -> bool {
        net.get(self.fuse).is_some_and(Fuse::blown)
    }
}

#[cfg(test)]
mod tests;
