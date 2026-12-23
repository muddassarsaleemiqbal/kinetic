//! Bench 3's chainsaw (`machines-handheld.md` §1): a 50 cm³ petrol saw, its two-stroke single driving the chain
//! through a centrifugal clutch, cutting a log.
//!
//! - **The clutch** ([`Centrifugal`]) is what makes the saw safe to hold: at idle its shoes hang on their springs and
//!   the chain stands still, and the engine takes the chain up by itself as the throttle is opened. Ridden, in a cut
//!   it cannot pull, it heats until its lining fades.
//! - **The cut** is a chip from every cutter. Each takes a bite no deeper than its depth gauge stands below it
//!   (0.64 mm as filed), as wide as the kerf, and as long as the wood the bar lies in. What the wood costs to cut is
//!   its specific energy, [`WOOD`] J per m³ of chip, so the power the engine has left over its own friction sets the
//!   bite it can keep up, and leaning harder on a saw that is already at full power only slows the chain.
//! - **Kickback** is the nose touching wood on its upper quarter, where the cutters are rising: the chain's own pull
//!   then throws the bar up around the hand, and the inertia brake is what stops it. A chain brake in order stops the
//!   chain inside 0.12 s, which is what EN ISO 11681-1 asks of one.
//!
//! The engine itself is its measured curve, not the cycle-resolved engine: that one is validated for bores and
//! strokes from 40 mm up and knows nothing of crankcase scavenging, and a saw's 44.7 by 32 mm two-stroke is outside
//! it on both counts (decisions §1092).

use core::f64::consts::PI;

use kn_drivetrain::clutch::{Centrifugal, CentrifugalSpec, Clutch, ClutchSpec, Stribeck};
use kn_drivetrain::{Handle, Shaft};
use kn_units::{Kelvin, KilogramMetersSquared, Meters, Newtons, RadiansPerSecond, Seconds};
use kn_wear::lip::{LipSeal, LipSpec};

use super::stand::Stand;

const DT: f64 = 1.0 / 240.0;

/// The chain: its pitch (3/8", m), the cutters it carries a metre, the kerf they cut (m) and how far a depth gauge
/// stands below its cutter as filed (m).
const PITCH: f64 = 9.525e-3;
const CUTTERS: f64 = 1.0 / (2.0 * PITCH);
const KERF: f64 = 6.3e-3;
const GAUGE: f64 = 0.64e-3;
/// The rim sprocket: seven teeth of that pitch, so its pitch radius is `7 p / 2π`.
const TEETH: f64 = 7.0;
/// What a cubic metre of chip costs to cut across the grain in softwood, J (the measured range for a chainsaw is some
/// 30 to 50 MJ/m³; the saw's own cutting time in a 250 mm log is what sets it here).
const WOOD: f64 = 39.0e6;
/// What the bar and chain take to drag round out of the cut at full speed, N·m, the share of that which goes with
/// the speed, and the speed that full speed is, rad/s (10 m/s at the sprocket).
const DRAG: (f64, f64, f64) = (0.12, 0.6, 945.0);
/// The crank's inertia with its flywheel, and the clutch drum's with the chain, kg·m².
const CRANK: f64 = 9.0e-4;
const DRUM: f64 = 3.0e-4;
/// What the chain brake's band grips the drum with, N, and how far the throttle stands open at idle.
const BRAKE: f64 = 1_600.0;
const IDLE: f64 = 0.12;
/// What a cut closed on the bar holds the chain with, N·m.
const PINCH: f64 = 50.0;
/// The bar's length, m, and where its upper nose quadrant lies along it.
const BAR: f64 = 0.45;
/// The share of the chain's pull at the nose that goes into throwing the bar up, the bar and hands' inertia about
/// the forward grip, kg·m², and what the arms hold it back with as it comes round, N·m per rad/s (estimates of the
/// class: a saw comes round in about a tenth of a second, which is faster than anybody lets go).
const KICK: (f64, f64, f64) = (0.8, 0.09, 1.4);

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SawReading {
    /// Time since it was built, s.
    pub time: f64,
    /// The engine's speed, rpm, and the torque it makes, N·m.
    pub engine: (f64, f64),
    /// The chain's speed, m/s.
    pub chain: f64,
    /// How far the chain has gone by since the saw was built, m.
    pub rolled: f64,
    /// How far its throttle stands open.
    pub throttle: f64,
    /// Whether the clutch is slipping, the torque it holds, N·m, and its lining's temperature, °C.
    pub clutch: (bool, f64, f64),
    /// Whether the chain brake is on.
    pub braked: bool,
    /// Whether its crank seal passes air, and how far its lip has hardened.
    pub seal: (bool, f64),
    /// How hot the piston runs, °C, and whether it has seized.
    pub piston: f64,
    /// See above.
    pub seized: bool,
    /// How deep the bar has cut, m, of the log's own width, and the bite each cutter is taking, mm.
    pub cut: (f64, f64, f64),
    /// How fast the bar is going into the wood, mm/s.
    pub feed: f64,
    /// What the hands press the bar in with, N.
    pub lean: f64,
    /// How far the bar has been thrown up, degrees, and how fast, degrees a second.
    pub kick: (f64, f64),
    /// Whether the chain is still cutting.
    pub cutting: bool,
    /// Whether the cut is through.
    pub through: bool,
}

/// What the saw is set to do.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Work {
    /// Idling, out of the wood.
    #[default]
    Idle,
    /// Cutting down through a log of that width, leaning with the weight given to [`Chainsaw::cut`].
    Cut,
    /// Held in a cut it cannot pull, so the clutch slips on.
    Pinched,
    /// Its nose touched the wood on the upper quarter.
    Kickback,
}

/// The saw.
pub struct Chainsaw {
    stand: Stand,
    crank: Shaft,
    drum: Shaft,
    clutch: Handle<Centrifugal>,
    brake: Handle<Clutch>,
    work: Work,
    /// The log's width, m, and how far the bar has gone into it.
    log: (f64, f64),
    /// What the hands lean on the bar with, N.
    lean: f64,
    throttle: f64,
    braked: bool,
    /// Its crank seal, and the piston's temperature, °C.
    seal: LipSeal,
    piston: f64,
    seized: bool,
    /// The bar's angle up about the forward grip, rad, and its rate.
    kick: (f64, f64),
    /// How far the chain has gone by, m.
    rolled: f64,
    time: f64,
    reading: SawReading,
}

/// The engine's torque at full throttle, N·m, by speed, rev/min: a 50 cm³ saw of its class makes about 2.6 kW at
/// 9,000 rev/min and its best torque a little under 3.3 N·m at 7,000, and its carburettor leans it off above that,
/// so unloaded it runs out at about 13,500 (makers' figures for 50 cm³ saws). Between the rows the curve is straight.
const CURVE: [(f64, f64); 7] =
    [(0.0, 1.4), (2_500.0, 2.3), (5_000.0, 3.1), (7_000.0, 3.28), (9_000.0, 2.76), (11_500.0, 1.5), (13_500.0, 0.0)];
/// What the engine's own friction and its pumping take, N·m at no throttle, and what more it takes a thousand
/// rev/min (an estimate of the class: a small two-stroke drags some 0.3 N·m hot).
const DRAGS: (f64, f64) = (0.28, 0.022);

/// How much air a crank seal that has gone passes, as a share of what the throttle lets through at full open.
const LEAKS: f64 = 0.10;
/// The piston's temperature on a right mixture at full load, °C, where a lean one takes it, and where it seizes.
const PISTON: (f64, f64, f64) = (210.0, 330.0, 300.0);
/// How long the piston takes to follow a change of mixture, s.
const SOAKS: f64 = 25.0;

/// The torque the engine makes at `rpm` with its throttle `open` and `leak` of air past its crank seal, N·m: its
/// curve less what it drags. Air that comes in past the seal is air the throttle did not meter, so it tells most
/// at a shut throttle, where it is most of the charge: that is why a saw with a gone seal races at idle.
fn makes(rpm: f64, open: f64, leak: f64) -> f64 {
    let full = between(rpm.max(0.0));
    let drag = DRAGS.0 + DRAGS.1 * rpm.max(0.0) / 1_000.0;
    (open.clamp(0.0, 1.0) + leak.max(0.0)).min(1.0) * (full + drag) - drag
}

/// The full-throttle curve read at `rpm`, N·m.
fn between(rpm: f64) -> f64 {
    let mut last = CURVE[0];
    for row in CURVE {
        if rpm <= row.0 {
            let span = row.0 - last.0;
            let share = if span > 0.0 { (rpm - last.0) / span } else { 0.0 };
            return last.1 + share * (row.1 - last.1);
        }
        last = row;
    }
    0.0
}

/// The sprocket's pitch radius, m.
fn sprocket() -> f64 {
    TEETH * PITCH / (2.0 * PI)
}

impl Chainsaw {
    /// A saw idling, out of the wood, on a 250 mm log. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let crank = stand.shaft(CRANK, 3_000.0 * PI / 30.0)?;
        let drum = stand.shaft(DRUM, 0.0)?;
        let air = Kelvin::from_celsius(20.0)?;
        let clutch = Centrifugal::new(&mut stand.line, (crank, drum), CentrifugalSpec::CHAINSAW, air);
        let clutch = stand.line.add(clutch);
        let band = ClutchSpec {
            faces: 1.0,
            outer: Meters::new(0.027),
            inner: Meters::new(0.027),
            friction: Stribeck::organic(0.45, 0.40),
            runaway: KilogramMetersSquared::new(0.0),
        };
        let brake = Clutch::new(&mut stand.line, drum, None, band);
        let brake = stand.line.add(brake);
        Some(Self {
            stand,
            crank,
            drum,
            clutch,
            brake,
            seal: LipSeal::new(LipSpec::CRANKCASE_15),
            piston: 20.0,
            seized: false,
            work: Work::Idle,
            log: (0.25, 0.0),
            lean: 0.0,
            throttle: IDLE,
            braked: false,
            kick: (0.0, 0.0),
            rolled: 0.0,
            time: 0.0,
            reading: SawReading::default(),
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> SawReading {
        self.reading
    }

    /// Opens its throttle to `share` of full.
    pub fn throttle(&mut self, share: f64) {
        self.throttle = share.clamp(IDLE, 1.0);
    }

    /// Puts the bar into the log `width` m across, leaning on it with `lean` N, and opens the throttle full.
    pub fn cut(&mut self, width: f64, lean: f64) {
        self.work = Work::Cut;
        self.log = (width.max(0.01), 0.0);
        self.lean = lean.max(0.0);
        self.throttle = 1.0;
    }

    /// Holds the bar in a cut that has closed on it, so the chain cannot move.
    pub fn pinch(&mut self) {
        self.work = Work::Pinched;
        self.throttle = 1.0;
    }

    /// Touches the nose's upper quarter on the wood, at full throttle.
    pub fn kickback(&mut self) {
        self.work = Work::Kickback;
        self.throttle = 1.0;
    }

    /// Ages its crank seal, as years of heat and hours would: hardened, its lip lets air into the crankcase.
    pub fn age_seal(&mut self) {
        self.seal.harden(0.95);
    }

    /// Fits a new crank seal and a new piston.
    pub fn mend(&mut self) {
        self.seal = LipSeal::new(LipSpec::CRANKCASE_15);
        self.piston = 20.0;
        self.seized = false;
    }

    /// Puts the chain brake on, or takes it off.
    pub fn brake(&mut self, on: bool) {
        self.braked = on;
    }

    /// Its clutch, to read.
    #[must_use]
    pub fn clutch(&self) -> Option<&Centrifugal> {
        self.stand.line.get(self.clutch)
    }

    /// The torque its engine makes at `rpm` with its throttle `open` and no air past its seal, N·m.
    #[must_use]
    pub fn engine(rpm: f64, open: f64) -> f64 {
        makes(rpm, open, 0.0)
    }
}

/// What presses the bar into the wood for every newton the cutters pull with (an estimate of the class: a cutter's
/// top plate takes its chip at a shallow rake, so the thrust is well under the cut's own force).
const THRUST: f64 = 0.6;

impl Chainsaw {
    /// The chain's speed now, m/s.
    #[must_use]
    pub fn chain(&self) -> f64 {
        self.stand.motion(self.drum).1 * sprocket()
    }

    /// The bite each cutter takes, m, and the chain's pull, N, for the work in hand at chain speed `v`.
    fn bites(&self, v: f64) -> (f64, f64) {
        let engaged = match self.work {
            Work::Cut => self.log.0,
            Work::Kickback => 2.0 * PITCH,
            Work::Idle | Work::Pinched => 0.0,
        };
        let cutters = engaged * CUTTERS;
        if cutters <= 0.0 || v <= 0.0 {
            return (0.0, 0.0);
        }
        let per_metre = WOOD * KERF * cutters;
        let lean = if self.work == Work::Kickback { KICK.0 * 40.0 } else { self.lean };
        let bite = (lean / (THRUST * per_metre)).min(GAUGE);
        (bite, per_metre * bite)
    }

    /// One 240 Hz step: the engine, the cut, the brake and the stand.
    pub fn step(&mut self) {
        let omega = self.stand.motion(self.crank).1;
        let rpm = omega * 30.0 / PI;
        // The crank seal: what it costs to turn, and the air it lets in once its lip has gone.
        let oil = Kelvin::from_celsius(self.piston.min(120.0)).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let seal = self.seal.turn(RadiansPerSecond::new(omega), oil, Seconds::new(DT)).value();
        let leak = if self.seal.reading().passing { LEAKS } else { 0.0 };
        let torque = (makes(rpm, self.throttle, leak) - seal).max(-2.0);
        // The curve's own fall with speed is what holds the engine steady, so it goes to the solver as a damping.
        let slope = (makes(rpm + 50.0, self.throttle, leak) - seal - torque) / (50.0 * PI / 30.0);
        let damping = (-slope).max(0.0);
        let drive = if self.seized { 0.0 } else { torque + damping * omega };
        self.stand.line.apply(self.crank, drive, if self.seized { 40.0 } else { damping });
        self.heat(rpm, leak);
        let v = self.chain();
        let (bite, pull) = self.bites(v);
        let held = if self.work == Work::Pinched { PINCH } else { 0.0 };
        // The bar's drag and what the cut pulls back with: both resist the way the chain is going, and neither
        // drives it when it stands still.
        let way = if v > 0.01 { 1.0 } else { 0.0 };
        let drag = DRAG.0 * (1.0 - DRAG.1) * way;
        self.stand.line.apply(self.drum, -pull * sprocket() - drag - held * way, DRAG.0 * DRAG.1 / DRAG.2);
        if let Some(b) = self.stand.line.get_mut(self.brake) {
            b.set_clamp(Newtons::new(if self.braked { BRAKE } else { 0.0 }));
        }
        self.stand.step();
        self.advance(bite, pull, v);
        self.rolled += v * DT;
        self.time += DT;
        self.observe(torque, bite, pull);
    }

    /// The piston's own heat: a right mixture carries it, a lean one does not, and a lean one at load seizes it.
    fn heat(&mut self, rpm: f64, leak: f64) {
        let working = (rpm / 9_000.0).clamp(0.0, 1.2) * self.throttle;
        let (right, lean, seizes) = PISTON;
        let wants = 20.0 + (right + (lean - right) * (leak / LEAKS).min(1.0) - 20.0) * working;
        self.piston += (wants - self.piston) * DT / SOAKS;
        if self.piston > seizes {
            self.seized = true;
        }
    }

    /// Takes the cut deeper, and throws the bar up where the nose has touched.
    fn advance(&mut self, bite: f64, pull: f64, v: f64) {
        let feed = bite * v * CUTTERS;
        match self.work {
            Work::Cut => {
                self.log.1 = (self.log.1 + feed * DT).min(self.log.0);
                if self.log.1 >= self.log.0 {
                    self.work = Work::Idle;
                }
            }
            Work::Kickback => {
                // Only a chain that is moving throws anything: a cutter kicks as it takes its chip.
                let up = KICK.0 * pull * (v / 10.0).clamp(0.0, 1.0) * BAR - KICK.2 * self.kick.1;
                self.kick.1 = (self.kick.1 + up * DT / KICK.1).max(0.0);
                self.kick.0 += self.kick.1 * DT;
                // Once the bar has come round a quarter turn the nose is clear of the wood.
                if self.kick.0 > PI / 2.0 {
                    self.work = Work::Idle;
                }
            }
            Work::Idle | Work::Pinched => {
                // The arms bring the bar back down once nothing is driving it up.
                self.kick.1 = (self.kick.1 - KICK.2 * self.kick.1 * DT / KICK.1).max(0.0);
                self.kick.0 += self.kick.1 * DT;
            }
        }
    }

    /// Writes the reading.
    fn observe(&mut self, torque: f64, bite: f64, pull: f64) {
        let v = self.chain();
        let clutch = self.stand.line.get(self.clutch);
        self.reading = SawReading {
            time: self.time,
            engine: (self.stand.motion(self.crank).1 * 30.0 / PI, torque),
            chain: v,
            rolled: self.rolled,
            throttle: self.throttle,
            clutch: clutch
                .map_or((false, 0.0, 0.0), |c| (c.slipping(), c.holds().value(), c.temperature().to_celsius())),
            braked: self.braked,
            seal: (self.seal.reading().passing, self.seal.reading().hardened),
            piston: self.piston,
            seized: self.seized,
            cut: (self.log.1, self.log.0, 1e3 * bite),
            feed: 1e3 * bite * v * CUTTERS,
            lean: self.lean,
            kick: (self.kick.0 * 180.0 / PI, self.kick.1 * 180.0 / PI),
            cutting: pull > 0.0,
            through: self.work == Work::Idle && self.log.1 >= self.log.0 && self.log.1 > 0.0,
        };
    }
}

#[cfg(test)]
mod tests;
