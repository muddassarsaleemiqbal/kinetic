//! A switch thrown by its machine (`rail.md` §6.2): a motor geared to a bar through a clutch that slips, the bar
//! unlocking the blades, drawing them across and locking them again, and contacts that prove them home.
//!
//! The figures are a Siemens S 700 K's as a comparison of eleven point machines gives them (*Comparison of constructional
//! aspects of different railway point machines*, thesis, METU): the blades' 150 mm in 5 s, thrown with 5.5 kN. The motor is any of an electrical network's with a shaft, and its circuits feed
//! it the way [`PointMachine::feed`] asks for, which is no way once the blades are proved or have been too long about it.
//!
//! Something between a blade and its stock rail stops the bar where it lies. The clutch slips, the switch stays half
//! thrown for any train that comes ([`kn_rail_network::SwitchState::Moving`]), and the machine gives up. Thrown back and
//! cleared, it works again. Blades that a train has bent it still moves, but it never proves them.

use kn_net_core::{Element, Handle, Network as Circuits, PortDrive, PortMotion};
use kn_rail_network::{Leg, Network, SwitchId, SwitchState};
use kn_units::{Meters, Newtons, Radians, RadiansPerSecond, Seconds};

/// The blades' stroke, and the bar's travel before they move and after they are home, each way, m.
const STROKE: f64 = 0.150;
const LOCKING: f64 = 0.035;
const BAR: f64 = STROKE + 2.0 * LOCKING;
/// How near its travel's end the bar proves the blades home and locked, m.
const PROVES: f64 = 0.002;
/// The force its clutch slips at, N.
const CLUTCH: f64 = 5_500.0;
/// The bar's travel for each radian of its motor's turn, m, and the share of the motor's work its gears and screw pass
/// on (an estimate).
const LEAD: f64 = 0.53e-3;
const PASSES: f64 = 0.6;
/// The motor's and its gears' moment of inertia at its shaft, kg m² (an estimate for some 700 W).
const TURNS: f64 = 0.004;
/// The mass of the two blades and their bars that moves, kg: some 10 m of 60 kg/m rail each, half of it at its tip's speed.
const BLADES: f64 = 600.0;
/// How long a machine is fed before its circuits give up, s: twice what a throw takes.
const PATIENCE: f64 = 10.0;

/// A point machine on a network's switch, its motor `M` in an electrical network.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PointMachine<M> {
    switch: SwitchId,
    motor: Handle<M>,
    /// What the blades drag on their slide chairs with, N: 2 to 3 kN greased, more than the clutch holds rusted.
    pub drag: Newtons,
    /// How far across something stands between a blade and its stock rail, as a share of the stroke from normal.
    pub stone: Option<f64>,
    /// The bar's place from normal and its speed, m and m/s, and the motor's at the bar.
    bar: [f64; 2],
    motor_at: [f64; 2],
    order: Leg,
    /// How long it has been at its order, s.
    waited: f64,
}

/// `v` slowed by `by`, not past a stand.
fn slowed(v: f64, by: f64) -> f64 {
    v.signum() * (v.abs() - by).max(0.0)
}

impl<M: Element<f64>> PointMachine<M> {
    /// A machine on `switch`, set and locked for its normal route, its shaft `motor`'s, its blades dragging with `drag`.
    #[must_use]
    pub const fn new(switch: SwitchId, motor: Handle<M>, drag: Newtons) -> Self {
        let bar = [0.0; 2];
        Self { switch, motor, drag, stone: None, bar, motor_at: [0.0; 2], order: Leg::Normal, waited: 0.0 }
    }

    /// Orders it to `leg`, normal or reverse; the toe is no order.
    pub fn throw(&mut self, leg: Leg) {
        if leg != Leg::Toe {
            (self.order, self.waited) = (leg, 0.0);
        }
    }

    /// The route its contacts prove the blades home and locked for, `None` between the two or with the blades bent.
    #[must_use]
    pub fn proved(&self, network: &Network) -> Option<Leg> {
        let [x, _] = self.bar;
        match network.switch(self.switch)?.state {
            SwitchState::Normal if x < PROVES => Some(Leg::Normal),
            SwitchState::Reverse if x > BAR - PROVES => Some(Leg::Reverse),
            _ => None,
        }
    }

    /// Which way its circuits feed its motor: 1 towards reverse, -1 towards normal, 0 not at all, where it is proved as
    /// ordered or has given up.
    #[must_use]
    pub fn feed(&self, network: &Network) -> f64 {
        if self.proved(network) == Some(self.order) || self.waited > PATIENCE {
            return 0.0;
        }
        if self.order == Leg::Reverse { 1.0 } else { -1.0 }
    }

    /// How far the blades stand from normal, a share of their stroke.
    #[must_use]
    pub fn across(&self) -> f64 {
        let [x, _] = self.bar;
        ((x - LOCKING) / STROKE).clamp(0.0, 1.0)
    }

    /// The ends of the bar's travel: its own, or where a stone stops the blades on the side they stand.
    fn travel(&self) -> [f64; 2] {
        let Some(at) = self.stone.filter(|s| *s > 0.0 && *s < 1.0) else { return [0.0, BAR] };
        let stop = LOCKING + at * STROKE;
        if self.across() <= at { [0.0, stop] } else { [stop, BAR] }
    }

    /// Between `circuits`' solve and its commit: moves the bar for `time` by its motor's torque, sets the switch on
    /// `network` to where its blades stand and gives the motor its shaft's motion. False where the circuits have no such
    /// motor.
    pub fn step(&mut self, circuits: &mut Circuits<f64>, network: &mut Network, time: Seconds) -> bool {
        let h = time.value();
        let Some(PortDrive::Torque { torque, damping }) = circuits.drive(self.motor) else {
            circuits.set_motion(self.motor, self.motion());
            return circuits.get(self.motor).is_some();
        };
        self.waited += h;
        // All at the bar: the motor's pull and its fall with speed, its inertia, and the blades' mass and drag.
        let (pull, falls) = (PASSES * torque.value() / LEAD, PASSES * damping.value() / (LEAD * LEAD));
        let (rotor, drag) = (TURNS / (LEAD * LEAD), self.drag.value().max(0.0));
        let ([x, v], [turned, u]) = (self.bar, self.motor_at);
        let [low, high] = self.travel();
        let stopped = |v: f64| if (v > 0.0 && x >= high) || (v < 0.0 && x <= low) { 0.0 } else { v };
        let whole = rotor + BLADES + h * falls;
        let one = stopped(slowed((rotor * u + BLADES * v + h * pull) / whole, h * drag / whole));
        // What the clutch must pass on for the two to go on as one.
        let passed = pull - ((rotor + h * falls) * one - rotor * u) / h;
        let (now, spun) = if passed.abs() <= CLUTCH {
            (one, one)
        } else {
            let slips = passed.signum() * CLUTCH;
            let bar = stopped(slowed(v + h * slips / BLADES, h * drag / BLADES));
            (bar, (rotor * u + h * (pull - slips)) / (rotor + h * falls))
        };
        self.bar = [(x + h * now).clamp(low, high), now];
        self.motor_at = [turned + h * spun, spun];
        let state = match self.across() {
            a if a <= 0.0 => SwitchState::Normal,
            a if a >= 1.0 => SwitchState::Reverse,
            a => SwitchState::Moving(a),
        };
        network.throw(self.switch, state);
        circuits.set_motion(self.motor, self.motion());
        true
    }

    /// Its motor's shaft.
    fn motion(&self) -> PortMotion {
        let (angle, rate) = self.shaft();
        PortMotion::Turning { angle, rate }
    }

    /// How far its motor's shaft has turned and how fast it turns.
    #[must_use]
    pub fn shaft(&self) -> (Radians, RadiansPerSecond) {
        let [turned, u] = self.motor_at;
        (Radians::new(turned / LEAD), RadiansPerSecond::new(u / LEAD))
    }

    /// Its bar's place from where it holds the switch normal.
    #[must_use]
    pub const fn bar(&self) -> Meters {
        let [x, _] = self.bar;
        Meters::new(x)
    }
}
