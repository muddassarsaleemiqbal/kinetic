//! A motor's heat (`machines-electric.md` §6): its losses warm it (`kn_electric_machine::thermal`), its warmth raises
//! its windings' and its cage's resistance, and past its insulation's end a winding burns through to the frame, or on a
//! brushed machine's armature open.

use kn_electric_machine::thermal::{Losses, MachineHeat, Status};
use kn_math::Complex;
use kn_net_ac::{Fault, FaultKind, InductionMotor, SinglePhaseMotor};
use kn_net_core::{Element, Handle, Network, Scalar};
use kn_net_dc::DcMachine;
use kn_units::{Kelvin, RadiansPerSecond, Seconds, Watts};

/// A motor on a network that its own losses heat.
pub trait Heats: Element<Self::Net> + Sized {
    /// What its network solves in: `f64` on direct current, [`Complex`] on alternating.
    type Net: Scalar;
    /// Its windings', its cage's and its core's loss at the last commit.
    fn lost(&self) -> [Watts; 3];
    /// Its shaft's rate, which turns its fan.
    fn turning(&self) -> RadiansPerSecond;
    /// Sets its windings' and its cage's temperatures.
    fn warm(&mut self, winding: Kelvin, cage: Kelvin);
    /// Its insulation has gone: its winding shorts to its frame through `burns`, or opens.
    fn burn(net: &mut Network<Self::Net>, motor: Handle<Self>, burns: Option<Handle<Fault>>);
}

/// An alternating winding burnt through: a short to its frame at its terminals.
fn short(net: &mut Network<Complex>, burns: Option<Handle<Fault>>) {
    if let Some(fault) = burns.and_then(|f| net.get_mut(f)) {
        fault.kind = FaultKind::LineToEarth;
    }
}

impl Heats for InductionMotor {
    type Net = Complex;
    fn lost(&self) -> [Watts; 3] {
        self.losses()
    }
    fn turning(&self) -> RadiansPerSecond {
        self.speed()
    }
    fn warm(&mut self, winding: Kelvin, cage: Kelvin) {
        self.set_winding_temperature(winding);
        self.set_cage_temperature(cage);
    }
    fn burn(net: &mut Network<Complex>, _: Handle<Self>, burns: Option<Handle<Fault>>) {
        short(net, burns);
    }
}

impl Heats for SinglePhaseMotor {
    type Net = Complex;
    fn lost(&self) -> [Watts; 3] {
        self.losses()
    }
    fn turning(&self) -> RadiansPerSecond {
        self.speed()
    }
    fn warm(&mut self, winding: Kelvin, cage: Kelvin) {
        self.set_temperatures(winding, cage);
    }
    fn burn(net: &mut Network<Complex>, _: Handle<Self>, burns: Option<Handle<Fault>>) {
        short(net, burns);
    }
}

/// A brushed machine: its armature (with its brushes' loss) is the winding that burns, its fields stand in the frame.
impl Heats for DcMachine {
    type Net = f64;
    fn lost(&self) -> [Watts; 3] {
        let [armature, field] = self.losses();
        [armature, Watts::ZERO, field]
    }
    fn turning(&self) -> RadiansPerSecond {
        self.speed()
    }
    fn warm(&mut self, winding: Kelvin, _: Kelvin) {
        self.set_winding_temperature(winding);
    }
    fn burn(net: &mut Network<f64>, motor: Handle<Self>, _: Option<Handle<Fault>>) {
        if let Some(m) = net.get_mut(motor) {
            m.burn();
        }
    }
}

/// A motor's thermal state, joined to the motor on its network.
#[derive(Clone, Debug)]
pub struct MotorHeat<M: Heats = InductionMotor> {
    heat: MachineHeat,
    motor: Handle<M>,
    /// Where its winding burns through to earth: a fault point at its terminals.
    burns: Option<Handle<Fault>>,
}

impl<M: Heats> MotorHeat<M> {
    /// `motor` with the thermal state `heat`. Its insulation gone, it shorts through `burns`, clear until then.
    #[must_use]
    pub const fn new(heat: MachineHeat, motor: Handle<M>, burns: Option<Handle<Fault>>) -> Self {
        Self { heat, motor, burns }
    }

    /// Its thermal state.
    #[must_use]
    pub const fn heat(&self) -> &MachineHeat {
        &self.heat
    }

    /// Its thermal state, to set the air round it.
    pub const fn heat_mut(&mut self) -> &mut MachineHeat {
        &mut self.heat
    }

    /// Takes in what the motor lost over the committed step of `dt`, and gives the motor its temperatures for the next one.
    /// Where it stands now.
    pub fn step(&mut self, net: &mut Network<M::Net>, dt: Seconds) -> Status {
        let Some(motor) = net.get_mut(self.motor) else { return self.heat.status() };
        let [copper, rotor, core] = motor.lost();
        self.heat.step(&Losses { copper, core, rotor }, motor.turning(), dt);
        motor.warm(self.heat.winding(), self.heat.rotor());
        let status = self.heat.status();
        if status == Status::Failed {
            M::burn(net, self.motor, self.burns);
        }
        status
    }

    /// The heat it gives the air round it now: what its frame is over the air by, through its cooling at the motor's speed.
    #[must_use]
    pub fn gives(&self, net: &Network<M::Net>) -> Watts {
        let Some(motor) = net.get(self.motor) else { return Watts::ZERO };
        self.heat.gives(motor.turning())
    }
}

#[cfg(test)]
mod tests;
