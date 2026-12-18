//! A cooling path in the heat network (§5.2): the duct's operating point fed through its stacked cores in order,
//! each core's air leaving warmer for the next (an A/C condenser warming the air the engine radiator gets).
//!
//! Each step the duct's mass flow and the outside air's temperature go to the first core; every later core gets the
//! air the one before it let out at its last commit (one step behind, 1/240 s, against cores whose air warms over
//! seconds). The fan's shaft torque is returned for the caller's drive.

use kn_aero_duct::{Duct, Fan, Operating};
use kn_math::DVec3;
use kn_net_core::{Handle, Network};
use kn_net_heat::CrossFlowExchanger;
use kn_units::{Kelvin, KilogramsPerCubicMeter, RadiansPerSecond};

/// A duct, its fan and its cores, upstream first.
#[derive(Clone, Debug)]
pub struct CoolingPath {
    /// The path's losses, ram and shutter.
    pub duct: Duct,
    /// Its fan, if it has one.
    pub fan: Option<Fan>,
    /// Its cores in the heat network, the air's way through.
    pub cores: Vec<Handle<CrossFlowExchanger>>,
}

impl CoolingPath {
    /// Sets the air through every core for the coming step from the duct's operating point with the fan at `speed`,
    /// the air at `air` relative to the body (body axes) and `outside` warm; returns the operating point.
    pub fn feed(
        &self,
        net: &mut Network<f64>,
        density: KilogramsPerCubicMeter,
        air: DVec3,
        speed: RadiansPerSecond,
        outside: Kelvin,
    ) -> Operating {
        let point = self.duct.operate(density, air, self.fan.as_ref(), speed);
        let mut temperature = outside;
        for &core in &self.cores {
            if let Some(c) = net.get_mut(core) {
                c.air_flow = point.mass_flow;
                c.air_in = temperature;
                temperature = c.air_out();
            }
        }
        point
    }
}

#[cfg(test)]
mod tests;
