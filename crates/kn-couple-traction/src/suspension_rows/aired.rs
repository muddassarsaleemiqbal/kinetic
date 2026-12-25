//! What rides on air: a body held to another at one point by an air spring of an air network (`kn-net-fluid`'s
//! [`AirSpring`]), which its levelling valve keeps at its height, and across and along by the bellows' own rubber.
//!
//! Each step the network is told how high the spring stands and how fast it rises ([`Aired::sense`]), it solves, its spring's
//! push goes to the world as a row that falls with the rate as the network says it will ([`Aired::push`]), the world steps, and
//! the network is told where the spring came to ([`Aired::finish`]) and commits.

use kn_net_core::{Handle, Network, PortDrive, PortMotion, PortRates};
use kn_net_fluid::{AirSpring, LevellingValve};
use kn_physics::{ExternalRowId, JointError, World};
use kn_units::{Meters, MetersPerSecond, Newtons, Seconds};

use super::boxed::{Stands, sides, stands};
use super::slung::{Rates, Slung, still};
use super::{IDLE, about};
use crate::coupler_rows::Hitch;

/// A push that has changed by less than this share of it since its row was set leaves the row as it is.
const SAME: f64 = 1e-6;

/// One body riding on another by air.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Aired {
    /// The bellows' rubber across and along, and what dampers stand beside it.
    pub rubber: Slung,
    /// Its spring.
    pub spring: Handle<AirSpring>,
    /// The valve that keeps its height, and the height it keeps, m.
    pub valve: Option<(Handle<LevellingValve>, f64)>,
    over: Hitch,
    under: Hitch,
    row: ExternalRowId,
    /// Its height as the step began, m.
    from: f64,
    /// Where its foot was, and the push's line, as its row was last set.
    set: Option<(Stands, [f64; 2])>,
}

impl Aired {
    /// `spring` between the point of the body `over` it where its top plate is and the point of the one `under` it where its foot
    /// is, with `rubber`'s rates across and along; its valve, if it has one, keeps it at a height.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`], and [`JointError::NoSuchBody`] for a body that is gone.
    pub fn new(
        world: &mut World,
        (over, under): (Hitch, Hitch),
        rubber: Rates,
        spring: Handle<AirSpring>,
        valve: Option<(Handle<LevellingValve>, Meters)>,
    ) -> Result<Self, JointError> {
        let s = stands(world, over, under).ok_or(JointError::NoSuchBody)?;
        let row = world.add_external_row(&sides([over.body, under.body], s.axes[1], s.point), IDLE)?;
        let rubber = Slung::new(world, over, under, rubber)?;
        let valve = valve.map(|(valve, kept)| (valve, kept.value()));
        Ok(Self { rubber, spring, valve, over, under, row, from: -s.at.y, set: None })
    }

    /// How high its spring stands and how fast it rises; none where a body is gone.
    #[must_use]
    pub fn height(&self, world: &World) -> Option<(Meters, MetersPerSecond)> {
        // The foot's place under the top plate, counted up.
        let s = stands(world, self.over, self.under)?;
        Some((Meters::new(-s.at.y), MetersPerSecond::new(-s.rate.y)))
    }

    /// Before `net` solves for a step: tells it how high the spring stands, and its valve's lever. False where a body is gone.
    pub fn sense(&mut self, world: &World, net: &mut Network<f64>) -> bool {
        let Some((travel, rate)) = self.height(world) else { return false };
        self.from = travel.value();
        net.set_motion(self.spring, PortMotion::Sliding { travel, rate });
        net.set_rates(self.spring, PortRates::AtEnds);
        if let Some((valve, kept)) = self.valve
            && let Some(valve) = net.get_mut(valve)
        {
            valve.set_over(Meters::new(travel.value() - kept));
        }
        true
    }

    /// After `net` solved: gives the spring's push and its rubber's to the world's coming step. False where a body is gone or the
    /// world refused a row.
    pub fn push(&mut self, world: &mut World, net: &Network<f64>) -> bool {
        let Some(s) = stands(world, self.over, self.under) else { return false };
        let Some(PortDrive::Force { force, damping }) = net.drive(self.spring) else { return false };
        let (push, slope) = (force.value(), damping.value());
        let same = |a: f64, b: f64| (a - b).abs() <= SAME * b.abs();
        if self.set.is_some_and(|(at, line)| still(s, at) && same(push, line[0]) && same(slope, line[1])) {
            return true;
        }
        self.set = Some((s, [push, slope]));
        let rate = -s.rate.y;
        let along = sides([self.over.body, self.under.body], s.axes[1], s.point);
        self.rubber.prepare(world)
            && world.set_external_row_sides(self.row, &along)
            && world.set_external_row(self.row, about(push - slope * rate, (0.0, slope), rate))
    }

    /// After the world stepped by `dt`, before `net` commits: tells it where the spring came to. False where a body is gone.
    pub fn finish(&self, world: &World, net: &mut Network<f64>, dt: Seconds) -> bool {
        let Some((travel, _)) = self.height(world) else { return false };
        let rate = MetersPerSecond::new((travel.value() - self.from) / dt.value());
        net.set_motion(self.spring, PortMotion::Sliding { travel, rate });
        true
    }

    /// What it carried upright over the last step, its rubber's and dampers' share in it.
    #[must_use]
    pub fn load(&self, world: &World) -> Newtons {
        Newtons::new(world.external_row_force(self.row).unwrap_or(0.0) + self.rubber.load(world).value())
    }
}
