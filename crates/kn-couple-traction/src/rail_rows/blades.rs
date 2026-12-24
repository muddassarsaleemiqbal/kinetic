//! A wheelset at a switch's blades (`rail.md` §6.2).
//!
//! - **Run through:** coming to the toe from a leg the blades are not set for, a wheel meets the closed blade lying
//!   against its own stock rail and has to wedge it open with its flange. The blade's lock pushes back until it gives:
//!   [`FORCES`] on the back of the flange, holding the wheel against its stock rail, from where the two routes' rails
//!   come within a rail's head and a flange of each other ([`OPENS`]) up to the toe. The first wheelset past the toe
//!   has bent the blades ([`Wheelset::wear_track`] leaves the switch damaged), and those after it are not held.
//! - **The closed blade** of a switch set for one leg lies on the side away from that leg: a blade leads the wheels
//!   over by the rail they are to leave. So the push is away from the leg the blades are set for.
//! - **Split:** a wheel that comes to the toe with the blades half thrown or bent has no rail to follow, and the end of
//!   an unfinished track has none either: its wheelset is derailed there.

use kn_math::DVec3;
use kn_physics::{Burden, Pose};
use kn_rail_network::{EdgeEnd, End, Event, Leg, Link, Network, SwitchState};
use kn_units::Meters;

use super::prepare::Under;
use super::wheelset::Wheelset;

/// The blades' push on a flange that forces them, N: the middle of the 40 to 80 kN `rail.md` §6.2 gives a switch that
/// is not made to be run through.
const FORCES: f64 = 60e3;
/// How far apart the two routes' rails stand where a flange first passes behind a closed blade, m: a 60E1 rail's head,
/// 72 mm (EN 13674-1), and an S1002 flange, 32.5 mm (EN 13715).
const OPENS: f64 = 0.1045;
/// Where along the legs their sides are told apart, m from the toe.
const APART: f64 = 5.0;

/// A point `along` metres from edge end `from`.
fn point(network: &Network, from: EdgeEnd, along: f64) -> Option<(DVec3, DVec3)> {
    let edge = network.edge(from.edge)?;
    let f = edge.frame(match from.end {
        End::Start => Meters::new(along),
        End::Finish => edge.length() - Meters::new(along),
    });
    Some((DVec3::from(f.position.map(Meters::value)), DVec3::from(f.lateral)))
}

impl Wheelset {
    /// The way the blades at the edge's end `end` push it as it forces them, along its track's lateral: `None` where
    /// there are none, or they are set for it, bent already or not locked.
    fn forces_blades(&self, network: &Network, end: End) -> Option<DVec3> {
        let here = EdgeEnd { edge: self.cursor.edge, end };
        let Link::Turnout(id, leg) = network.link(here) else { return None };
        let switch = network.switch(id)?;
        let set = match (leg, switch.state) {
            (Leg::Normal, SwitchState::Reverse) => switch.reverse,
            (Leg::Reverse, SwitchState::Normal) => switch.normal,
            _ => return None,
        };
        let station = self.cursor.station;
        let left = match end {
            End::Start => station,
            End::Finish => network.edge(here.edge)?.length() - station,
        };
        let aside = |along: f64| {
            let ((mine, lateral), (other, _)) = (point(network, here, along)?, point(network, set, along)?);
            Some(((other - mine).dot(lateral), lateral))
        };
        let ((gap, lateral), (side, _)) = (aside(left.value())?, aside(APART.max(left.value()))?);
        (gap.abs() < OPENS).then_some(if side > 0.0 { -lateral } else { lateral })
    }

    /// Pushes it as the blades it is forcing do, `radius` under its axle where its flange meets them.
    pub(super) fn wedge(&self, world: &mut impl Burden, network: &Network, pose: &Pose, u: &Under, radius: f64) {
        let moving = world.velocity(self.axle.body).map_or(DVec3::ZERO, |v| v.0);
        let along = moving.dot(u.tangent);
        if along == 0.0 {
            return;
        }
        if let Some(way) = self.forces_blades(network, if along > 0.0 { End::Finish } else { End::Start }) {
            world.apply_force(self.axle.body, way * FORCES, pose.position - u.up * radius);
        }
    }

    /// Takes in what its cursor met: a switch forced, to be damaged after the step, or no rail to go on with.
    pub(super) fn meet(&mut self, event: Event) {
        self.event = Some(event);
        match event {
            Event::RanThrough(switch) => self.forced = Some(switch),
            Event::Split(_) | Event::Open => self.derailed = true,
            Event::Buffer => {}
        }
    }
}
