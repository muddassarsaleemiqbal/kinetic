//! What stands between a wheel's carrier and the body: its springs, its damper and its stops, along one line.

use kn_physics::{ExternalKind, ExternalRowId, JointError, World};
use kn_suspension::damper::{Damper, Oil};
use kn_suspension::spring::Coil;
use kn_suspension::stop::Stop;
use kn_suspension::{Push, gas, leaf};
use kn_units::{Joules, Kelvin, Meters, MetersPerSecond, Seconds};

use super::{IDLE, about, line};
use crate::coupler_rows::Hitch;

/// Ends that have moved less than this since the row was set, m, at less than this, m/s, leave it as it is, so that a parked
/// vehicle may fall asleep on its springs.
const STILL: (f64, f64) = (1e-6, 1e-4);

/// A damper in its place.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shock {
    /// The damper, and its oil now.
    pub damper: Damper,
    /// Its oil now.
    pub oil: Oil,
    /// How far apart its ends are at mid-stroke.
    pub middle: Meters,
}

/// The parts between two points, each by how far apart those are.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Parts {
    /// A coil, and how much further apart the two points are than its seats.
    pub coil: Option<(Coil, Meters)>,
    /// A leaf spring, and how far apart they are with it free.
    pub leaf: Option<(leaf::Leaf, Meters)>,
    /// A damper.
    pub shock: Option<Shock>,
    /// A gas strut, and how far apart they are with it all the way out.
    pub gas: Option<(gas::Strut, Meters)>,
    /// A bump stop, and how far apart they are as it is touched.
    pub bump: Option<(Stop, Meters)>,
    /// A rebound stop, and how far apart they are as it is touched.
    pub rebound: Option<(Stop, Meters)>,
}

impl Parts {
    /// Its springs' and its damper's push at `length` apart, parting at `rate`, having moved `moved` closer since the last step; and how much of it the
    /// damper holds, N.
    pub fn push(&mut self, length: Meters, rate: MetersPerSecond, moved: Meters) -> (Push, f64) {
        let mut all = Push::default();
        let closing = -rate;
        if let Some((coil, more)) = self.coil {
            all = all + coil.push(length - more);
        }
        if let Some((leaf, free)) = &mut self.leaf {
            all = all + leaf.bend((*free - length, moved), closing);
        }
        if let Some((strut, out)) = self.gas {
            all = all + strut.push(out - length, closing);
        }
        let held = self.shock.map_or(0.0, |s| {
            let (push, held) = s.damper.push(s.middle - length, closing, s.oil);
            all = all + push;
            held
        });
        (all, held)
    }

    /// Its stops' push there: a bump stop's, or a rebound stop's, which pulls.
    #[must_use]
    pub fn stop(&self, length: Meters, rate: MetersPerSecond) -> Push {
        let bump = self.bump.map_or(Push::default(), |(stop, touched)| stop.push(touched - length, -rate));
        let pulls = self.rebound.map_or(Push::default(), |(stop, touched)| stop.push(length - touched, rate));
        bump + Push { force: -pulls.force, ..pulls }
    }
}

/// Parts standing between two points on two bodies.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sprung {
    ends: [Hitch; 2],
    /// What stands there.
    pub parts: Parts,
    row: ExternalRowId,
    /// Its stops' own row: they push one way, and let go within a step.
    stops: ExternalRowId,
    /// How far apart its ends were and how fast they parted as its row was last set.
    set: Option<(f64, f64)>,
    /// How far apart they were a step ago.
    was: f64,
    /// What its damper held.
    held: f64,
}

impl Sprung {
    /// `parts` between `ends` as they stand.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`], and [`JointError::NoSuchBody`] for ends that are gone or on one another.
    pub fn new(world: &mut World, ends: [Hitch; 2], parts: Parts) -> Result<Self, JointError> {
        let line = line(world, ends).ok_or(JointError::NoSuchBody)?;
        let row = world.add_external_row(&line.sides, IDLE)?;
        let stops = world.add_external_row(&line.sides, IDLE)?;
        Ok(Self { ends, parts, row, stops, set: None, was: line.length, held: 0.0 })
    }

    /// Sets it for a coming step, its damper in `air` that passes at `wind`. False where a body is gone or the world refused
    /// it.
    pub fn prepare(&mut self, world: &mut World, air: (Kelvin, MetersPerSecond)) -> bool {
        let Some(line) = line(world, self.ends) else { return false };
        let (length, rate) = (line.length, line.rate);
        if let Some(shock) = &mut self.parts.shock {
            // What it held over the last step, as its ends moved.
            let work = Joules::new((self.held * (self.was - length)).max(0.0));
            shock.damper.warm(&mut shock.oil, work, Seconds::new(world.settings().step.value()), air);
        }
        let moved = self.was - length;
        let still = self.set.is_some_and(|(at, went)| (length - at).abs() < STILL.0 && (rate - went).abs() < STILL.1);
        if still {
            // It stands as it was set: its leaves still know how far they have crept.
            return true;
        }
        self.was = length;
        let (push, held) = self.parts.push(Meters::new(length), MetersPerSecond::new(rate), Meters::new(moved));
        self.held = held;
        self.set = Some((length, rate));
        let stop = self.parts.stop(Meters::new(length), MetersPerSecond::new(rate));
        let stops = match about(stop.force, (stop.stiffness, stop.damping), rate) {
            ExternalKind::Compliant { stiffness, damping, position, .. } if stop.force != 0.0 => {
                let (least, most) = if stop.force > 0.0 { (0.0, f64::INFINITY) } else { (f64::NEG_INFINITY, 0.0) };
                ExternalKind::Compliant { stiffness, damping, position, least, most }
            }
            _ => IDLE,
        };
        world.set_external_row_sides(self.stops, &line.sides)
            && world.set_external_row(self.stops, stops)
            && world.set_external_row_sides(self.row, &line.sides)
            && world.set_external_row(self.row, about(push.force, (push.stiffness, push.damping), rate))
    }

    /// Its parts are not what they were: it is set anew even if it has not moved.
    pub(super) const fn changed(&mut self) {
        self.set = None;
    }

    /// The force that pushed its ends apart over the last step, N.
    #[must_use]
    pub fn force(&self, world: &World) -> f64 {
        [self.row, self.stops].iter().filter_map(|&r| world.external_row_force(r)).sum()
    }

    /// How far apart its ends were as it was last set.
    #[must_use]
    pub fn length(&self) -> Meters {
        Meters::new(self.was)
    }
}
