//! Rotors' wash over the world (`air-water-atmosphere.md` §5.1): each [`RotorMount`] publishes its slipstream and the jet
//! it makes along the ground ([`DownwashEmitter`]), and whatever stands in it feels it: the machine's own
//! fuselage, another aircraft, a crate, the water.
//!
//! The slipstream leaves the disc with the air that comes through it: the wind over the hub and the mean induced speed the
//! blades' own inflow has ([`kn_aero_rotor`]), against the thrust, so it is swept back by a rotor's way and by the wind.
//! A step's emitters are read before any body's loads, so every body is in the same air whatever order they come in.
//!
//! On water the wash stands as a dimple: the air's dynamic pressure where it is turned aside is carried by the water's own
//! weight, `½ ρ v² / ρ_w g` deep.

use kn_atmo::wake::DownwashEmitter;
use kn_math::DVec3;
use kn_physics::World;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals};

use crate::{Medium, RotorMount};

/// The slowest mean flow through a disc that makes a slipstream, m/s.
const LEAST: f64 = 0.1;

/// How many slipstreams a box is laid about: rotors read one after another mostly stand near one another.
const TOGETHER: usize = 8;

/// The wash of a step's rotors.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Wash {
    emitters: Vec<(usize, DownwashEmitter)>,
    /// The box that each [`TOGETHER`] of them in turn blow within.
    boxes: Vec<[DVec3; 2]>,
}

impl RotorMount {
    /// Its slipstream as it blows now in `medium`; `None` for one that pushes no air or is not in the world.
    #[must_use]
    pub fn slipstream(&self, world: &World, medium: &Medium) -> Option<DownwashEmitter> {
        let (carrier, (v, w)) = (world.pose(self.carrier)?, world.velocity(self.carrier)?);
        let hub = carrier.compose(&self.hub);
        // The inflow runs down the shaft, and up it for a rotor that pushes the other way.
        let induced = self.state.inflow.states[0] * self.state.scale();
        let blown = hub.rotation * (DVec3::Z * -induced);
        let past = medium.wind - v - w.cross(hub.position - carrier.position);
        let wake = (blown + past).try_normalize()?;
        (induced.abs() > LEAST).then_some(DownwashEmitter {
            hub: hub.position,
            wake,
            radius: self.rotor.blade.radius,
            induced: MetersPerSecond::new(induced.abs()),
        })
    }
}

impl Wash {
    /// Reads `rotors` in `world`, each with the medium it is in, in their order.
    pub fn read<'a>(&mut self, world: &World, rotors: impl IntoIterator<Item = (&'a RotorMount, Medium)>) {
        self.emitters.clear();
        self.emitters.extend(
            rotors.into_iter().enumerate().filter_map(|(i, (r, medium))| Some((i, r.slipstream(world, &medium)?))),
        );
        self.boxes.clear();
        self.boxes.extend(self.emitters.chunks(TOGETHER).map(|some| {
            let none = [DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)];
            some.iter().fold(none, |[low, high], (_, e)| {
                let [l, h] = e.extent();
                [low.min(l), high.max(h)]
            })
        }));
    }

    /// The slipstreams, for [`kn_atmo::Air::emitters`].
    pub fn emitters(&self) -> impl Iterator<Item = DownwashEmitter> + '_ {
        self.emitters.iter().map(|&(_, e)| e)
    }

    /// The part of it that may be felt within `reach` of `centre` over ground or water standing at `ground`, each slipstream
    /// at its own rotor's place: anywhere in there it reads the same as the whole wash, and asks only the rotors near.
    #[must_use]
    pub fn within(&self, centre: DVec3, reach: Meters, ground: Meters) -> Self {
        let about = DVec3::splat(reach.value());
        let near = |[low, high]: &[DVec3; 2]| (centre + about).cmpge(*low).all() && (centre - about).cmple(*high).all();
        let some = self
            .emitters
            .chunks(TOGETHER)
            .enumerate()
            .filter(|(i, _)| self.boxes.get(*i).is_none_or(near))
            .flat_map(|(_, some)| some);
        Self {
            emitters: some.filter(|(_, e)| e.blows_within(centre, reach, ground)).copied().collect(),
            boxes: Vec::new(),
        }
    }

    /// What the wash adds to the air at `point` over ground or water standing at `ground`, m/s.
    #[must_use]
    pub fn at(&self, point: DVec3, ground: Meters) -> DVec3 {
        self.at_rotor(None, point, ground)
    }

    /// [`Wash::at`] without the slipstream of the rotor whose place in the order read is `own`: a rotor's inflow is its own
    /// already, and only the others' wash is wind to it.
    #[must_use]
    pub fn at_rotor(&self, own: Option<usize>, point: DVec3, ground: Meters) -> DVec3 {
        let others = self.emitters.iter().filter(|(i, _)| own != Some(*i));
        others.map(|(_, e)| e.velocity_at(point, ground)).sum()
    }

    /// How far it presses the water at `point`'s place down, its surface else at `level`: the slipstreams' own dynamic pressure
    /// in air of `density` over the weight of `water`, under `gravity` m/s².
    #[must_use]
    pub fn dimple(
        &self,
        point: DVec3,
        level: Meters,
        (density, water): (KilogramsPerCubicMeter, KilogramsPerCubicMeter),
        gravity: f64,
    ) -> Meters {
        let on = DVec3::new(point.x, level.value(), point.z);
        // On the surface itself a jet along it has no speed: what is left there comes straight down.
        let down = self.at(on, level).y.min(0.0);
        let pressure = Pascals::new(0.5 * density.value() * down * down);
        Meters::new(pressure.value() / (water.value() * gravity))
    }
}
