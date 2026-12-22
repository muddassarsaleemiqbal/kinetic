//! Flats on a wheelset's treads (`rail.md` §3.2): ground by a locked slide, and rolled over once a turn.
//!
//! - **Ground:** a wheel that slides over [`SLIDES`] with its rim all but still ([`HELD`]) keeps the same steel on the
//!   rail, and Archard's law wears it away there (`kn_rail::flat`). What it wears is a cap: the wheel's own curve along
//!   the rail and the relative curve of the two across it, cut off level, so a flat as deep as `d` is `√(8 r d)` long
//!   and `√(8 d / c)` wide, `c` that relative curvature, and never narrower than the Hertz patch it starts from. A
//!   slide that grinds a flat grinds the rail too, over so much more of it that nothing is left to see; that is left
//!   out.
//! - **Where:** a flat is steel, so it is kept at its angle on the wheel, and turns with it. A wheel locked again
//!   where a flat already bears deepens that one; elsewhere it starts another, up to [`SPOTS`], the shallowest given
//!   up for it.
//! - **Rolled over:** the tread's contact sinks and leads as the wheel turns over the flat's ends, meaned over the
//!   step's sweep (`kn_rail::flat::Stand`), so a wheel stood on its flat takes a push to start, and one rolling beats
//!   once a turn on the axle boxes. The blow itself, too short for a step, is read by [`Wheelset::blows`].

use kn_math::DVec3;
use kn_physics::World;
use kn_rail::flat::{Flat, Stand, archard};
use kn_units::{Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals, Radians};
use libm::{atan2, remainder, sqrt};

use super::wheelset::{Patch, Wheelset};

/// The flats a wheel's tread keeps.
pub(super) const SPOTS: usize = 4;
/// The slowest slide that grinds, m/s (`rail.md` §3.2).
const SLIDES: f64 = 1.5;
/// The most of the slide's speed a wheel's rim may turn at and still be locked: brakes hold a wheel or let it turn.
const HELD: f64 = 0.01;
/// Archard's coefficient for the wheel's steel in full slip: the top of the lowest band, 4.4e-4, of the map Lewis and
/// Olofsson (*Wear* 257, 2004, fig. 7) draw for an R7 wheel on 900A rail, dry, above whose catastrophic band the rate
/// falls again as the slide quickens.
const WEAR: f64 = 4.4e-4;
/// That wheel's hardness, Pa: 2.75 GPa (their table 1).
const HARDNESS: f64 = 2.75e9;
/// Half a loaded wheel's Hertz patch along the rail, m: 6 mm at 100 kN. No edge is felt sharper than it.
const PATCH: f64 = 0.006;

/// How long a wheel's load is meaned over, s.
const BORNE: f64 = 0.1;

/// One flat on a wheel.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Spot {
    /// Its middle's angle round the wheel, from the axle's own reference line about its axis.
    pub at: f64,
    pub flat: Flat,
}

/// A wheel's tread: its flats, and the last blow it struck its rail.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Tread {
    pub spots: [Spot; SPOTS],
    pub blow: f64,
    /// How fast it strikes a rail joint in the step (`joints.rs`).
    #[serde(default)]
    pub joint: f64,
    /// The load the wheel bears, meaned over [`BORNE`]: what presses it down across a flat it flies over, bearing
    /// nothing.
    pub borne: f64,
}

/// What a contact is worn on: the wheel's rolling radius there, the Hertz patch's half width and half length, and the
/// relative curvature across the rail.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Ground {
    pub radius: f64,
    pub wide: f64,
    #[serde(default)]
    pub long: f64,
    pub curve: f64,
}

/// `angle` within half a turn of zero.
fn near(angle: f64) -> f64 {
    remainder(angle, core::f64::consts::TAU)
}

impl Tread {
    /// Where the wheel stands on its flats, its lowest steel at `low` round it, turning at `spin` for `dt`: how far its
    /// axle sinks, and how far towards `up × axis` its contact lies.
    pub(super) fn stand(&self, low: f64, spin: f64, dt: f64) -> (f64, f64) {
        self.spots.iter().filter(|s| s.flat.chord.value() > 0.0).fold((0.0, 0.0), |(sink, lead), s| {
            let (from, pad) = (near(s.at - low), PATCH / s.flat.radius.value());
            let to = from + spin * dt;
            let Stand { sink: d, lead: l } =
                s.flat.stand(Radians::new(from.min(to) - pad), Radians::new(from.max(to) + pad));
            (sink + d.value(), lead + l.value())
        })
    }

    /// Wears `volume` m³ off the steel at `low` round the wheel.
    fn grind(&mut self, low: f64, volume: f64, ground: &Ground) {
        if ground.radius <= 0.0 || volume <= 0.0 {
            return;
        }
        let reach = |s: &Spot| 0.5 * s.flat.chord.value() + PATCH;
        let here = |s: &Spot| s.flat.chord.value() > 0.0 && near(s.at - low).abs() * ground.radius < reach(s);
        let found = self.spots.iter().position(here);
        let least = |a: &(usize, &Spot), b: &(usize, &Spot)| a.1.flat.chord.value().total_cmp(&b.1.flat.chord.value());
        let Some(k) = found.or_else(|| self.spots.iter().enumerate().min_by(least).map(|(k, _)| k)) else { return };
        let Some(spot) = self.spots.get_mut(k) else { return };
        if found.is_none() {
            *spot = Spot { at: low, flat: Flat { radius: Meters::new(ground.radius), chord: Meters::new(0.0) } };
        }
        // An elliptic cap's level area is `π/4` of its length by its width.
        let wide = if ground.curve > 0.0 { sqrt(8.0 * spot.flat.depth().value() / ground.curve) } else { 0.0 };
        spot.flat.wear(volume, Meters::new(core::f64::consts::FRAC_PI_4 * wide.max(2.0 * ground.wide)));
    }

    /// The hardest blow of the flats whose middles passed under the axle in the last `turned` radians, the lowest steel
    /// now at `low`, rolling at `speed` and pressed down at `pressed`.
    fn strike(&self, low: f64, turned: f64, speed: f64, pressed: f64) -> f64 {
        let passed = |s: &&Spot| {
            let now = near(s.at - low);
            s.flat.chord.value() > 0.0 && turned != 0.0 && now * (now - turned) <= 0.0
        };
        let blow = |s: &Spot| s.flat.blow(MetersPerSecond::new(speed), MetersPerSecondSquared::new(pressed)).value();
        self.spots.iter().filter(passed).map(blow).fold(0.0, f64::max)
    }
}

impl Wheelset {
    /// The angle round the wheels of their lowest steel, the wheelset turned `rotation` and the track's normal `up`.
    pub(super) fn lowest(&self, rotation: kn_math::DQuat, up: DVec3) -> f64 {
        let axis = self.axle.axis;
        let first = axis.any_orthonormal_vector();
        let down = rotation.inverse() * -up;
        atan2(down.dot(axis.cross(first)), down.dot(first))
    }

    /// Where wheel `k` stands on its flats ([`Tread::stand`]).
    pub(super) fn stand(&self, k: usize, low: f64, spin: f64, dt: f64) -> (f64, f64) {
        self.treads.get(k).map_or((0.0, 0.0), |t| t.stand(low, spin, dt))
    }

    /// After the step: grinds each wheel that slid locked, and reads the blows its flats struck.
    pub(super) fn wear_treads(&mut self, world: &World) {
        let (Some(pose), Some((velocity, spin))) = (world.pose(self.axle.body), world.velocity(self.axle.body)) else {
            return;
        };
        let half = 0.5 * world.moving_mass(self.axle.body).map_or(0.0, kn_units::Kilograms::value);
        let dt = world.settings().step.value();
        let turning = spin.dot(pose.rotation * self.axle.axis);
        for k in 0..2 {
            let Some(Patch { state, .. }) = self.wheels.get(k).and_then(|w| w.patches.first()).copied() else {
                continue;
            };
            let [up, along, _] = state.frame;
            let low = self.lowest(pose.rotation, up);
            let Some(tread) = self.treads.get_mut(k) else { continue };
            tread.blow = tread.joint;
            // A wheel with no contact this step, lifted clear off its rail, has no frame there either.
            if state.ground.radius <= 0.0 {
                continue;
            }
            tread.borne += (state.load - tread.borne) * (dt / BORNE).min(1.0);
            let speed = velocity.dot(along).abs();
            if speed > SLIDES && turning.abs() * state.ground.radius < HELD * speed {
                let slid = Meters::new(speed * dt);
                let volume = archard(Newtons::new(state.load), slid, WEAR, Pascals::new(HARDNESS));
                tread.grind(low, volume, &state.ground);
            } else if half > 0.0 {
                tread.blow = tread.joint.max(tread.strike(low, turning * dt, speed, tread.borne / half));
            }
        }
    }

    /// Puts a flat `chord` long on a wheel (0 the left, 1 the right) of radius `radius`, its middle at `angle` round the
    /// wheel from its lowest steel in `world` now: a worn wheel as it comes to the track.
    pub fn flatten(&mut self, world: &World, wheel: usize, angle: Radians, (radius, chord): (Meters, Meters)) {
        let Some(pose) = world.pose(self.axle.body) else { return };
        let at = near(self.lowest(pose.rotation, DVec3::Y) + angle.value());
        let least = |a: &&mut Spot, b: &&mut Spot| a.flat.chord.value().total_cmp(&b.flat.chord.value());
        if let Some(spot) = self.treads.get_mut(wheel).and_then(|t| t.spots.iter_mut().min_by(least)) {
            *spot = Spot { at, flat: Flat { radius, chord } };
        }
    }

    /// The longest flat on the left and right wheels' treads, a zero chord where there is none.
    #[must_use]
    pub fn flats(&self) -> [Flat; 2] {
        self.treads.map(|t| {
            t.spots
                .iter()
                .map(|s| s.flat)
                .fold(Flat::default(), |a, b| if b.chord.value() > a.chord.value() { b } else { a })
        })
    }

    /// How fast each wheel struck its rail over the last step, by a flat or in a rail joint, zero in a step with
    /// neither: what the wheel-flat's and the joints' beat is sounded from, and what a rail or a bearing is struck by.
    #[must_use]
    pub fn blows(&self) -> [MetersPerSecond; 2] {
        self.treads.map(|t| MetersPerSecond::new(t.blow))
    }
}
