//! Bench 2's aeroplane that climbs through cloud with its pitot tube iced over (`docs/decisions.md` §1137): ice shuts the tube's mouth and
//! its drain hole is frozen too, so the line keeps the pressure it had, while the static port's falls as the aeroplane goes up
//! (`kn_couple_air_water::Pitot`). The needle then shows a speed that grows with height. A pilot who climbs by it, as one does, his throttle
//! open and his nose set to hold it, raises the nose to take the speed off, climbs the steeper, sees more speed yet, and stalls (as Northwest
//! Orient 6231 did in 1974, its pitot heaters off). Its heater on, or its pilot on the attitude that has always given that climb, it goes on up.

use kn_atmo::{Air, AtmoQuery, AtmoSample, Cloud, SurfaceWeather, sample_atmo};
use kn_couple_air_water::Pitot;
use kn_math::{DVec3, det};
use kn_physics::{BodyId, Pose, Settings, World};
use kn_units::{DeltaKelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, Seconds, Watts};

use super::aircraft::Aircraft;
use super::airframe::Parts;
use super::boat::GRAVITY;
use super::pilot::{Climbs, Pilot, Sortie};
use super::ridge::Ridge;
use super::seen::Seen;

/// How high it starts, m, and how much colder the day is than the standard one, K: −6 °C up there.
const HIGH: f64 = 900.0;
const COLD: f64 = -15.0;
/// The speed its pilot climbs at, m/s, on the needle.
const NEEDLE: f64 = 38.0;
/// The tube's outer diameter and its mouth's, m, and its heater, W (a light single's).
const TUBE: (f64, f64, f64) = (0.012, 0.005, 100.0);
/// The cloud's liquid water, kg/m³, and its drops, m (FAR 25 appendix C's continuous maximum for them at that cold).
const WATER: (f64, f64) = (5.0e-4, 20.0e-6);
/// How long it has been in the cloud before the bench begins, s, at the climb's speed.
const BEFORE: u32 = 210;
/// The angle its wing is stalled at, rad (its section's, with what its span takes off).
const STALLS: f64 = 0.28;

/// How it is flown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Climber {
    /// By the needle, the tube's heater on.
    #[default]
    Heated,
    /// By the needle, the heater forgotten.
    Trusts,
    /// By the nose's attitude, the heater forgotten.
    Attitude,
}

/// What it shows and does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Climbing {
    /// Time, s.
    pub time: f64,
    /// Its true airspeed, what a sound needle would show for it and what this one does, m/s.
    pub speed: [f64; 3],
    /// Its height and how fast it climbs, m and m/s.
    pub height: [f64; 2],
    /// Its nose over the horizon and its wing's angle to the air, rad.
    pub nose: [f64; 2],
    /// The ice on the tube's lip, m, and whether it has shut the mouth.
    pub ice: (f64, bool),
    /// Whether it has stalled, and the height it did at, m.
    pub stalled: Option<f64>,
}

/// The bench.
pub struct Climb {
    /// How it is flown.
    pub way: Climber,
    world: World,
    craft: Option<Aircraft>,
    sky: Ridge,
    tube: Pitot,
    /// The same tube, never iced: what a sound needle shows.
    sound: Pitot,
    reading: Climbing,
}

impl Default for Climb {
    fn default() -> Self {
        Self::new(Climber::Heated)
    }
}

/// The cloud's air at `height`.
fn cloud(height: f64) -> AtmoSample {
    let (water, drops) = WATER;
    let air = Air {
        weather: SurfaceWeather { temperature_offset: DeltaKelvin::new(COLD), ..SurfaceWeather::STANDARD },
        humidity: 1.0,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::ZERO,
        decks: Default::default(),
        cloud: Cloud { water: KilogramsPerCubicMeter::new(water), droplet: Meters::new(drops) },
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    };
    let query = AtmoQuery {
        pos: DVec3::Y * height,
        terrain_y: Meters::ZERO,
        orography: kn_atmo::wind::Orography::FLAT,
        char_span: Meters::ZERO,
        exclude_emitter: None,
    };
    sample_atmo(&air, &query, Seconds::ZERO)
}

impl Climb {
    /// It climbs north, flown so.
    #[must_use]
    pub fn new(way: Climber) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let sky = Ridge { origin: DVec3::X * 1.0e6, wind: DVec3::ZERO };
        let pilot = Pilot::new(Sortie::Climb { by: Climbs::Nose });
        let pose = Pose::at(DVec3::Y * HIGH);
        let velocity = DVec3::X * pilot.speed();
        let craft = Parts::add(&mut world, pose, velocity, 1).map(|parts| Aircraft::new(&world, parts, pilot));
        let (outer, mouth, heater) = TUBE;
        let around = cloud(HIGH);
        let mut tube = Pitot::new((Meters::new(outer), Meters::new(mouth)), Watts::new(heater), around.pressure);
        let sound = tube;
        tube.blocked.0 = way != Climber::Heated;
        for _ in 0..BEFORE {
            tube.step(&around, MetersPerSecond::new(pilot.speed()), way == Climber::Heated, Seconds::new(1.0));
        }
        let reading = Climbing { height: [HIGH, 0.0], speed: [pilot.speed(); 3], ..Climbing::default() };
        Self { way, world, craft, sky, tube, sound, reading }
    }

    /// The bench's one act: the next way to fly it.
    pub fn act(&mut self) {
        *self = Self::new(match self.way {
            Climber::Heated => Climber::Trusts,
            Climber::Trusts => Climber::Attitude,
            Climber::Attitude => Climber::Heated,
        });
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// One step: the tube, then the pilot by its needle, then the aeroplane.
    fn step(&mut self) {
        let dt = self.world.settings().step;
        self.needle(Seconds::new(dt.value()));
        let told = self.reading.speed[2];
        if let Some(craft) = &mut self.craft {
            let by = if self.way == Climber::Attitude { Climbs::Nose } else { Climbs::Speed([told, NEEDLE]) };
            craft.pilot.sortie = Sortie::Climb { by };
            craft.fly(&mut self.world, (self.reading.time, &self.sky), &[], false);
        }
        self.world.step();
        self.reading.time += dt.value();
    }

    fn needle(&mut self, dt: Seconds) {
        let Some(body) = self.airframe() else { return };
        let (Some(pose), Some((v, _))) = (self.world.pose(body), self.world.velocity(body)) else { return };
        let past = pose.rotation.inverse() * v;
        let ahead = MetersPerSecond::new(past.x);
        let around = cloud(pose.position.y);
        self.tube.step(&around, ahead, self.way == Climber::Heated, dt);
        self.sound.ice = kn_aero_surface::Ice::default();
        self.sound.step(&around, ahead, true, dt);
        let r = &mut self.reading;
        r.speed = [v.length(), self.sound.airspeed().value(), self.tube.airspeed().value()];
        r.height = [pose.position.y, v.y];
        r.nose = [det::asin((pose.rotation * DVec3::X).y.clamp(-1.0, 1.0)), det::atan2(-past.y, past.x)];
        r.ice = (self.tube.ice.thickness.value(), self.tube.is_iced());
        if r.nose[1] > STALLS && r.stalled.is_none() {
            r.stalled = Some(pose.position.y);
        }
    }

    /// What it shows.
    #[must_use]
    pub const fn reading(&self) -> Climbing {
        self.reading
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its airframe.
    #[must_use]
    pub fn airframe(&self) -> Option<BodyId> {
        self.craft.as_ref().map(Aircraft::body)
    }

    /// How it stands.
    #[must_use]
    pub fn pose(&self) -> Option<Pose> {
        self.world.pose(self.airframe()?)
    }

    /// Its propeller and its wheels, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        if let Some(craft) = &self.craft {
            craft.show(&self.world, &mut out);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Eighty seconds of it, read every ten.
    fn flies(way: Climber) -> Vec<Climbing> {
        let mut c = Climb::new(way);
        (0..8)
            .map(|_| {
                (0..10 * 60).for_each(|_| c.frame());
                println!("{way:?} {:.2?}", c.reading());
                c.reading()
            })
            .collect()
    }

    /// Its heater on, or its pilot on the attitude, it goes on up; by an iced needle it stalls, the needle showing plenty of speed as it does.
    #[test]
    fn the_needle_iced_over_climbs_it_into_a_stall() {
        let [sound, trusts, nose] =
            [Climber::Heated, Climber::Trusts, Climber::Attitude].map(|way| std::thread::spawn(move || flies(way)));
        let (sound, trusts, nose) = (sound.join().unwrap(), trusts.join().unwrap(), nose.join().unwrap());
        let r = sound.last().unwrap();
        assert!(r.stalled.is_none() && r.height[0] > HIGH + 150.0 && (r.speed[2] - r.speed[1]).abs() < 0.5, "{r:?}");
        let r = nose.last().unwrap();
        assert!(r.stalled.is_none() && r.ice.1 && r.height[0] > HIGH + 60.0, "{r:?}");
        assert!(trusts.last().unwrap().stalled.is_some());
    }
}
