//! Bench 2's aeroplane in cloud (`docs/decisions.md` §1036): its pilot sees nothing outside, and flies by the gyroscope instruments that its engine's vacuum pump blows round (`kn_couple_sensors::spun`).
//!
//! The pump has given out some minutes before, and nobody has noticed: the horizon's wheel runs down, and it leans over by a few degrees a minute. A pilot who looks at nothing else banks the aeroplane to have it show level wings, and so
//! turns. Its axis stays where it is in space, so a quarter round what was a wrong bank is a wrong nose: it shows a climb that is none, and they push the aeroplane down. One who believes the turn needle, whose motor is electric, and the
//! altimeter flies on. (Nor does a sound horizon save who looks at nothing else: a slow turn teaches it that the turn is level, so with the pump sound they look at the heading and the height too.) No line here knows any of that.

use core::f64::consts::PI;

use kn_couple_sensors::spun::{Felt, HeadingGyro, Horizon, TurnNeedle, compass};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, JointMotion, Pose, Settings, World};
use kn_units::{Pascals, Radians, Seconds};

use super::aircraft::Aircraft;
use super::airframe::Parts;
use super::boat::GRAVITY;
use super::pilot::{Pilot, Sight, Sortie};
use super::ridge::Ridge;
use super::seen::Seen;

/// How high it flies, m.
const HIGH: f64 = 1_500.0;
/// The suction its relief valve holds, Pa, and the propeller's speed from which its pump makes it, rad/s.
const SUCTION: (f64, f64) = (16_900.0, 120.0);
/// How long the pump has been dead, s.
const DEAD: u32 = 11 * 60;
/// The sine of the latitude, and the earth's field there, its dip, rad (45° north).
const LATITUDE: f64 = 0.707;
const DIP: f64 = 65.0 * PI / 180.0;
/// North.
const NORTH: DVec3 = DVec3::X;
/// How much of the bank that the turn needle tells a pilot answers at once.
const CALM: f64 = 0.25;
/// How long the case takes to feel a change of its speed, s (its shock mounts).
const MOUNTS: f64 = 0.1;

/// What its pilot flies by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Scan {
    /// The horizon and the heading gyro, their pump sound.
    #[default]
    Sound,
    /// The horizon alone, its pump dead.
    Trusts,
    /// The turn needle, its pump dead.
    Checks,
}

/// What its instruments show, and what it does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Blind {
    /// Time, s.
    pub time: f64,
    /// Its bank and what the horizon shows for it, right wing down, rad.
    pub bank: [f64; 2],
    /// Its nose over the horizon and what the instrument shows for it, rad.
    pub nose: [f64; 2],
    /// Its heading, what the heading gyro shows and what the compass does, rad.
    pub heading: [f64; 3],
    /// The turn needle, 1 at its mark, and the ball, rad.
    pub needle: (f64, f64),
    /// The suction gauge, Pa, and the horizon's wheel's speed, rev/min.
    pub suction: f64,
    /// See `suction`.
    pub wheel: f64,
    /// Its airspeed, m/s, its height, m, and the load on its pilot, g.
    pub speed: f64,
    /// See `speed`.
    pub height: f64,
    /// See `speed`.
    pub load: f64,
    /// How far it has gone round, to the right, rad.
    pub round: f64,
    /// Whether it has flown into the ground.
    pub down: bool,
}

/// The bench.
pub struct BlindFlight {
    /// What its pilot flies by.
    pub scan: Scan,
    world: World,
    craft: Option<Aircraft>,
    sky: Ridge,
    horizon: Horizon,
    gyro: HeadingGyro,
    needle: TurnNeedle,
    /// Its speed at the last step, and what its instruments' mounts pass on of its changes, m/s².
    was: DVec3,
    shoves: DVec3,
    reading: Blind,
}

impl Default for BlindFlight {
    fn default() -> Self {
        Self::new(Scan::Sound)
    }
}

/// Clockwise from north, 0 to a whole turn.
fn heading(nose: DVec3) -> f64 {
    det::atan2(nose.z, nose.x).rem_euclid(2.0 * PI)
}

impl BlindFlight {
    /// It flies north, level, its pilot on `scan`.
    #[must_use]
    pub fn new(scan: Scan) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        // The ridge a hundred kilometres off, and no wind.
        let sky = Ridge { origin: DVec3::X * 1.0e6, wind: DVec3::ZERO };
        let pilot = Pilot::new(Sortie::Blind { height: HIGH });
        let pose = Pose::at(DVec3::Y * HIGH);
        let velocity = NORTH * pilot.speed();
        let craft = Parts::add(&mut world, pose, velocity, 1).map(|parts| Aircraft::new(&world, parts, pilot));
        let (mut horizon, mut gyro) = (Horizon::running(), HeadingGyro::running(NORTH));
        gyro.set(pose.rotation, Radians::ZERO);
        let level = Felt { stands: pose.rotation, turns: DVec3::ZERO, force: DVec3::Y * GRAVITY };
        let mut ago = |seconds: u32, suction: f64| {
            for _ in 0..seconds * 4 {
                horizon.step(&level, Pascals::new(suction), (NORTH, LATITUDE), Seconds::new(0.25));
                gyro.step(&level, Pascals::new(suction), (NORTH, LATITUDE), Seconds::new(0.25));
            }
        };
        ago(600, SUCTION.0);
        if scan != Scan::Sound {
            ago(DEAD, 0.0);
        }
        Self {
            scan,
            world,
            craft,
            sky,
            horizon,
            gyro,
            needle: TurnNeedle::default(),
            was: velocity,
            shoves: DVec3::ZERO,
            reading: Blind { height: HIGH, load: 1.0, ..Blind::default() },
        }
    }

    /// The bench's one act: the next way to fly it.
    pub fn act(&mut self) {
        *self = Self::new(match self.scan {
            Scan::Sound => Scan::Trusts,
            Scan::Trusts => Scan::Checks,
            Scan::Checks => Scan::Sound,
        });
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// One step: the instruments, then the pilot by them, then the aeroplane.
    fn step(&mut self) {
        self.reading.down |= self.reading.height < 2.0;
        if self.reading.down {
            return;
        }
        let dt = self.world.settings().step.value();
        self.instruments(dt);
        let r = self.reading;
        if let Some(craft) = &mut self.craft {
            let speed = r.speed.max(20.0);
            let [_, shown, _] = r.heading;
            let astray = det::atan2(-det::sin(shown), det::cos(shown));
            craft.pilot.sight = Some(match self.scan {
                Scan::Sound => Sight { pitch: r.nose[1], bank: r.bank[1], astray, height: true },
                Scan::Trusts => Sight { pitch: r.nose[1], bank: r.bank[1], astray: 0.0, height: false },
                // A part of the bank that makes such a turn, since the needle follows the bank late, and the nose where the height stays.
                Scan::Checks => Sight {
                    pitch: det::asin((self.was.y / speed).clamp(-1.0, 1.0)),
                    bank: CALM * det::atan(speed * r.needle.0 * PI / 60.0 / GRAVITY),
                    astray: 0.0,
                    height: true,
                },
            });
            craft.fly(&mut self.world, (r.time, &self.sky), &[], false);
        }
        self.world.step();
        self.reading.time += dt;
    }

    fn instruments(&mut self, dt: f64) {
        let Some(body) = self.airframe() else { return };
        let (Some(pose), Some((v, spin))) = (self.world.pose(body), self.world.velocity(body)) else { return };
        self.shoves += ((v - self.was) / dt - self.shoves) * (dt / MOUNTS).min(1.0);
        self.was = v;
        let felt = Felt { stands: pose.rotation, turns: spin, force: DVec3::Y * GRAVITY + self.shoves };
        let propeller = self.craft.as_ref().and_then(|c| match self.world.joint_motion(c.propeller.shaft) {
            Some(JointMotion::Turning { rate, .. }) => Some(rate.value()),
            _ => None,
        });
        let pumps = if self.scan == Scan::Sound { propeller.unwrap_or(0.0) / SUCTION.1 } else { 0.0 };
        let suction = Pascals::new(SUCTION.0 * pumps.clamp(0.0, 1.0));
        let (place, h) = ((NORTH, LATITUDE), Seconds::new(dt));
        self.horizon.step(&felt, suction, place, h);
        self.gyro.step(&felt, suction, place, h);
        self.needle.step(&felt, true, h);
        let field = NORTH * det::cos(DIP) - DVec3::Y * det::sin(DIP);
        let (nose, wing) = (pose.rotation * DVec3::X, pose.rotation * DVec3::Z);
        let [pitch, roll] = self.horizon.shows(pose.rotation).map(Radians::value);
        let r = &mut self.reading;
        let goes = heading(nose);
        let by = goes - r.heading[0];
        r.round += det::atan2(det::sin(by), det::cos(by));
        r.heading = [goes, self.gyro.shows(pose.rotation).value(), compass(&felt, field).value()];
        r.bank = [det::atan2(-wing.y, (pose.rotation * DVec3::Y).y), roll];
        r.nose = [det::asin(nose.y.clamp(-1.0, 1.0)), pitch];
        r.needle = (self.needle.needle(), self.needle.ball().value());
        (r.suction, r.wheel) = (suction.value(), self.horizon.wheel.speed().value() * 30.0 / PI);
        (r.speed, r.height) = (v.length(), pose.position.y);
        r.load = felt.force.dot(pose.rotation * DVec3::Y) / GRAVITY;
    }

    /// What it shows.
    #[must_use]
    pub const fn reading(&self) -> Blind {
        self.reading
    }

    /// Its horizon, to draw.
    #[must_use]
    pub const fn horizon(&self) -> &Horizon {
        &self.horizon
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

    /// A minute of it, read three times.
    fn flies(scan: Scan) -> [Blind; 3] {
        let mut b = BlindFlight::new(scan);
        [(); 3].map(|()| {
            (0..20 * 60).for_each(|_| b.frame());
            println!("{scan:?} {:.2?}", b.reading());
            b.reading()
        })
    }

    fn deg(a: f64) -> f64 {
        a.to_degrees().abs()
    }

    /// With its pump, a minute in cloud, it flies on straight and level.
    #[test]
    fn on_sound_instruments_it_flies_straight() {
        let [.., r] = flies(Scan::Sound);
        assert!(deg(r.bank[0]) < 3.0 && deg(r.round) < 10.0 && (r.height - HIGH).abs() < 30.0);
    }

    /// With the pump eleven minutes dead a pilot on the horizon has turned it well off within 40 s and pushed it down some hundreds of metres, and what they look at shows it straight and level all the while.
    #[test]
    fn a_dead_pump_takes_who_trusts_the_horizon_down() {
        let [_, c, _] = flies(Scan::Trusts);
        assert!(deg(c.round) > 30.0 && HIGH - c.height > 200.0 && c.nose[0] < -0.15);
        assert!(deg(c.bank[1]) < 3.0 && deg(c.nose[1]) < 3.0);
    }

    /// On the turn needle they fly on straight, whatever the horizon shows.
    #[test]
    fn on_the_turn_needle_it_flies_on_with_no_pump() {
        let [.., r] = flies(Scan::Checks);
        assert!(deg(r.bank[0]) < 3.0 && deg(r.round) < 20.0 && deg(r.bank[1]) > 10.0);
    }
}
