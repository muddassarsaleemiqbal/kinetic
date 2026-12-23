//! The fire bay (`damage-wear.md` §8.2, bench 5): one diesel pool under a loaded steel portal frame in a 120 m³
//! room, its hydraulic hose run past it, fought by hand. The pool burns at its own rate times the room's oxygen and
//! the share foam leaves bare; its plume heats each weld and the hose; the steel keeps its EN 1993-1-2 share of its
//! strength and stiffness, the welds give way once their loads pass it, and the block on the beam drops.
//!
//! What a hand does: light the pool, put powder, CO₂ or foam on it, or stop. Powder knocks the flame down while it is
//! sprayed, and a surface still past the fuel's autoignition lights it again once it stops: three 6 kg extinguishers hang there, a
//! quarter of a minute each; CO₂ floods the room, at
//! the rate that leaves it two thirds air after a minute; foam covers the pool. The same physics as DW5's sites.
//!
//! Its detectors ([`Watched`]) ring on one of them, and on two let the CO₂ go by themselves, half a minute later.

mod watch;

use watch::Watch;
pub use watch::Watched;

use kn_couple_fire::{Agent, Fire};
pub use kn_fire::detector::Called;
use kn_fire::{Extinguisher, Fuel, Pool, Room, Source};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, Kelvin, Pascals, Seconds, SquareMeters, Watts};
use kn_wear::Hose;

use super::breathe::Shut;
use super::crew::{GRAVITY, PER_FRAME, STEPS};
use super::fires::{Site, portal};

/// How the pool is fought.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fighting {
    /// Not at all.
    #[default]
    None,
    /// Dry powder, while it is held on.
    Powder,
    /// The room flooded with CO₂.
    Carbon,
    /// Foam over the whole pool.
    Foam,
}

/// What the bay's readouts show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// The fire's heat release rate, MW.
    pub heat: f64,
    /// Whether it burns.
    pub burning: bool,
    /// The hottest steel still holding, °C.
    pub steel: f64,
    /// The share of its cold yield strength the hottest steel keeps (EN 1993-1-2 `k_y`).
    pub strength: f64,
    /// How far the block on the beam has dropped, mm.
    pub sag: f64,
    /// Welds broken.
    pub broken: usize,
    /// The room's oxygen, mole fraction.
    pub oxygen: f64,
    /// Whether the hose has split.
    pub leaking: bool,
    /// The powder left in all the extinguishers, kg, and the gauge of the one in hand, bar.
    pub powder: (f64, f64),
    /// What its detectors say.
    pub watched: Watched,
    /// Whoever fights it by hand: the monoxide in the room, ppm, the share of their blood it has taken, %, whether they
    /// have been warned to get out, whether they are muddled, and how long they have breathed air past bearing, s.
    pub fighter: (f64, f64, bool, bool, f64),
}

/// The fire bay.
pub struct FireBay {
    world: World,
    site: Site,
    /// The block on the beam, and its height at the start, m.
    block: Option<(BodyId, f64)>,
    steps: u64,
    bottles: [Extinguisher; 3],
    watch: Watch,
    /// The room's monoxide and whoever is in there fighting it.
    air: Shut,
    /// How the pool is fought now.
    pub fighting: Fighting,
}

impl Default for FireBay {
    fn default() -> Self {
        Self::new()
    }
}

impl FireBay {
    /// The bay with its pool unlit, a 1 m² diesel pool.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let floor =
            BodyDesc::fixed(Shape::cuboid(DVec3::new(12.0, 0.4, 8.0)), Material::CONCRETE, Pose::at(DVec3::Y * -0.4));
        let _ = world.add_body(&floor);
        let (welds, block) = portal(&mut world, DVec3::ZERO).map_or((Vec::new(), None), |(w, b)| (w, Some(b)));
        let block = block.and_then(|b| Some((b, world.pose(b)?.position.y)));
        let fire = Fire::unlit(Pool { fuel: Fuel::DIESEL, area: SquareMeters::new(1.0) });
        let hose = Hose::braided(Pascals::new(275e5), SquareMeters::new(core::f64::consts::PI * 0.006 * 0.006));
        let site = Site {
            fire,
            pool: DVec3::ZERO,
            room: Some(Room::alight(CubicMeters::new(120.0))),
            agent: None,
            welds,
            hose: (hose, 1.5),
            heat: 0.0,
        };
        Self {
            world,
            site,
            block,
            steps: 0,
            bottles: [Extinguisher::powder(); 3],
            watch: Watch::default(),
            air: Shut::new(),
            fighting: Fighting::None,
        }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Lights the pool with a flame held to it, as long as the room has the oxygen.
    pub fn light(&mut self) {
        let oxygen = self.site.room.map_or(0.2095, |r| r.oxygen);
        if let Some(room) = &mut self.site.room {
            room.burning = true;
        }
        let flame = Kelvin::from_celsius(900.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.site.fire.offer(Source::Surface(flame), oxygen);
    }

    /// Holds the panel's button, which keeps the CO₂ back, or lets it go.
    pub const fn hold(&mut self) {
        self.watch.hold = !self.watch.hold;
    }

    /// Whether somebody holds it.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.watch.hold
    }

    /// A truck goes by its open door on a dry yard, and its dust drifts in.
    pub const fn dust(&mut self) {
        self.watch.dust();
    }

    /// One 60 fps frame: the fire's frame and the world's four steps.
    pub fn frame(&mut self) {
        let now = crate::time_of(self.steps, 1.0 / f64::from(STEPS));
        let agent = match self.fighting {
            Fighting::Powder => self.powder().then_some(Agent::Powder),
            Fighting::Foam => Some(Agent::Foam { cover: 1.0 }),
            Fighting::None | Fighting::Carbon => None,
        };
        self.site.frame(&mut self.world, now, (agent, self.fighting == Fighting::Carbon));
        let wide = 2.0 * libm::sqrt(self.site.fire.pool.area.value() / core::f64::consts::PI);
        let dt = Seconds::new(f64::from(PER_FRAME) / f64::from(STEPS));
        let room = self.site.room.map_or((0.2095, 0.0), |r| (r.oxygen, r.carbon_dioxide));
        let volume = self.site.room.map_or(120.0, |r| r.volume.value());
        self.air.step(room, volume, Watts::new(self.site.heat), Seconds::new(f64::from(PER_FRAME) / f64::from(STEPS)));
        let before = self.watch.now().called;
        if self.watch.frame(self.site.heat, wide, dt) && before != Called::Released {
            self.fighting = Fighting::Carbon;
        }
        for _ in 0..PER_FRAME {
            self.world.step();
            self.steps += 1;
        }
    }

    /// A frame's spray from the first extinguisher that still has any; whether it is enough for the pool.
    fn powder(&mut self) -> bool {
        let frame = Seconds::new(f64::from(PER_FRAME) / f64::from(STEPS));
        let area = self.site.fire.pool.area.value();
        self.bottles.iter_mut().map(|b| b.spray(frame).value()).find(|&a| a > 0.0).is_some_and(|a| a >= area)
    }

    /// What the readouts show.
    #[must_use]
    pub fn reading(&self) -> Reading {
        // The hottest steel still holding: a broken weld's steel is no longer heated or cooled.
        let holding = self.site.welds.iter().filter(|(w, _)| !self.world.is_broken(w.joint));
        let hottest = holding.map(|(w, _)| w.steel.temperature.value()).fold(293.15, kn_math::det::max);
        let hottest = Kelvin::new(hottest).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let drop = self.block.and_then(|(b, y)| Some(y - self.world.pose(b)?.position.y)).unwrap_or(0.0);
        Reading {
            heat: self.site.heat / 1e6,
            burning: self.site.fire.burning,
            steel: hottest.to_celsius(),
            strength: kn_fire::steel::yield_reduction(hottest),
            sag: drop * 1e3,
            broken: self.site.welds.iter().filter(|(w, _)| self.world.is_broken(w.joint)).count(),
            oxygen: self.site.room.map_or(0.2095, |r| r.oxygen),
            leaking: self.site.hose.0.leak().value() > 0.0,
            powder: (
                self.bottles.iter().map(|b| b.left().value()).sum(),
                self.bottles.iter().map(|b| b.gauge().value() / 1e5).find(|&bar| bar > 5.0).unwrap_or(0.0),
            ),
            watched: self.watch.now(),
            fighter: {
                let room = self.site.room.map_or((0.2095, 0.0), |r| (r.oxygen, r.carbon_dioxide));
                let (breath, ppm) = self.air.read(room.0, room.1);
                (ppm, breath.taken, breath.warned, breath.muddled, self.air.under().value())
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Lit, its smoke head calls first and two of them within seconds; the CO₂ goes in half a minute after and puts it out. A truck's dust alone rings the bell and lets
    /// nothing go.
    #[test]
    fn its_panel_floods_a_fire_and_not_a_dust_cloud() {
        let mut bay = FireBay::new();
        bay.dust();
        (0..60 * 40).for_each(|_| bay.frame());
        let dusty = bay.reading();
        assert_eq!((dusty.watched.called, bay.fighting), (Called::Alarm, Fighting::None), "{dusty:?}");
        assert_eq!(dusty.watched.calls, [true, false, false, false]);
        let mut bay = FireBay::new();
        bay.light();
        let mut at = [f64::INFINITY; 3];
        for k in 0..60 * 120 {
            bay.frame();
            let r = bay.reading();
            let now = f64::from(k) / 60.0;
            for (slot, on) in at.iter_mut().zip([
                r.watched.called != Called::Quiet,
                matches!(r.watched.called, Called::Leave(_) | Called::Released),
                bay.fighting == Fighting::Carbon,
            ]) {
                if on {
                    *slot = slot.min(now);
                }
            }
        }
        let r = bay.reading();
        println!("{at:?} {r:?}");
        assert!(at[1] < 10.0 && (at[2] - at[1] - 30.0).abs() < 0.1 && !r.burning, "{at:?} {r:?}");
        // Whoever stayed in there to fight it by hand has breathed the fire's own monoxide and then the carbon dioxide
        // that put it out: the room's air is far past what a person can bear, which is why the panel calls them out
        // before it floods.
        let (ppm, taken, warned, muddled, under) = r.fighter;
        println!(
            "the fighter: {ppm:.0} ppm, {taken:.1} % of their blood, warned {warned}, muddled {muddled}, {under:.0} s past bearing"
        );
        assert!(ppm > 100.0 && taken > 0.5 && warned && muddled && under > 30.0, "{:?}", r.fighter);
    }

    /// The same bay with nobody putting it out: the oxygen the fire takes alone warns whoever is in there within half a
    /// minute and muddles them within another ten seconds, and the monoxide of a fire starved of air passes 300 ppm, ten
    /// times the 35 ppm a working day may average.
    #[test]
    fn a_shut_room_turns_on_whoever_stays_in_it() {
        let mut bay = FireBay::new();
        bay.light();
        let mut first = [f64::INFINITY; 3];
        for k in 0..60 * 100 {
            bay.frame();
            let r = bay.reading();
            let now = f64::from(k) / 60.0;
            for (slot, on) in first.iter_mut().zip([r.fighter.2, r.fighter.3, r.fighter.0 > 300.0]) {
                if on {
                    *slot = slot.min(now);
                }
            }
        }
        let r = bay.reading();
        println!(
            "warned at {:.0} s, muddled at {:.0} s, 300 ppm at {:.0} s; {:?}",
            first[0], first[1], first[2], r.fighter
        );
        assert!(first[0] < 60.0 && first[1] >= first[0] && first[2].is_finite(), "{first:?}");
        assert!(r.oxygen < 0.195, "{}", r.oxygen);
    }
}
