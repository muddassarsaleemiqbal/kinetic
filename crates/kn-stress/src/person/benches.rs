//! The person lab's benches 1–5 and 7–10 (`person.md` §8.2), each a [`Site`] built here so the lab (`--lab person`)
//! and the forge build and step the very same thing. Bench 6 is the monster scenes P1–P5 themselves.

use kn_math::DVec3;
use kn_person::physio::thermal::{Medium, Surroundings};
use kn_physics::{BodyDesc, Material, Pose, Shape};
use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond, Radians};

use super::athletes::Athletes;
use super::cab::Cab;
use super::climber::Climber;
use super::deck::{Deck, Motion, Rider};
use super::doorman::Doorman;
use super::driver::Driver;
use super::lane::{Lane, LaneKind};
use super::live::Live;
use super::pusher::Pusher;
use super::shaft::Shafts;
use super::slopes::Sloper;
use super::tools::Tools;
use super::{Site, SiteError, Walker};

/// A bench of the person lab.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PersonBench {
    /// Bench 1: balance, a push, stairs and soft ground: a worker standing to be pushed, and walkers up 180 mm stairs,
    /// through mud and snow and up a 10° ramp.
    Balance,
    /// Bench 2: moving ground and water: riders on truck beds at ±2 and ±3 m/s², a swaying crane walkway and a
    /// heaving boat deck and a pitching one, a walker wading into a river, one standing in it, a swimmer who leaves a pool
    /// by its bank, and one who hauls themselves out over a wall.
    Platforms,
    /// Bench 3: the cab: a worker sitting down and taking the wheel, a belted operator in a cab stopping hard, and a
    /// worker opening and shutting a cab's door by its handle, or trying it locked.
    Cab,
    /// Bench 4: climbing and carrying: a worker climbing a 4 m ladder (dry, or wet with `wet`), one each carrying a 20, a 5 and a 35 kg
    /// crate, and one climbing out of a 1 m trench.
    Climb,
    /// Bench 5: comfort: a worker in a −10 °C, 10 m/s gale, one in a +20 °C cab's air, one walking up a 10° ramp
    /// (Pandolf and W′), and an operator riding the cab (ISO 2631-1).
    Comfort,
    /// Bench 7: a hand on something live: three workers take hold of machines whose insulation has failed to the
    /// casing, one with its earth wire whole, one with only a residual-current device, one with neither.
    Shock,
    /// Bench 8: tools in the hands: a jack pumped up under a trailer and a nut tightened to its torque.
    Tools,
    /// Bench 9: slopes too steep to walk: a worker sliding down a smooth one of 38° sitting, one scrambling up 18° and over the top, one up 33° of rough rock.
    Slopes,
    /// Bench 10: running, jumping and crouching: one runs laps, one jumps on the spot, one goes under a low beam.
    Athletes,
}

impl PersonBench {
    /// Every bench, in order.
    pub const ALL: [Self; 9] = [
        Self::Balance,
        Self::Platforms,
        Self::Cab,
        Self::Climb,
        Self::Comfort,
        Self::Shock,
        Self::Tools,
        Self::Slopes,
        Self::Athletes,
    ];

    /// Its number in the lab, and its key; 6 is the monster scenes'.
    #[must_use]
    pub const fn number(self) -> u8 {
        match self {
            Self::Balance => 1,
            Self::Platforms => 2,
            Self::Cab => 3,
            Self::Climb => 4,
            Self::Comfort => 5,
            Self::Shock => 7,
            Self::Tools => 8,
            Self::Slopes => 9,
            Self::Athletes => 10,
        }
    }

    /// The bench of that number.
    #[must_use]
    pub fn numbered(n: u8) -> Option<Self> {
        Self::ALL.into_iter().find(|b| b.number() == n)
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Balance => "balance, push, stairs and soft ground",
            Self::Platforms => "moving ground and water",
            Self::Cab => "cab seat, wheel, belt and door",
            Self::Climb => "ladder, carrying and a trench",
            Self::Comfort => "comfort chamber",
            Self::Shock => "live machines",
            Self::Tools => "tools in the hands",
            Self::Slopes => "slopes too steep to walk",
            Self::Athletes => "running, jumping and crouching",
        }
    }

    /// The bench built, its ladder wet when `wet`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn build(self, wet: bool) -> Result<Site, SiteError> {
        let mut site = Site::new();
        let mut g = 1_u32;
        let mut group = || {
            g += 1;
            g
        };
        match self {
            Self::Balance => {
                let lanes = [
                    LaneKind::Level,
                    LaneKind::Stairs,
                    LaneKind::Mud,
                    LaneKind::Snow,
                    LaneKind::Ramp(10.0),
                    LaneKind::Step(0.38),
                    LaneKind::Step(0.48),
                    LaneKind::Icy,
                ];
                for (i, kind) in lanes.into_iter().enumerate() {
                    let lane = Lane { kind, start: 0.0, z: 3.0 * f64::from(u32::try_from(i).unwrap_or(0)), floor: 0.0 };
                    lane.build(site.world_mut()).map_err(|_| SiteError)?;
                    // The first stands to be pushed: it never sets off.
                    let wait = if i == 0 { u32::MAX / 2 } else { 0 };
                    let w = Walker::new(site.world_mut(), lane, group(), wait)?;
                    site.add_walker(w);
                }
            }
            Self::Platforms => {
                for (i, motion) in [Motion::TruckCalm, Motion::Truck, Motion::Sway, Motion::Heave, Motion::Pitch]
                    .into_iter()
                    .enumerate()
                {
                    let centre = DVec3::new(0.0, 0.0, 8.0 * f64::from(u32::try_from(i).unwrap_or(0)));
                    let deck = Deck::new(site.world_mut(), centre, 1.0, motion)?;
                    site.add_deck(deck);
                    let r = Rider::new(site.world_mut(), deck, DVec3::ZERO, DVec3::X, false, group())?;
                    site.add_rider(r);
                }
                for (kind, z, wait) in [
                    (LaneKind::River, -6.0, 0),
                    (LaneKind::Ford, -9.0, u32::MAX / 2),
                    (LaneKind::Pool, -13.0, 0),
                    (LaneKind::WalledPool, -19.0, 0),
                ] {
                    let lane = Lane { kind, start: -6.0, z, floor: 0.0 };
                    lane.build(site.world_mut()).map_err(|_| SiteError)?;
                    let w = Walker::new(site.world_mut(), lane, group(), wait)?;
                    site.add_walker(w);
                }
            }
            Self::Cab => {
                floor(&mut site, DVec3::Z * 14.0, 24.0)?;
                let d = Driver::new(site.world_mut(), DVec3::ZERO, group())?;
                site.add_driver(d);
                let c = Cab::new(site.world_mut(), DVec3::new(0.0, 0.0, 8.0), group())?;
                site.add_cab(c);
                let groups = [group(), group()];
                let d = Doorman::new(site.world_mut(), DVec3::new(0.0, 0.0, -4.0), groups)?;
                site.add_doorman(d);
                // Three on a farm track: a seat bolted down, one on its spring, and one on a spring set for a child's
                // weight.
                for (dial, z) in [(None, 16.0), (Some(80.0), 24.0), (Some(35.0), 32.0)] {
                    let fit = (Motion::Field, true, dial.map(kn_units::Kilograms::new));
                    let c = Cab::driven(site.world_mut(), DVec3::Z * z, group(), fit)?;
                    site.add_cab(c);
                }
            }
            Self::Climb => {
                climbs(&mut site, wet, group)?;
            }
            Self::Comfort => comfort(&mut site, &mut group)?,
            Self::Shock => {
                floor(&mut site, DVec3::ZERO, 10.0)?;
                let live = Live::new(site.world_mut(), DVec3::ZERO, &mut group)?;
                site.add_live(live);
                let shafts = Shafts::new(site.world_mut(), DVec3::X * -4.0, group)?;
                site.add_shafts(shafts);
            }
            Self::Tools => {
                floor(&mut site, DVec3::ZERO, 10.0)?;
                let tools = Tools::new(site.world_mut(), DVec3::ZERO, group)?;
                site.add_tools(tools);
            }
            Self::Slopes => {
                for (i, (steep, far, friction)) in SLOPES.into_iter().enumerate() {
                    let from = DVec3::new(0.0, 0.0, 8.0 * f64::from(u32::try_from(i).unwrap_or(0)));
                    let how = (Radians::from_degrees(steep), Meters::new(far), friction);
                    let sloper = Sloper::new(site.world_mut(), from, how, group())?;
                    site.add_sloper(sloper);
                }
            }
            Self::Athletes => {
                floor(&mut site, DVec3::ZERO, 20.0)?;
                let all = Athletes::new(site.world_mut(), DVec3::ZERO, group)?;
                site.add_athletes(all);
            }
        }
        Ok(site)
    }
}

/// Bench 9's slopes: how steep, °, how long, m level, and their friction: smooth wet clay or steel, dry rock, and rough rock (estimates).
const SLOPES: [(f64, f64, f64); 3] = [(-38.0, 6.5, 0.45), (18.0, 2.0, 0.9), (33.0, 6.0, 1.5)];

/// Workers in a gale at 10 below, in still air, up a ramp, and in a cold autumn wind, dry and in the rain; and one in a
/// cab.
fn comfort(site: &mut Site, group: &mut impl FnMut() -> u32) -> Result<(), SiteError> {
    let gale = Surroundings {
        medium: Medium::Air,
        temperature: Kelvin::from_celsius(-10.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
        radiant: Kelvin::from_celsius(-10.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
        air_speed: MetersPerSecond::new(10.0),
        humidity: 0.7,
    };
    let warm = Surroundings::still_air(Kelvin::STANDARD_AMBIENT);
    let five = Kelvin::from_celsius(5.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    let autumn = Surroundings { temperature: five, radiant: five, humidity: 0.8, ..gale };
    for (i, (kind, around)) in [
        (LaneKind::Level, Some(gale)),
        (LaneKind::Level, Some(warm)),
        (LaneKind::Ramp(10.0), None),
        (LaneKind::Level, Some(autumn)),
        (LaneKind::Level, Some(autumn)),
    ]
    .into_iter()
    .enumerate()
    {
        let lane = Lane { kind, start: 0.0, z: 3.0 * f64::from(u32::try_from(i).unwrap_or(0)), floor: 0.0 };
        lane.build(site.world_mut()).map_err(|_| SiteError)?;
        let wait = if around.is_some() { u32::MAX / 2 } else { 0 };
        let w = Walker::new(site.world_mut(), lane, group(), wait)?;
        site.add_walker(w);
        if let Some(a) = around {
            site.set_climate(i, a);
        }
    }
    // The last of them in the rain, 10 mm an hour of it.
    site.set_rain(4, MetersPerSecond::new(0.01 / 3_600.0));
    let c = Cab::new(site.world_mut(), DVec3::new(0.0, 0.0, 18.0), group())?;
    site.add_cab(c);
    site.freeze_cabs();
    Ok(())
}

/// The ladder, the crates, the trench and the platform trucks.
fn climbs(site: &mut Site, wet: bool, mut group: impl FnMut() -> u32) -> Result<(), SiteError> {
    // Clear of the lanes beside it: two faces on one level flicker.
    floor(site, DVec3::ZERO, 2.9)?;
    let c = Climber::new(site.world_mut(), DVec3::ZERO, wet, group())?;
    site.add_climber(c);
    for (kind, start, z, load) in [
        (LaneKind::Carrying, -2.0, 4.0, 20.0),
        (LaneKind::Carrying, -2.0, 6.0, 5.0),
        (LaneKind::Carrying, -2.0, 8.0, 35.0),
        (LaneKind::Trench, -5.0, -4.2, 0.0),
    ] {
        let lane = Lane { kind, start, z, floor: 0.0 };
        lane.build(site.world_mut()).map_err(|_| SiteError)?;
        let w = Walker::laden(site.world_mut(), lane, (group(), 0), Kilograms::new(load))?;
        site.add_walker(w);
    }
    for (ice, z) in [(false, -7.5), (true, -10.0)] {
        let p = Pusher::new(site.world_mut(), DVec3::new(-2.0, 0.0, z), ice, group())?;
        site.add_pusher(p);
    }
    Ok(())
}

/// A level concrete floor `half` m each way about `at`, its top at `at`'s height.
fn floor(site: &mut Site, at: DVec3, half: f64) -> Result<(), SiteError> {
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let shape = Shape::cuboid(DVec3::new(2.0 * half, 1.0, 2.0 * half));
    site.world_mut()
        .add_body(&BodyDesc::fixed(shape, material, Pose::at(at - DVec3::Y * 0.5)))
        .map_err(|_| SiteError)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::PersonBench;

    /// Five seconds in 10 mm/h at 10 m/s put 2.13 g/s on the last of the comfort bench's workers, a hundred and
    /// fiftieth of what their clothes hold, and none on the one beside them. The one in the ford has their legs soaked
    /// at once.
    #[test]
    fn the_rain_and_the_ford_soak_who_stands_in_them() {
        let wetness = |bench: PersonBench| {
            let mut site = bench.build(false).unwrap();
            for _ in 0..=60 * 5 {
                let _ = site.frame();
            }
            let view = site.people().snapshot(&|_: f64, _: f64| 0.0);
            view.people.iter().map(|p| p.readout.wetness).collect::<Vec<_>>()
        };
        let (comfort, moving) = (wetness(PersonBench::Comfort), wetness(PersonBench::Platforms));
        println!("{comfort:.4?} {moving:.3?}");
        assert!((comfort[4] / (5.0 * 2.13e-3 / 1.565) - 1.0).abs() < 0.1 && comfort[..4].iter().all(|w| *w <= 0.0));
        assert!(moving.iter().any(|w| (0.1..0.5).contains(w)) && moving.iter().any(|w| *w <= 0.0));
    }

    /// Every bench builds and steps.
    #[test]
    fn every_bench_builds_and_steps() {
        for bench in PersonBench::ALL {
            let mut site = bench.build(false).expect("built");
            for _ in 0..5 {
                let _ = site.frame();
            }
            assert!(site.finite(), "{}", bench.name());
        }
    }

    /// Bench 3: the worker sits down and takes the wheel within 4 s, and the wheel turned half a radian, the hands
    /// follow it on the rim.
    #[test]
    fn bench3_takes_the_seat_and_the_wheel() {
        let mut site = PersonBench::Cab.build(false).expect("built");
        for _ in 0..240 {
            let _ = site.frame();
        }
        site.steer(0.5);
        for _ in 0..120 {
            let _ = site.frame();
        }
        let d = site.drivers().next().expect("driver");
        let angle = d.wheel_angle(site.world());
        let pelvis = d.person.pelvis(site.world()).expect("pelvis");
        eprintln!("seated {}, hands {:?}, wheel {angle:.3} rad, pelvis {pelvis:?}", d.seated(), d.hands);
        assert!(d.seated() && d.hands == [true, true] && (angle - 0.5).abs() < 0.05, "{:?} {angle}", d.hands);
        assert!((0.4..0.7).contains(&pelvis.y), "{pelvis:?}");
    }

    /// Bench 4: the worker takes hold of the ladder and climbs, three points or four holding throughout.
    #[test]
    fn bench4_climbs_the_ladder() {
        let mut site = PersonBench::Climb.build(false).expect("built");
        let mut least = 4;
        for k in 0..600 {
            let _ = site.frame();
            if k > 120 {
                least = site.climbers().map(crate::person::Climber::holding).min().unwrap_or(0).min(least);
            }
        }
        let c = site.climbers().next().expect("climber");
        eprintln!("feet on rung {:?}, holding at least {least}", c.rung());
        assert!(c.rung().is_some_and(|r| r >= 4) && least >= 3, "{:?} {least}", c.rung());
    }

    /// Bench 1: a truck's 380 mm step is walked up, and before a block of 480 mm they stop.
    #[test]
    fn bench1_walks_up_what_a_person_can() {
        let mut site = PersonBench::Balance.build(false).expect("built");
        let mut far = [0.0_f64; 2];
        for _ in 0..60 * 26 {
            let _ = site.frame();
            for (f, w) in far.iter_mut().zip(site.walkers().skip(5)) {
                *f = f.max(w.person.pelvis(site.world()).map_or(0.0, |p| p.x));
            }
        }
        let laps: Vec<_> = site.walkers().map(|w| (w.lane.kind, w.laps, w.falls)).collect();
        println!("{far:.2?} {laps:?}");
        assert!(
            matches!(laps.get(5..), Some([(_, 1.., 0), (_, 0, 0), ..])) && far[1] < 1.0 && far[1] > 0.2,
            "{far:?} {laps:?}"
        );
    }

    /// Bench 4: a rung that breaks under the hand leaves the climber hanging by three points or two, and they go on up past the gap.
    #[test]
    fn bench4_goes_on_past_a_broken_rung() {
        let mut site = PersonBench::Climb.build(false).expect("built");
        (0..330).for_each(|_| _ = site.frame());
        let before = site.climbers().next().and_then(crate::person::Climber::rung);
        assert!(site.break_rung());
        let mut least = 4;
        for _ in 0..600 {
            let _ = site.frame();
            least = site.climbers().map(crate::person::Climber::holding).min().unwrap_or(0).min(least);
        }
        let after = site.climbers().next().and_then(crate::person::Climber::rung);
        println!("from {before:?} to {after:?}, holding at least {least}");
        assert!(after.zip(before).is_some_and(|(a, b)| a > b + 3) && least >= 2, "{before:?} {after:?} {least}");
    }

    /// Bench 4: a lap each with 5, 20 and 35 kg in their hands, the heaviest braced and slower.
    #[test]
    fn bench4_carries_its_loads() {
        let mut site = PersonBench::Climb.build(false).expect("built");
        for _ in 0..60 * 22 {
            let _ = site.frame();
        }
        for w in site.walkers().filter(|w| w.lane.kind == super::LaneKind::Carrying) {
            println!("{:.0} kg: {} laps, {} falls", w.load.value(), w.laps, w.falls);
            assert!(w.laps >= 1 && w.falls == 0, "{:.0} kg: {} laps, {} falls", w.load.value(), w.laps, w.falls);
        }
    }
}
