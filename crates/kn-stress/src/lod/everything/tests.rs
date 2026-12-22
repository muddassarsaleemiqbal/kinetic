use super::{Everything, EverythingSize, Scene};
use crate::lod::living::LivingSize;
use crate::lod::monster::{Phase, Plan, Size};
use crate::lod::town::TownSize;
use crate::save::{Whole, go_on};

/// Five streets of forty cars and two hundred beyond, a train of four wagons met from a kilometre beside a street, a grid of
/// 200 buses, and a car each half second that stays two.
const SMALL: EverythingSize = EverythingSize {
    town: LivingSize { streets: 1, each: 40, beyond: 200 },
    train: (1, Size { wagons: 4, rigs: 1, zones: 2 }, Plan { from: 1_000.0, stay: 4.0 }),
    grid: TownSize { stations: 1, feeders: 4 },
    west: -640.0,
    stream: (1, 480),
};

/// The player comes down the road, boards the train and leaves it: it goes to LOD0 and is a coarser tier again behind them,
/// cars of the town come near and go far, the town spends only what the train and the stream leave it, four or five cars of
/// the stream are in the world at a time, and nothing fails.
#[test]
fn everything_goes_on_at_once_under_one_budget() {
    let mut scene = Everything::sized(&SMALL).unwrap();
    let (mut boarded, mut behind) = (false, false);
    let clock = std::time::Instant::now();
    for frame in 0..60 * 60 {
        scene.frame();
        let r = scene.reading();
        if frame % 100 == 0 {
            println!("{frame} {:?} {r:?} {:?}", clock.elapsed(), scene.town().reading().tiers);
        }
        assert!(r.work[0] + r.work[1] + r.work[2] <= r.work[3], "frame {frame}: {r:?}");
        assert!(frame < 600 || (3..=5).contains(&(r.stream.0 - r.stream.1)), "frame {frame}: {r:?}");
        boarded |= matches!(r.train.phase, Phase::Aboard(_)) && r.train.tier == 0;
        behind |= boarded && r.train.phase == Phase::Leaving && r.train.tier == 2;
        if behind {
            break;
        }
    }
    assert!(boarded && behind, "{:?}", scene.reading());
    let faults = Scene::faults(&scene);
    assert!(faults.iter().all(|&(_, n)| n == 0), "{faults:?}");
    let r = scene.town().reading();
    assert!(r.finer.iter().chain(&r.coarser).all(|&n| n > 0), "{r:?}");
}

/// Saved with cars being made and the train's bodies being built, and read back into a scene never stepped, it goes
/// on bit for bit.
#[test]
fn everything_goes_on_bit_for_bit_from_a_save() {
    let build = || Everything::sized(&SMALL).unwrap();
    let r = go_on(build(), build(), 61, 60).unwrap();
    assert_eq!(r.after[0], r.after[1]);
}
