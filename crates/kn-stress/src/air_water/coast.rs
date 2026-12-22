//! AW6, the storm coast with everything at once (`air-water.md` §5.1): every scene's crews in one world under AW1's
//! Force 8 storm and its wind, stepped together at 240 Hz. Twenty-five boats ride the sea with the breached 100,000-part
//! ship to their west; ten helicopters fly south of them; twenty-five trucks drive the coast road through its puddles
//! and ford to the north; and five aircraft fly over the ridge beyond. All share the one physics step (so a boat can
//! strike the ship), the sea's one surface each 60 Hz frame and the storm's wind, the gusty ridge flow over it.

use kn_math::DVec3;

use super::airfield::Airfield;
use super::convoy::Convoy;
use super::crew::{Crew, Scene, Sea};
use super::fleet::Fleet;
use super::rotorcraft::Rotorcraft;
use super::ship::Ships;

/// Where each crew is laid out on the coast, m: the boats, the ship, the helicopters, the trucks and the aircraft.
pub const COAST: [DVec3; 5] = [
    DVec3::ZERO,
    DVec3::new(-1_500.0, 0.0, -600.0),
    DVec3::new(0.0, 0.0, -1_200.0),
    DVec3::new(0.0, 0.0, 1_200.0),
    DVec3::new(0.0, 0.0, 2_500.0),
];

/// AW6's boats and helicopters alone at `scale`, 25 and 10 a scale, on `sea`: the storm coast's craft for a weather to
/// blow on (W5).
#[must_use]
pub fn offshore(scale: u32, sea: Sea) -> Scene {
    let n = scale.max(1);
    let wind = sea.wind();
    let mut scene = Scene::new(Some(sea));
    let [boats, _, helicopters, ..] = COAST;
    let world = scene.world_mut();
    let crews: [Box<dyn Crew>; 2] =
        [Box::new(Fleet::launch(world, 25 * n, boats)), Box::new(Rotorcraft::add(world, 10 * n, helicopters, wind))];
    for crew in crews {
        scene.add(crew);
    }
    scene
}

/// AW6 at `scale`: 25 boats, a ship, 10 helicopters, 25 trucks and 5 aircraft a scale.
#[must_use]
pub fn aw6(scale: u32) -> Scene {
    let n = scale.max(1);
    let mut scene = Scene::new(Some(Sea::storm()));
    let wind = scene.sea().map_or(DVec3::ZERO, Sea::wind);
    let [boats, ship, helicopters, trucks, aircraft] = COAST;
    let world = scene.world_mut();
    let crews: [Box<dyn Crew>; 5] = [
        Box::new(Fleet::launch(world, 25 * n, boats)),
        Box::new(Ships::launch(world, n, ship)),
        Box::new(Rotorcraft::add(world, 10 * n, helicopters, wind)),
        Box::new(Convoy::add(world, 25 * n, trucks, wind)),
        Box::new(Airfield::add(world, 5 * n, aircraft, DVec3::new(wind.x, 0.0, wind.z))),
    ];
    for crew in crews {
        scene.add(crew);
    }
    scene
}
