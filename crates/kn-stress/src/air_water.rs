//! The air and water's monster scenes AW1–AW6 (`air-water.md` §5; plan 1.24), each timed against its air-and-water
//! budget (§5.2) and hashed on one thread and ten (§6): AW1, a hundred boats in a storm, AW2, the 100,000-part ship,
//! AW3, fifty helicopters, AW4, a hundred trucks in a crosswind, puddles and a river, AW5, twenty aircraft and their
//! wakes by a ridge, and AW6, all of them at once on a storm coast. Each is crews of craft in one shared world
//! ([`Scene`]).

mod aero;
mod aircraft;
mod airfield;
mod airframe;
mod autorotation;
pub mod bench;
mod boat;
mod budget;
mod coast;
mod convoy;
mod cooling;
mod crew;
mod fleet;
mod heli;
mod keep;
mod pilot;
mod ridge;
mod rotorcraft;
mod scene;
mod shell;
mod ship;
mod truck;
mod vessel;
mod wake;
mod weldment;
mod wheel;

pub use aircraft::Aircraft;
pub use airfield::{Airfield, aw5};
pub use autorotation::Autorotation;
pub use boat::{Boat, Class};
pub use budget::{AirWaterBudget, AirWaterKind};
pub use coast::{COAST, aw6};
pub use convoy::{Convoy, aw4, waters};
pub use cooling::Cooling;
pub use crew::{Count, Crew, Scene, Sea, Step};
pub use fleet::{Fleet, aw1, storm};
pub use heli::{Helicopter, Role};
pub use keep::round_trip;
pub use ridge::Ridge;
pub use rotorcraft::{Rotorcraft, aw3};
pub use scene::{AirWaterScene, FleetSplit, Tally};
pub use shell::{compartments, compartments_at, shell, shell_cut};
pub use ship::{Ships, aw2};
pub use truck::Truck;
pub use vessel::Ship;
pub use weldment::{Group, Part, Weld, Weldment};
pub use wheel::Wheel;
