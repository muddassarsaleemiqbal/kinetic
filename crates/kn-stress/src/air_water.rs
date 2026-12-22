//! The air and water's monster scenes AW1–AW6 (`air-water.md` §5; plan 1.24), each timed against its air-and-water
//! budget (§5.2) and hashed on one thread and ten (§6): AW1, a hundred boats in a storm, AW2, the 100,000-part ship,
//! AW3, fifty helicopters, AW4, a hundred trucks in a crosswind, puddles and a river, AW5, twenty aircraft and their
//! wakes by a ridge, and AW6, all of them at once on a storm coast. Each is crews of craft in one shared world
//! ([`Scene`]).

mod aero;
mod aircraft;
mod airfield;
mod airframe;
mod anchorage;
mod barge;
mod beach;
pub mod bench;
mod boat;
mod budget;
mod coast;
mod convoy;
mod cooling;
mod crew;
mod drive;
mod fleet;
mod ford;
mod heli;
mod helipad;
mod jetboat;
mod keep;
mod light;
mod pilot;
mod ridge;
mod rotorcraft;
mod runabout;
mod scene;
mod screwstand;
mod shell;
mod ship;
mod skiff;
mod steering;
mod tank;
mod truck;
mod tunnel;
mod vessel;
mod wake;
mod weldment;
mod wheel;

pub use aircraft::Aircraft;
pub use airfield::{Airfield, aw5};
pub use anchorage::{Anchorage, Lies};
pub use barge::{Afloat, BARGE, Barge, HURRY, Inclining, Rammed, Twins};
pub use beach::{Beach, Surf};
pub use boat::{Boat, Class};
pub use budget::{AirWaterBudget, AirWaterKind};
pub use coast::{COAST, aw6, offshore};
pub use convoy::{Convoy, aw4, waters};
pub use cooling::Cooling;
pub use crew::{Count, Crew, Scene, Sea, Step};
pub use fleet::{Fleet, aw1, storm};
pub use ford::{FORD, Ford, Wading, riverbed};
pub use heli::{Helicopter, Role};
pub use helipad::{Helipad, Instruments, Lane, Sweep};
pub use jetboat::{JetBoat, Underway};
pub use keep::round_trip;
pub use light::{LightHelicopter, Phase, Reading};
pub use ridge::Ridge;
pub use rotorcraft::{Rotorcraft, aw3};
pub use runabout::{Runabout, Running as Planed};
pub use scene::{AirWaterScene, FleetSplit, Tally};
pub use screwstand::{Dynamometer, Running, ScrewStand};
pub use shell::{compartments, compartments_at, shell, shell_cut};
pub use ship::{Ships, aw2};
pub use skiff::Skiff;
pub use tank::{Resistance, Rocked, Tow, Wakes};
pub(crate) use truck::skin;
pub use truck::{Truck, Underfoot};
pub use tunnel::{Balance, Model, Rigged, Tunnel};
pub use vessel::Ship;
pub use weldment::{Group, Part, Weld, Weldment};
pub use wheel::Wheel;
