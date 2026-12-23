//! The statistical tier: its route, a vehicle's compiled description, its driver, its state and the world of them.

mod against;
mod agent;
mod archetype;
mod blows;
mod built;
mod drive;
mod driver;
mod map;
mod near;
mod ring;
mod route;
mod smoke;
mod soft;
mod step;
mod world;

pub use against::{Against, HullDrag};
pub use agent::{Breach, Rubbed, StatAgent, Stranded};
pub use archetype::{Archetype, Limits};
pub use blows::Blows;
pub use built::Built;
pub use drive::{Drive, Screw};
pub use driver::Driver;
pub use map::EngineMap;
pub use near::Drawn;
pub use ring::Ring;
pub(crate) use ring::{count, index};
pub use route::Route;
pub use smoke::{Puff, SmokeMap};
pub use soft::{Gives, Soft, Treads};
pub use world::StatWorld;
