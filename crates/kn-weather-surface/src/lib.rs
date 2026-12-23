//! Weather on the ground (`docs/design/weather-precip.md` §1, §2 and §4; plan 1.31).
//!
//! - [`film`]: the water film on a road, Gallaway's depth and its drainage.
//! - [`evaporation`]: Penman's drying of a wet surface.
//! - [`ice`]: black ice under road salt, freezing rain, and Jones's glaze on a wire.
//! - [`snow`]: fresh snow's density, the pack settling, and melt by its energy balance.
//! - [`runoff`]: a catchment's quick and slow flow to its river, and rut healing.
//! - [`drift`]: the snow a wind carries along the ground.
//! - [`lake`]: ice on a lake, as it comes, grows under its snow and thaws.
//! - [`bearing`]: what a sheet of ice on water bears.
//! - [`lying`]: snow on a roof or a bonnet, and when it slides off.
//! - [`comfort`]: the wind chill, and how soon it freezes bare skin.
//! - [`creep`]: what a load left standing on ice does to it over hours.

pub mod bearing;
pub mod comfort;
pub mod creep;
pub mod drift;
pub mod evaporation;
pub mod film;
pub mod ice;
pub mod lake;
pub mod lying;
pub mod runoff;
pub mod slab;
pub mod snow;

pub use bearing::{Load, Sheet};
pub use creep::Standing;
pub use evaporation::{Drying, penman};
pub use film::{Film, Road};
pub use lake::LakeIce;
pub use lying::Blanket;
pub use runoff::{Basin, Reservoir};
pub use slab::{Grains, Slab};
pub use snow::Snowpack;
