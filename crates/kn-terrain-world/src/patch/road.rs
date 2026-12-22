//! The weather's film on a patch's hard ground (`weather.md` §2, item 2): the road water, the ice over it and the
//! surface's temperature, as `kn-couple-weather` writes them each second from the weather grid. It is the weather's
//! state, not the ground's, so a region's delta leaves it out (the whole world's state keeps it); a patch the weather has not reached reads as dry at 15 °C.

/// The weather's film on a patch's hard ground, in the patch's integer units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct RoadFilm {
    /// The water above the texture's floor, in nanometres.
    pub water_nm: u32,
    /// The ice over it, in nanometres.
    pub ice_nm: u32,
    /// The surface's temperature in hundredths of a kelvin; 0 where the weather has given none.
    pub temperature_ck: u16,
}
