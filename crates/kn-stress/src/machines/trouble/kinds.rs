//! The troubles.

/// What can be made to go wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trouble {
    /// Nothing.
    None,
    /// The belt that turns the water pump and the fan comes off.
    Belt,
    /// Chaff covers the radiator.
    Chaff,
    /// A hose splits.
    Hose,
    /// One cylinder's injector is dead.
    Injector,
    /// One cylinder's rings are worn out.
    Rings,
    /// The head gasket is blown between one cylinder and the water.
    Gasket,
    /// The oil's line is cut.
    Oil,
    /// The turbocharger's shaft is worn out.
    Turbo,
    /// The fuel filter is clogged.
    FuelFilter,
    /// The machine stands on a slope with its tank low.
    Slope,
    /// The air filter's element is torn, in a dusty field.
    Dust,
    /// The tank is filled to its brim and its cap's valves are blocked.
    Cap,
    /// Water has got into the tank.
    Water,
    /// The soot filter is full, as days of idling leave it.
    SootFilter,
    /// It is twenty below.
    Frost,
}

impl Trouble {
    /// Every trouble, in the bench's order.
    pub const ALL: [Self; 16] = [
        Self::None,
        Self::Belt,
        Self::Chaff,
        Self::Hose,
        Self::Injector,
        Self::Rings,
        Self::Gasket,
        Self::Oil,
        Self::Turbo,
        Self::FuelFilter,
        Self::Slope,
        Self::Dust,
        Self::Cap,
        Self::Water,
        Self::SootFilter,
        Self::Frost,
    ];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::None => "nothing wrong",
            Self::Belt => "the fan belt is off",
            Self::Chaff => "chaff over the radiator",
            Self::Hose => "a hose has split",
            Self::Injector => "a dead injector",
            Self::Rings => "worn rings in one cylinder",
            Self::Gasket => "a blown head gasket",
            Self::Oil => "the oil line is cut",
            Self::Turbo => "the turbocharger's shaft is gone",
            Self::FuelFilter => "a clogged fuel filter",
            Self::Slope => "on a slope with a low tank",
            Self::Dust => "a torn air filter in the dust",
            Self::Cap => "a full tank with a blocked cap",
            Self::Water => "water in the fuel",
            Self::SootFilter => "a full soot filter",
            Self::Frost => "a morning at -20 C",
        }
    }
}
