//! The troubles.

use kn_couple_machines::EngineRoom;
use kn_engine::engine::Engine;
use kn_units::{CubicMeters, KilogramsPerCubicMeter, SquareMeters};

/// What water gets into the tank, m³, and the soot a full filter holds, g/L.
const WATER: f64 = 5.5e-3;
const FULL: f64 = 16.0;
/// What a blown manifold gasket opens, m², and how long it has run without DEF, h.
const BLOWN: f64 = 1.0e-4;
const DRY: f64 = 40.0;
/// The share of its tension a slack belt has left.
const SLACK: f64 = 0.12;

/// What can be made to go wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trouble {
    /// Nothing.
    None,
    /// The belt that turns the water pump and the fan comes off.
    Belt,
    /// That belt has gone slack.
    Slack,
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
    /// It idles facing a ground blizzard, which packs its grille.
    Snow,
    /// The gasket of its exhaust manifold is blown.
    Manifold,
    /// The valve that lets exhaust back into its intake is stuck open.
    Recirculation,
    /// It has run forty hours without DEF.
    Def,
}

impl Trouble {
    /// Every trouble, in the bench's order.
    pub const ALL: [Self; 21] = [
        Self::None,
        Self::Belt,
        Self::Slack,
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
        Self::Snow,
        Self::Manifold,
        Self::Recirculation,
        Self::Def,
    ];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::None => "nothing wrong",
            Self::Belt => "the fan belt is off",
            Self::Slack => "a slack fan belt",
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
            Self::Snow => "a ground blizzard in its grille",
            Self::Manifold => "a blown exhaust manifold gasket",
            Self::Recirculation => "its EGR valve stuck open",
            Self::Def => "forty hours without DEF",
        }
    }

    /// Makes it go wrong with an engine and its circuits; a slope, a dusty field, a cold morning and a blizzard are the place's to make.
    pub fn strike(self, engine: &mut Engine, room: &mut EngineRoom) {
        match self {
            Self::None | Self::Slope | Self::Frost | Self::Snow => {}
            Self::Belt => room.cooling.faults.belt = false,
            Self::Slack => room.belt.tightened = SLACK,
            Self::Chaff => room.cooling.faults.covered = 0.9,
            Self::Hose => room.cooling.faults.hole = SquareMeters::new(2e-5),
            Self::Injector => _ = engine.condition_mut(1).map(|c| c.injector = 0.0),
            Self::Rings => _ = engine.condition_mut(1).map(|c| c.rings = 15.0),
            Self::Gasket => _ = engine.condition_mut(1).map(|c| c.gasket = 2e-6),
            Self::Oil => room.lube.cut(&mut room.net, SquareMeters::new(5e-5)),
            Self::Turbo => engine.shaft.worn = 1.0,
            Self::FuelFilter => room.fuel.faults.clogged = 0.97,
            Self::Dust => room.service.sound = false,
            Self::Cap => room.block_cap(),
            Self::Water => room.tank_air.wet(CubicMeters::new(WATER)),
            Self::SootFilter => room.exhaust.fill(KilogramsPerCubicMeter::new(FULL)),
            Self::Manifold => room.exhaust.gap = SquareMeters::new(BLOWN),
            Self::Recirculation => {
                if let Some(r) = &mut engine.recirculator {
                    r.open = 1.0;
                    r.stick();
                }
            }
            Self::Def => room.exhaust.def.go_without(DRY),
        }
    }
}
