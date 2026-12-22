//! A power harrow's rotors ([`Rotors`]) in a tine's place: what turning them and pulling them through the ground takes. The ground they pass is cut and laid back as a tine's is,
//! over their whole width; the board behind them levels it, so it is ground again as soon as they have gone by, for the roller to press.

use kn_terrain_soil::SoilKind;
use kn_terrain_tool::{Cut, Rotors, Stirred, Tool};
use kn_units::{KilogramsPerCubicMeter, Newtons, Pascals, PascalsPerMeter, Radians, RadiansPerSecond};

/// How long the soil laid behind them lies loose, s: until the levelling board has gone over it, some 0.3 m behind.
pub(super) const LEVELLED: f64 = 0.1;

/// The rotors, how fast they turn, and what the ground takes from them.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Stirs {
    rotors: Rotors,
    pub(super) omega: RadiansPerSecond,
    #[serde(skip)]
    pub(super) took: Stirred,
}

impl Stirs {
    pub(super) fn new(rotors: Rotors) -> Self {
        Self { rotors, omega: RadiansPerSecond::new(0.0), took: Stirred::default() }
    }

    /// Meets `standing` ground of `kind`: loose, it is as heavy as its kind lies when tipped, and has no cohesion left. Its draft is the cut that holds the
    /// machine back; upright tines neither lift nor dig themselves in.
    pub(super) fn meets(&mut self, standing: &Tool, kind: SoilKind) -> Option<Cut> {
        let light = kind.params().loose_density.value();
        let heavy = standing.density.value().max(1.0);
        let loose = Tool {
            density: KilogramsPerCubicMeter::new(light.min(heavy)),
            unit_weight: PascalsPerMeter::new(standing.unit_weight.value() * (light / heavy).min(1.0)),
            cohesion: Pascals::new(0.0),
            adhesion: Pascals::new(0.0),
            ..*standing
        };
        let upright = |soil: Tool| Tool { rake: Radians::new(core::f64::consts::FRAC_PI_2), ..soil };
        self.took = self.rotors.stir(&upright(*standing), &upright(loose), self.omega, standing.speed);
        let draft = self.took.draft;
        let plane = Radians::new(0.0);
        (draft.value() > 0.0).then_some(Cut { plane, force: draft, draft, vertical: Newtons::new(0.0) })
    }
}
