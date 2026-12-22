//! A field as a far vehicle's route feels it: the terrain's own soil laws, at its water and its frost, in one sample a wheel.

use core::ops::Range;

use kn_lod_systems::Soft;
use kn_terrain_soil::{Condition, SoilKind};
use kn_units::Meters;

/// How deep the soil is that a wheel shears.
const SHEARS: Meters = Meters::new(0.1);

/// Ground of `kind` in `condition` from `along.start` to `along.end` metres of a route, by the laws a near wheel sinks and pushes by.
#[must_use]
pub fn soft_ground(kind: SoilKind, condition: &Condition, along: Range<f64>) -> Soft {
    let soil = condition.soil(kind, SHEARS);
    let law = condition.law(kind, condition.hard());
    Soft { along, sinkage: [law.n, law.k_c, law.k_phi], cohesion: soil.cohesion, friction: soil.friction }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_lod_systems::Treads;
    use kn_terrain_soil::{Reload, Rut, compaction_resistance};
    use kn_units::{Pascals, PascalsPerMeter};

    /// A 40 t truck's wheels, 39 kN each on ten: on dry clay it rolls over the field, on soaked it stands deeper than its drive can push it out of, and frozen hard it is a road.
    /// What holds it back is the near wheel's own compaction resistance at that depth.
    #[test]
    fn rain_makes_a_field_a_trap_and_frost_a_road() {
        let truck = Treads { wheels: [10.0, 4.0], size: [0.315, 1.0].map(Meters::new), presses: Pascals::new(850e3) };
        let weight = 40_000.0 * 9.806_65;
        let on = |condition: Condition| {
            let gives = soft_ground(SoilKind::Clay, &condition, 0.0..1.0).under(&truck, weight);
            println!("{condition:?}: {gives:?}");
            let law = condition.law(SoilKind::Clay, condition.hard()).narrow(Meters::new(0.315));
            let near = compaction_resistance(
                &law,
                &Reload { k_0: PascalsPerMeter::new(0.0), a_u: 0.0 },
                &Rut::default(),
                Meters::new(0.315),
                gives.sinks,
            );
            assert!((gives.holds / (2.0 * near.value()) - 1.0).abs() < 1e-9, "{gives:?} against {near:?}");
            gives
        };
        let dry = on(Condition::wet(0.4));
        let wet = on(Condition::wet(1.0));
        assert!(dry.pushes > 1.5 * dry.holds && wet.pushes < wet.holds, "{dry:?} {wet:?}");
        assert!(wet.sinks > dry.sinks * 1.5);
        let iced = on(Condition { frozen: Meters::new(0.3), chill: 8.0, ..Condition::wet(1.0) });
        assert!(iced.sinks.value() < 0.01 && iced.pushes > 5.0 * iced.holds, "{iced:?}");
    }
}
