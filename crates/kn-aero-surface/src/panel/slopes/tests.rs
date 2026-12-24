//! The slopes by hand against the whole model's central differences.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds};

use crate::panel::{Cylinder, box_panels};
use crate::{Floor, Flow, Occlusion, Over, Shape, Wrench};

/// A lorry's body and cab with a mast, some of it in the lee of the rest, and a vent in its cab.
fn lorry() -> Shape {
    let mut panels = box_panels(DVec3::new(-1.0, 0.4, 0.0), DVec3::new(3.0, 1.2, 1.2), Meters::new(0.05));
    panels.extend(box_panels(DVec3::new(3.0, 0.0, 0.1), DVec3::new(0.9, 0.8, 1.1), Meters::new(0.2)));
    if let Some(vent) = panels.get_mut(6) {
        vent.porosity = 0.3;
    }
    let mast = Cylinder {
        centre: DVec3::new(2.0, 2.5, 0.3),
        axis: DVec3::Y,
        length: Meters::new(2.0),
        diameter: Meters::new(0.1),
    };
    Shape { panels, cylinders: vec![mast], rough: Meters::new(1e-4), ..Shape::default() }
}

/// From ahead, abeam, behind and below, turning or not, over a road or not, each entry is the central differences' of
/// [`Shape::loads_in`] to a part in 2,000 of the largest in its row, and the loads themselves are its own.
#[test]
fn by_hand_they_are_the_differences_of_the_whole_model() {
    let shape = lorry();
    let occlusion = Occlusion::build(&shape);
    let floor = Floor::of(&shape, DVec3::X, DVec3::Y).unwrap();
    let gaps = vec![0.3; floor.points().len()];
    let field = |at: DVec3| DVec3::new(0.3 * at.y, 0.1, -0.2 * at.x);
    let length = 8.0;
    let cases = [
        (DVec3::new(-22.0, 1.0, 3.0), DVec3::new(0.0, 0.2, 0.0), true),
        (DVec3::new(-9.0, -0.7, 11.0), DVec3::new(0.1, -0.3, 0.2), false),
        (DVec3::new(15.0, 2.5, -4.0), DVec3::ZERO, true),
        (DVec3::new(3.0, 12.0, 2.0), DVec3::new(0.4, 0.0, 0.1), false),
    ];
    for (air, spin, roads) in cases {
        let flow =
            Flow { air, spin, density: KilogramsPerCubicMeter::new(1.2), viscosity: PascalSeconds::new(1.789e-5) };
        let over = roads.then_some(Over { floor: &floor, gaps: &gaps });
        let loads = |flow: Flow| shape.loads_in(&flow, Some(&occlusion), &field, over.as_ref());
        let (total, slopes) = shape.slopes_in(&flow, Some(&occlusion), &field, over.as_ref(), length).unwrap();
        let whole = loads(flow);
        let off = (total.force - whole.force).length() + (total.moment - whole.moment).length();
        assert!(off < 1e-9 * (whole.force.length() + whole.moment.length()), "{air}: {total:?} for {whole:?}");
        let h = 1e-4 * air.length();
        let between = |a: Flow, b: Flow| {
            let (a, b) = (loads(a), loads(b));
            Wrench { force: (a.force - b.force) / (2.0 * h), moment: (a.moment - b.moment) / (2.0 * h) }
        };
        for ((by_air, by_spin), e) in slopes.air.iter().zip(&slopes.spin).zip(DVec3::AXES) {
            let differences = [
                between(Flow { air: air + e * h, ..flow }, Flow { air: air - e * h, ..flow }),
                between(Flow { spin: spin + e * h, ..flow }, Flow { spin: spin - e * h, ..flow }),
            ];
            for (own, by) in [by_air, by_spin].into_iter().zip(differences) {
                for (own, by) in [(own.force, by.force), (own.moment, by.moment)] {
                    assert!((own - by).length() < 5e-4 * by.length().max(1.0), "{air} {spin} by {e}: {own} for {by}");
                }
            }
        }
    }
}
