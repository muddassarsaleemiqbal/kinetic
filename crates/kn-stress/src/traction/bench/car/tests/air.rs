//! A truck whose drive axle rides on air.

use super::*;

/// Its valves hold it at its height loaded and empty, where its leaves in front let it stand higher empty, and its springs' air tells
/// what its axle carries, as the gauge in a cab does: within 1 % of what its tyres stand on the road with.
#[test]
fn air_keeps_a_truck_level_and_weighs_its_axle() {
    for (kind, bars) in [(Kind::Air, 3.5..4.5), (Kind::Empty, 0.8..1.4)] {
        let mut c = Cars::new(kind, Test::Free).unwrap();
        for _ in 0..30 * RATE {
            c.step();
        }
        let r = c.reading();
        let (springs, main) = r.air.unwrap();
        let area = crate::traction::air::Kit::LORRY.spring.area.value();
        let [_, _, left, right] = r.loads;
        // Beside its springs, its dampers' gas and what is under them.
        let [_, shock] = c.car.design.dampers;
        let under =
            2.0 * (9.806_65 * c.car.design.corner.iter().sum::<f64>() - super::super::corner::aired(shock, 0.0));
        let gauge = springs.iter().map(|[bar, _]| bar * area).sum::<f64>() + under;
        println!("{kind:?}: {springs:?}, main {main:.0}: {gauge:.0} N by its air, {:.0} on the road", left + right);
        for [bar, height] in springs {
            assert!((height - 0.3).abs() < 0.006 && bars.contains(&(bar / 1e5)), "{kind:?}: {springs:?}");
        }
        assert!(
            (gauge / (left + right) - 1.0).abs() < 0.01,
            "{kind:?}: {gauge} N by its air, {} on the road",
            left + right
        );
    }
}

/// Empty, braked at a third of its pedal, its load-sensing valves let its rear brakes have what its springs carry: its drive wheels,
/// which the same pedal would lock at once with a loaded truck's brakes, go on rolling, and it stops straight.
#[test]
fn an_empty_trucks_rear_brakes_are_eased() {
    let mut c = Cars::new(Kind::Empty, Test::Free).unwrap();
    c.hands.throttle = 0.5;
    while c.reading().speed < 15.0 {
        c.step();
    }
    (c.hands.throttle, c.hands.brake) = (0.0, 0.33);
    let (mut most, mut eased) = (0.0_f64, 0.0_f64);
    while c.reading().speed > 3.0 {
        c.step();
        let r = c.reading();
        most = most.max(r.slips[2].max(r.slips[3]));
        eased = eased.max(c.car.eased(2));
    }
    let r = c.reading();
    println!("rear slip {most:.3} at most, eased to {eased:.2}: {r:?}");
    assert!(most < 0.1 && eased < 0.4 && r.off.abs() < 0.3 && r.yaw.abs() < 0.02, "{most} {eased} {r:?}");
}
