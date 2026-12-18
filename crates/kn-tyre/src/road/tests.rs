//! The road's grip under ice and snow against Svendenius's measured peaks: 0.088 / 1.10 = 0.08 on ice and
//! 0.40 / 1.10 = 0.3636 on packed snow, each within 0.5 %; a bare road keeps the reference road's grip.

use kn_units::Meters;

use super::road_grip;

const TEXTURE: Meters = Meters::new(0.001);

#[test]
fn ice_and_snow_take_the_measured_grip() {
    let bare = road_grip(Meters::new(0.0), Meters::new(0.0), TEXTURE);
    assert!((bare - 1.0).abs() < 1e-12);
    let iced = road_grip(Meters::new(0.0005), Meters::new(0.0), TEXTURE);
    assert!((iced - 0.08).abs() < 0.005 * 0.08, "{iced}");
    assert!(iced * 1.10 <= 0.15, "black ice is under the design's 0.15");
    let snowed = road_grip(Meters::new(0.0), Meters::new(0.02), TEXTURE);
    assert!((snowed - 0.363_636).abs() < 0.005 * 0.3636, "{snowed}");
    let both = road_grip(Meters::new(0.001), Meters::new(0.02), TEXTURE);
    assert!((both - iced).abs() < 1e-12);
    let thin = road_grip(Meters::new(0.000_25), Meters::new(0.0), TEXTURE);
    assert!(thin < 1.0 && thin > iced, "a film thinner than the texture leaves its peaks: {thin}");
}
