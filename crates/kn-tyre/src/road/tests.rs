//! The road's grip under ice and snow against Svendenius's measured peaks: 0.088 / 1.10 = 0.08 on ice and
//! 0.40 / 1.10 = 0.3636 on packed snow, each within 0.5 %; a bare road keeps the reference road's grip.

use kn_units::Meters;

use super::{mud_grip, road_grip};
use crate::season::{Season, Shod};
use crate::thermal::Tread;

const DRY: Meters = Meters::new(0.0);
const TEXTURE: Meters = Meters::new(0.001);
const WINTER: Shod = Shod::common(Season::Winter);

#[test]
fn ice_and_snow_take_the_measured_grip() {
    let bare = road_grip(DRY, Meters::new(0.0), (Meters::new(0.0), 0.0), TEXTURE, WINTER);
    assert!((bare - 1.0).abs() < 1e-12);
    let iced = road_grip(DRY, Meters::new(0.0005), (Meters::new(0.0), 0.0), TEXTURE, WINTER);
    assert!((iced - 0.08).abs() < 0.005 * 0.08, "{iced}");
    assert!(iced * 1.10 <= 0.15, "black ice is under the design's 0.15");
    let snowed = road_grip(DRY, Meters::new(0.0), (Meters::new(0.02), 0.0), TEXTURE, WINTER);
    assert!((snowed - 0.363_636).abs() < 0.005 * 0.3636, "{snowed}");
    let both = road_grip(DRY, Meters::new(0.001), (Meters::new(0.02), 0.0), TEXTURE, WINTER);
    assert!((both - iced).abs() < 1e-12);
    let thin = road_grip(DRY, Meters::new(0.000_25), (Meters::new(0.0), 0.0), TEXTURE, WINTER);
    assert!(thin < 1.0 && thin > iced, "a film thinner than the texture leaves its peaks: {thin}");
}

/// Water on ice: 0.054 / 1.10 = 0.0491, 0.054 / 0.088 = 0.614 of dry ice's; water on a road without ice changes nothing here.
#[test]
fn wet_ice_is_worse_than_ice() {
    let (ice, none) = (Meters::new(0.001), Meters::new(0.0));
    let wet = road_grip(Meters::new(0.0002), ice, (none, 0.0), TEXTURE, WINTER);
    assert!((wet - 0.049_09).abs() < 0.005 * 0.0491, "{wet}");
    let half = road_grip(Meters::new(0.000_025), ice, (none, 0.0), TEXTURE, WINTER);
    assert!(wet < half && half < road_grip(DRY, ice, (none, 0.0), TEXTURE, WINTER), "{half}");
    assert!((road_grip(Meters::new(0.0002), none, (none, 0.0), TEXTURE, WINTER) - 1.0).abs() < 1e-12);
}

/// TRL's cars held 0.48 on wet clay for 0.78 on the dry asphalt under it, and its bald tyre 0.28; a trace of mud leaves the texture bare, and dry mud takes a tenth.
#[test]
fn mud_takes_over_a_third_of_a_new_tyres_grip_and_most_of_a_bald_ones() {
    let new = Tread::new(Meters::new(0.008), 1.0);
    let bald = new.worn(Meters::new(0.006_4));
    let on = |tread: &Tread, mud: f64, wet: f64| mud_grip(tread, Meters::new(mud), wet, TEXTURE);
    assert!((on(&new, 0.002, 1.0) * 0.78 - 0.48).abs() < 0.005);
    assert!((on(&bald, 0.002, 1.0) * 0.78 - 0.28).abs() < 0.005);
    assert!((on(&new, 0.002, 0.0) - 0.9).abs() < 1e-12 && on(&new, 0.000_02, 1.0) > 0.99);
    assert!((on(&new, 0.0, 1.0) - 1.0).abs() < 1e-12);
}
