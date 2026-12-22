//! Poles against hand figures, and a line that goes down in an ice storm.

use super::*;
use crate::overhead::Conductor;
use crate::testing::sample;
use kn_weather_synoptic::PrecipKind;
use kn_weather_synoptic::Wind;

fn line(count: usize, glaze: f64) -> Vec<Overhead> {
    let span = Overhead::new(Conductor::RABBIT, Meters::new(100.0));
    vec![Overhead { glaze: Meters::new(glaze), ..span }; count]
}

fn blowing(speed: f64) -> Sample {
    let wind = Wind { east: MetersPerSecond::new(0.0), north: MetersPerSecond::new(speed) };
    Sample { wind, ..sample(-1.0, PrecipKind::None, 0.0) }
}

/// A sound pole holds 55.2 MPa × π 0.23³ / 32 = 65.9 kN·m. In 25 m/s, 403 Pa, on three bare 10.05 mm wires of 100 m a pole they
/// bend it by 10.3 kN·m and the wind on itself by 2.7; under 25 mm of ice the wires, 60 mm wide, take it to 64.4.
#[test]
fn a_pole_bends_by_hand_figures() {
    let pole = Pole::eleven_kilovolt(0, false);
    assert!((pole.holds() / 65.9e3 - 1.0).abs() < 0.002, "{}", pole.holds());
    let bends = |glaze: f64| pole.across(100.0 * line(1, glaze)[0].width().value(), MetersPerSecond::new(25.0));
    let (bare, iced) = (bends(0.0), bends(0.025));
    assert!((bare / 13.0e3 - 1.0).abs() < 0.01 && (iced / 64.4e3 - 1.0).abs() < 0.01, "{bare} {iced}");
}

/// A line of 21 spans, stayed at every tenth pole. Bare, a 35 m/s storm blows over its two poles rotted 33 and 40 mm deep and no other, and a span that
/// parts takes no pole with it. Under 20 mm of ice in a breeze all stand till a span parts; then the poles on its two sides are
/// pulled over one after another as far as the stayed ones, and the rest of the line stands.
#[test]
fn an_iced_line_goes_down_as_far_as_its_stays() {
    let down = |row: &Row| (0..22).filter(|&n| row.poles[n].down.is_some()).collect::<Vec<_>>();
    let sound = || {
        let mut row = Row::new(1, 21, 10);
        row.poles.iter_mut().for_each(|p| p.rot = Meters::ZERO);
        row
    };
    let (mut old, mut bare) = (Row::new(1, 21, 10), line(21, 0.0));
    old.stand(&mut bare, &blowing(35.0));
    assert_eq!(down(&old), vec![7, 20]);
    assert!(old.poles.iter().all(|p| p.down != Some(Fall::Along)) && bare.iter().all(|s| !s.down));
    let (mut row, mut bare) = (sound(), line(21, 0.0));
    bare[4].down = true;
    assert_eq!(row.stand(&mut bare, &blowing(5.0)), 0);
    let mut iced = line(21, 0.02);
    assert_eq!(row.stand(&mut iced, &blowing(5.0)), 0);
    iced[4].down = true;
    assert_eq!(row.stand(&mut iced, &blowing(5.0)), 9);
    assert_eq!(down(&row), (1..10).collect::<Vec<_>>());
    assert!(iced[..10].iter().all(|s| s.down) && iced[10..].iter().all(|s| !s.down));
    row.mend();
    assert_eq!(row.fallen(), 0);
}
