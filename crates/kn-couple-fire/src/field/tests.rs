use kn_fire::{Solid, Stuff};
use kn_units::{Kilograms, SquareMeters};

use super::*;
use crate::{Blaze, Burning};

const DT: Seconds = Seconds::new(0.1);

fn meadow(count: [usize; 2], bare: impl Fn(DVec3) -> bool) -> Field {
    Field::new(DVec3::ZERO, Meters::new(1.0), count, |p| Square {
        bed: (!bare(p)).then_some(Bed::TALL_GRASS),
        moisture: 0.08,
        ..Square::default()
    })
}

/// Where fire has been, its span along x and z, m.
fn spans(field: &Field) -> [f64; 2] {
    let been = || field.squares().filter(|(_, s)| s.left < 1.0 || s.fire.is_some()).map(|(p, _)| p);
    [|p: DVec3| p.x, |p: DVec3| p.z]
        .map(|of| been().map(of).fold(f64::MIN, f64::max) - been().map(of).fold(f64::MAX, f64::min))
}

/// Lit at a point in a wind of 5 m/s it grows as Anderson's ellipse: its head goes at Rothermel's pace, and it is as many times longer than
/// wide as he measured. All the heat it gives is what its grass holds.
#[test]
fn a_point_fire_grows_as_an_ellipse() {
    let mut field = meadow([140, 80], |_| false);
    assert!(field.light(DVec3::new(20.5, 0.0, 40.5)) && !field.light(DVec3::new(-3.0, 0.0, 5.0)));
    let wind = DVec3::X * 5.0;
    let front = Front::new(&Bed::TALL_GRASS, 0.08, [5.0 * Bed::TALL_GRASS.feels(), 0.0], [0.0; 2]).unwrap();
    let (mut time, mut gave) = (0.0, 0.0);
    while time < 90.0 / front.speed.value() {
        gave += field.step(wind, DT).value() * DT.value();
        time += DT.value();
    }
    let head = field.squares().filter(|(_, s)| s.left < 1.0).map(|(p, _)| p.x).fold(0.0, f64::max) - 20.5;
    let [long, wide] = spans(&field);
    println!(
        "{:.2} m/s at the flames, {:.2} m/s, head {head} m, {long} by {wide} m, {:.2} against {:.2}",
        5.0 * Bed::TALL_GRASS.feels(),
        front.speed.value(),
        long / wide,
        front.longer
    );
    assert!(
        (head / 90.0 - 1.0).abs() < 0.03 && (long / wide / front.longer - 1.0).abs() < 0.12,
        "{head} {long} {wide}"
    );
    let holds = front.flux.value() * front.stays.value() * field.squares().map(|(_, s)| 1.0 - s.left).sum::<f64>();
    println!("{:.1} GJ, {:.1} MJ a square metre", gave * 1e-9, front.flux.value() * front.stays.value() * 1e-6);
    assert!((gave / holds - 1.0).abs() < 1e-9, "{gave} {holds}");
}

/// Its flames reach over a track 3 m wide and not over a road of 14; and a strip that is wetted stops it as the road does.
#[test]
fn a_road_stops_it_and_a_track_does_not() {
    let wind = DVec3::X * 5.0;
    let over = |bare: [f64; 2], wetted: bool| {
        let strip = move |p: DVec3| (bare[0]..bare[1]).contains(&p.x);
        let mut field = meadow([60, 30], |p| !wetted && strip(p));
        if wetted {
            for z in 0..30 {
                let middle = DVec3::new(0.5 * (bare[0] + bare[1]), 0.0, f64::from(z));
                field.wet(middle, Meters::new(0.5 * (bare[1] - bare[0])), KilogramsPerSquareMeter::new(1.0));
            }
        }
        for z in 0..30 {
            field.light(DVec3::new(0.5, 0.0, f64::from(z) + 0.5));
        }
        for _ in 0..1_500 {
            field.step(wind, DT);
        }
        let beyond = field.squares().filter(|(p, s)| p.x > bare[1] && s.left < 1.0).count();
        println!("{bare:?} {wetted}: {beyond} squares beyond, {:.2} burnt", field.burnt());
        beyond > 0
    };
    assert!(over([30.0, 33.0], false) && !over([30.0, 44.0], false) && !over([30.0, 44.0], true));
}

/// It runs up a hill in still air and hardly down it; rain-wet grass does not burn, and an afternoon's dry air makes it burn again.
#[test]
fn it_climbs_and_it_dries() {
    let mut hill = Field::new(DVec3::ZERO, Meters::new(1.0), [80, 20], |p| Square {
        bed: Some(Bed::TALL_GRASS),
        moisture: 0.3,
        high: 0.5 * p.x,
        ..Square::default()
    });
    let at = DVec3::new(30.5, 15.0, 10.5);
    assert!(!hill.light(at));
    hill.dry(Kelvin::from_celsius(30.0).unwrap(), 0.3, Seconds::new(6.0 * 3_600.0));
    assert!(hill.light(at));
    for _ in 0..1_200 {
        hill.step(DVec3::ZERO, DT);
    }
    let been = || hill.squares().filter(|(_, s)| s.left < 1.0).map(|(p, _)| p.x);
    let (up, down) = (been().fold(0.0, f64::max) - 30.5, 30.5 - been().fold(99.0, f64::min));
    println!("up {up} m, down {down} m in 2 min");
    assert!(up > 3.0 * down && down > 0.0, "{up} {down}");
}

/// A tyre standing in the grass lights as the front passes, one behind a road does not; and a burning tyre lights the grass round it.
#[test]
fn it_lights_what_stands_in_it() {
    let wind = DVec3::X * 5.0;
    let tyre = |x: f64| {
        Burning::new(
            DVec3::new(x, 0.3, 10.5),
            Solid::new(Stuff::RUBBER, Kilograms::new(8.0), SquareMeters::new(1.2), Kelvin::STANDARD_AMBIENT),
        )
    };
    let mut field = meadow([60, 20], |p| p.x > 40.0);
    let mut blaze = Blaze::windy(wind);
    blaze.things = vec![tyre(20.5), tyre(58.5)];
    for z in 0..20 {
        field.light(DVec3::new(0.5, 0.0, f64::from(z) + 0.5));
    }
    let mut most = [0.0_f64; 2];
    for _ in 0..1_200 {
        field.step(wind, DT);
        blaze.round = field.flames(wind).collect();
        blaze.step(&mut [], DT);
        for (most, t) in most.iter_mut().zip(&blaze.things) {
            *most = most.max(t.flux);
        }
    }
    println!("{most:?} W/m2, {:?}", blaze.things.iter().map(|t| t.solid.burns()).collect::<Vec<_>>());
    assert!(blaze.things[0].solid.burns() && !blaze.things[1].solid.burns());
    let mut other = meadow([10, 10], |_| false);
    let mut car = Blaze::windy(wind);
    car.things = vec![Burning { at: DVec3::new(5.5, 0.3, 5.5), ..blaze.things[0] }];
    car.step(&mut [], DT);
    let flames: Vec<Flame> = car.flames().map(|(_, f)| f).collect();
    assert!(!flames.is_empty() && other.lights(&flames) > 0);
}
