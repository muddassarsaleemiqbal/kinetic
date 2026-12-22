use super::*;

const POND: Spot = Spot { ground: -1.0, deep: 0.3, soil: 0.0 };

/// The hiding part of a point's colour.
fn hides(p: Point) -> f32 {
    p.colour[3]
}

#[test]
fn a_pond_stands_level_against_its_wall_and_goes_under_it() {
    let bank = Spot { ground: 0.0, deep: 0.0, soil: 0.0 };
    let (pond, wall) = (point(POND, None), point(bank, Some(POND)));
    assert!((pond.high + 0.7).abs() < 1e-9 && pond.high.to_bits() == wall.high.to_bits());
    assert_eq!(pond.colour, wall.colour);
    assert!(hides(pond) > 0.7);
}

#[test]
fn a_stream_thins_out_to_an_edge_under_the_ground_beside_it() {
    let stream = Spot { ground: 0.0, deep: 0.01, soil: 0.0 };
    let edge = point(Spot::default(), Some(stream));
    assert!((edge.high + UNDER).abs() < 1e-9 && hides(edge) <= 0.0);
    let dry = point(Spot::default(), None);
    assert!((dry.high + UNDER).abs() < 1e-9 && hides(dry) <= 0.0);
}

#[test]
fn a_film_comes_up_from_clear_and_soil_makes_it_brown() {
    let film = |deep, soil| point(Spot { ground: 0.0, deep, soil }, None);
    assert!(hides(film(FILM * 1.01, 0.0)) < 0.01 && hides(film(SEEN, 0.0)) > 0.5);
    let (clear, muddy) = (film(0.02, 0.0).colour, film(0.02, MUDDY).colour);
    assert!(clear[2] > clear[0] && muddy[0] > muddy[2]);
}
