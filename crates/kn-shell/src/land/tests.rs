//! Ground that is worked is drawn as it is in that very beat, without a gap, and what is not worked is left alone.

use bevy::mesh::VertexAttributeValues;
use bevy::prelude::*;
use kn_math::DVec3;

use super::{Land, Lands, Look, Point, Skin, TURN, Window};
use crate::Placed;

const WINDOW: Window = Window { middle: [0.0, 0.0], side: 40.0, quad: 0.25 };

/// The ground: flat but for a pit a metre across at `pit`, and what works it.
#[derive(Resource)]
struct Ground {
    pit: Option<[f64; 2]>,
    near: Vec<([f64; 2], f64)>,
    window: Window,
    look: Look,
}

fn draw(ground: Res<Ground>, mut land: Land) {
    land.show(0, (ground.window, DVec3::ZERO), &ground.near, ground.look, |x, z| {
        let deep = ground.pit.is_some_and(|[a, b]| (x - a).abs() < 0.5 && (z - b).abs() < 0.5);
        Point { high: if deep { -0.3 } else { 0.0 }, colour: [1.0; 4] }
    });
}

fn app() -> App {
    let mut app = App::new();
    app.init_resource::<Assets<Mesh>>().init_resource::<Assets<StandardMaterial>>().init_resource::<Lands>();
    app.insert_resource(Ground { pit: None, near: vec![], window: WINDOW, look: Look::Missing });
    app.add_systems(Update, draw);
    app.update();
    app
}

/// Every drawn corner: where it is, in units of a quad, and how high.
fn corners(app: &mut App) -> Vec<([i64; 2], f32)> {
    let drawn: Vec<(Placed, Handle<Mesh>)> =
        app.world_mut().query::<(&Placed, &Mesh3d)>().iter(app.world()).map(|(p, m)| (*p, m.0.clone())).collect();
    let meshes = app.world().resource::<Assets<Mesh>>();
    let mut out = Vec::new();
    for (place, mesh) in drawn {
        let mesh = meshes.get(&mesh).expect("its mesh is in the store");
        let Some(VertexAttributeValues::Float32x3(points)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else {
            panic!("a tile has points")
        };
        out.extend(points.iter().map(|[x, y, z]| {
            let on = [place.position.x + f64::from(*x), place.position.z + f64::from(*z)];
            (on.map(|v| i64::from(super::whole((v / WINDOW.quad).round()))), *y)
        }));
    }
    out
}

/// Nowhere do two triangles that meet at a point have it at two heights.
fn whole_ground(app: &mut App) {
    let mut at: std::collections::HashMap<[i64; 2], f32> = std::collections::HashMap::new();
    for (place, high) in corners(app) {
        let first = *at.entry(place).or_insert(high);
        assert!((first - high).abs() < 1e-6, "{place:?} is at {first} and at {high}");
    }
}

fn deep(app: &mut App) -> bool {
    corners(app).iter().any(|(_, high)| *high < -0.2)
}

#[test]
fn a_rut_is_drawn_in_the_beat_it_is_pressed_and_its_tiles_meet() {
    let mut app = app();
    assert!(!deep(&mut app));
    // A pit across the corner of four tiles, its worker near one of them.
    app.insert_resource(Ground {
        pit: Some([4.0, 4.0]),
        near: vec![([3.2, 3.2], 0.5)],
        window: WINDOW,
        look: Look::Beat,
    });
    app.update();
    assert!(deep(&mut app));
    assert_eq!(corners(&mut app).iter().filter(|(at, high)| *at == [16, 16] && *high < -0.2).count(), 6);
    whole_ground(&mut app);
}

#[test]
fn what_nothing_is_near_is_drawn_in_its_turn() {
    let mut app = app();
    app.insert_resource(Ground { pit: Some([-9.0, 11.0]), near: vec![], window: WINDOW, look: Look::Beat });
    let beats = (0..TURN).take_while(|_| {
        app.update();
        whole_ground(&mut app);
        !deep(&mut app)
    });
    assert!(beats.count() < usize::try_from(TURN).unwrap());
}

/// Two grounds drawn one after the other: each is gone round whole.
#[test]
fn each_of_two_grounds_has_its_turn() {
    fn both(ground: Res<Ground>, mut land: Land) {
        for n in 0..2 {
            land.show(n, (ground.window, DVec3::ZERO), &[], ground.look, |_, _| Point {
                high: ground.pit.map_or(0.0, |_| -0.3),
                colour: [1.0; 4],
            });
        }
    }
    let mut app = App::new();
    app.init_resource::<Assets<Mesh>>().init_resource::<Assets<StandardMaterial>>().init_resource::<Lands>();
    // One tile a side, so that no neighbour's change brings it up to date.
    let window = Window { middle: [2.0, 2.0], side: 1.0, quad: 0.25 };
    app.insert_resource(Ground { pit: None, near: vec![], window, look: Look::Missing });
    app.add_systems(Update, both);
    app.update();
    app.insert_resource(Ground { pit: Some([0.0; 2]), near: vec![], window, look: Look::Beat });
    for _ in 0..TURN {
        app.update();
    }
    assert!(corners(&mut app).iter().all(|(_, high)| *high < -0.2));
}

/// Ground that sinks every beat with a film of water on it: whichever tiles are brought up to date, in their turn or
/// for something near, each has the water's own depth between the two.
#[test]
fn water_is_drawn_over_the_ground_as_it_is_now() {
    #[derive(Resource, Default)]
    struct Sunk(f64);
    fn sink(mut sunk: ResMut<Sunk>, mut land: Land) {
        sunk.0 += 0.01;
        let high = -sunk.0;
        let at = |up: f64| move |_, _| Point { high: high + up, colour: [1.0; 4] };
        let window = Window { middle: [0.0, 0.0], side: 40.0, quad: 0.25 };
        let look = if sunk.0 < 0.015 { Look::Missing } else { Look::Beat };
        land.show_wet(0, (window, DVec3::ZERO), &[([3.0, 3.0], 0.5)], look, (at(0.0), at(0.002)));
    }
    let mut app = App::new();
    app.init_resource::<Assets<Mesh>>().init_resource::<Assets<StandardMaterial>>().init_resource::<Lands>();
    app.init_resource::<Sunk>().add_systems(Update, sink);
    for _ in 0..5 {
        app.update();
        let lands = app.world().resource::<Lands>();
        let grounds = lands.on.iter().filter(|((_, skin, _), _)| *skin == Skin::Ground);
        let mut n = 0;
        for (&(k, _, tile), soil) in grounds {
            let water = &lands.on[&(k, Skin::Water, tile)];
            let deep = water.points[0].high - soil.points[0].high;
            assert!((deep - 0.002).abs() < 1e-9, "{tile:?} {deep}");
            n += 1;
        }
        assert!(n > 100, "{n}");
    }
}

#[test]
fn a_window_that_moves_leaves_what_is_drawn_where_it_is() {
    let mut app = app();
    let before: Vec<Entity> = app.world_mut().query_filtered::<Entity, With<Mesh3d>>().iter(app.world()).collect();
    for step in 1..=60 {
        app.world_mut().resource_mut::<Ground>().window.middle = [0.1 * f64::from(step), 0.0];
        app.update();
    }
    let after: Vec<Entity> = app.world_mut().query_filtered::<Entity, With<Mesh3d>>().iter(app.world()).collect();
    assert!(before.iter().all(|e| after.contains(e)) && after.len() > before.len());
    whole_ground(&mut app);
    // Another resolution: every tile of the old one goes as the new ones come.
    app.world_mut().resource_mut::<Ground>().window.quad = 0.5;
    app.update();
    let now: Vec<Entity> = app.world_mut().query_filtered::<Entity, With<Mesh3d>>().iter(app.world()).collect();
    assert!(!now.is_empty() && after.iter().all(|e| !now.contains(e)));
}
