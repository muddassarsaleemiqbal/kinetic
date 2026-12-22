//! A whole mesh passes, and each fault is told.

use bevy::prelude::*;

use super::wrong;

#[test]
fn whole_meshes_are_whole() {
    let round = Cylinder::new(0.4, 1.0).mesh().resolution(48).build();
    for mesh in [Mesh::from(Cuboid::new(1.0, 2.0, 0.1)), round] {
        assert_eq!(wrong(&mesh), None);
    }
}

#[test]
fn each_fault_is_told() {
    let whole = || Mesh::from(Cuboid::from_length(1.0));
    let points = super::points(&whole()).to_vec();
    let with = |points: Vec<[f32; 3]>| whole().with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, points);
    let mut hole = points.clone();
    hole[3] = [0.0, f32::NAN, 0.0];
    let mut flat = points.clone();
    flat[1] = flat[0];
    let mut out = whole();
    out.insert_indices(bevy::mesh::Indices::U32(vec![0, 1, 99]));
    let mirrored = points.iter().map(|[x, y, z]| [-x, *y, *z]).collect();
    let long = whole().with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 2.0, 0.0]; 24]);
    for (mesh, told) in [
        (with(hole), "not numbers"),
        (with(flat), "without area"),
        (out, "does not have"),
        (with(mirrored), "the other way"),
        (long, "unit length"),
    ] {
        let what = wrong(&mesh);
        assert!(what.as_ref().is_some_and(|w| w.contains(told)), "{told}: {what:?}");
    }
}
