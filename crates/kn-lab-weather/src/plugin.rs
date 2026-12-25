//! The weather lab's plugin: its bench, camera, light and panel, and the order its systems run in.

use bevy::prelude::*;
use kn_shell::{LabPlugin, Roll, camera, swept, tip};

use crate::{
    avalanche, bridge, bursts, fitted, lanes, map, marks, mast, outlook, panel, plot, plough, reached, river, sim, sky,
    snowed, stand, tarped, wire, woods, yard,
};

/// The weather lab.
pub struct WeatherLabPlugin;

impl Plugin for WeatherLabPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(LabPlugin)
            .insert_resource(sim::Lab::new())
            .init_resource::<map::MapLook>()
            .init_resource::<Roll<lanes::Wheel>>()
            .init_resource::<Roll<stand::Piece>>()
            .init_resource::<Roll<plough::Part>>()
            .init_resource::<Roll<avalanche::Part>>()
            .init_resource::<Roll<bridge::Part>>()
            .init_resource::<Roll<snowed::Part>>()
            .init_resource::<Roll<woods::Drawn>>()
            .init_resource::<Roll<tarped::Drawn>>()
            .init_resource::<Roll<bursts::Dot>>()
            .init_resource::<Roll<wire::Part>>()
            .init_resource::<Roll<reached::Mark>>()
            .init_resource::<Roll<fitted::Part>>()
            .add_systems(Startup, (camera::spawn, panel::spawn, kn_shell::daylight::day, sky::spawn, tip::spawn))
            .add_systems(
                FixedUpdate,
                (
                    sim::step,
                    lanes::show,
                    lanes::wheels,
                    stand::show,
                    plough::show,
                    avalanche::show,
                    bridge::show,
                    snowed::show,
                    woods::show,
                    tarped::show,
                    bursts::show,
                    wire::show,
                    reached::show,
                    fitted::show,
                    mast::turn,
                )
                    .chain(),
            )
            .add_systems(
                Update,
                (
                    camera::fly,
                    sim::keys,
                    sim::rebuild,
                    (
                        (
                            swept::<lanes::Wheel>,
                            swept::<stand::Piece>,
                            swept::<plough::Part>,
                            swept::<avalanche::Part>,
                            swept::<bridge::Part>,
                            swept::<snowed::Part>,
                            swept::<woods::Drawn>,
                            swept::<tarped::Drawn>,
                            swept::<bursts::Dot>,
                            swept::<wire::Part>,
                            swept::<reached::Mark>,
                            swept::<fitted::Part>,
                        ),
                        lanes::wheels,
                        stand::show,
                        plough::show,
                        avalanche::show,
                        bridge::show,
                        snowed::show,
                        woods::show,
                        tarped::show,
                        bursts::show,
                        wire::show,
                        reached::show,
                        fitted::show,
                    )
                        .chain()
                        .run_if(sim::fresh),
                    sim::aim,
                    sim::strike,
                    map::draw,
                    marks::gauges,
                    marks::lines,
                    (river::build, river::rise).chain(),
                    plot::draw,
                    (yard::build, yard::paint, lanes::build, mast::draw, point).chain(),
                    sky::follow,
                    marks::flashes,
                    outlook::issue,
                    panel::refresh,
                )
                    .chain(),
            );
    }
}

/// Reads whatever stands under the pointer: a thing in bench 2's yard, its solar shed or its power line, one of bench 3's lanes, its ploughed field, its snowed-up slopes, its roads with a bridge or its snowed-up pickups, a tree of bench 4's wood, or a thing in bench 5's mast yard.
fn point(lab: Res<sim::Lab>, mut pointer: tip::Pointer) {
    let said = pointer.ray().and_then(|ray| {
        yard::said(&lab, ray)
            .or_else(|| fitted::said(&lab, ray))
            .or_else(|| wire::said(&lab, ray))
            .or_else(|| lanes::said(&lab, ray))
            .or_else(|| plough::said(&lab, ray))
            .or_else(|| avalanche::said(&lab, ray))
            .or_else(|| bridge::said(&lab, ray))
            .or_else(|| snowed::said(&lab, ray))
            .or_else(|| woods::said(&lab, ray))
            .or_else(|| mast::said(&lab, ray))
    });
    pointer.say(said);
}
