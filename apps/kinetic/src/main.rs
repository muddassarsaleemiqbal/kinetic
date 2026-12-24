//! Kinetic: a realistic vehicle building and driving game (plan: `docs/PLAN.md`).
//!
//! The app is only this file and its build script (the build stamp): it reads the command line and puts the
//! game's crates together (plan, section 19.2):
//!
//! - `--lab NAME` opens a lab; `--benches` prints every lab's benches and their keys, and ends;
//! - `--far METRES` stands the lab that far from the world's origin, which must change nothing that is seen;
//! - `--check FILE` checks every mesh and where it is drawn, and writes what it finds; `--uncull` draws what is out of
//!   view too, which must change nothing that is seen (`kn-look-check`);
//! - `--agent ADDRESS` lets the agent player in, and `--steady` beside it runs on a clock that counts frames.

use bevy::prelude::*;
use kn_agent::Bench;

/// The build this binary was made from (`build.rs`).
const STAMP: &str = env!("KINETIC_STAMP");

/// Hands out memory to the game's threads without one waiting on another: the systems' own allocators share what they give out
/// under a lock (decisions §1375). Not in `just run`'s build, whose Bevy is a library loaded beside the game with an allocator of
/// its own already in it.
#[cfg(not(feature = "dev"))]
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

/// A lab the game can boot into (plan, section 13.2).
struct Lab {
    /// Its name after `--lab`.
    name: &'static str,
    /// Its benches and the keys that show them, for `--benches`.
    benches: fn() -> Vec<Bench>,
    add: fn(&mut App),
}

/// Every lab. A new one joins here, and the flicker test (`just flicker`) then watches each of its benches.
const LABS: [Lab; 12] = [
    // The rigid-body core: bodies, joints, contacts, stress, breaking and gears.
    Lab { name: "physics", benches: kn_lab_physics::benches, add: |a| plug(a, kn_lab_physics::PhysicsLabPlugin) },
    // The network solver: DC, three-phase AC, hydraulics, fuel and coolant, each coupled to real shafts.
    Lab { name: "networks", benches: kn_lab_networks::benches, add: |a| plug(a, kn_lab_networks::NetworksLabPlugin) },
    // The core stress gate's monster scenes, each against its budget live.
    Lab { name: "stress", benches: kn_lab_stress::benches, add: |a| plug(a, kn_lab_stress::StressLabPlugin) },
    // The deformable ground's benches and its monster scenes T1-T6.
    Lab { name: "terrain", benches: kn_lab_terrain::benches, add: |a| plug(a, kn_lab_terrain::TerrainLabPlugin) },
    // The machines' benches (a cold start, gensets, motor starts and an e-axle, a powershift under load, a cell lab, a
    // crank rig and tank wagons) and their scenes without traction.
    Lab { name: "machines", benches: kn_lab_machines::benches, add: |a| plug(a, kn_lab_machines::MachinesLabPlugin) },
    // The weather's benches (the island's map and its time skip, the sky, mud under rain, a boom tip's wind, a town
    // under lightning) and its monster scenes W1-W5.
    Lab { name: "weather", benches: kn_lab_weather::benches, add: |a| plug(a, kn_lab_weather::WeatherLabPlugin) },
    // The air and water's monster scenes AW1-AW6: boats in a storm, the 100,000-part ship, helicopters, trucks in wind
    // and water, aircraft and their wakes, and the storm coast with all of them at once.
    Lab {
        name: "air-water",
        benches: kn_lab_air_water::benches,
        add: |a| plug(a, kn_lab_air_water::AirWaterLabPlugin),
    },
    // The damage-and-wear monster scenes DW1-DW6: a collapse, a pile-up, a crane yard's year, a fleet wearing, fires,
    // and all of them at once.
    Lab { name: "damage", benches: kn_lab_damage::benches, add: |a| plug(a, kn_lab_damage::DamageLabPlugin) },
    // The tyres', tracks' and rails' benches (a flat-track tyre rig) and the traction monster scenes C2-C4: a dozer and
    // an excavator on their tracks, a freight train through its yard and tractors ploughing.
    Lab { name: "traction", benches: kn_lab_traction::benches, add: |a| plug(a, kn_lab_traction::TractionLabPlugin) },
    // The person's benches (balance and stairs, moving ground and water, a cab's seat and wheel, a ladder, comfort) and
    // the monster scenes P1-P5.
    Lab { name: "person", benches: kn_lab_person::benches, add: |a| plug(a, kn_lab_person::PersonLabPlugin) },
    // What is reduced far away and woken near by: a town's grid under lightning (L4), the rest as their scenes land.
    Lab { name: "lod", benches: kn_lab_lod::benches, add: |a| plug(a, kn_lab_lod::LodLabPlugin) },
    // A clean bench and one planted fault each: the flicker test's own test.
    Lab { name: "flicker", benches: kn_lab_flicker::benches, add: |a| plug(a, kn_lab_flicker::FlickerLabPlugin) },
];

fn plug(app: &mut App, plugin: impl Plugin) {
    app.add_plugins(plugin);
}

/// What follows `flag` on the command line.
fn after(flag: &str) -> Option<String> {
    std::env::args().skip_while(|arg| arg != flag).nth(1)
}

/// Prints every lab's benches and their keys, one JSON object a line, as a program prints its help.
fn list() -> AppExit {
    for bench in LABS.iter().flat_map(|lab| kn_agent::listed(lab.name, (lab.benches)())) {
        println!("{}", serde_json::to_string(&bench).unwrap_or_default());
    }
    AppExit::Success
}

fn main() -> AppExit {
    if std::env::args().any(|arg| arg == "--benches") {
        return list();
    }
    // A panic anywhere leaves a report on the Mac (plan §22.4), named on standard error.
    kn_crash::install(kn_crash::default_dir(), STAMP, "kinetic");
    let agent = kn_agent_host::Link::from_args(std::env::args());
    let lab = after("--lab").and_then(|name| LABS.iter().find(|lab| lab.name == name));
    let steady = agent.as_ref().is_some_and(kn_agent_host::Link::steady);
    let silent = std::env::var("KINETIC_SILENT").is_ok_and(|v| v == "1");
    let blind = agent.is_some() && std::env::args().any(|arg| arg == "--blind");
    let mut window = kn_shell::boot::window(STAMP);
    if agent.is_some() {
        // Agent runs stay in the background, on the second display (owner, 2026-12-10).
        window = kn_agent_host::window(window);
    }
    let mut app = App::new();
    app.insert_resource(kn_shell::Steady(steady))
        .add_plugins(kn_shell::boot::plugins(window, silent, steady, blind))
        .add_plugins((kn_shell::StampPlugin(STAMP), kn_shell::OverlayPlugin));
    if let Some(metres) = after("--far").and_then(|m| m.parse().ok()) {
        app.insert_resource(kn_shell::Stage::far(metres));
    }
    match lab {
        Some(lab) => (lab.add)(&mut app),
        None => plug(&mut app, kn_shell::ScenePlugin),
    }
    if let Some(file) = after("--check") {
        app.add_plugins(kn_look_check::LookCheckPlugin(file));
    }
    if std::env::args().any(|arg| arg == "--uncull") {
        app.add_plugins(kn_look_check::UncullPlugin);
    }
    if let Some(link) = agent {
        app.add_plugins(kn_agent_host::AgentPlugin(link));
    }
    app.run()
}
