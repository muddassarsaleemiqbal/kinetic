//! Kinetic: a realistic vehicle building and driving game (plan: `docs/PLAN.md`).
//!
//! The app is only this file and its build script (the build stamp): it reads the command line and puts the
//! game's crates together (plan, section 19.2).

use bevy::prelude::*;

/// The build this binary was made from (`build.rs`).
const STAMP: &str = env!("KINETIC_STAMP");

/// A lab the game can boot into (plan, section 13.2), named after `--lab`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Lab {
    /// The rigid-body core: bodies, joints, contacts, stress, breaking and gears.
    Physics,
    /// The network solver: DC, three-phase AC, hydraulics, fuel and coolant, each coupled to real shafts.
    Networks,
    /// The core stress gate's monster scenes, each against its budget live.
    Stress,
    /// The deformable ground's benches and its monster scenes T1–T6.
    Terrain,
    /// The machines' benches (a cold start, gensets, motor starts and an e-axle, a powershift under load, a cell lab,
    /// a crank rig and tank wagons) and their scenes without traction.
    Machines,
    /// The weather's benches (the island's map and its time skip, the sky, mud under rain, a boom tip's wind, a town
    /// under lightning) and its monster scenes W1–W5.
    Weather,
    /// The air and water's monster scenes AW1–AW6: boats in a storm, the 100,000-part ship, helicopters, trucks in
    /// wind and water, aircraft and their wakes, and the storm coast with all of them at once.
    AirWater,
    /// The damage-and-wear monster scenes DW1–DW6: a collapse, a pile-up, a crane yard's year, a fleet wearing, fires,
    /// and all of them at once.
    Damage,
    /// The tyres', tracks' and rails' benches (a flat-track tyre rig) and the traction monster scenes C2–C4: a dozer
    /// and an excavator on their tracks, a freight train through its yard and tractors ploughing.
    Traction,
    /// The person's benches (balance and stairs, moving ground and water, a cab's seat and wheel, a ladder, comfort)
    /// and the monster scenes P1–P5.
    Person,
}

impl Lab {
    /// The lab named after `--lab`, if the game was started with one.
    fn from_args(mut args: impl Iterator<Item = String>) -> Option<Self> {
        while let Some(arg) = args.next() {
            if arg == "--lab" {
                return match args.next().as_deref() {
                    Some("physics") => Some(Self::Physics),
                    Some("networks") => Some(Self::Networks),
                    Some("stress") => Some(Self::Stress),
                    Some("terrain") => Some(Self::Terrain),
                    Some("machines") => Some(Self::Machines),
                    Some("weather") => Some(Self::Weather),
                    Some("air-water") => Some(Self::AirWater),
                    Some("damage") => Some(Self::Damage),
                    Some("traction") => Some(Self::Traction),
                    Some("person") => Some(Self::Person),
                    _ => None,
                };
            }
        }
        None
    }
}

fn main() -> AppExit {
    // A panic anywhere leaves a report on the Mac (plan §22.4), named on standard error.
    kn_crash::install(kn_crash::default_dir(), STAMP, "kinetic");
    let agent = kn_agent_host::Link::from_args(std::env::args());
    let lab = Lab::from_args(std::env::args());
    let silent = std::env::var("KINETIC_SILENT").is_ok_and(|v| v == "1");
    let mut window = kn_shell::boot::window(STAMP);
    if agent.is_some() {
        // Agent runs stay in the background, on the second display (owner, 2026-12-10).
        window = kn_agent_host::window(window);
    }
    let mut app = App::new();
    app.add_plugins(kn_shell::boot::plugins(window, silent))
        .add_plugins((kn_shell::StampPlugin(STAMP), kn_shell::OverlayPlugin));
    match lab {
        Some(Lab::Physics) => app.add_plugins(kn_lab_physics::PhysicsLabPlugin),
        Some(Lab::Networks) => app.add_plugins(kn_lab_networks::NetworksLabPlugin),
        Some(Lab::Stress) => app.add_plugins(kn_lab_stress::StressLabPlugin),
        Some(Lab::Terrain) => app.add_plugins(kn_lab_terrain::TerrainLabPlugin),
        Some(Lab::Machines) => app.add_plugins(kn_lab_machines::MachinesLabPlugin),
        Some(Lab::Weather) => app.add_plugins(kn_lab_weather::WeatherLabPlugin),
        Some(Lab::AirWater) => app.add_plugins(kn_lab_air_water::AirWaterLabPlugin),
        Some(Lab::Damage) => app.add_plugins(kn_lab_damage::DamageLabPlugin),
        Some(Lab::Traction) => app.add_plugins(kn_lab_traction::TractionLabPlugin),
        Some(Lab::Person) => app.add_plugins(kn_lab_person::PersonLabPlugin),
        None => app.add_plugins(kn_shell::ScenePlugin),
    };
    if let Some(link) = agent {
        app.add_plugins(kn_agent_host::AgentPlugin(link));
    }
    app.run()
}
