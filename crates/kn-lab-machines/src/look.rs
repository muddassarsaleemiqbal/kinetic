//! How the bench is drawn: each engine (or alternator, motor, box output, battery or wagon) as a block coloured by its state with a
//! flywheel beside it turning with its shaft, in a row on a bed. Which machines are
//! drawn, their speeds and their states are plain functions of the lab ([`dials`]); the rest is Bevy. Their works stand behind them
//! (`works`).

use bevy::prelude::*;
use kn_couple_machines::ClutchState;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::beat::seen;
use kn_shell::camera::Flyer;
use kn_stress::machines::axle::Region;
use kn_stress::machines::cold::{ColdStart, Phase};
use kn_stress::machines::farm::Farm;
use kn_stress::machines::mounted::MountedEngine;
use kn_stress::machines::mower::Mower;
use kn_stress::machines::petrol::PetrolStand;
use kn_stress::machines::scenes::MachineScene;
use kn_stress::machines::split::SPUN;
use kn_stress::machines::starter::{Insulation, Run};
use kn_stress::machines::trouble::TroubledEngine;
use kn_stress::machines::turbine::{Stage, TestStand};

use crate::palette::{self, Tone};
use crate::sim::{Lab, Rig};

/// Machines drawn at most (a scene's first ones).
const MOST: usize = 20;
/// How large a dial is drawn, small enough to see the works over it, and how far before the works the row stands, m.
const SIZE: f32 = 0.5;
const FRONT: f64 = 0.7;
/// Their spacing along the row, m.
const PITCH: f32 = 2.5;
/// A tank wagon's wheel radius, m, to turn its flywheel at its wheels' speed.
const WAGON_WHEEL: f64 = 0.46;

/// One drawn machine: its shaft's speed, rpm, and its state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Dial {
    pub(crate) rpm: f64,
    pub(crate) tone: Tone,
}

/// The machines the bench shows, in a row.
pub(crate) fn dials(lab: &Lab) -> Vec<Dial> {
    let mut out = Vec::new();
    match &lab.rig {
        Rig::Cold(c) => out.push(cold_dial(c)),
        Rig::Mounted(m) => out.push(mounted_dial(m)),
        Rig::Troubled(e) => out.push(troubled_dial(e)),
        Rig::Mower(m) => out.push(mower_dial(m)),
        Rig::Turbine(s) => out.extend(turbine_dials(s)),
        Rig::Petrol(s) => out.push(petrol_dial(s)),
        Rig::Farm(f) => farm_dials(f, &mut out),
        Rig::Standby(s) => {
            let r = s.reading();
            out.push(Dial { rpm: r.set.rpm, tone: if r.set.closed { Tone::Good } else { Tone::Plain } });
            for rpm in r.pumps {
                out.push(Dial { rpm, tone: if rpm > 30.0 { Tone::Busy } else { Tone::Plain } });
            }
        }
        Rig::Express(e) => {
            // Its wheels, and its pantograph, amber while it arcs and red off the wire.
            let r = e.reading();
            out.push(Dial { rpm: r.wheels, tone: if r.closed.0 { Tone::Good } else { Tone::Plain } });
            let tone = match (r.closed.1, r.power.1 > 0.1) {
                (_, true) => Tone::Busy,
                (true, false) => Tone::Good,
                (false, false) => Tone::Bad,
            };
            out.push(Dial { rpm: 0.0, tone });
        }
        Rig::Searchlight(s) => {
            // Its turntable, red while its light is out, and its jack's motor.
            let r = s.reading();
            out.push(Dial { rpm: r.table.1, tone: if r.lamp.1 > 0.5 { Tone::Good } else { Tone::Bad } });
            out.push(Dial { rpm: r.motor.1, tone: if r.fuses[1] { Tone::Bad } else { Tone::Plain } });
        }
        Rig::Yard(y) => {
            // Its two breakers, green closed, and its board, red while an arc burns on it. Nothing here turns.
            let r = y.reading();
            for closed in r.closed {
                out.push(Dial { rpm: 0.0, tone: if closed { Tone::Good } else { Tone::Plain } });
            }
            out.push(Dial { rpm: 0.0, tone: if r.arc.0 { Tone::Bad } else { Tone::Plain } });
        }
        Rig::Motor(_) | Rig::Workshop(_) | Rig::Axle(_) | Rig::Hoist(_) | Rig::Saw(_) | Rig::Main(_) => {
            motor_dials(&lab.rig, &mut out);
        }
        Rig::Cells(c) => {
            let r = c.reading();
            let tone = if r.runaway > 0 || c.bms().1.is_some() {
                Tone::Bad
            } else if r.bleeding > 0 || r.amps.abs() > 1.0 {
                Tone::Busy
            } else {
                Tone::Good
            };
            out.push(Dial { rpm: 0.0, tone });
        }
        Rig::Crank(c) => {
            let r = c.reading();
            let tone = if r.spent.is_some() {
                Tone::Bad
            } else if r.amps > 0.0 {
                Tone::Busy
            } else {
                Tone::Good
            };
            out.push(Dial { rpm: 0.0, tone });
        }
        Rig::Wagons(p) => {
            for w in p.wagons() {
                let rpm = w.speed() / WAGON_WHEEL * 30.0 / core::f64::consts::PI;
                out.push(Dial { rpm, tone: if w.speed() > 0.0 { Tone::Busy } else { Tone::Good } });
            }
        }
        Rig::Scene(s) => scene_dials(s, &mut out),
        Rig::Broken => {}
        rig => drive_dials(rig, &mut out),
    }
    out
}

/// Bench 3's dials.
fn motor_dials(rig: &Rig, out: &mut Vec<Dial>) {
    match rig {
        Rig::Motor(m) => {
            let r = m.reading();
            let tone = match r.run {
                Run::Stopped => Tone::Plain,
                Run::Starting => Tone::Busy,
                Run::Running => Tone::Good,
                Run::Tripped | Run::Burnt => Tone::Bad,
            };
            out.push(Dial { rpm: r.rpm, tone });
        }
        Rig::Saw(s) => {
            // Its chain, which stands still until the clutch takes up, and its engine.
            let r = s.reading();
            let chain = r.chain * 30.0 / (core::f64::consts::PI * 0.010_6);
            out.push(Dial { rpm: chain, tone: if r.braked { Tone::Bad } else { Tone::Good } });
            out.push(Dial { rpm: r.engine.0, tone: if r.clutch.2 > 250.0 { Tone::Bad } else { Tone::Good } });
        }
        Rig::Main(m) => {
            // The water's own speed, as a dial: the main runs at 2 m/s and the needle falls to nothing as it shuts.
            let r = m.reading();
            let tone = if r.line.burst { Tone::Bad } else { Tone::Good };
            out.push(Dial { rpm: 600.0 * r.line.speed, tone });
        }
        Rig::Hoist(h) => {
            let r = h.reading();
            let tone = if r.tripped || r.load.1 < -0.4 {
                Tone::Bad
            } else if r.link.2 > 0.0 {
                Tone::Busy
            } else {
                Tone::Good
            };
            out.push(Dial { rpm: r.motor.1, tone });
        }
        Rig::Workshop(w) => {
            let r = w.reading();
            let tone = if r.cut || r.insulation == Insulation::Failed {
                Tone::Bad
            } else if r.on && r.starting {
                Tone::Busy
            } else if r.on {
                Tone::Good
            } else {
                Tone::Plain
            };
            out.push(Dial { rpm: r.rpm, tone });
        }
        Rig::Axle(a) => {
            let r = a.reading();
            let tone = match r.region {
                Region::Idle => Tone::Plain,
                Region::Mtpa => Tone::Good,
                Region::FieldWeakening | Region::Mtpv => Tone::Busy,
                Region::Tripped | Region::Rectifying | Region::Shorted => Tone::Bad,
            };
            out.push(Dial { rpm: r.rpm, tone });
        }
        _ => {}
    }
}

/// Bench 4's dials.
fn drive_dials(rig: &Rig, out: &mut Vec<Dial>) {
    match rig {
        Rig::Tractor(t) => {
            let r = t.reading();
            out.push(Dial { rpm: r.engine_rpm, tone: if r.shifting { Tone::Busy } else { Tone::Good } });
            out.push(Dial { rpm: r.output_rpm, tone: Tone::Plain });
        }
        Rig::Split(a) => {
            let r = a.reading();
            for w in r.spins {
                let tone = if w.abs() > SPUN { Tone::Bad } else { Tone::Good };
                out.push(Dial { rpm: w * 30.0 / core::f64::consts::PI, tone });
            }
        }
        Rig::Pto(p) => {
            let r = p.reading();
            let rotor = if r.sheared || r.jammed {
                Tone::Bad
            } else if r.engaged && !r.locked {
                Tone::Busy
            } else {
                Tone::Good
            };
            out.push(Dial { rpm: r.engine_rpm, tone: Tone::Good });
            out.push(Dial { rpm: r.rotor_rpm, tone: rotor });
        }
        Rig::Car(c) => {
            let r = c.reading();
            out.push(Dial { rpm: r.rpm.0, tone: Tone::Good });
            out.push(Dial { rpm: r.rpm.1, tone: if r.locked { Tone::Good } else { Tone::Busy } });
            let output = r.rpm.1 / if r.ratio.abs() > 0.0 { r.ratio } else { 1.0 };
            out.push(Dial { rpm: output, tone: if r.spin > 0.2 { Tone::Bad } else { Tone::Good } });
        }
        Rig::Air(s) => {
            let r = s.reading();
            let starved = r.line < 6.0 && r.engine.0 > 500.0;
            out.push(Dial { rpm: r.engine.0, tone: if r.cranking { Tone::Busy } else { Tone::Good } });
            // The air end's rotor on its gear.
            out.push(Dial { rpm: 2.0 * r.engine.0, tone: if starved { Tone::Bad } else { Tone::Good } });
        }
        Rig::Splitter(s) => {
            let (rpm, _, _, tripped) = s.reading().motor;
            let stalls = tripped || (s.on() && rpm < 1_000.0);
            out.push(Dial { rpm, tone: if stalls { Tone::Bad } else { Tone::Good } });
        }
        Rig::Backhoe(b) => {
            let r = b.reading();
            // The engine and its pump, amber with air in its oil.
            out.push(Dial { rpm: r.engine.0, tone: Tone::Good });
            out.push(Dial { rpm: r.engine.0, tone: if r.tank.1 > 0.02 { Tone::Bad } else { Tone::Good } });
        }
        Rig::Offroad(o) => {
            let r = o.reading();
            out.push(Dial { rpm: r.engine.0, tone: if r.engine.2 { Tone::Bad } else { Tone::Good } });
            // Its four wheels, red where one spins.
            for (w, slip) in o.wheels().into_iter().zip(r.spins) {
                out.push(Dial { rpm: w, tone: if slip.abs() > 0.8 { Tone::Bad } else { Tone::Plain } });
            }
        }
        Rig::Scooter(s) => {
            // Its front pulley, its back one, red where its belt slips, and its wheel.
            let r = s.reading();
            let tone = if r.belt.2 > 0.95 || s.parted() { Tone::Bad } else { Tone::Good };
            out.push(Dial { rpm: r.engine.0, tone });
            out.push(Dial { rpm: r.shoes.0, tone });
            out.push(Dial { rpm: r.shoes.1, tone: if r.shoes.2 { Tone::Good } else { Tone::Plain } });
        }
        rig => later_dials(rig, out),
    }
}

/// Bench 4's dials from the cab at night on.
fn later_dials(rig: &Rig, out: &mut Vec<Dial>) {
    match rig {
        Rig::Stepless(s) => {
            // The engine, the sun that its oil turns, and the output.
            let r = s.reading();
            out.push(Dial { rpm: r.engine, tone: Tone::Good });
            let [sun, turned] = s.turns().map(|w| w * 9.549_3);
            out.push(Dial { rpm: sun, tone: Tone::Plain });
            out.push(Dial { rpm: turned, tone: if r.holds { Tone::Plain } else { Tone::Bad } });
        }
        Rig::Helped(h) => {
            // Its pump, red where its belt slips or it draws air, and its front wheels.
            let r = h.reading();
            let bad = r.pump.slips || r.state[1] > 0.05;
            out.push(Dial { rpm: 1.15 * r.engine * 9.549_3, tone: if bad { Tone::Bad } else { Tone::Good } });
            out.push(Dial { rpm: h.rolls / 0.37 * 9.549_3, tone: Tone::Plain });
        }
        Rig::Night(c) => {
            // The heater's fan: some 4,500 r/min at its most.
            let r = c.reading();
            let (rpm, bad) = (4_500.0 * r.gives.turns, r.firing.1.is_some());
            out.push(Dial { rpm, tone: if bad { Tone::Bad } else { Tone::Good } });
        }
        Rig::Mowing(m) => {
            // Its engine and its discs, red where one is without a knife or stands.
            let r = m.reading();
            let hurt = m.bar().discs().iter().any(|d| d.lost > 0 || d.sheared);
            out.push(Dial { rpm: r.engine.0, tone: Tone::Good });
            out.push(Dial { rpm: r.discs.0, tone: if hurt { Tone::Bad } else { Tone::Good } });
        }
        Rig::Elevator(e) => {
            // Its motor, its head pulley, red where that rubs on its belt, and its boot's pulley, that the belt turns.
            let r = e.reading();
            let boot = r.belt.1 / 0.25 * 30.0 / core::f64::consts::PI;
            out.push(Dial { rpm: r.motor.0, tone: if r.motor.3 || r.stopped { Tone::Bad } else { Tone::Good } });
            out.push(Dial { rpm: r.belt.0, tone: if r.belt.2 > 500.0 { Tone::Bad } else { Tone::Good } });
            out.push(Dial { rpm: boot, tone: if e.chain().harm().1 { Tone::Bad } else { Tone::Plain } });
        }
        Rig::TailLift(t) => {
            // Its pack's motor, red where its thermal switch has it off.
            let (rpm, _, tripped) = t.reading().motor;
            out.push(Dial { rpm, tone: if tripped { Tone::Bad } else { Tone::Good } });
        }
        Rig::Artic(a) => {
            let r = a.reading();
            let (input, output) = a.turning();
            let tone = |good: bool| if good { Tone::Good } else { Tone::Bad };
            out.push(Dial { rpm: r.engine.0, tone: Tone::Good });
            out.push(Dial { rpm: input, tone: tone(r.brake) });
            out.push(Dial { rpm: output, tone: tone(r.air) });
        }
        Rig::Truck(t) => {
            let r = t.reading();
            let clutch = match r.state {
                ClutchState::Sound => Tone::Good,
                ClutchState::Fading | ClutchState::Spent => Tone::Bad,
                ClutchState::Glazed => Tone::Busy,
            };
            out.push(Dial { rpm: r.engine_rpm, tone: if r.stalled { Tone::Bad } else { Tone::Good } });
            out.push(Dial { rpm: r.engine_rpm - r.slip, tone: clutch });
            out.push(Dial { rpm: r.output_rpm, tone: if r.broken { Tone::Bad } else { Tone::Good } });
        }
        _ => {}
    }
}

/// The cold start's dial.
fn cold_dial(c: &ColdStart) -> Dial {
    let r = c.reading();
    let tone = match r.phase {
        Phase::Glowing | Phase::Cranking => Tone::Busy,
        Phase::Running => Tone::Good,
        Phase::Failed => Tone::Bad,
    };
    Dial { rpm: r.rpm, tone }
}

/// The mounted engine's dial.
fn mounted_dial(m: &MountedEngine) -> Dial {
    let r = m.reading();
    let tone = match (r.cranking, r.running) {
        (true, _) => Tone::Busy,
        (false, true) => Tone::Good,
        (false, false) => Tone::Plain,
    };
    Dial { rpm: r.rpm, tone }
}

/// The troubled engine's dial: harmed, starting or stopped, running.
fn troubled_dial(e: &TroubledEngine) -> Dial {
    let r = e.reading();
    let [gasket, grip, rings] = r.harm;
    let tone = if gasket > 0.0 || grip > 0.0 || rings > 2.0 || (r.key && r.oil.0 < 0.5 && !r.cranking) {
        Tone::Bad
    } else if r.cranking || (r.rpm > 5.0 && !r.key) {
        Tone::Busy
    } else if r.key {
        Tone::Good
    } else {
        Tone::Plain
    };
    Dial { rpm: r.rpm, tone }
}

/// The mower's blade: harmed or running dry, running, stopped.
fn mower_dial(m: &Mower) -> Dial {
    let r = m.reading();
    let turns = r.blade.0 > 5.0;
    let tone = match (r.harm.1 || (turns && r.oil < 0.5), turns) {
        (true, _) => Tone::Bad,
        (false, true) => Tone::Good,
        (false, false) => Tone::Plain,
    };
    Dial { rpm: r.blade.0, tone }
}

/// The generating sets on their bus.
fn farm_dials(f: &Farm, out: &mut Vec<Dial>) {
    for (k, s) in f.sets().iter().enumerate() {
        let r = s.reading();
        let tone = if r.closed {
            Tone::Good
        } else if f.synchronising() == Some(k) {
            Tone::Busy
        } else {
            Tone::Plain
        };
        out.push(Dial { rpm: r.rpm, tone });
    }
}

/// The petrol engine: running, cranked, not firing, stopped.
fn petrol_dial(s: &PetrolStand) -> Dial {
    let r = s.reading();
    let tone = match (r.key, r.cranking, r.fires) {
        (false, ..) => Tone::Plain,
        (_, true, _) => Tone::Busy,
        (_, _, true) if r.catalyst.is_none_or(|c| !c.2) => Tone::Good,
        _ => Tone::Bad,
    };
    Dial { rpm: r.rpm, tone }
}

/// The gas turbine: harmed or shut down by itself, being started, running, stopped.
fn turbine_dials(s: &TestStand) -> [Dial; 3] {
    let tone = match s.stage() {
        Stage::Out | Stage::Tripped | Stage::Burst => Tone::Bad,
        Stage::Cranking => Tone::Busy,
        Stage::Running => Tone::Good,
        Stage::Off => Tone::Plain,
    };
    s.reading().rpm.map(|rpm| Dial { rpm, tone })
}

/// The dials of a scene's first machines.
fn scene_dials(scene: &MachineScene, out: &mut Vec<Dial>) {
    match scene {
        MachineScene::Fleet(f) => {
            let (stand, units) = f.parts();
            for u in units.iter().take(MOST) {
                let rpm = stand.motion(u.ends().0).1 * 30.0 / core::f64::consts::PI;
                out.push(Dial { rpm, tone: Tone::Good });
            }
        }
        MachineScene::Ground(g) => {
            let field = g.field();
            for k in 0..field.machines().len().min(MOST) {
                let r = field.reading(k);
                out.push(Dial { rpm: r.engine_rpm, tone: if r.shifting { Tone::Busy } else { Tone::Good } });
            }
        }
        MachineScene::Gensets(g) => {
            for s in g.farm().sets().iter().take(MOST) {
                let r = s.reading();
                out.push(Dial { rpm: r.rpm, tone: if r.closed { Tone::Good } else { Tone::Plain } });
            }
        }
        // Its tank wagons, each with an axle for a flywheel: rolling, braked, stopped.
        MachineScene::Yard(y) => {
            for (rate, rolls, braked) in y.wagons().take(MOST) {
                let tone = match (rolls, braked) {
                    (true, false) => Tone::Good,
                    (true, true) => Tone::Busy,
                    (false, _) => Tone::Plain,
                };
                out.push(Dial { rpm: rate * 30.0 / core::f64::consts::PI, tone });
            }
        }
    }
}

/// The drawn machines' speeds, rpm.
pub(crate) fn speeds(lab: &Lab) -> Vec<f64> {
    dials(lab).iter().map(|d| d.rpm).collect()
}

/// A drawn block, its place in the row.
#[derive(Component)]
pub(crate) struct Block(usize);

/// A drawn flywheel, its place in the row.
#[derive(Component)]
pub(crate) struct Flywheel(usize);

/// The bar across a drawn flywheel, its place in the row.
#[derive(Component)]
pub(crate) struct Mark(usize);

/// Something drawn for the bench, cleared with it.
#[derive(Component)]
pub(crate) struct Drawn;

/// The meshes and materials, made once.
#[derive(Resource, Default)]
pub(crate) struct Looks {
    made: Option<Made>,
}

struct Made {
    block: Handle<Mesh>,
    wheel: Handle<Mesh>,
    mark: Handle<Mesh>,
    bed: Handle<Mesh>,
    tones: [Handle<StandardMaterial>; 4],
    steel: Handle<StandardMaterial>,
    dark: Handle<StandardMaterial>,
    floor: Handle<StandardMaterial>,
}

impl Made {
    /// A tone's block material.
    const fn tone(&self, tone: Tone) -> &Handle<StandardMaterial> {
        let [plain, good, busy, bad] = &self.tones;
        match tone {
            Tone::Plain => plain,
            Tone::Good => good,
            Tone::Busy => busy,
            Tone::Bad => bad,
        }
    }
}

fn paint(materials: &mut Assets<StandardMaterial>, srgb: [f32; 3], metal: bool) -> Handle<StandardMaterial> {
    materials.add(StandardMaterial {
        base_color: palette::colour(srgb),
        perceptual_roughness: if metal { 0.4 } else { 0.8 },
        metallic: if metal { 0.6 } else { 0.0 },
        ..default()
    })
}

/// Where the `k`th of `n` machines stands along the row, m.
pub(crate) fn place(k: usize, n: usize) -> f32 {
    let at = |x: usize| u16::try_from(x).map_or(f32::MAX, f32::from);
    (at(k) - 0.5 * (at(n) - 1.0)) * PITCH
}

/// Draws a bench just built: the bed, and each machine's block and flywheel, and frames the row.
pub(crate) fn draw(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut camera: Query<&mut Flyer>,
) {
    if lab.drawn {
        return;
    }
    let made = looks.made.get_or_insert_with(|| Made {
        block: meshes.add(Cuboid::new(1.2 * SIZE, 0.9 * SIZE, 0.8 * SIZE)),
        wheel: meshes.add(Cylinder::new(0.45 * SIZE, 0.12 * SIZE)),
        mark: meshes.add(Cuboid::new(0.14 * SIZE, 0.13 * SIZE, 0.3 * SIZE)),
        bed: meshes.add(Cuboid::new(1.0, 0.1, 1.0)),
        tones: [Tone::Plain, Tone::Good, Tone::Busy, Tone::Bad]
            .map(|t| paint(&mut materials, palette::block(t), false)),
        steel: paint(&mut materials, palette::STEEL, true),
        dark: paint(&mut materials, palette::MARK, false),
        floor: paint(&mut materials, palette::BED, false),
    });
    let dials = dials(&lab);
    let n = dials.len().max(1);
    let width = place(n, n) + PITCH;
    // The bed reaches under the row's last machine at each end.
    let bed = width.max(2.0 * (place(n, n) - 0.5 * PITCH)).max(5.0);
    commands.spawn((
        Drawn,
        Mesh3d(made.bed.clone()),
        MeshMaterial3d(made.floor.clone()),
        Placed::from(Transform::from_xyz(0.0, -0.05, -1.0).with_scale(Vec3::new(bed, 1.0, 5.0))),
    ));
    for (k, d) in dials.iter().enumerate() {
        let x = place(k, n);
        commands.spawn((
            Drawn,
            Block(k),
            Mesh3d(made.block.clone()),
            MeshMaterial3d(made.tone(d.tone).clone()),
            body(f64::from(x)),
        ));
        // The flywheel stands across the row in front of its block, turning about the row's normal (z).
        commands.spawn((
            Drawn,
            Flywheel(k),
            Mesh3d(made.wheel.clone()),
            MeshMaterial3d(made.steel.clone()),
            wheel(x, 0.0),
        ));
        let bar = (Mesh3d(made.mark.clone()), MeshMaterial3d(made.dark.clone()));
        commands.spawn((Drawn, Mark(k), bar, mark(&wheel(x, 0.0), 1.0)));
    }
    if let Ok(mut flyer) = camera.single_mut() {
        // The works stand behind the row, up to a crane's height, and under the readings at the picture's top.
        let span = f64::from(width.clamp(5.0, 60.0));
        flyer.aim(DVec3::new(0.0, 0.8 + 0.36 * span, 0.9 * span), DVec3::new(0.0, 1.5, -1.0));
    }
    lab.drawn = true;
}

/// The block of the machine at `x` along the row.
fn body(x: f64) -> Placed {
    let up = f64::from(SIZE);
    Placed::at(DVec3::new(x, 0.45 * up, FRONT - 0.3 * up))
}

/// The flywheel of the machine at `x` along the row, turned by `angle`.
fn wheel(x: f32, angle: f64) -> Placed {
    let up = f64::from(SIZE);
    Placed::at(DVec3::new(f64::from(x), 0.55 * up, FRONT + 0.25 * up)).turned(turned(angle))
}

/// The bar across a flywheel, `share` of it seen: it turns with the crank, and at speed it goes, as an eye loses it;
/// what is left of it then is inside the wheel. The lab's clock slowed (`,`), it is there to follow.
fn mark(wheel: &Placed, share: f32) -> Placed {
    let there =
        Placed::at(wheel.position + wheel.rotation * (DVec3::Z * (0.3 * f64::from(SIZE)))).turned(wheel.rotation);
    let size = if share > 0.05 { Vec3::new(share, 1.0, 1.0) } else { Vec3::new(0.05, 0.3, 0.6) };
    there.whirling_about(wheel.whirl.rate, wheel.position).scaled(size)
}

/// A flywheel turned by `angle`: its own axis is its local y, laid along the lab's z.
fn turned(angle: f64) -> DQuat {
    DQuat::from_rotation_x(core::f64::consts::FRAC_PI_2) * DQuat::from_rotation_y(-angle)
}

/// A block and its colour.
type Blocks = (&'static Block, &'static mut MeshMaterial3d<StandardMaterial>);

/// Turns each flywheel to its angle and colours each block by its state.
pub(crate) fn sync(
    lab: Res<Lab>,
    looks: Res<Looks>,
    clock: Res<Time<Virtual>>,
    mut wheels: Query<(&Flywheel, &mut Placed), Without<Mark>>,
    mut marks: Query<(&Mark, &mut Placed), Without<Flywheel>>,
    mut blocks: Query<Blocks, (Without<Flywheel>, Without<Mark>)>,
) {
    let Some(made) = &looks.made else { return };
    let dials = dials(&lab);
    let at = |k: usize| {
        let rate = dials.get(k)?.rpm * core::f64::consts::TAU / 60.0;
        Some((wheel(place(k, dials.len().max(1)), *lab.angles.get(k)?).whirling(DVec3::NEG_Z * rate), rate))
    };
    for (w, mut t) in &mut wheels {
        if let Some((there, _)) = at(w.0) {
            t.set_if_neq(there);
        }
    }
    for (m, mut t) in &mut marks {
        if let Some((there, rate)) = at(m.0) {
            t.set_if_neq(mark(&there, seen(rate, clock.relative_speed_f64())));
        }
    }
    for (b, mut m) in &mut blocks {
        if let Some(d) = dials.get(b.0) {
            let want = made.tone(d.tone);
            if m.0 != *want {
                m.0 = want.clone();
            }
        }
    }
}
