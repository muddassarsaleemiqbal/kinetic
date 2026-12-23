//! A tool driven into a hardening cut stalls where its reference run does (`terrain.md` §8 test 19).
//!
//! A 0.5 m steel block is driven along +x at a cylinder's flow speed, 180 L/min through a 120 mm bore (the design's prototype's cylinder), by a row that
//! holds that speed up to the cylinder's relief force, 343 bar on its bore (an ideal drive, as the plan's rigs before
//! the machines of 1e have). A guide holds it level. Its lip, at its centre, cuts a bank of firm clay whose depth
//! grows with x, so the draft hardens as it goes. The reference: the block runs at the flow speed until the draft
//! (`kn_terrain_tool::cut`, at that speed) meets the relief force, found by bisection, and then slows under the
//! relief force less the draft, `m ẍ = F − H(x, ẋ)`, integrated by the classical fourth-order Runge–Kutta method
//! at 10 µs until it stops. At 240 Hz the block must stop within 1 mm of the reference; never move back; hold the
//! relief force on the bank once stalled; and be pulled down by the draft it carries times the cut's `V / H`, not by
//! the failure load's `V`. The pressure and the relief valve's heat the design's test also checks wait for the
//! cylinder of 1e (`docs/decisions.md` §134).

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain_soil::SoilKind;
use kn_terrain_tool::{Cut, Tool, cut};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalsPerMeter, Radians};

use super::Cutter;

/// The bank's depth at the lip's start and its growth per metre of travel.
const START_DEPTH: f64 = 1.6;
const GROWTH: f64 = 0.5;

/// The cut of a 2 m wide lip at a 60° rake, `depth` into firm clay, at `speed`.
fn clay_cut(depth: f64, speed: f64) -> Option<Cut> {
    let soil = SoilKind::Clay.params();
    let density = soil.bank_density.value();
    cut(&Tool {
        rake: Radians::new(60.0_f64.to_radians()),
        depth: Meters::new(depth),
        slope: Radians::new(0.0),
        width: Meters::new(2.0),
        crescents: false,
        unit_weight: PascalsPerMeter::new(density * 9.81),
        cohesion: soil.cohesion,
        friction: soil.friction,
        tool_friction: soil.steel_friction,
        adhesion: soil.adhesion,
        surcharge: kn_units::Pascals::new(0.0),
        heaped: kn_units::Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(density),
        speed: MetersPerSecond::new(speed),
    })
}

/// Where along x the draft at `speed` equals `force`.
fn meets(force: f64, speed: f64) -> f64 {
    let draft = |x: f64| clay_cut(START_DEPTH + GROWTH * x, speed).unwrap().draft.value();
    let (mut lo, mut hi) = (0.0, 8.0);
    assert!(draft(lo) < force && draft(hi) > force, "{} {}", draft(lo), draft(hi));
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if draft(mid) < force { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

/// The reference run's stop: at `speed` until the draft meets `force`, then `m ẍ = F − H(x, ẋ)` by RK4 at 10 µs
/// until the block stops.
fn reference_stop(mass: f64, force: f64, speed: f64) -> f64 {
    let accel = |x: f64, v: f64| (force - clay_cut(START_DEPTH + GROWTH * x, v.max(0.0)).unwrap().draft.value()) / mass;
    let (mut x, mut v) = (meets(force, speed), speed);
    let dt = 1e-5;
    while v > 0.0 {
        let (k1x, k1v) = (v, accel(x, v));
        let (k2x, k2v) = (v + 0.5 * dt * k1v, accel(x + 0.5 * dt * k1x, v + 0.5 * dt * k1v));
        let (k3x, k3v) = (v + 0.5 * dt * k2v, accel(x + 0.5 * dt * k2x, v + 0.5 * dt * k2v));
        let (k4x, k4v) = (v + dt * k3v, accel(x + dt * k3x, v + dt * k3v));
        let next = v + dt / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
        if next <= 0.0 {
            // The last part of a step, to where the speed reaches zero, at the step's mean deceleration.
            return x + 0.5 * v * v / (v - next) * dt;
        }
        x += dt / 6.0 * (k1x + 2.0 * k2x + 2.0 * k3x + k4x);
        v = next;
    }
    x
}

#[test]
fn a_driven_lip_stalls_where_the_draft_meets_the_relief_force() {
    let bore = core::f64::consts::PI * 0.06 * 0.06;
    let relief = 343e5 * bore;
    let flow = 180e-3 / 60.0 / bore;
    let mut w = World::new(Settings::default());
    let g = -w.settings().gravity.y;
    let start = DVec3::Y * 2.0;
    let block =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::STEEL, Pose::at(start))).unwrap();
    let m = kn_physics::MassProperties::of(&Shape::cuboid(DVec3::splat(0.5)), &Material::STEEL).mass.value();
    let want = reference_stop(m, relief, flow);
    let along = |force: DVec3| [RowSide::Body { body: block, force, point: start, moment: DVec3::ZERO }];
    let drive =
        w.add_external_row(&along(DVec3::X), ExternalKind::Bounded { cap: relief, slope: 0.0, rate: flow }).unwrap();
    let guide =
        w.add_external_row(&along(DVec3::Y), ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }).unwrap();
    let mut lip = Cutter::new(&mut w, block, DVec3::ZERO, DVec3::X).unwrap();
    // The travel to the stall at the flow speed, and a second after it.
    let steps = (0u32..).find(|&k| f64::from(k) > want / flow * 240.0).unwrap() + 240;
    let mut x_before = 0.0;
    for step in 0..steps {
        let ahead = lip.ahead(&w).unwrap();
        let speed = w.velocity(block).unwrap().0.x.max(0.0);
        let c = clay_cut(START_DEPTH + GROWTH * (ahead.x - start.x), speed).unwrap();
        assert!(lip.prepare(&mut w, DVec3::X, Some(&c)));
        let lift = lip.lift();
        let carried = lip.draft(&w).value();
        w.step();
        let x = w.pose(block).unwrap().position.x - start.x;
        assert!(x >= x_before - 1e-12, "step {step}: moved back from {x_before} to {x}");
        x_before = x;
        if step + 60 >= steps {
            let v = w.velocity(block).unwrap().0.x;
            assert!(v.abs() < 1e-9, "step {step}: still moving at {v}");
            let pushed = w.external_row_force(drive).unwrap();
            let held = lip.draft(&w).value();
            assert!((pushed - relief).abs() < 1e-6 * relief, "step {step}: the drive gave {pushed} of {relief}");
            assert!((held - relief).abs() < 1e-6 * relief, "step {step}: the bank held {held} of {relief}");
            let up = w.external_row_force(guide).unwrap();
            let down = m * g + lift * carried;
            assert!((up - down).abs() < 1e-6 * down, "step {step}: the guide held {up} against {down}");
            assert!(lift * carried < c.vertical.value(), "the stalled lip was pulled down by the failure load's V");
        }
    }
    let x = w.pose(block).unwrap().position.x - start.x;
    assert!((x - want).abs() < 1e-3, "stalled at {x} m against {want} m");
}
