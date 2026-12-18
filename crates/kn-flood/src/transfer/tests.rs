//! The flow through a breach, a door and over a sill against the hand formulas, and the exact step against the
//! closed-form flooding of wall-sided rooms (HYDW-08's inflow and HYDW-08c's equalisation through a door).

use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3, det};
use kn_units::{CubicMeters, Meters, MetersPerSecondSquared, Seconds, SquareMeters};

use crate::Flooding;
use crate::opening::{Opening, Room, SHARP};
use crate::sounding::Compartment;

const G: f64 = 9.806_65;
const IDENTITY: (DVec3, DQuat) = (DVec3::ZERO, DQuat::IDENTITY);

fn gravity() -> MetersPerSecondSquared {
    MetersPerSecondSquared::new(G)
}

/// A box from `min` to `max`.
fn room(min: DVec3, max: DVec3) -> HydroMesh {
    let centre = (min + max) / 2.0;
    let cube = HydroMesh::cuboid(max - min);
    let vertices = cube.vertices().iter().map(|v| *v + centre).collect();
    let triangles = (0..12).map(|t| [0, 1, 2].map(|j| corner(t, j))).collect();
    HydroMesh::new(vertices, triangles).unwrap_or(cube)
}

/// The cuboid's triangles, as [`HydroMesh::cuboid`] winds them.
fn corner(triangle: usize, j: usize) -> usize {
    let faces = [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]];
    let [a, b, c, d] = faces.get(triangle / 2).copied().unwrap_or_default();
    let tri = if triangle.is_multiple_of(2) { [a, b, c] } else { [a, c, d] };
    tri.get(j).copied().unwrap_or_default()
}

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1e-30)
}

#[test]
fn a_breach_a_metre_down_lets_in_the_design_flow() {
    // HYDW-08: a 0.10 m round breach centred 1.0 m under the sea, the hold dry: Q = C_d A √(2 g h).
    let breach = Opening::round(DVec3::new(5.0, -1.0, 0.0), Meters::new(0.1), [Room::Sea, Room::Compartment(0)]);
    let q = breach.place(IDENTITY).flow(Meters::new(0.0), Meters::new(-2.0), gravity()).value();
    let hand = SHARP * core::f64::consts::FRAC_PI_4 * 0.01 * det::sqrt(2.0 * G * 1.0);
    assert!(close(q, hand, 1e-12), "{q} against {hand}");
    assert!(close(q, 0.021_56, 0.01), "{q} against 21.56 L/s");
}

#[test]
fn a_free_weir_over_a_sill_matches_the_hand_formula() {
    let sill = Opening {
        centre: DVec3::new(0.0, 0.15, 0.0),
        area: SquareMeters::new(0.2),
        height: Meters::new(0.4),
        coefficient: SHARP,
        between: [Room::Sea, Room::Compartment(0)],
    };
    let q = sill.place(IDENTITY).flow(Meters::new(0.0), Meters::new(-1.0), gravity()).value();
    let hand = 2.0 / 3.0 * SHARP * 0.5 * det::sqrt(2.0 * G) * 0.05 * det::sqrt(0.05);
    assert!(close(q, hand, 1e-12), "{q} against {hand}");
    let dry = sill.place(IDENTITY).flow(Meters::new(-0.06), Meters::new(-1.0), gravity()).value();
    assert!(dry.abs() < 1e-15, "{dry}");
}

/// A hold 10 × 2 × 4 m with its floor 2 m under the sea, and a 0.10 m breach 1 m down.
fn breached_hold() -> Flooding {
    let hold = Compartment::new(room(DVec3::new(-5.0, -2.0, -2.0), DVec3::new(5.0, 0.5, 2.0)), CubicMeters::new(0.0));
    let breach = Opening::round(DVec3::new(5.0, -1.0, 0.0), Meters::new(0.1), [Room::Sea, Room::Compartment(0)]);
    Flooding::new(vec![hold], vec![breach])
}

#[test]
fn a_hold_floods_as_the_closed_form_says_through_the_free_jet_and_after() {
    // Until the inside water reaches the breach's centre the head is the breach's depth, 1 m, so the flow holds at
    // Q₀; then the head is the difference of the levels, `√ΔH = 1 − c (t − t₁)/2` with `c = C_d A √(2g) / A_hold`.
    let mut flooding = breached_hold();
    let k = SHARP * core::f64::consts::FRAC_PI_4 * 0.01 * det::sqrt(2.0 * G);
    let first = 40.0 / k;
    let c = k / 40.0;
    let hand = |t: f64| {
        if t <= first {
            k * t
        } else {
            let root = 1.0 - 0.5 * c * (t - first);
            40.0 + 40.0 * (1.0 - root * root)
        }
    };
    let mut t = 0.0;
    for steps in [60, 2000, 1000] {
        for _ in 0..steps {
            flooding.step(IDENTITY, Meters::new(0.0), Seconds::new(1.0), gravity());
        }
        t += f64::from(steps);
        let water = flooding.water().value();
        assert!(close(water, hand(t), 1e-9), "at {t} s: {water} against {}", hand(t));
    }
}

#[test]
fn two_rooms_equalise_through_a_door_without_reversing() {
    // HYDW-08c: rooms of 20 m² each, levels 1 m apart, a 0.5 × 0.4 m door under both: they meet at t = 2 √ΔH₀ / c,
    // `c = C_d A √(2g) (1/A₁ + 1/A₂)`, and no water flows back.
    let left = Compartment::new(room(DVec3::new(-5.0, -2.0, -2.0), DVec3::new(0.0, 0.0, 2.0)), CubicMeters::new(30.0));
    let right = Compartment::new(room(DVec3::new(0.0, -2.0, -2.0), DVec3::new(5.0, 0.0, 2.0)), CubicMeters::new(10.0));
    let door = Opening {
        centre: DVec3::new(0.0, -1.8, 0.0),
        area: SquareMeters::new(0.2),
        height: Meters::new(0.4),
        coefficient: SHARP,
        between: [Room::Compartment(0), Room::Compartment(1)],
    };
    let mut flooding = Flooding::new(vec![left, right], vec![door]);
    let meet = 2.0 / (SHARP * 0.2 * det::sqrt(2.0 * G) * 0.1);
    let dt = 1.0 / 60.0;
    let mut stopped = None;
    for step in 0..3000_u32 {
        let flows = flooding.step(IDENTITY, Meters::new(-10.0), Seconds::new(dt), gravity());
        let flow = flows.first().map_or(0.0, |v| v.value());
        assert!(flow >= 0.0, "the flow reversed at step {step}: {flow}");
        if flow == 0.0 && stopped.is_none() {
            stopped = Some(f64::from(step) * dt);
        }
    }
    let stopped = stopped.unwrap_or(f64::INFINITY);
    assert!(close(stopped, meet, 0.02), "met at {stopped} s against {meet} s");
    let [a, b] = [0, 1].map(|i| flooding.compartments().get(i).map_or(0.0, |c| c.water().value()));
    assert!(close(a, 20.0, 1e-9) && close(b, 20.0, 1e-9), "{a} and {b}");
    assert!(close(a + b, 40.0, 1e-12), "water was not conserved: {}", a + b);
}
