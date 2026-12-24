//! A shovel goes in as far as what pushes it can overcome the soil on its edge and its faces, stands there, and is levered
//! out with what it cut.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, MassProperties, Material, Pose, RowSide, Settings, Shape, World,
};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{Kilograms, Meters, Seconds};

use super::{Shovel, ShovelBlade};

const DT: Seconds = Seconds::new(1.0 / 240.0);
const MASS: f64 = 2.2;
/// A 0.2 by 0.28 m blade, 2 mm thick at its edge, held at 60°.
const BLADE: ShovelBlade = ShovelBlade { length: Meters::new(0.28), dish: Meters::new(0.03), edge: Meters::new(0.002) };
const WIDE: f64 = 0.2;
const RAKE: f64 = core::f64::consts::FRAC_PI_3;

struct Rig {
    terrain: Terrain,
    world: World,
    body: BodyId,
    shovel: Shovel,
    /// Along its blade, square to it, and turning about its lip.
    rows: [ExternalRowId; 3],
    /// All the rows that hold it but the ground's.
    held: [ExternalRowId; 6],
    up: DVec3,
}

/// The shovel's body is a plate as long as the blade, its lip at `+x`, 1 cm over flat loam.
fn rig() -> Rig {
    let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 50_000)])));
    let mut world = World::new(Settings::default());
    let turn = DQuat::from_rotation_z(-RAKE);
    let up = turn * -DVec3::X;
    let lip = DVec3::new(0.06, 0.01, 0.06);
    let shape = Shape::cuboid(DVec3::new(0.28, 0.02, WIDE));
    let mut mass = MassProperties::of(&shape, &Material::STEEL);
    let light = MASS / mass.mass.value();
    mass.mass = Kilograms::new(MASS);
    mass.inertia = mass.inertia.map(|i| i * light);
    let desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(lip + up * 0.14, turn)).with_mass(mass);
    let body = world.add_body(&desc).unwrap();
    let ends = [DVec3::new(0.14, 0.0, -0.5 * WIDE), DVec3::new(0.14, 0.0, 0.5 * WIDE)];
    let shovel = Shovel::new(&mut world, (body, 9), ends, BLADE).unwrap();
    let mut hold = |force: DVec3, moment: DVec3, cap: f64| {
        let side = [RowSide::Body { body, force, point: lip + up * 0.14, moment }];
        world.add_external_row(&side, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).unwrap()
    };
    let rows = [hold(up, DVec3::ZERO, 0.0), hold(turn * DVec3::Y, DVec3::ZERO, 1e6), hold(DVec3::ZERO, DVec3::Z, 1e6)];
    let sides = [hold(DVec3::Z, DVec3::ZERO, 1e6), hold(DVec3::ZERO, DVec3::X, 1e6), hold(DVec3::ZERO, DVec3::Y, 1e6)];
    let ([a, b, c], [d, e, f]) = (rows, sides);
    Rig { terrain, world, body, shovel, rows, held: [a, b, c, d, e, f], up }
}

impl Rig {
    fn steps(&mut self, n: usize) {
        for _ in 0..n {
            assert!(self.shovel.prepare(&mut self.world, self.terrain.world()));
            self.world.step();
            let commits = self.shovel.commits(&mut self.world, self.terrain.world());
            let _ = self.terrain.step(commits, &Weather::default(), DT);
            for (id, mut soil) in self.terrain.take_cut() {
                assert!(id == 9 && self.shovel.fill(&mut self.world, &mut soil));
            }
        }
    }

    fn push(&mut self, row: usize, cap: f64, rate: f64) {
        assert!(self.world.set_external_row(self.rows[row], ExternalKind::Bounded { cap, slope: 0.0, rate }));
    }

    /// How deep its lip is.
    fn deep(&self) -> f64 {
        -self.world.pose(self.body).unwrap().transform_point(DVec3::X * 0.14).y
    }
}

/// By hand, in loam (`c` 5 kPa, `φ` 28°, `c_a` 3 kPa, `δ` 15°, 1,750 kg/m³) at a depth `z`, `l = z / sin 60°` of blade in it:
/// the edge `(c N_c s_c + γ z N_q s_q + ½ γ t N_γ) t w`, the skin `2 w l (c_a + (1 − sin φ) γ (z / 2) tan δ)`.
#[test]
fn a_shovel_goes_in_as_far_as_its_push_and_comes_up_with_what_it_cut() {
    let mut rig = rig();
    let push = 200.0;
    // Slowly: its own momentum would carry it on.
    rig.push(0, push, -0.02);
    rig.steps(2400);
    let z = rig.deep();
    println!("{:?} load {}", rig.shovel.hold(), rig.shovel.load().soil().mass().value());
    let (sin, weight) = (RAKE.sin(), 1750.0 * 9.806_65);
    let phi = 28f64.to_radians();
    let n_q = (core::f64::consts::PI * phi.tan()).exp() * (0.25 * core::f64::consts::PI + 0.5 * phi).tan().powi(2);
    let n_c = (n_q - 1.0) / phi.tan();
    let n_gamma = 2.0 * (n_q + 1.0) * phi.tan();
    let thin = 0.002 / WIDE;
    let q = 5e3 * n_c * (1.0 + thin * n_q / n_c)
        + weight * z * n_q * (1.0 + thin * phi.tan())
        + 0.5 * weight * 0.002 * n_gamma * (1.0 - 0.4 * thin);
    let skin = 2.0 * WIDE * z / sin * (3e3 + (1.0 - phi.sin()) * weight * 0.5 * z * 15f64.to_radians().tan());
    let load = rig.shovel.load().soil().mass().value();
    let down = push + (MASS + load) * 9.806_65 * sin;
    assert!((q * 0.002 * WIDE + skin - down).abs() < 0.01 * down, "{z} m deep: {q} Pa, {skin} N against {down} N");
    // What stood over its face: a triangle as deep as it went and as long as its lean.
    let cut = 0.5 * z * z / RAKE.tan() * WIDE * 1750.0;
    assert!((load - cut).abs() < 0.02 * cut, "{load} kg on it against {cut}");

    // Let go, it stands; pulled up square to its face, it takes the passive wedge's whole push to move.
    rig.push(0, 0.0, 0.0);
    rig.steps(240);
    assert!((rig.deep() - z).abs() < 1e-4, "it sank to {} m", rig.deep());
    let front = rig.shovel.hold().front;
    for (part, moved) in [(0.9, false), (1.2, true)] {
        let share = (MASS + load) * 9.806_65 * RAKE.cos();
        rig.push(1, part * front + share, 0.1);
        rig.steps(60);
        assert_eq!((rig.deep() - z).abs() > 2e-3, moved, "{part} of {front} N: {} m from {z}", rig.deep());
    }
    // Pushed twice a twentieth of its depth, its wedge has broken out: of the passive push the weight's part alone is left.
    let broken = rig.shovel.hold().front;
    println!("{front} N whole, {broken} N broken out");
    assert!(broken < 0.25 * front, "{broken} N of {front}");
    // Drawn on up and out, it has all it cut.
    rig.push(0, 1e6, 0.5);
    rig.push(1, 1e6, 0.5);
    rig.steps(240);
    assert!(rig.deep() < 0.0 && rig.up.y > 0.0);
    assert_eq!(Some(*rig.shovel.load().soil()), rig.terrain.world().dug());
}

/// Pushed in and let go, with nothing else holding it, it stands there: against its weight, a push at its grip that its faces' skin takes, and a twist; one past that moves it.
#[test]
fn a_shovel_stands_where_it_was_pushed_in() {
    let mut rig = rig();
    rig.push(0, 200.0, -0.02);
    rig.steps(1200);
    for row in rig.held {
        rig.world.remove_external_row(row);
    }
    let was = rig.world.pose(rig.body).unwrap();
    let moved = |rig: &Rig| {
        let now = rig.world.pose(rig.body).unwrap();
        (now.position - was.position).length() + 0.1 * now.rotation.angle_between(was.rotation)
    };
    rig.steps(480);
    assert!(moved(&rig) < 1e-3, "it stands {} m off", moved(&rig));
    let skin = rig.shovel.hold().skin;
    let lip = rig.world.pose(rig.body).unwrap().transform_point(DVec3::X * 0.14);
    for (part, holds) in [(0.6, true), (1.6, false)] {
        for _ in 0..60 {
            rig.world.apply_force(rig.body, DVec3::Z * (part * skin), lip + rig.up * 0.05);
            rig.steps(1);
        }
        assert_eq!(moved(&rig) < 2e-3, holds, "{part} of {skin} N: {} m", moved(&rig));
    }
}
