//! A hull in the water: §9.1's HYDW-03.

use kn_hydro::{HydroMesh, Water, planing, resist};
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{AddedInertia, BodyDesc, BodyId, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond,
    MetersPerSecondSquared, PascalSeconds,
};

use super::{HullBody, Swell};

/// Standard gravity, m/s².
const G: f64 = 9.80665;
/// Sea water, kg/m³.
const SEA: f64 = 1025.0;

/// Lets the 10 t box, 5 m long, 2 m wide and 2 m tall, go 0.5 m above where it floats in calm sea with the hull
/// `make` gives its body, for `seconds`, and gives its heave period over the swings, their count, the widest swing and
/// the highest point of each swing between its upward crossings.
fn bob(seconds: f64, make: impl FnOnce(BodyId, CubicMeters) -> HullBody) -> (f64, u32, f64, Vec<f64>) {
    let size = DVec3::new(5.0, 2.0, 2.0);
    let draft = 10_000.0 / (SEA * 10.0);
    let rest = 1.0 - draft;
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(10_000.0 / 20.0), ..Material::WOOD };
    let desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::new(DVec3::Y * (rest + 0.5), DQuat::IDENTITY));
    let body = world.add_body(&desc).unwrap();
    let mut hull = make(body, CubicMeters::new(10_000.0 / SEA));
    let dt = world.settings().step.value();
    let (mut t, mut last, mut crossings, mut widest) = (0.0, 0.5, Vec::new(), 0.0_f64);
    let (mut highs, mut high) = (Vec::new(), 0.0_f64);
    while t < seconds {
        assert!(hull.load(&mut world, KilogramsPerCubicMeter::new(SEA), &|_| Meters::new(0.0)));
        world.step();
        t += dt;
        let off = world.pose(body).unwrap().position.y - rest;
        if last < 0.0 && off >= 0.0 {
            crossings.push(t - dt * off / (off - last));
            highs.push(high);
            high = 0.0;
        }
        high = high.max(off);
        widest = widest.max(off.abs());
        last = off;
    }
    let (Some(first), Some(end)) = (crossings.first(), crossings.last()) else { panic!("no swing") };
    let swings = u32::try_from(crossings.len().saturating_sub(1)).unwrap();
    ((end - first) / f64::from(swings), swings, widest, highs)
}

/// HYDW-03: the box carrying 12 t of water in heave (more than itself), let go 0.5 m above where it floats. It bobs
/// at `2π √((m + m_A)/(ρ g A_wp))` = 2.9395 s by hand (Newman 1977 ch. 6; Fossen 2011 §5.1), within 3 % over ten
/// swings, and never swings wider than it started (no damping yet: the radiation memory comes with the waves).
#[test]
fn hydw_03_a_box_heavier_with_its_water_bobs_at_its_heave_period() {
    let added = AddedInertia { mass: DMat3::from_diagonal(DVec3::new(0.0, 12_000.0, 0.0)), ..AddedInertia::NONE };
    let (period, swings, widest, _) =
        bob(32.0, |body, floating| HullBody::new(body, HydroMesh::cuboid(DVec3::new(5.0, 2.0, 2.0)), added, floating));
    let by_hand = 2.0 * core::f64::consts::PI * (22_000.0 / (SEA * G * 10.0)).sqrt();
    assert!((by_hand - 2.9395).abs() < 1e-3, "by hand {by_hand}");
    assert!(swings >= 10 && (period / by_hand - 1.0).abs() < 0.03, "{swings} swings at {period} s");
    assert!(widest <= 0.5 + 1e-3, "swung to {widest}");
}

/// The same box with its added mass and radiation memory from its own sections. At its 0.9756 m draft (`H` = 1.025,
/// `σ` = 1) Lewis's form gives `C_v` = 1.42653 and 11 484.07 kg over its 5 m, 4.3 % under the case's 12 t. Its waves
/// carry its swing away: with the memory filter fitted to its damping curve (`K₀` = 28 631.79, `ω_p` = 1.524 49,
/// `ζ` = 0.486 17), the roots of `(M s² + ρ g A_wp)(s² + 2ζ ω_p s + ω_p²) + K₀ s²` by hand put its heave at 2.5646 s,
/// each swing 0.5404 of the last. It bobs at that period within 3 % and, once the second, slower root has died away
/// (swings four to nine), decays at that rate within 3 %, never wider than it started. The waves it makes leave it
/// lighter at its own frequency than at infinite frequency (Cummins 1962; Newman 1977 ch. 6). Half as dense as water and
/// square, it cannot float upright (`GM` = −0.17 m), and rolls over when its swings have died away: it is read before.
#[test]
fn hydw_03_with_its_added_mass_and_memory_from_its_own_sections() {
    let shell = HydroMesh::cuboid(DVec3::new(5.0, 2.0, 2.0));
    let floating = CubicMeters::new(10_000.0 / SEA);
    let level = kn_hydro::waterline(&shell, floating);
    assert!((level.value() - (10_000.0 / (SEA * 10.0) - 1.0)).abs() < 1e-12, "{}", level.value());
    let heave = kn_hydro::added_mass(&shell, level, 10, KilogramsPerCubicMeter::new(SEA)).mass.y_axis.y;
    assert!((heave - 11_484.071).abs() < 1e-3, "{heave}");
    assert!((heave / 12_000.0 - 1.0).abs() < 0.05);
    let mut carried = 0.0;
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let (period, swings, widest, highs) = bob(25.0, |body, floating| {
        let hull = HullBody::estimated(body, shell, floating, water);
        carried = hull.added.mass.y_axis.y;
        hull
    });
    assert!((carried - heave).abs() < f64::EPSILON * heave, "{carried}");
    assert!(swings >= 6 && (period / 2.5646 - 1.0).abs() < 0.03, "{swings} swings at {period} s");
    let decay = highs.get(8).zip(highs.get(3)).map_or(0.0, |(b, a)| (b / a).powf(0.2));
    assert!((decay / 0.5404 - 1.0).abs() < 0.03, "each swing {decay} of the last, {highs:?}");
    assert!(widest <= 0.5 + 1e-3, "swung to {widest}");
}

/// Froude–Krylov: the box (draft `T` = 0.97561 m, waterplane 10 m²) floating at rest under a 1 cm crest of a 125.7 m
/// swell (`k` = 0.05 rad/m, the water's lift `−g k η`) feels `ρ g A η (1 − k (T + η) e^{−k (T + η)/2})` more than in
/// calm water, to 1e-9, which is linear theory's `ρ g A η e^{−kT}` within 0.1 % (Newman 1977): the crest lifts it
/// less than its height in still water would.
#[test]
fn under_a_crest_the_water_lifts_a_hull_less_than_still_water_would() {
    let size = DVec3::new(5.0, 2.0, 2.0);
    let draft = 10_000.0 / (SEA * 10.0);
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(10_000.0 / 20.0), ..Material::WOOD };
    let pose = Pose::new(DVec3::Y * (1.0 - draft), DQuat::IDENTITY);
    let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, pose)).unwrap();
    let mut hull = HullBody::new(body, HydroMesh::cuboid(size), AddedInertia::NONE, CubicMeters::new(draft * 10.0));
    let rho = KilogramsPerCubicMeter::new(SEA);
    assert!(hull.load(&mut world, rho, &|_| Meters::new(0.0)));
    let calm = hull.last().force.y;
    let (eta, k) = (0.01, 0.05);
    let swell = Swell { lift: -G * k * eta, wavenumber: k, ..Swell::CALM };
    assert!(hull.load_in(&mut world, rho, &|_| Meters::new(eta), swell));
    let more = hull.last().force.y - calm;
    let wet = draft + eta;
    let by_hand = SEA * G * 10.0 * eta * (1.0 - k * wet * (-0.5 * k * wet).exp());
    assert!((more - by_hand).abs() < 1e-9 * by_hand, "{more} against {by_hand}");
    let linear = SEA * G * 10.0 * eta * (-k * draft).exp();
    assert!((more / linear - 1.0).abs() < 1e-3, "{more} against {linear}");
    assert!(more < SEA * G * 10.0 * eta);
}

/// A box of `size` and `mass` afloat on calm sea, its bow up by `pitch`, moving at `velocity`, and its hull.
fn afloat(size: DVec3, mass: f64, (velocity, pitch): (DVec3, f64)) -> (World, HullBody) {
    let volume = size.x * size.y * size.z;
    let material = Material { density: KilogramsPerCubicMeter::new(mass / volume), ..Material::WOOD };
    let draft = mass / (SEA * size.x * size.z);
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let place = Pose::new(DVec3::Y * (0.5 * size.y - draft), DQuat::from_rotation_z(pitch));
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, place);
    desc.velocity = velocity;
    let body = world.add_body(&desc).unwrap();
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let hull = HullBody::estimated(body, HydroMesh::cuboid(size), CubicMeters::new(mass / SEA), water);
    (world, hull)
}

/// The box of HYDW-03 going ahead at 4 m/s while it rises at 0.5 m/s: its transom's section carries 11 484 kg / 5 m of
/// water a metre, so it leaves `U a w` = 4 · 2 297 · 0.5 N behind, 2.5 m aft (Salvesen, Tuck and Faltinsen 1970).
#[test]
fn the_transom_leaves_the_water_it_moved_behind() {
    let level = |_: DVec3| Meters::new(0.0);
    let density = KilogramsPerCubicMeter::new(SEA);
    let (mut world, mut hull) = afloat(DVec3::new(5.0, 2.0, 2.0), 10_000.0, (DVec3::new(4.0, 0.5, 0.0), 0.0));
    let mut closed = HullBody { ends: Default::default(), ..hull.clone() };
    assert!(closed.load(&mut world, density, &level) && hull.load(&mut world, density, &level));
    let (force, moment) = (hull.last().force - closed.last().force, hull.last().moment - closed.last().moment);
    let by_hand = -4.0 * 11_484.0 / 5.0 * 0.5;
    assert!((force.y / by_hand - 1.0).abs() < 1e-3 && force.x.abs() < 1e-9, "{force} against {by_hand}");
    assert!((moment.z / (-2.5 * by_hand) - 1.0).abs() < 1e-3, "{moment}");
}

/// A 10 m, 8 t boat driven at 8 m/s, its bow 0.03 rad down to start, keeps its bow within 6° of level. Without what its transom leaves behind, the
/// Munk moment of the water it carries stands it on its nose.
#[test]
fn a_boat_driven_hard_keeps_its_bow_up() {
    let level = |_: DVec3| Meters::new(0.0);
    let most = |open: bool| {
        let (mut world, mut hull) = afloat(DVec3::new(10.0, 1.8, 3.2), 8_000.0, (DVec3::X * 8.0, -0.03));
        if !open {
            hull.ends = Default::default();
        }
        let mut most = 0.0_f64;
        for _ in 0..240 * 10 {
            assert!(hull.load(&mut world, KilogramsPerCubicMeter::new(SEA), &level));
            let (Some(at), Some((v, _))) = (world.pose(hull.body), world.velocity(hull.body)) else { panic!("gone") };
            world.apply_force(hull.body, DVec3::X * (16_000.0 * (8.0 - v.x)), at.position);
            world.step();
            most = most.max((at.rotation * DVec3::X).y.abs());
        }
        most
    };
    let (open, closed) = (most(true), most(false));
    assert!(open < 0.1 && closed > 0.5, "{open} with its transom's wake, {closed} without");
}

/// HYDW-11: a 1 kg plate, 0.5 m² and 10 mm thick, dropped flat into still water at 5 m/s, its added mass and memory from
/// its own sections. The water it sets moving takes its share of the plate's momentum as it strikes (von Kármán 1929:
/// `m v = (m + m_A) v'`), so it goes on at `5 m / (m + m_A)`, and the plate and its water never hold more energy than the
/// plate brought: 12.5 J and what gravity gives it on its way down. It comes to rest afloat.
#[test]
fn hydw_11_a_light_plate_dropped_flat_gains_nothing() {
    let size = DVec3::new(1.0, 0.01, 0.5);
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(1.0 / 0.005), ..Material::WOOD };
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::new(DVec3::Y * 0.1, DQuat::IDENTITY));
    desc.velocity = DVec3::Y * -5.0;
    let body = world.add_body(&desc).unwrap();
    let floating = CubicMeters::new(1.0 / SEA);
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let mut hull = HullBody::estimated(body, HydroMesh::cuboid(size), floating, water);
    let carried = hull.added.mass.y_axis.y;
    // How fast it was before it met the water, and once all of it that it carries goes with it.
    let (mut most, mut struck, mut going) = (0.0_f64, None, None);
    for _ in 0..240 * 20 {
        let before = world.velocity(body).unwrap().0.y;
        assert!(hull.load(&mut world, water.0, &|_| Meters::new(0.0)));
        world.step();
        let (y, v) = (world.pose(body).unwrap().position.y, world.velocity(body).unwrap().0.y);
        let share = hull.set.mass.y_axis.y;
        if struck.is_none() && share > 0.0 {
            struck = Some(before);
        }
        if going.is_none() && share >= carried {
            going = Some(v);
        }
        most = most.max(0.5 * (1.0 + share) * v * v + G * (y - 0.1));
    }
    let (before, after) = (struck.unwrap(), going.unwrap());
    let (y, v) = (world.pose(body).unwrap().position.y, world.velocity(body).unwrap().0.y);
    println!("carries {carried:.1} kg: {before:.3} m/s to {after:.4}; most {most:.3} J; at {y:.4} m, {v:.2e} m/s");
    assert!((after - before / (1.0 + carried)).abs() < 0.05, "struck at {before}, went on at {after} m/s");
    assert!(most <= 12.5 + 1e-6, "{most} J");
    assert!(v.abs() < 1e-3 && (y - (0.005 - 1.0 / (SEA * 0.5))).abs() < 1e-3, "at {y} m, {v} m/s");
}

/// A 1 m cube of water's own weight let go still, deep in a stream running at 2 m/s: the stream takes it along, and
/// what is left of the difference is `u₀ / (1 + C u₀ t / 2 L)`, 0.2920 m/s after 5 s with a plate's `C` = 1.17 (friction
/// left out by a thousandth of water's viscosity, within 1 % of nothing).
#[test]
fn a_stream_takes_a_body_along_by_its_drag() {
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(1_000.0), ..Material::WOOD };
    let pose = Pose::new(DVec3::Y * -50.0, DQuat::IDENTITY);
    let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), material, pose)).unwrap();
    let mut hull = HullBody::new(body, HydroMesh::cuboid(DVec3::ONE), AddedInertia::NONE, CubicMeters::new(1.0))
        .dragged(PascalSeconds::new(1e-6));
    let swell = Swell { current: DVec3::X * 2.0, ..Swell::CALM };
    for _ in 0..1_200 {
        assert!(hull.load_in(&mut world, KilogramsPerCubicMeter::new(1_000.0), &|_| Meters::new(0.0), swell));
        world.step();
    }
    let left = 2.0 - world.velocity(body).unwrap().0.x;
    let by_hand: f64 = 2.0 / (1.0 + 1.17 * 2.0 * 5.0 / 2.0);
    assert!((by_hand - 0.2920_f64).abs() < 1e-4 && (left / by_hand - 1.0).abs() < 0.02, "{left} against {by_hand}");
}

/// An 8 by 2 by 2 m hull whose last two metres come to a stem, its box's centre `ahead` of its body's.
fn stemmed(ahead: f64) -> HydroMesh {
    let plan = [(-4.0, 1.0), (2.0, 1.0), (4.0, 0.0), (2.0, -1.0), (-4.0, -1.0)];
    let level = |y: f64| plan.map(|(x, z)| DVec3::new(x + ahead, y, z));
    let vertices = [level(-1.0), level(1.0)].concat();
    let mut triangles = Vec::new();
    for i in 0..5 {
        let j = (i + 1) % 5;
        triangles.extend([[i, j, j + 5], [i, j + 5, i + 5]]);
    }
    for i in 1..4 {
        triangles.extend([[0, i + 1, i], [5, i + 5, i + 6]]);
    }
    HydroMesh::new(vertices, triangles).unwrap()
}

/// A 10 t hull pushed along its keel by its own resistance at 3 m/s makes 3 m/s within 3 %, yawing as a hull with no fin does; pushed the same
/// across it, swinging as it goes, a plate's drag on its sides lets it make no more than `√(2 F / ρ C L T)`.
#[test]
fn a_hull_makes_its_resistances_speed_ahead_and_far_less_across() {
    let size = DVec3::new(8.0, 2.0, 2.0);
    let floating = CubicMeters::new(10_000.0 / SEA);
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let mut made = [DVec3::X, DVec3::Z].map(|way| {
        let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
        let material = Material { density: KilogramsPerCubicMeter::new(10_000.0 / 32.0), ..Material::WOOD };
        let draft = floating.value() / 14.0;
        let pose = Pose::new(DVec3::Y * (1.0 - draft), DQuat::IDENTITY);
        let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, pose)).unwrap();
        let mut hull = HullBody::estimated(body, stemmed(0.0), floating, water).keeled(PascalSeconds::new(1.19e-3));
        let particulars = hull.dragged.unwrap().hull.unwrap();
        let w = Water { density: water.0, viscosity: PascalSeconds::new(1.19e-3), gravity: water.1 };
        let at = MetersPerSecond::new(3.0);
        let push = resist::resistance(&particulars, &w, at).value();
        let still = |_: DVec3| Meters::new(0.0);
        for _ in 0..240 * 60 {
            assert!(hull.load(&mut world, water.0, &still));
            let pose = world.pose(body).unwrap();
            world.apply_force(body, pose.rotation * way * push, hull.last().centre);
            world.step();
        }
        let across = (2.0 * push / (SEA * kn_hydro::drag::PLATE * 8.0 * draft)).sqrt();
        println!("{push:.0} N along {way}: {:.3}, a plate's {across:.3} m/s", world.velocity(body).unwrap().0);
        (world.velocity(body).unwrap().0.length(), across)
    });
    let [(ahead, _), (aside, plate)] = &mut made;
    assert!((*ahead / 3.0 - 1.0).abs() < 0.03, "{ahead} m/s");
    assert!(*aside < *plate && *aside > 0.5 * *plate, "{aside} against {plate}");
}

/// A deep-V boat's shell: a prism 8 m long and 2.2 m wide of 20° deadrise, 1.2 m deep, its forefoot rising over its last
/// 3 m, its keel 0.6 m under its centre of mass and its transom 3 m aft of it.
fn deep_v() -> HydroMesh {
    let rise = 1.1 * 0.363_970_234_266_202_4;
    let ring = |x: f64, up: f64, half: f64| {
        [(up, 0.0), (up + rise * half / 1.1, half), (0.6, half), (0.6, -half), (up + rise * half / 1.1, -half)]
            .map(|(y, z)| DVec3::new(x, y, z))
    };
    let rings = [ring(-3.0, -0.6, 1.1), ring(2.0, -0.6, 1.1), ring(4.0, -0.3, 0.7), ring(5.0, 0.2, 0.1)];
    let mut triangles = Vec::new();
    for i in 0..3 {
        for k in 0..5 {
            let (a, b, n) = (5 * i, 5 * (i + 1), (k + 1) % 5);
            triangles.extend([[a + k, b + k, b + n], [a + k, b + n, a + n]]);
        }
    }
    for k in 1..4 {
        triangles.extend([[0, k, k + 1], [15, 16 + k, 15 + k]]);
    }
    HydroMesh::new(rings.concat(), triangles).unwrap()
}

/// A free 3 t deep-V, let go still on a heading of its own and pushed level through its centre of mass, 6 kN for each m/s
/// short of 15 and 12 kN at most: it squats by the stern at its hump, climbs, and within ten seconds runs straight and
/// upright at Savitsky's equilibrium for the speed it makes, its trim within 0.05° of his 3.85° and its resistance, with
/// his whisker spray's, within 1 % of 4.94 kN.
#[test]
fn a_free_boat_climbs_onto_the_plane_at_savitskys_trim() {
    let (density, gravity) = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let water = Water { density, viscosity: PascalSeconds::new(1.19e-3), gravity };
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let inertia = [1_500.0, 12_500.0, 12_500.0].map(KilogramMetersSquared::new);
    let mass = MassProperties { mass: Kilograms::new(3_000.0), inertia, volume: CubicMeters::new(8.0) };
    let place = Pose::new(DVec3::Y * 0.15, DQuat::from_rotation_y(0.8));
    let shape = Shape::cuboid(DVec3::new(4.0, 0.5, 2.0));
    let body = world.add_body(&BodyDesc::dynamic(shape, Material::ALUMINIUM, place).with_mass(mass)).unwrap();
    let floating = CubicMeters::new(3_000.0 / SEA);
    let mut hull = HullBody::estimated(body, deep_v(), floating, (density, gravity)).planing(water.viscosity);
    let bottom = hull.dragged.unwrap().bottom.unwrap().0;
    let (course, mut push, mut least) = (place.rotation * DVec3::X, 0.0, 1.0_f64);
    for _ in 0..240 * 15 {
        assert!(hull.load(&mut world, density, &|_| Meters::new(0.0)));
        let (pose, (v, _)) = (world.pose(body).unwrap(), world.velocity(body).unwrap());
        push = (6_000.0 * (15.0 - v.dot(course))).clamp(0.0, 12_000.0);
        least = least.min((pose.rotation * DVec3::X).y);
        world.apply_force(body, course * push, pose.position);
        world.step();
    }
    let (turned, (v, _)) = (world.pose(body).unwrap().rotation, world.velocity(body).unwrap());
    let speed = MetersPerSecond::new(v.length());
    let run = planing::equilibrium(&bottom.planing, Kilograms::new(3_000.0), Meters::new(3.0), speed, &water).unwrap();
    let trim = (turned * DVec3::X).y.asin();
    let all = (run.resistance + planing::spray(&bottom.planing, run.trim, speed, &water)).value();
    println!(
        "{speed:.2}: trim {:.3}° against {:.3}°, {push:.0} N against {all:.0} N",
        trim.to_degrees(),
        run.trim.to_degrees()
    );
    assert!((trim - run.trim.value()).abs() < 0.05_f64.to_radians() && (push / all - 1.0).abs() < 0.01);
    assert!(least > -0.01 && (turned * DVec3::Z).y.abs() < 1e-3 && v.normalize().dot(course) > 0.999_99);
}

/// The 10 t hull floats 0.70 m deep, so over a bank 0.80 m down it has a hand's breadth to spare. Towed over it at 1 m/s
/// it goes down by Tuck's 28 mm for its sections and passes clear; at 2 m/s it would go down by over a tenth of a metre,
/// and strikes. Over deep water at 2 m/s it does not sink at all.
#[test]
fn a_hull_that_clears_a_bank_slowly_grounds_on_it_fast() {
    let floating = CubicMeters::new(10_000.0 / SEA);
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let tow = |speed: f64, depth: f64| {
        let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
        let material = Material { density: KilogramsPerCubicMeter::new(10_000.0 / 32.0), ..Material::WOOD };
        let rest = 1.0 - floating.value() / 14.0;
        let place = Pose::new(DVec3::Y * rest, DQuat::IDENTITY);
        let shape = Shape::cuboid(DVec3::new(8.0, 2.0, 2.0));
        let body = world.add_body(&BodyDesc::dynamic(shape, material, place)).unwrap();
        // 100 m under where the water is deep.
        let bank = Pose::at(DVec3::Y * (-depth.min(100.0) - 0.5));
        let slab = Shape::cuboid(DVec3::new(400.0, 1.0, 40.0));
        let bank = world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, bank)).unwrap();
        // Its weight under its buoyancy, 0.48 m aft of the box's middle by the stem it lacks, so it floats level.
        let shell = stemmed(6.667 / 14.0);
        let mut hull = HullBody::estimated(body, shell, floating, water).keeled(PascalSeconds::new(1.19e-3));
        let (mut sunk, mut steps, mut struck) = (0.0, 0.0, false);
        // Before it can roll over: as high as it is wide, it is not stable for long.
        for step in 0..240 * 12 {
            let swell = Swell { depth, ..Swell::CALM };
            assert!(hull.load_in(&mut world, water.0, &|_| Meters::new(0.0), swell));
            let pose = world.pose(body).unwrap();
            let push = 20_000.0 * (speed - world.velocity(body).unwrap().0.x);
            world.apply_force(body, DVec3::X * push, hull.last().centre + pose.rotation * DVec3::X * 6.0);
            world.step();
            struck |= world.deepest_overlap_among(&[body, bank]).is_some();
            if step >= 240 * 8 {
                (sunk, steps) = (sunk + rest - world.pose(body).unwrap().position.y, steps + 1.0);
            }
        }
        (sunk / steps, struck, hull.dragged.unwrap().squat)
    };
    let (slow, struck, squat) = tow(1.0, 0.8);
    let w = Water { density: water.0, viscosity: PascalSeconds::new(1.19e-3), gravity: water.1 };
    let by_hand = |v: f64| -squat.load(&w, Meters::new(0.8), MetersPerSecond::new(v))[0] / (SEA * G * 14.0);
    let (fast, hit, _) = tow(2.0, 0.8);
    let (deep, _, _) = tow(2.0, f64::INFINITY);
    println!("{slow:.4} of {:.4}, {struck}; {fast:.4} of {:.4}, {hit}; {deep:.4} m", by_hand(1.0), by_hand(2.0));
    assert!((slow / by_hand(1.0) - 1.0).abs() < 0.03 && !struck, "{slow}");
    assert!(by_hand(2.0) > 0.1 && hit);
    assert!(deep.abs() < 2e-3, "{deep}");
}

/// Under a sloping sea (swell 125.7 m long, `k` = 0.05 rad/m, its slope 0.03) the box is pushed down the slope by linear theory's
/// `ρ g V s e^{−k T/2}`, less than the surface's own `ρ g V s`: its pressure's slope falls with depth.
#[test]
fn a_swells_slope_pushes_a_hull_by_what_is_left_of_it_down_there() {
    let (mut world, mut hull) = afloat(DVec3::new(5.0, 2.0, 2.0), 10_000.0, (DVec3::ZERO, 0.0));
    hull.added = AddedInertia::NONE;
    let (k, slope) = (0.05, 0.03);
    let swell = Swell { wavenumber: k, ..Swell::CALM };
    let rho = KilogramsPerCubicMeter::new(SEA);
    assert!(hull.load_in(&mut world, rho, &|p| Meters::new(slope * p.x), swell));
    let push = -hull.last().force.x;
    let draft = 10_000.0 / (SEA * 10.0);
    let by_hand = 10_000.0 * G * slope * (-0.5 * k * draft).exp();
    assert!((push / by_hand - 1.0).abs() < 2e-3, "{push} against {by_hand}");
}

/// A box as heavy as the water it displaces, wholly under and carrying its own strips' water, goes as the water round it goes: heaved by
/// a swell's 1.2 m/s² at 0.8 rad/s, and carried round by a stream it lies askew in without being turned (`ρ V + M_A` on the water's
/// acceleration and no Munk moment: Newman 1977). Taken by its own motion alone it would heave by less than half that.
#[test]
fn a_body_as_heavy_as_water_goes_just_as_the_water_does() {
    let size = DVec3::new(5.0, 1.0, 1.0);
    let mass = SEA * 5.0;
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(mass / 5.0), ..Material::WOOD };
    let (accel, omega) = (1.2, 0.8);
    let flow = DVec3::new(2.0, 0.0, 0.0);
    let pose = Pose::new(DVec3::ZERO, DQuat::from_rotation_y(0.5));
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, pose);
    desc.velocity = flow;
    let body = world.add_body(&desc).unwrap();
    let mut hull = HullBody::estimated(body, HydroMesh::cuboid(size), CubicMeters::new(2.5), water);
    hull.radiation = kn_hydro::Radiation::NONE;
    let dt = world.settings().step.value();
    let mut t = 0.0;
    while t < core::f64::consts::PI / omega {
        // `y = a (1 − cos ωt)/ω²`, from rest.
        let phase = omega * (t + 0.5 * dt);
        let orbit = DVec3::Y * (accel / omega * phase.sin());
        let swell = Swell { lift: accel * phase.cos(), orbit, current: flow, ..Swell::CALM };
        assert!(hull.load_in(&mut world, water.0, &|_| Meters::new(50.0), swell));
        world.step();
        t += dt;
    }
    let pose = world.pose(body).unwrap();
    let heave = accel / (omega * omega) * (1.0 - (omega * t).cos());
    let yaw = pose.rotation.mul_vec3(DVec3::X);
    println!("{:?} against {heave}, heading {yaw:?}", pose.position);
    assert!((pose.position.y / heave - 1.0).abs() < 0.01, "{} against {heave}", pose.position.y);
    assert!((pose.position.x / (2.0 * t) - 1.0).abs() < 1e-3 && pose.position.z.abs() < 0.02, "{:?}", pose.position);
    assert!((yaw.z + 0.5_f64.sin()).abs() < 1e-3, "{yaw:?}");
}

/// A thin rod as heavy as the water it displaces, wholly under a wave along it: the water at one end goes up as that at the other goes
/// down, and the rod turns just as the water along it does (`(I + A₅₅) θ̈ = (ρ V L²/12 + A₅₅) ω̇`, both sides one by strip theory).
/// Answering to its middle's water alone it would not turn at all.
#[test]
fn a_rod_as_heavy_as_water_turns_as_the_water_along_it() {
    let size = DVec3::new(8.0, 0.2, 0.2);
    let volume = size.x * size.y * size.z;
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
    let material = Material { density: water.0, ..Material::WOOD };
    let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, Pose::IDENTITY)).unwrap();
    let mut hull = HullBody::estimated(body, HydroMesh::cuboid(size), CubicMeters::new(0.5 * volume), water);
    hull.radiation = kn_hydro::Radiation::NONE;
    // The water's vertical acceleration differs by `g cos ωt` a metre along it.
    let (gathers, omega) = (0.12, 1.5);
    let dt = world.settings().step.value();
    let mut t = 0.0;
    while t < core::f64::consts::PI / omega {
        let phase = omega * (t + 0.5 * dt);
        let swell = Swell {
            lifts: DVec3::X * (gathers * phase.cos()),
            turns: DVec3::Z * (gathers / omega * phase.sin()),
            ..Swell::CALM
        };
        assert!(hull.load_in(&mut world, water.0, &|_| Meters::new(50.0), swell));
        world.step();
        t += dt;
    }
    let turned = gathers / (omega * omega) * (1.0 - (omega * t).cos());
    let ahead = world.pose(body).unwrap().rotation * DVec3::X;
    println!("{ahead:?} against {turned}");
    assert!((ahead.y.asin() / turned - 1.0).abs() < 0.01, "{ahead:?}");
}

/// Under a wave as long as itself, 0.2 m up and down, its middle where the wave crosses still water, a barge 20 m long and 1 m deep is
/// pitched by linear theory's pressure on its bottom and its ends, worked out by hand: `ρ g a e^{−kT} B ∫ x sin kx dx`, and
/// nothing on its ends, where the wave crosses still water too. The surface's height alone would give it 1.37 times that.
#[test]
fn a_wave_as_long_as_a_barge_pitches_it_by_its_pressure_down_there() {
    let (length, beam, draft) = (20.0, 4.0, 1.0);
    let volume = length * beam * draft;
    let (mut world, hull) = afloat(DVec3::new(length, 2.0, beam), SEA * volume, (DVec3::ZERO, 0.0));
    // Its sides and its bottom in forty lengths, to lie in the wave.
    let ring = |i: usize| {
        let x = length * (f64::from(u32::try_from(i).unwrap()) / 40.0 - 0.5);
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(y, z)| DVec3::new(x, y, 0.5 * beam * z))
    };
    let vertices = (0..=40).flat_map(ring).collect();
    let mut triangles = vec![[0, 2, 1], [0, 3, 2], [160, 161, 162], [160, 162, 163]];
    for i in 0..40 {
        for (j, k) in [(0, 1), (1, 2), (2, 3), (3, 0)].map(|(j, k)| (4 * i + j, 4 * i + k)) {
            triangles.extend([[j, k + 4, j + 4], [j, k, k + 4]]);
        }
    }
    let shell = HydroMesh::new(vertices, triangles).unwrap();
    assert!((shell.volume().value() / (2.0 * volume) - 1.0).abs() < 1e-9, "{:?}", shell.volume());
    let mut hull = HullBody::new(hull.body, shell, AddedInertia::NONE, CubicMeters::new(volume));
    let (k, a) = (2.0 * core::f64::consts::PI / length, 0.1);
    let swell = Swell::under(&hull, &world, k, |p| (-G * k * a * (k * p.x).sin(), DVec3::ZERO));
    let rho = KilogramsPerCubicMeter::new(SEA);
    assert!(hull.load_in(&mut world, rho, &|p| Meters::new(a * (k * p.x).sin()), swell));
    let pitch = hull.last().moment.z;
    // `∫ x sin kx dx` over one wave is `L²/2π`.
    let by_hand = SEA * G * a * (-k * draft).exp() * beam * length * length / (2.0 * core::f64::consts::PI);
    println!("{pitch:.0} against {by_hand:.0} N·m");
    assert!((pitch / by_hand - 1.0).abs() < 0.05, "{pitch} against {by_hand}");
}

/// The mean of a wave over a hull: one as long as the hull itself carries it nowhere, one ten times as long as at its middle.
#[test]
fn waves_shorter_than_a_hull_carry_it_nowhere() {
    let (world, hull) = afloat(DVec3::new(10.0, 2.0, 3.0), 20_000.0, (DVec3::ZERO, 0.0));
    let felt = |length: f64| {
        let k = 2.0 * core::f64::consts::PI / length;
        Swell::under(&hull, &world, k, |p| ((k * p.x).cos(), DVec3::X * (k * p.x).cos()))
    };
    let mean = |length: f64| (core::f64::consts::PI * 10.0 / length).sin() / (core::f64::consts::PI * 10.0 / length);
    for length in [10.0, 25.0, 100.0] {
        let by = felt(length);
        println!("{length} m: {} against {}", by.lift, mean(length));
        assert!((by.lift - mean(length)).abs() < 0.15 && (by.orbit.x - by.lift).abs() < 1e-12);
    }
}

/// A barge 10 m by 4 m, 0.976 m deep, pushed to and fro sideways through its middle once it has settled to it. By hand its sway `z` and its heel
/// `φ` go by `(−ω² (M + A) + jω K(jω) + C) x = F`, `K` its filters' response at the height they act: its sway does within 0.5 %, and its roll, on which the swings
/// it was started with live long, within 5 %.
#[test]
fn pushed_to_and_fro_a_barge_makes_waves_sideways() {
    let (size, mass) = (DVec3::new(10.0, 2.0, 4.0), 40_000.0);
    let water = KilogramsPerCubicMeter::new(SEA);
    for omega in [0.8, 2.2, 4.0_f64] {
        let (mut world, mut hull) = afloat(size, mass, (DVec3::ZERO, 0.0));
        let force = 2_000.0;
        let step = world.settings().step.value();
        let mut most = [[f64::MAX, f64::MIN]; 2];
        let (steps, from) = (240 * 60, 240 * 45);
        for i in 0..steps {
            assert!(hull.load(&mut world, water, &|_| Meters::new(0.0)));
            let pose = world.pose(hull.body).unwrap();
            let push = force * (omega * step * (f64::from(i) + 0.5)).sin() * (f64::from(i) / 4_800.0).min(1.0);
            world.apply_force(hull.body, DVec3::Z * push, pose.position);
            world.step();
            if i >= from {
                let (v, w) = world.velocity(hull.body).unwrap();
                most = [(most[0], v.z), (most[1], w.x)].map(|([low, high], v)| [low.min(v), high.max(v)]);
            }
        }
        let most = most.map(|[low, high]| 0.5 * (high - low));
        // By hand, in speeds: `(jω M + K + C/(jω)) v = F`.
        let waves = hull.radiation;
        let j = |re: f64, im: f64| kn_math::Complex::new(re, im);
        let ((s, sm), (r, rm)) = (waves.sway.response(omega), waves.roll.response(omega));
        let (added, up) = (&hull.added, waves.sways[1]);
        let draft = mass / (SEA * 40.0);
        let stiff = SEA * G * 40.0 * draft * (16.0 / (12.0 * draft) + 0.5 * draft - 1.0);
        let aa = j(s, sm + omega * (mass + added.mass.z_axis.z));
        let ab = j(s * up, sm * up + omega * added.coupling.x_axis.z);
        let inertia = mass * 20.0 / 12.0 + added.inertia.x_axis.x;
        let bb = j(s * up * up + r, sm * up * up + rm + omega * inertia - stiff / omega);
        let whole = aa * bb - ab * ab;
        let hand = [(bb / whole).abs() * force, (ab / whole).abs() * force];
        println!("{omega} rad/s: {most:?} against {hand:?}; {} {}", hull.added.mass.z_axis.z, hull.late.mass.z_axis.z);
        let [sway, roll] = [0, 1].map(|i| most[i] / hand[i] - 1.0);
        assert!(sway.abs() < 0.005 && roll.abs() < 0.05, "{omega}: {most:?} against {hand:?}");
    }
}

/// Two flat hulls that gained from their own waves, on still water: one that falls 0.9 m on its corner, which the memory of its
/// fall threw up again (§1363), and one going ahead and aside at 1.9 m/s, whose bow the wave it climbed lifted until it stood
/// on its side (§1361). Neither ever has more than it began with, but for a fiftieth.
#[test]
fn flat_hulls_gain_nothing_from_their_own_waves() {
    let falls = (DVec3::new(1.61, 0.07, 0.23), 3.94, 0.9, DVec3::ZERO, DVec3::new(-0.4, -0.6, -0.15));
    let runs = (DVec3::new(4.27, 0.3, 0.89), 112.0, 0.12, DVec3::new(1.6, 0.0, 1.0), DVec3::new(0.08, 0.0, 0.05));
    for (size, mass, high, velocity, tilt) in [falls, runs] {
        let mut world = World::new(Settings { gravity: DVec3::Y * -G, ..Settings::default() });
        let density = KilogramsPerCubicMeter::new(mass / (size.x * size.y * size.z));
        let material = Material { density, ..Material::WOOD };
        let pose = Pose::new(DVec3::Y * high, DQuat::from_scaled_axis(tilt));
        let desc = BodyDesc { velocity, ..BodyDesc::dynamic(Shape::cuboid(size), material, pose) };
        let body = world.add_body(&desc).unwrap();
        let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
        let to = size / DVec3::new(8.0, 2.0, 2.0);
        let corners: Vec<DVec3> = stemmed(0.0).triangles().flatten().map(|v| v * to).collect();
        let faces = (0..corners.len() / 3).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect();
        let shell = HydroMesh::new(corners, faces).unwrap();
        let mut hull = HullBody::estimated(body, shell.clone(), CubicMeters::new(mass / SEA), water)
            .keeled(PascalSeconds::new(1.2e-3));
        // Its motion's energy with the water it carries, its height's, and that of the water it has lifted.
        let weigh = |world: &World| {
            let pose = world.pose(body).unwrap();
            let placed = (pose.position, pose.rotation);
            let wet = kn_hydro::wet(&shell, placed, water, &|_| Meters::new(0.0), DVec3::ZERO);
            world.kinetic_energy().value() + G * (mass * pose.position.y - SEA * wet.volume.value() * wet.centre.y)
        };
        let mut had = None;
        for step in 0..240 * 10 {
            assert!(hull.load(&mut world, water.0, &|_| Meters::new(0.0)));
            world.step();
            let now = weigh(&world);
            let had = *had.get_or_insert(now);
            let scale = 0.5 * mass * velocity.length_squared() + mass * G * (high + size.y);
            assert!(now <= had + 0.02 * scale, "{size} at step {step}: {now} J, {had} at first");
        }
    }
}
