//! Series rows (`ExternalKind::Series`; `kn-constraint`'s `series.rs`): a tangential contact's carcass spring and
//! damper in series with its tread's damper, bounded, and two sharing a friction ellipse, each against its hand
//! calculation on a free 0.2 m steel cube (62.8 kg) carrying the rows through its centre.

use kn_math::DVec3;

use crate::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};

/// A world with `gravity` and one free cube at rest at 5 m up, moving at `velocity`: the world, the cube and its mass.
fn cube(gravity: DVec3, velocity: DVec3) -> (World, BodyId, f64) {
    let mut w = World::new(Settings { gravity, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let m = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * 5.0));
    desc.velocity = velocity;
    let body = w.add_body(&desc).unwrap();
    (w, body, m)
}

/// A row on the cube along `axis` through its centre.
fn on(w: &mut World, body: BodyId, axis: DVec3, kind: ExternalKind) -> ExternalRowId {
    let point = w.pose(body).unwrap().position;
    w.add_external_row(&[RowSide::Body { body, force: axis, point, moment: DVec3::ZERO }], kind).unwrap()
}

/// A series row of carcass `k` and a critical damper for the cube's mass `m`, its tread stuck, capped at `cap`.
fn carcass(k: f64, m: f64, cap: f64) -> ExternalKind {
    ExternalKind::Series { stiffness: k, damping: 2.0 * (k * m).sqrt(), deflection: 0.0, tread: 0.0, drift: 0.0, cap }
}

/// The tread's damper alone (no carcass: a rail wheel's creep, `c = G a b C₁₁ / V`) of `c` = `25 m / h` slows the cube
/// by backward Euler, `v₁ = v₀ / (1 + h c / m)` a step, its force `−c v₁`, never overshooting. To 1e-9.
#[test]
fn a_tread_damper_alone_slows_by_backward_euler() {
    let (mut w, body, m) = cube(DVec3::ZERO, DVec3::X * 3.0);
    let h = w.settings().step.value();
    let c = 25.0 * m / h;
    let kind =
        ExternalKind::Series { stiffness: 0.0, damping: 0.0, deflection: 0.0, tread: 1.0 / c, drift: 0.0, cap: 1e12 };
    let row = on(&mut w, body, DVec3::X, kind);
    let mut v = 3.0;
    for k in 0..5 {
        w.step();
        v /= 1.0 + h * c / m;
        let now = w.velocity(body).unwrap().0.x;
        assert!((now - v).abs() < 1e-9, "step {k}: {now} against {v}");
        let force = w.external_row_force(row).unwrap();
        assert!((force + c * v).abs() < 1e-9 * c, "step {k}: {force} against {}", -c * v);
    }
}

/// The carcass alone (the tread stuck) holds the cube under its weight: after 2 s its force is `m g`, its deflection
/// `−m g / k`, and the cube stands still, not creeping; with a tread damper of compliance `τ` in series it creeps at
/// the tread's steady slip, `−m g τ` (`τ` 1e-4, so 0.062 m/s, above the sleep speed: at 1e-6 the cube fell asleep
/// creeping 0.6 mm/s). To 1e-9.
#[test]
fn a_carcass_holds_without_creep_and_a_tread_creeps_at_its_slip() {
    for tau in [0.0, 1e-4] {
        let (mut w, body, m) = cube(DVec3::Y * -9.81, DVec3::ZERO);
        let g = 9.81;
        let k = 1e6;
        let ExternalKind::Series { stiffness, damping, deflection, cap, .. } = carcass(k, m, 1e9) else { return };
        let kind = ExternalKind::Series { stiffness, damping, deflection, tread: tau, drift: 0.0, cap };
        let row = on(&mut w, body, DVec3::Y, kind);
        for _ in 0..480 {
            w.step();
        }
        let force = w.external_row_force(row).unwrap();
        assert!((force - m * g).abs() < 1e-9 * m * g, "τ {tau}: force {force} against {}", m * g);
        let bend = w.external_row_position(row).unwrap();
        assert!((bend + m * g / k).abs() < 1e-9, "τ {tau}: deflection {bend} against {}", -m * g / k);
        let speed = w.velocity(body).unwrap().0.y;
        assert!((speed + m * g * tau).abs() < 1e-9, "τ {tau}: rate {speed} against {}", -m * g * tau);
        if tau == 0.0 {
            let before = w.pose(body).unwrap().position.y;
            for _ in 0..240 {
                w.step();
            }
            let after = w.pose(body).unwrap().position.y;
            assert!((after - before).abs() < 1e-12, "crept {} m in 1 s", after - before);
        }
    }
}

/// Pushed past its cap `C` by a steady `P` = `2 C`, the cube slips: the row carries `−C` and the cube gains
/// `h (P − C) / m` a step. To 1e-9.
#[test]
fn a_series_row_slips_at_its_cap() {
    let (mut w, body, m) = cube(DVec3::ZERO, DVec3::ZERO);
    let h = w.settings().step.value();
    let cap = 400.0;
    let row = on(&mut w, body, DVec3::X, carcass(1e6, m, cap));
    let push = 2.0 * cap;
    let mut last = 0.0;
    for k in 0..240 {
        let at = w.pose(body).unwrap().position;
        w.apply_force(body, DVec3::X * push, at);
        w.step();
        let v = w.velocity(body).unwrap().0.x;
        if k >= 120 {
            let force = w.external_row_force(row).unwrap();
            assert!((force + cap).abs() < 1e-9 * cap, "step {k}: {force} against {}", -cap);
            let gain = v - last;
            let want = h * (push - cap) / m;
            assert!((gain - want).abs() < 1e-9, "step {k}: gained {gain} against {want}");
        }
        last = v;
    }
}

/// Two paired rows, along x (cap `a`) and z (cap `b`), pushed past what the ellipse holds: the forces lie on the
/// ellipse `(F_x / a)² + (F_z / b)² = 1`, not on the box's corner (where it would read 2); and for equal caps pushed
/// along the diagonal they oppose the push, each `−a / √2`. To 1e-9.
#[test]
fn paired_rows_share_one_friction_ellipse() {
    for (a, b, push) in
        [(400.0, 400.0, DVec3::new(1000.0, 0.0, 1000.0)), (600.0, 300.0, DVec3::new(1500.0, 0.0, 400.0))]
    {
        let (mut w, body, m) = cube(DVec3::ZERO, DVec3::ZERO);
        let x = on(&mut w, body, DVec3::X, carcass(1e6, m, a));
        let z = on(&mut w, body, DVec3::Z, carcass(1e6, m, b));
        assert!(w.pair_external_rows(x, z));
        for _ in 0..240 {
            let at = w.pose(body).unwrap().position;
            w.apply_force(body, push, at);
            w.step();
        }
        let (fx, fz) = (w.external_row_force(x).unwrap(), w.external_row_force(z).unwrap());
        let n = (fx / a).powi(2) + (fz / b).powi(2);
        assert!((n - 1.0).abs() < 1e-9, "caps {a}, {b}: forces {fx}, {fz} at {n} of the ellipse");
        if a == b {
            let each = -a / 2.0_f64.sqrt();
            assert!((fx - each).abs() < 1e-9 * a && (fz - each).abs() < 1e-9 * a, "{fx}, {fz} against {each}");
        }
    }
}

/// Only two distinct series rows pair: a row with itself, or with a row of another kind, is refused and counted.
#[test]
fn only_two_series_rows_pair() {
    let (mut w, body, m) = cube(DVec3::ZERO, DVec3::ZERO);
    let x = on(&mut w, body, DVec3::X, carcass(1e6, m, 100.0));
    let other = on(&mut w, body, DVec3::Z, ExternalKind::OneWay { rate: 0.0 });
    let refused = w.refused();
    assert!(!w.pair_external_rows(x, x));
    assert!(!w.pair_external_rows(x, other));
    assert_eq!(w.refused(), refused + 2);
}

/// A braked car on a 20° slope (gravity tilted, as its slope's frame sees it) held by its tyres' series rows alone,
/// as `tyres-tracks-rail.md` §3.2 has it: a 1 t chassis on four 20 kg wheels hinged to it, each wheel's brake a
/// bounded row on its hinge, its tyre a compliant normal row and a paired longitudinal and lateral series row through
/// its contact point (the carcass 100 kN/m, critically damped for a quarter of the car, the tread stuck at rest, the
/// caps 0.9 of its share of the weight). The world, the chassis, the brakes, the longitudinal tyre rows and the pull
/// down the slope.
fn braked_car() -> (World, BodyId, Vec<ExternalRowId>, Vec<ExternalRowId>, f64) {
    let slope = 20f64.to_radians();
    let g = 9.81;
    let mut w =
        World::new(Settings { gravity: DVec3::new(-g * slope.sin(), -g * slope.cos(), 0.0), ..Settings::default() });
    let steel = |kg: f64, size: DVec3| Material {
        density: kn_units::KilogramsPerCubicMeter::new(kg / (size.x * size.y * size.z)),
        ..Material::STEEL
    };
    let (body, wheel, r) = (DVec3::new(4.0, 0.5, 1.6), DVec3::splat(0.3), 0.3);
    let (mass, wheel_mass) = (1000.0, 20.0);
    let chassis =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(body), steel(mass, body), Pose::at(DVec3::Y * 1.0))).unwrap();
    let weight = (mass + 4.0 * wheel_mass) * g * slope.cos() / 4.0;
    let k = 1e5;
    let quarter = (mass + 4.0 * wheel_mass) / 4.0;
    let (mut tyres, mut brakes) = (Vec::new(), Vec::new());
    for (x, z) in [(-1.4, -1.1), (-1.4, 1.1), (1.4, -1.1), (1.4, 1.1)] {
        let at = DVec3::new(x, r, z);
        let hub = w.add_body(&BodyDesc::dynamic(Shape::cuboid(wheel), steel(wheel_mass, wheel), Pose::at(at))).unwrap();
        let d = super::joint_here(&w, crate::JointKind::Hinge { limits: None }, chassis, hub, at, DVec3::Z);
        let joint = w.add_joint(chassis, hub, &d).unwrap();
        brakes.push(w.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], brake(1e6)).unwrap());
        let contact = at - DVec3::Y * r;
        let side = |force: DVec3| [RowSide::Body { body: hub, force, point: contact, moment: DVec3::ZERO }];
        let normal = ExternalKind::Compliant {
            stiffness: 2e5,
            damping: 2.0 * (2e5 * quarter).sqrt(),
            position: 0.0,
            least: 0.0,
            most: f64::INFINITY,
        };
        w.add_external_row(&side(DVec3::Y), normal).unwrap();
        let tread = carcass(k, quarter, 0.9 * weight);
        let along = w.add_external_row(&side(DVec3::X), tread).unwrap();
        let across = w.add_external_row(&side(DVec3::Z), tread).unwrap();
        assert!(w.pair_external_rows(along, across));
        tyres.push(along);
    }
    let pull = (mass + 4.0 * wheel_mass) * g * slope.sin();
    (w, chassis, brakes, tyres, pull)
}

/// A brake of `cap` holding its wheel still.
fn brake(cap: f64) -> ExternalKind {
    ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }
}

/// The braked car of [`braked_car`] settles and then holds, creeping less than 1 µm in 10 s (the design's prototype,
/// on cold Gauss-Seidel sweeps, crept 3.8 m in 60 s): the brake and the tread rows meet on the wheel's small inertia,
/// so they are solved together, exactly, in the tree's block. Its brakes are set again each step, as a vehicle's
/// controller sets them, and it is kept awake (`World::wake`): the hold is the solver's, not sleep's.
#[test]
fn a_braked_car_holds_on_a_slope_without_creep() {
    let (mut w, chassis, brakes, tyres, pull) = braked_car();
    let step = |w: &mut World| {
        for &b in &brakes {
            assert!(w.set_external_row(b, brake(1e6)));
        }
        w.wake(chassis);
        w.step();
    };
    for _ in 0..480 {
        step(&mut w);
    }
    let held: f64 = tyres.iter().map(|&t| w.external_row_force(t).unwrap()).sum();
    assert!((held - pull).abs() < 1e-6 * pull, "the tyres hold {held} N against {pull} N");
    let before = w.pose(chassis).unwrap().position;
    for _ in 0..2400 {
        step(&mut w);
    }
    let crept = w.pose(chassis).unwrap().position - before;
    assert!(crept.length() < 1e-6, "crept {crept:?} in 10 s");
}

/// The braked car of [`braked_car`] with its brakes set again unchanged every step (`tyres-tracks-rail.md` §4.2, step
/// 6): settled, it is still, so it falls asleep within 4 s, its tyre rows' rates then exactly zero; it stays asleep,
/// and where it is, through 60 s of the same brakes. Its brakes let go (a cap of zero) wake it in the same call, and it
/// moves off down the slope (−x), more than 0.1 m in 2 s, fifty times the sleep range (its tyre rows here stay on the
/// points of the rims they were set through, so it does not roll freely as a tyre's patch rows, set again each step,
/// would let it). A row set again unchanged kept every such car awake forever (`decisions.md` §25).
#[test]
fn a_braked_car_falls_asleep_on_its_tyres_and_wakes_when_its_brakes_let_go() {
    let (mut w, chassis, brakes, tyres, _) = braked_car();
    let set = |w: &mut World, cap: f64| {
        for &b in &brakes {
            assert!(w.set_external_row(b, brake(cap)));
        }
    };
    let mut slept = None;
    for n in 0..960 {
        set(&mut w, 1e6);
        w.step();
        if slept.is_none() && w.is_asleep(chassis) {
            slept = Some(n);
        }
    }
    assert!(slept.is_some(), "the parked car never fell asleep in 4 s");
    let rates: Vec<f64> = tyres.iter().map(|&t| w.external_row_rate(t).unwrap()).collect();
    assert!(rates.iter().all(|&r| r == 0.0), "asleep, its tyre rows move at {rates:?}");
    let parked = w.pose(chassis).unwrap().position;
    for n in 0..14_400 {
        set(&mut w, 1e6);
        w.step();
        assert!(w.is_asleep(chassis), "the same brakes woke the car at step {n}");
    }
    assert_eq!(w.pose(chassis).unwrap().position, parked, "asleep, the car moved");
    set(&mut w, 0.0);
    assert!(!w.is_asleep(chassis), "letting the brakes go did not wake the car");
    for _ in 0..480 {
        set(&mut w, 0.0);
        w.step();
    }
    let rolled = parked.x - w.pose(chassis).unwrap().position.x;
    assert!(rolled > 0.1, "with its brakes let go the car moved {rolled} m down the slope in 2 s");
}

/// Three sliding contacts on one body: a 2 × 0.4 × 2 m steel slab with no gravity, moving at 1 m/s along `x` and
/// turning at 2 rad/s about `y`, held at three points of its underside's plane by stiff series pairs, each capped at
/// 50 N. Every contact slides, so each pair's force is Coulomb's, `−50 û` against its point's slip `u = v + ω × r`,
/// whatever the others do (maximum dissipation: Moreau 1988; Stewart, *SIAM Review* 42(1), 2000). The first step's
/// change of the slab's velocity and turn is `h ΣF / m` and `h ΣM / I` with the slips at the step's end (backward
/// Euler), found here by fixed-point iteration on the hand calculation. To 1e-6 of the change.
#[test]
fn sliding_contacts_on_one_body_each_oppose_their_own_slip() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::new(2.0, 0.4, 2.0));
    let props = crate::MassProperties::of(&shape, &Material::STEEL);
    let (m, iy) = (props.mass.value(), props.inertia[1].value());
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::ZERO));
    let (v0, w0) = (DVec3::X, DVec3::Y * 2.0);
    desc.velocity = v0;
    desc.angular_velocity = w0;
    let body = w.add_body(&desc).unwrap();
    let points = [DVec3::new(0.5, 0.0, 0.3), DVec3::new(-0.4, 0.0, 0.5), DVec3::new(-0.2, 0.0, -0.6)];
    let cap = 50.0;
    let kind = ExternalKind::Series { stiffness: 1e9, damping: 0.0, deflection: 0.0, tread: 0.0, drift: 0.0, cap };
    for p in points {
        let side = |axis: DVec3| [RowSide::Body { body, force: axis, point: p, moment: DVec3::ZERO }];
        let a = w.add_external_row(&side(DVec3::X), kind).unwrap();
        let b = w.add_external_row(&side(DVec3::Z), kind).unwrap();
        assert!(w.pair_external_rows(a, b));
    }
    let h = w.settings().step.value();
    // Backward Euler: the forces oppose the slips at the step's end, which they make.
    let (mut v1, mut w1) = (v0, w0);
    for _ in 0..200 {
        let (mut f, mut t) = (DVec3::ZERO, DVec3::ZERO);
        for r in points {
            let u = v1 + w1.cross(r);
            let force = -u.normalize() * cap;
            f += force;
            t += r.cross(force);
        }
        v1 = v0 + f * (h / m);
        w1 = w0 + DVec3::Y * (t.y * h / iy);
    }
    w.step();
    let (v, spin) = w.velocity(body).unwrap();
    let (dv, dw) = (v - v0, spin.y - w0.y);
    let (hv, hw) = (v1 - v0, w1.y - w0.y);
    assert!((dv - hv).length() < 1e-6 * hv.length(), "Δv {dv} against {hv}");
    assert!((dw - hw).abs() < 1e-6 * hw.abs(), "Δω {dw} against {hw}");
}

/// A row that may hold nothing holds no carcass bent either: a cube that drifts off with its cap at nothing leaves the carcass
/// straight, its damper letting go of the bend it had, `u₁ = c u₀ / (h k + c)` a step, on either solver. Carried on by the
/// rim's travel as a tread that holds, it stood bent by all the way that the cube had gone, and pushed it that way as soon as it had
/// grip again.
#[test]
fn a_row_without_a_grip_lets_its_carcass_go() {
    for machine in [false, true] {
        let (mut w, body, m) = cube(DVec3::ZERO, DVec3::X * 3.0);
        w.set_machine_solver(machine);
        let (h, k) = (w.settings().step.value(), 1e5);
        let c = 2.0 * (k * m).sqrt();
        let bent = |deflection: f64, cap: f64| ExternalKind::Series {
            stiffness: k,
            damping: c,
            deflection,
            tread: 0.0,
            drift: 0.0,
            cap,
        };
        let row = on(&mut w, body, DVec3::X, bent(0.01, 0.0));
        let mut want = 0.01;
        for step in 0..60 {
            w.step();
            want *= c / (h * k + c);
            let at = w.external_row_position(row).unwrap();
            assert!((at - want).abs() < 1e-3 * 0.01, "machine {machine}, step {step}: {at} against {want}");
        }
        assert!((w.velocity(body).unwrap().0.x - 3.0).abs() < 1e-12, "machine {machine}");
    }
}

/// A cube on a slope with a grip of `μ` 0.5 of the load it stands with, its cap found in the solve (`World::tie_friction`): it
/// holds at `tan θ` 0.45, and past 0.5 slides at `g (sin θ − μ cos θ)`, to the first step's worth of a slope with nothing yet on it;
/// and its carcass is bent by what it carries, `F / k`, on either solver. Judged by the cap in its kind, which such a row leaves at
/// nothing, it was carried on by the cube's way down: 0.22 m after a second in place of 0.27 mm.
#[test]
fn a_grip_tied_to_its_load_is_bent_by_what_it_carries() {
    for (machine, slope) in [false, true].into_iter().flat_map(|m| [0.45_f64, 0.55, 0.8].map(|s| (m, s))) {
        let (theta, g, k, mu) = (slope.atan(), 9.81, 1e6, 0.5);
        let (mut w, body, m) = cube(DVec3::new(g * theta.sin(), -g * theta.cos(), 0.0), DVec3::ZERO);
        w.set_machine_solver(machine);
        let normal = on(&mut w, body, DVec3::Y, ExternalKind::Unilateral { gap: 0.0 });
        let grip = on(&mut w, body, DVec3::X, carcass(k, m, 0.0));
        assert!(w.tie_friction(grip, normal, mu, kn_units::Newtons::new(0.0)));
        for _ in 0..240 {
            w.step();
        }
        let speed = w.velocity(body).unwrap().0.x;
        let want = (g * (theta.sin() - mu * theta.cos())).max(0.0);
        assert!((speed - want).abs() < 0.01, "machine {machine}, slope {slope}: {speed} against {want}");
        let bend = w.external_row_position(grip).unwrap();
        let want = g * m * theta.sin().min(mu * theta.cos()) / k;
        assert!((bend.abs() / want - 1.0).abs() < 1e-6, "machine {machine}, slope {slope}: {bend} against {want}");
    }
}
