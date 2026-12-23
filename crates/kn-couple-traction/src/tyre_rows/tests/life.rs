//! A tyre with a life of its own (issue #148): a holed one goes down as its orifice says and sits lower, a rolling one
//! warms by what it loses, a dragged one wears by its sliding work, and a worn one keeps less of a wet road.
//!
//! One 205/55R16 on a wheel in a fork that slides up and down a sled, 450 kg on it, on the flat reference road.

use kn_math::DVec3;
use kn_net_core::{Domain, Network};
use kn_net_heat::{Conductance, HeatCapacity};
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalKind, JointDesc, JointId, JointKind, MassProperties, Material, Pose, RowSide,
    Settings, Shape, World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_world::{CellPos, MacroMap, RoadFilm, Strata};
use kn_tyre::gas::{ATMOSPHERE, AirLine, DISCHARGE, GAMMA, R_AIR};
use kn_tyre::size::{Designation, Generated};
use kn_tyre::thermal::{ABRADABILITY, Tread};
use kn_tyre::wet::wet_grip;
use kn_units::{
    JoulesPerKelvin, Kelvin, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, NewtonMeters,
    NewtonSecondsPerMeter, Newtons, Pascals, Radians, Seconds, SquareMeters, WattsPerKelvin,
};

use crate::{Around, GroundTyre, Life, Plane, RimHeat, Tyre};

const STEP: f64 = 1.0 / 240.0;
/// The mass on the wheel, kg.
const LOADED: f64 = 450.0;
/// The cold gauge pressure, Pa, and the temperature it was filled at, K.
const FILLED: f64 = 2.2e5;
const COLD: f64 = 293.15;

pub struct Rig {
    pub world: World,
    sled: BodyId,
    hub: JointId,
    pub wheel: BodyId,
    pub tyre: Tyre,
    road: Plane,
}

pub fn body(w: &mut World, mass: f64, pose: Pose) -> BodyId {
    let shape = Shape::cuboid(DVec3::splat(0.4));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [KilogramMetersSquared::new(1.0); 3],
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

/// The rig drawn along `x` at `speed` and settled for a second, its tyre living from the first step.
fn rig(speed: f64) -> Rig {
    steered(speed, Radians::new(0.0))
}

/// [`rig`], its wheel steered by `angle` from the way it is drawn.
fn steered(speed: f64, angle: Radians) -> Rig {
    leant(speed, DVec3::new(libm::sin(angle.value()), 0.0, libm::cos(angle.value())))
}

/// [`rig`], its wheel turning about `axle`, a unit vector.
pub fn leant(speed: f64, axle: DVec3) -> Rig {
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let centre = DVec3::new(0.0, size.free.value() - 0.02, 0.0);
    let at = Pose { position: centre, ..Pose::IDENTITY };
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    w.set_group(base, 1);
    let (sled, fork, wheel) = (body(&mut w, 10.0, at), body(&mut w, LOADED - 20.0, at), body(&mut w, 20.0, at));
    let joint = |kind, axis| JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, axis);
    let slide = JointKind::Slider { limits: None };
    w.add_joint(base, sled, &JointDesc { anchor_parent: centre, ..joint(slide, DVec3::X) }).unwrap();
    let damper = Compliance { linear_damping: NewtonSecondsPerMeter::new(6_000.0), ..Compliance::default() };
    w.add_joint(sled, fork, &joint(slide, DVec3::Y).with_compliance(damper)).unwrap();
    let hub = w.add_joint(fork, wheel, &joint(JointKind::Hinge { limits: None }, axle)).unwrap();
    let mut tyre = Tyre::new(&mut w, (wheel, hub), axle, size, Pascals::new(FILLED)).unwrap();
    tyre.live(Life::new(&size, Pascals::new(FILLED), Kelvin::new(COLD).unwrap()));
    let side = [RowSide::Body { body: sled, force: DVec3::X, point: centre, moment: DVec3::ZERO }];
    w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: speed }).unwrap();
    let mut rig = Rig { world: w, sled, hub, wheel, tyre, road: Plane::slope(Radians::new(0.0)) };
    rig.run(1.0);
    rig
}

impl Rig {
    fn step(&mut self) {
        assert!(self.tyre.prepare(&mut self.world, &self.road));
        self.world.step();
        self.tyre.finish(&self.world);
    }

    #[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
    pub fn run(&mut self, seconds: f64) {
        for _ in 0..libm::round(seconds / STEP) as u32 {
            self.step();
        }
    }

    fn life(&self) -> &Life {
        self.tyre.life().unwrap()
    }

    fn height(&self) -> f64 {
        self.world.pose(self.wheel).unwrap().position.y
    }
}

/// Holed by a 6 mm nail (28.3 mm²), the standing tyre's absolute pressure falls as a choked orifice empties a bottle, `p
/// = p₀ e^(−t / τ)`, `τ = V / (C_d A √γ (2 / (γ + 1))^((γ + 1) / (2 (γ − 1))) √(R T))` (ISO 6358-1:2013), within 1 %
/// while it is choked, and the wheel sits down to the load's deflection at the pressure left (Rhyne 2005), within 1 %.
/// Empty, it stands on its carcass, no lower than its rim.
#[test]
fn a_holed_tyre_goes_down_as_its_orifice_says_and_the_wheel_with_it() {
    let mut r = rig(0.0);
    let size = *r.tyre.size();
    let load = LOADED * 9.806_65;
    let hole = core::f64::consts::PI * 0.003 * 0.003;
    let from = r.tyre.pressure().value();
    assert!(from > FILLED && from < 1.03 * FILLED, "loaded it stands at {from} Pa");
    r.tyre.life_mut().unwrap().puncture(SquareMeters::new(hole));
    let volume = r.life().air().value() * R_AIR * COLD / (from + ATMOSPHERE.value());
    let choked = libm::sqrt(GAMMA) * libm::pow(2.0 / (GAMMA + 1.0), (GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)));
    let tau = volume / (DISCHARGE * hole * choked * libm::sqrt(R_AIR * COLD));
    let seconds = 0.4 * tau;
    r.run(seconds);
    let want = (from + ATMOSPHERE.value()) * libm::exp(-seconds / tau);
    let got = r.tyre.pressure().value() + ATMOSPHERE.value();
    println!("after {seconds:.2} s: {got:.0} Pa against {want:.0}; wheel at {:.4} m", r.height());
    assert!(want * 0.5283 > ATMOSPHERE.value(), "no longer choked");
    assert!((got - want).abs() < 0.01 * want, "{got} Pa against {want}");
    let sits = size.free.value() - size.spring.deflection(Newtons::new(load), r.tyre.pressure()).value();
    let down = size.free.value() - r.height();
    assert!((r.height() - sits).abs() < 0.01 * down + 1e-3 * 0.2, "wheel at {} against {sits}", r.height());
    r.run(20.0);
    let flat = size.free.value() - r.height();
    println!(
        "empty: {:.0} Pa, {flat:.4} m down of {:.4} to its rim",
        r.tyre.pressure().value(),
        size.spring.rim_travel.value()
    );
    assert!(r.tyre.pressure().value() < 0.02 * FILLED);
    assert!(flat > 1.5 * down && flat < size.spring.rim_travel.value() + 0.01, "{flat} m down");
}

/// Rolling free at 30 m/s for 10 s, the tyre's rubber and air take up what its rolling resistance loses, less what the
/// air and the road carry off: warmed from cold, that is little at first, so by hand its carcass has gained at most, and
/// more than half of, `F_rr v t / C_c`; the gas follows the carcass and its pressure the gas, `p ∝ T_g` (the ideal gas),
/// within 0.1 %.
#[test]
fn a_rolling_tyre_warms_by_its_rolling_loss_and_its_pressure_by_its_gas() {
    let speed = 30.0;
    let mut r = rig(speed);
    let size = *r.tyre.size();
    let (cold, before) = (*r.life().temperatures(), r.tyre.pressure().value() + ATMOSPHERE.value());
    let (seconds, half) = (10.0, 0.5);
    let rolling = size
        .rolling
        .force(r.tyre.load(), r.tyre.pressure(), kn_units::MetersPerSecond::new(speed), cold.carcass)
        .value();
    r.run(seconds);
    let warm = *r.life().temperatures();
    let network =
        kn_tyre::thermal::ThermalNetwork::of(size.width, size.free, size.rim, size.tread, r.life().air().value());
    let most = rolling * speed * seconds / network.capacity[1];
    let gained = warm.carcass.value() - cold.carcass.value();
    println!("carcass +{gained:.3} K of {most:.3}, gas +{:.3} K", warm.gas.value() - cold.gas.value());
    assert!(gained > half * most && gained <= 1.02 * most, "{gained} K against {most}");
    assert!(warm.gas.value() > cold.gas.value());
    let after = r.tyre.pressure().value() + ATMOSPHERE.value();
    let ratio = (after / before) / (warm.gas.value() / cold.gas.value());
    assert!((ratio - 1.0).abs() < 1e-3, "pressure rose {} for {ratio}", after / before);
}

/// Dragged locked at 5 m/s for 2 s, the tread loses `k_w E / (b 2 π r₀)` (Schallamach and Turner 1960), `E` its friction
/// over the distance it slid, within 2 %, and its surface heats by the share of that work it keeps, hotter than its
/// carcass.
#[test]
fn a_locked_tyre_wears_by_its_sliding_work() {
    let speed = 5.0;
    let mut r = rig(speed);
    r.tyre.set_brake(NewtonMeters::new(1e5));
    r.run(0.5);
    let size = *r.tyre.size();
    let (new, start) = (r.life().tread().depth.value(), r.world.pose(r.sled).unwrap().position.x);
    let (mut drag, mut n) = (0.0, 0.0);
    for _ in 0..480 {
        r.step();
        drag += r.tyre.force()[0].value().abs();
        n += 1.0;
    }
    let slid = r.world.pose(r.sled).unwrap().position.x - start;
    let work = drag / n * slid;
    let want = ABRADABILITY * work / (size.tread.value() * 2.0 * core::f64::consts::PI * size.free.value());
    let lost = new - r.life().tread().depth.value();
    let t = r.life().temperatures();
    println!(
        "lost {:.4} µm against {:.4}; surface {:.1} K, carcass {:.1} K",
        lost * 1e6,
        want * 1e6,
        t.surface.value(),
        t.carcass.value()
    );
    assert!((lost - want).abs() < 0.02 * want, "lost {lost} m against {want}");
    assert!(t.surface.value() > t.carcass.value() + 1.0);
}

/// Steered 10° from the way it is drawn at 5 m/s, a nearly empty tyre, its bead holding `k (p + p_fit) 2a` (`tyres.md`
/// §3.2), comes off its rim, and the open bead, 400 mm², empties it within two seconds; at its placard pressure the
/// same corner leaves it seated.
#[test]
fn a_soft_tyre_pushed_sideways_comes_off_its_bead() {
    for (gauge, off) in [(FILLED, false), (5.0e3, true)] {
        let mut r = steered(5.0, Radians::new(0.1745));
        let size = *r.tyre.size();
        r.tyre.live(Life::new(&size, Pascals::new(gauge), Kelvin::new(COLD).unwrap()));
        r.run(2.0);
        println!("filled to {gauge}: side {:.0} N, unseated {}", r.tyre.force()[1].value(), r.life().unseated());
        assert_eq!(r.life().unseated(), off, "filled to {gauge}, {:.0} N across", r.tyre.force()[1].value());
        if off {
            assert!(r.tyre.pressure().value() < 1e3);
            // Off its bead it still rolls: on its rim, at half its grip.
            let spin = r.world.velocity(r.wheel).unwrap().1.length();
            assert!(spin > 0.4 * 5.0 / size.free.value(), "turning at {spin} rad/s");
        }
    }
}

/// On a hard road under 1 mm of water a tyre worn to the legal 1.6 mm keeps the share of a new one's grip its own tread
/// gives it (`kn_tyre::wet`, TY-05), as the terrain's ground reads it.
#[test]
fn a_worn_tyre_keeps_less_of_a_wet_road() {
    let film = RoadFilm { water_nm: 1_000_000, ice_nm: 0, temperature_ck: 28_815 };
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let made = Commit { body: 0, sub: 0, edit: Edit::Bank { cell: CellPos::new(0, 0), units: 0 } };
    let _ = terrain.step(vec![made], &Weather::default(), Seconds::new(STEP));
    terrain.lay_weather(|_, patch| patch.set_road(film));
    let grip = |depth: Option<f64>| {
        let mut r = rig(0.0);
        let size = *r.tyre.size();
        let hub = r.hub;
        let mut tyre = GroundTyre::new(&mut r.world, (r.wheel, hub, 1), DVec3::Z, size, size.placard).unwrap();
        let life = Life::new(&size, Pascals::new(FILLED), Kelvin::new(COLD).unwrap());
        let tread = *life.tread();
        let worn = depth.map_or(tread, |d| Tread { depth: Meters::new(d), ..tread });
        tyre.tyre_mut().live(life.with_tread(worn));
        assert!(tyre.prepare(&mut r.world, terrain.world()));
        assert!(tyre.tyre().life().unwrap().around().wet);
        (tyre.road_grip().unwrap(), wet_grip(&worn, Meters::new(1e-3)))
    };
    let ((new, by_new), (bald, by_bald)) = (grip(None), grip(Some(1.6e-3)));
    println!("wet grip {new:.4} new, {bald:.4} worn");
    assert!((new - by_new).abs() < 1e-9 && (bald - by_bald).abs() < 1e-9);
    assert!(bald < 0.9 * new);
}

/// Drawn on a hot day (35 °C) at 66 m/s, its speed symbol's own, the tyre lasts at its own pressure; let down to 0.25 bar it runs past the
/// speed its carcass's waves travel at, heats, and bursts: its air is gone within a tenth of a second, its rim comes
/// down on its sidewalls and it drags four times as hard. Filled cold past six times its placard it bursts where it
/// stands. A burst tyre is past mending.
#[test]
fn a_tyre_run_on_too_little_air_bursts_and_so_does_an_overfilled_one() {
    let speed = 66.0;
    let hot = Kelvin::new(308.15).unwrap();
    let mut kept = rig(speed);
    kept.tyre.life_mut().unwrap().set_around(Around::at(hot));
    kept.run(120.0);
    assert!(!kept.life().has_burst(), "{:?}", kept.life().temperatures());
    let mut soft = rig(speed);
    let size = *soft.tyre.size();
    soft.tyre.live(Life::new(&size, Pascals::new(0.25e5), Kelvin::new(COLD).unwrap()));
    soft.tyre.life_mut().unwrap().set_around(Around::at(hot));
    let mut seconds = 0.0;
    while !soft.life().has_burst() && seconds < 600.0 {
        soft.run(0.05);
        seconds += 0.05;
    }
    println!("burst after {seconds:.0} s at {:?}", soft.life().temperatures());
    assert!(soft.life().has_burst() && seconds > 20.0, "after {seconds} s: {:?}", soft.life().temperatures());
    soft.run(0.1);
    assert!(soft.tyre.pressure().value() < 1e3 && soft.life().unseated(), "{:?}", soft.tyre.pressure());
    soft.run(0.5);
    let down = soft.height();
    assert!(down < size.free.value() - 0.9 * size.spring.rim_travel.value(), "stands {down} m up");
    let mut over = rig(0.0);
    over.tyre.live(Life::new(&size, Pascals::new(6.1 * size.placard.value()), Kelvin::new(COLD).unwrap()));
    over.run(0.2);
    assert!(over.life().has_burst() && over.tyre.pressure().value() < 1e3);
    over.tyre.life_mut().unwrap().mend(Pascals::new(FILLED));
    over.run(0.2);
    assert!(over.tyre.pressure().value() < 1e3);
}

/// Braked to a stand at 15 m/s, a blown up tyre's wheel locks and its tread slides, its rim fast in it. A burst one's rim
/// turns in its loose bead: the drag is the bead's `0.35 F_z r_rim` at the patch's rolling radius, a third of the other's,
/// and the tyre goes on rolling round the locked rim, whose turning in it is the road's length run.
#[test]
fn a_rim_turns_in_its_loose_tyre() {
    let speed = 15.0;
    let drag = |r: &mut Rig| {
        r.tyre.set_brake(NewtonMeters::new(5_000.0));
        r.run(2.0);
        (-r.tyre.force()[0].value(), r.life().turned().value())
    };
    let mut whole = rig(speed);
    let (firm, fast) = drag(&mut whole);
    let mut burst = rig(speed);
    let size = *burst.tyre.size();
    burst.tyre.live(Life::new(&size, Pascals::new(6.1 * size.placard.value()), Kelvin::new(COLD).unwrap()));
    burst.run(0.5);
    assert!(burst.life().has_burst());
    let (loose, turned) = drag(&mut burst);
    let deflection = size.spring.deflection(burst.tyre.load(), Pascals::new(0.0));
    let radius = kn_tyre::patch::rolling_radius(size.free, deflection, size.rim * 0.5, size.construction).value();
    let hand = 0.35 * burst.tyre.load().value() * 0.5 * size.rim.value() / radius;
    println!("drags {firm:.0} N, {loose:.0} loose for {hand:.0}; turned {turned:.1}");
    assert!(firm > 2.5 * loose && fast == 0.0);
    assert!((loose / hand - 1.0).abs() < 0.03, "{loose} for {hand}");
    assert!((-turned / (2.0 * speed / radius) - 1.0).abs() < 0.1, "{turned}");
    // The bead rubs with its force times the road's speed.
    let rubs = burst.life().bead_heat().value();
    assert!((rubs / (loose * speed) - 1.0).abs() < 0.05, "{rubs} W");
}

/// Rolling at 15 m/s into 10 mm of water a tyre is held back by `0.75 ½ ρ V² b d` (NASA TN D-552, 1960) over its tread.
#[test]
fn water_holds_a_tyre_back() {
    let film = RoadFilm { water_nm: 10_000_000, ice_nm: 0, temperature_ck: 28_815 };
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let made = Commit { body: 0, sub: 0, edit: Edit::Bank { cell: CellPos::new(120, 0), units: 0 } };
    let _ = terrain.step(vec![made], &Weather::default(), Seconds::new(STEP));
    terrain.lay_weather(|_, patch| patch.set_road(film));
    let mut r = rig(15.0);
    let size = *r.tyre.size();
    let hub = r.hub;
    let mut tyre = GroundTyre::new(&mut r.world, (r.wheel, hub, 1), DVec3::Z, size, size.placard).unwrap();
    assert!(tyre.prepare(&mut r.world, terrain.world()));
    let deep = tyre.found().unwrap().water_depth.value();
    r.world.step();
    tyre.finish(&r.world);
    let got = tyre.compaction(&r.world).unwrap().value().abs();
    let hand = 0.75 * 0.5 * 1_000.0 * 225.0 * size.tread.value() * deep;
    println!("{:.0} mm of water holds {got:.1} N against {hand:.1}", deep * 1e3);
    assert!(deep > 0.009 && (got / hand - 1.0).abs() < 0.01, "{got} against {hand}");
}

/// Run over a kerb 100 mm high at 10 m/s, the wheel's rim comes down through its tyre: it is dented, the tyre is cut and
/// goes flat within half a minute. On a new tyre the dent stays: the load swings once a turn, more than ten times what it
/// swung before, and twice as often at twice the speed. A 30 mm kerb does it nothing.
#[test]
fn a_kerb_bends_the_rim_and_cuts_the_tyre_and_the_wheel_shakes_after() {
    let up = |r: &mut Rig, by: f64| r.road.road.point += DVec3::Y * by;
    // The load's swing over a second, N, and how often it passes its middle upward.
    let swing = |r: &mut Rig| {
        let loads: Vec<f64> = (0..240)
            .map(|_| {
                r.step();
                r.tyre.load().value()
            })
            .collect();
        let mean = loads.iter().sum::<f64>() / 240.0;
        let least = loads.iter().copied().fold(f64::INFINITY, f64::min);
        let most = loads.iter().copied().fold(0.0, f64::max);
        let turns = loads.windows(2).filter(|w| w[0] < mean && w[1] >= mean).count();
        (most - least, turns)
    };
    let mut low = rig(10.0);
    up(&mut low, 0.03);
    low.run(1.0);
    assert!(low.tyre.dented() == 0.0 && low.tyre.pressure().value() > FILLED);
    for (speed, turns) in [(5.0, 2..=3), (10.0, 4..=6)] {
        let mut r = rig(speed);
        let (before, _) = swing(&mut r);
        up(&mut r, 0.1);
        r.run(1.0);
        let dent = r.tyre.dented();
        println!("{speed} m/s: {:.1} mm", dent * 1e3);
        r.run(30.0);
        assert!((1e-3..0.03).contains(&dent), "{dent}");
        assert!(r.tyre.pressure().value() < 0.2 * FILLED, "{:?}", r.tyre.pressure());
        let size = *r.tyre.size();
        r.tyre.live(Life::new(&size, Pascals::new(FILLED), Kelvin::new(COLD).unwrap()));
        r.run(3.0);
        let (after, times) = swing(&mut r);
        println!("swings {before:.0} N, then {after:.0} N, {times} times a second");
        assert!(after > 10.0 * before.max(1.0) && turns.contains(&times), "{before} then {after}, {times}");
        r.tyre.mend_rim();
        r.run(2.0);
        assert!(swing(&mut r).0 < 0.2 * after);
    }
}

/// A 650/65R38 three quarters full of calcium chloride brine at 1.3 kg/L carries 817 kg by hand, `0.75 × 0.7 π/4 (1.81² −
/// 0.965²) × 0.65 × 1300`, and squeezed as far as its rated load squeezes it, its air's quarter rises in pressure four
/// times as much as a dry tyre's whole.
#[test]
fn water_in_a_tractors_tyre_weighs_it_down_and_stiffens_its_air() {
    let size = Generated::from(&Designation::parse("650/65R38 157D").unwrap(), None).unwrap();
    let at = Kelvin::new(COLD).unwrap();
    let dry = Life::new(&size, size.placard, at);
    let wet = dry.ballasted(&size, 0.75, size.placard);
    let mass = wet.ballast(KilogramsPerCubicMeter::new(1_300.0)).value();
    let rise = |life: &Life| {
        let mut r = rig(0.0);
        r.tyre.size = size;
        r.tyre.live(*life);
        let empty = r.tyre.pressure().value();
        r.tyre.state.touching = true;
        r.tyre.state.spring = size.rated.value();
        r.tyre.age(&r.world);
        r.tyre.pressure().value() - empty
    };
    let (plain, heavy) = (rise(&dry), rise(&wet));
    println!("brine {mass:.0} kg; the gauge rises {plain:.0} Pa dry, {heavy:.0} Pa ballasted");
    assert!((mass / 817.0 - 1.0).abs() < 0.005, "{mass}");
    assert!((heavy / plain - 4.0).abs() < 0.15, "{heavy} against {plain}");
}

/// A disc glowing at 600 °C warms its rim and the rim the standing tyre: what the disc and rim lose is what the tyre takes,
/// and its pressure climbs with its gas.
#[test]
fn a_hot_brake_warms_its_tyre() {
    let mut r = rig(0.0);
    let mut net = Network::<f64>::default();
    let [disc, rim] = [net.node(Domain::Thermal), net.node(Domain::Thermal)];
    let of = |j: f64| JoulesPerKelvin::new(j);
    let hot = net.add(HeatCapacity::new(disc, of(4_600.0), Kelvin::new(873.15).unwrap()));
    let cold = net.add(HeatCapacity::new(rim, of(7_000.0), Kelvin::new(COLD).unwrap()));
    net.add(Conductance::new(disc, rim, WattsPerKelvin::new(20.0)));
    let seat = RimHeat::new(&mut net, rim);
    let (start, before) = (r.life().temperatures().gas.value(), r.tyre.pressure().value() + ATMOSPHERE.value());
    let held = |net: &Network<f64>| {
        4_600.0 * net.get(hot).unwrap().temperature().value() + 7_000.0 * net.get(cold).unwrap().temperature().value()
    };
    let first = held(&net);
    let mut taken = 0.0;
    for _ in 0..240 * 300 {
        r.step();
        assert!(seat.exchange(&mut net, &mut r.tyre));
        taken += r.life().from_rim().value() * STEP;
        net.step(Seconds::new(STEP)).unwrap();
    }
    let gas = r.life().temperatures().gas.value();
    let after = r.tyre.pressure().value() + ATMOSPHERE.value();
    println!("the rim gave {taken:.0} J of {:.0}; gas {:.1} K, {:.3} bar", first - held(&net), gas, after * 1e-5);
    assert!(((first - held(&net)) / taken - 1.0).abs() < 1e-6 && gas > start + 40.0);
    assert!(((after / before) / (gas / start) - 1.0).abs() < 0.01);
}

/// Off its bead a tyre standing jacked up takes no air from a workshop's line, 7 bar through a 4 mm valve: its gap lets it all out. A blast
/// tank's 25 mm nozzle pushes the bead home, and the line then fills it to its own pressure.
#[test]
fn a_blast_of_air_seats_a_bead_that_a_hose_cannot() {
    let bore = |d: f64| SquareMeters::new(0.25 * core::f64::consts::PI * d * d);
    let mut r = steered(5.0, Radians::new(0.1745));
    let size = *r.tyre.size();
    r.tyre.live(Life::new(&size, Pascals::new(5.0e3), Kelvin::new(COLD).unwrap()));
    r.run(2.0);
    assert!(r.life().unseated());
    let hose = AirLine { supply: Pascals::new(2.2e5), bore: bore(0.004) };
    r.tyre.life_mut().unwrap().connect(Some(hose));
    r.run(5.0);
    println!("the hose raises it to {:.0} Pa", r.tyre.pressure().value());
    assert!(r.life().unseated() && r.tyre.pressure().value() < 5e3);
    r.tyre.life_mut().unwrap().connect(Some(AirLine { supply: Pascals::new(7.0e5), bore: bore(0.025) }));
    let mut blown = 0.0;
    while r.life().unseated() && blown < 2.0 {
        r.run(0.05);
        blown += 0.05;
    }
    println!("seated after {blown:.2} s of the blast at {:.0} Pa", r.tyre.pressure().value());
    assert!(!r.life().unseated() && blown < 1.0);
    r.tyre.life_mut().unwrap().connect(Some(hose));
    r.run(5.0);
    assert!(r.tyre.pressure().value() > 1.0e5);
}
