//! TR-01's sinkage and compaction resistance (`tracks.md` §8): the 20 t test crawler drawn over flat sandy loam
//! against Wong's continuous closed forms for a track under uniform pressure (Wong, *Theory of Ground Vehicles*, 4th
//! ed., 2008, ch. 4).

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{SoilKind, wetted};
use kn_terrain_world::{CellPos, MACRO_CELLS_PER_TILE, MacroCell, MacroMap, MacroTile, Strata};
use kn_track::shoe::Grousers;
use kn_units::{Meters, NewtonMeters, Pascals, Radians, Seconds};

use super::{GroundTrack, probe, shoe_query};
use crate::decks::Laid;
use crate::track_rows::tests::crawler::{Crawler, MASS, RUN, crawler};

/// Five metres of the soil table's sandy loam over rock, in 40 µm units.
const LOAM: [(SoilKind, i64); 1] = [(SoilKind::Loam, 125_000)];

/// One step of the crawler on the terrain: each track's rows set from the ground under it, the world stepped, the
/// tracks read back and their ruts committed to the ground.
fn step(c: &mut Crawler, tracks: &mut [GroundTrack], terrain: &mut Terrain) {
    for t in tracks.iter_mut() {
        assert!(t.prepare(&mut c.world, terrain.world()));
    }
    c.world.step();
    let mut commits = Vec::new();
    for t in tracks.iter_mut() {
        t.finish(&c.world);
        commits.extend(t.commits(&c.world, terrain.world()));
    }
    let _ = terrain.step(commits, &Weather::default(), Seconds::new(c.world.settings().step.value()));
}

/// The speed the frame is drawn at, m/s, and the steps it is brought up to it over: 0.5 s, so its acceleration
/// (2 m/s²) pitches it little on the soil, which keeps any pitch it is pressed to past its elastic press.
const SPEED: f64 = 1.0;
const SPEED_UP: u32 = 120;

/// The crawler set down on flat loam over `lower` steps, a hand under its frame letting go by a half cosine so the
/// shoes come to their depth without the overshoot a sudden load would press into the soil for good, then drawn
/// along `+x` at [`SPEED`] by a bar at its frame's centre, its sprockets free. Returns the stations' mean sinkage, the
/// tracks' summed compaction resistance and Bekker's for the ruts they leave ([`compaction`] at each track's deepest
/// station's sinkage), means over the last 60 steps.
fn drawn(lower: u32, draw: u32, speed: f64) -> (f64, f64, f64) {
    let mut c = crawler(Radians::new(0.0));
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&LOAM)));
    let mut tracks: Vec<GroundTrack> =
        c.tracks.drain(..).zip(1..).map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap()).collect();
    let width = tracks[0].track().plate.width.value();
    let weight = MASS * c.world.settings().gravity.length();
    let up = RowSide::Body { body: c.frame, force: DVec3::Y, point: c.at(), moment: DVec3::ZERO };
    let hand = c.world.add_external_row(&[up], ExternalKind::Bounded { cap: weight, slope: 0.0, rate: 0.0 }).unwrap();
    let (mut sunk, mut drag, mut wong, mut n) = (0.0, 0.0, 0.0, 0.0);
    let mut pull = None;
    for k in 0..lower + draw {
        if k < lower {
            let ease = 0.5 + 0.5 * libm::cos(core::f64::consts::PI * f64::from(k) / f64::from(lower));
            assert!(
                c.world.set_external_row(hand, ExternalKind::Bounded { cap: weight * ease, slope: 0.0, rate: 0.0 })
            );
        } else if k == lower {
            assert!(c.world.remove_external_row(hand));
            let bar = RowSide::Body { body: c.frame, force: DVec3::X, point: c.at(), moment: DVec3::ZERO };
            pull = Some(
                c.world.add_external_row(&[bar], ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate: 0.0 }).unwrap(),
            );
        }
        if let Some(bar) = pull {
            let rate = speed * (f64::from(k - lower) / f64::from(SPEED_UP)).min(1.0);
            assert!(c.world.set_external_row(bar, ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate }));
        }
        step(&mut c, &mut tracks, &mut terrain);
        if k >= lower + draw - 60 {
            let pose = c.world.pose(c.frame).unwrap();
            let bottoms: Vec<f64> = tracks
                .iter()
                .flat_map(|t| t.track().stations.iter().map(|s| pose.transform_point(s.local).y))
                .collect();
            sunk -= bottoms.iter().sum::<f64>() / f64::from(u32::try_from(bottoms.len()).unwrap());
            drag += tracks.iter().map(|t| t.compaction(&c.world).unwrap().value().abs()).sum::<f64>();
            let rut = |t: &GroundTrack| t.sinkage().into_iter().map(|z| z.value()).fold(0.0, f64::max);
            let give = |t: &GroundTrack| t.track().cell * width / t.found[0].unwrap().stiffness;
            wong += tracks.iter().map(|t| compaction(width, rut(t), give(t))).sum::<f64>();
            n += 1.0;
        }
    }
    (sunk / n, drag / n, wong / n)
}

/// The compaction resistance of a track `b` wide leaving a rut `rut` deep in dry loam that gives `give` m/Pa: the work
/// down Bekker's curve `p = k z^n` (Bekker 1956; Wong 2008, eq. 2.49 and ch. 4) from where the soil's elastic line meets
/// it, `z* = (c k)^(1 / (1 − n))`, to the depth the rut was pressed to, `z₀ − c p(z₀) = rut`, less what the soil gives
/// back, `½ c p²`, more at `z₀` than at `z*`.
fn compaction(b: f64, rut: f64, give: f64) -> f64 {
    let law = wetted(SoilKind::Loam, 0.0);
    let (k, n) = (law.modulus(Meters::new(b)), law.n);
    let pressure = |z: f64| k * libm::pow(z, n);
    // From below the curve's root the step overshoots and comes back: a contraction, its slope `c p′` under 1 past `z*`.
    let pressed = (0..200).fold(rut + give * pressure(rut), |z, _| rut + give * pressure(z));
    let kept = |z: f64| k * libm::pow(z, n + 1.0) / (n + 1.0) - 0.5 * give * pressure(z) * pressure(z);
    b * (kept(pressed) - kept(libm::pow(give * k, 1.0 / (1.0 - n))))
}

/// TR-01 on sandy loam: under uniform pressure `p = W / (2 b L)` the tracks sink `z₀ = (p / k)^(1 / n)`,
/// `k = k_c / b + k_φ` (Wong 2008, §4.1, Bekker's law over the track as one plate), within TR-01's 5 %, and drawn on
/// they meet the compaction resistance of the ruts they leave (Wong 2008, eq. 2.49 and ch. 4; less what the soil gives
/// back, [`compaction`]), within 5 %: the front
/// stations press virgin ground and the ones behind run in their rut and press it only deeper. The machine's sprockets
/// sit at its rear, so its rear stations carry a little more and sink a little deeper than its front ones, and the rut
/// is their depth.
#[test]
fn tr01_drawn_over_loam_tracks_sink_and_compact_as_wong_has_it() {
    let (sunk, drag, resist) = drawn(240, 360, SPEED);
    let law = wetted(SoilKind::Loam, 0.0);
    let b = 0.6;
    let k = law.modulus(Meters::new(b));
    let pressure = MASS * 9.806_65 / (2.0 * b * RUN);
    let want = libm::pow(pressure / k, 1.0 / law.n);
    eprintln!("sank {:.3} mm against {:.3} mm; compaction {drag:.1} N against {resist:.1} N", sunk * 1e3, want * 1e3);
    assert!((sunk - want).abs() < 0.05 * want, "sank {sunk} against {want}");
    assert!((drag - resist).abs() < 0.05 * resist, "compaction {drag} against {resist}");
}

/// TR-01's crawler set down on the same loam and held where it stands: standing, its stations press the ground as one
/// plate under uniform pressure, and sink Bekker's `z₀ = (p / k)^(1 / n)` (Bekker 1956; Wong 2008, §4.1), within 5 %,
/// as drawn.
#[test]
fn tr01_standing_on_loam_tracks_sink_as_bekker_has_it() {
    let (sunk, _, _) = drawn(240, 360, 0.0);
    let law = wetted(SoilKind::Loam, 0.0);
    let pressure = MASS * 9.806_65 / (2.0 * 0.6 * RUN);
    let want = libm::pow(pressure / law.modulus(Meters::new(0.6)), 1.0 / law.n);
    eprintln!("standing sank {:.3} mm against {:.3} mm", sunk * 1e3, want * 1e3);
    assert!((sunk - want).abs() < 0.05 * want, "sank {sunk} against {want}");
}

/// Sandy loam rising toward `+x` at `angle` through the origin: every macro node of the four tiles about the origin at
/// its height on the plane, to the millimetre, so the bilinear ground between them is the plane.
#[expect(clippy::as_conversions, reason = "test arithmetic: a node's height, rounded to whole millimetres")]
fn slope(angle: f64) -> MacroMap {
    let mut map = MacroMap::flat(0, Strata::new(&LOAM));
    let rise = 2000.0 * libm::tan(angle);
    let side = MACRO_CELLS_PER_TILE;
    for (tx, tz) in [(-1, -1), (-1, 0), (0, -1), (0, 0)] {
        let mut tile = MacroTile::filled(MacroCell::default());
        for (i, j) in (0..side).flat_map(|i| (0..side).map(move |j| (i, j))) {
            let node = (tx * side + i) as f64;
            tile.cell_mut(i, j).unwrap().elevation_mm = libm::round(rise * node) as i32;
        }
        map.set_tile(tx, tz, tile);
    }
    map
}

/// TR-06 on the terrain (`tracks.md` §8): the braked 20 t crawler parked on 30° of the soil table's sandy loam, a
/// brittle soil, standing on the terrain's own ground. A hand under its frame holds it level with the slope, takes
/// its weight and lets go by a half cosine over 10 s, so its stations sink to their depth and the slope's pull comes onto its shoes slowly, as a machine
/// driven there and stopped would have pressed and sheared its soil; it settles for 20 s, then holds for 60 s,
/// drifting under 0.5 mm in all, its shoes and the compaction row carrying the slope's pull `W sin θ` (within 1 %, the
/// rest their faces' third of a degree to the slope, its rear sunk deeper than its front).
#[test]
#[expect(clippy::as_conversions, reason = "test arithmetic: whole counts of steps from seconds")]
fn tr06_braked_crawler_holds_on_30_degrees_of_the_terrains_loam_for_a_minute() {
    let angle = 30f64.to_radians();
    let mut c = crawler(Radians::new(angle));
    let mut terrain = Terrain::new(slope(angle));
    let mut tracks: Vec<GroundTrack> =
        c.tracks.drain(..).zip(1..).map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap()).collect();
    for t in &mut tracks {
        t.track_mut().set_brake(NewtonMeters::new(50_000.0));
    }
    let per = |s: f64| libm::round(s / c.world.settings().step.value()) as u32;
    let (ease, settle, hold) = (per(10.0), per(20.0), per(60.0));
    let weight = MASS * c.world.settings().gravity.length();
    let up = RowSide::Body { body: c.frame, force: DVec3::Y, point: c.at(), moment: DVec3::ZERO };
    let hand = c.world.add_external_row(&[up], ExternalKind::Bounded { cap: weight, slope: 0.0, rate: 0.0 }).unwrap();
    let tilt = RowSide::Body { body: c.frame, force: DVec3::ZERO, point: c.at(), moment: DVec3::Z };
    let held = |cap: f64| ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 };
    let tilt = c.world.add_external_row(&[tilt], held(weight * RUN)).unwrap();
    for k in 0..ease {
        let cap = weight * (0.5 + 0.5 * libm::cos(core::f64::consts::PI * f64::from(k) / f64::from(ease)));
        assert!(c.world.set_external_row(hand, held(cap)) && c.world.set_external_row(tilt, held(cap * RUN)));
        step(&mut c, &mut tracks, &mut terrain);
    }
    assert!(c.world.remove_external_row(hand) && c.world.remove_external_row(tilt));
    for _ in 0..settle {
        step(&mut c, &mut tracks, &mut terrain);
    }
    let start = c.at();
    for _ in 0..hold {
        step(&mut c, &mut tracks, &mut terrain);
    }
    let drift = (c.at() - start).length();
    let pull = weight * libm::sin(angle);
    let shoes: f64 = tracks.iter().flat_map(|t| t.track().forces()).map(|f| f[0].value()).sum();
    let ahead: f64 = tracks.iter().map(|t| t.compaction(&c.world).unwrap().value()).sum();
    eprintln!("shoes {shoes:.0} N, compaction {ahead:.0} N");
    let held = shoes + ahead;
    let sunk: Vec<f64> = tracks.iter().flat_map(|t| t.sinkage()).map(|z| z.value() * 1e3).collect();
    eprintln!("drift {:.5} mm; held {held:.0} N of {pull:.0} N; sinkage {sunk:.2?} mm", drift * 1e3);
    assert!(drift < 0.5e-3, "drift {drift}");
    assert!((held.abs() - pull).abs() < 0.01 * pull, "held {held} against {pull}");
}

/// A station half over a pit stands on the ground beside it (Wong 2008, ch. 4: a track's shoes are rigid plates under
/// its road wheels): the 20 t crawler set down on flat loam with a pit 0.25 m deep under the front half of one track's
/// front station, its rear half on the loam. The frame stands on its other stations at their sinkage, so the shoe's
/// rear half presses the loam beside the pit as deep as they press theirs, and at their pressure carries about half
/// their load (Bekker's `p = k zⁿ` over half the area). A floor read at the pit's bottom left the station hanging 0.25
/// m over it, its loam carrying nothing.
#[test]
fn a_station_half_over_a_pit_stands_on_the_ground_beside_it() {
    let mut c = crawler(Radians::new(0.0));
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&LOAM)));
    // Cells of 0.125 m: x from 1.5 m on, the front half of the front station (1.29 m to 1.80 m) and on past it, and z
    // 0.75 m to 1.625 m, across its shoe (0.9 m to 1.5 m).
    let pit: Vec<Commit> = (12..=20)
        .flat_map(|x| (6..=12).map(move |z| CellPos::new(x, z)))
        .zip(0u32..)
        .map(|(cell, sub)| Commit { body: 9, sub, edit: Edit::Bank { cell, units: -6250 } })
        .collect();
    let _ = terrain.step(pit, &Weather::default(), Seconds::new(c.world.settings().step.value()));
    let mut tracks: Vec<GroundTrack> =
        c.tracks.drain(..).zip(1..).map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap()).collect();
    let weight = MASS * c.world.settings().gravity.length();
    let up = RowSide::Body { body: c.frame, force: DVec3::Y, point: c.at(), moment: DVec3::ZERO };
    let hand = c.world.add_external_row(&[up], ExternalKind::Bounded { cap: weight, slope: 0.0, rate: 0.0 }).unwrap();
    let lower = 240;
    for k in 0..lower {
        let cap = weight * (0.5 + 0.5 * libm::cos(core::f64::consts::PI * f64::from(k) / f64::from(lower)));
        assert!(c.world.set_external_row(hand, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }));
        step(&mut c, &mut tracks, &mut terrain);
    }
    assert!(c.world.remove_external_row(hand));
    for _ in 0..120 {
        step(&mut c, &mut tracks, &mut terrain);
    }
    let loads: Vec<f64> = tracks[0].track().stations.iter().map(|s| s.state.load).collect();
    let others = loads[1..6].iter().sum::<f64>() / 5.0;
    eprintln!("front station {:.0} N; the middle five {others:.0} N each; loads {loads:.0?}", loads[6]);
    assert!(loads[6] > 0.25 * others, "the station over the pit carries {} N against {others} N", loads[6]);
}

/// Two tracks that look at the ground before either sets a row go as they do each in its turn, to the bit.
#[test]
fn tracks_that_foresee_go_as_those_that_do_not() {
    let run = |foresees: bool| {
        let mut c = crawler(Radians::new(0.05));
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&LOAM)));
        let mut tracks: Vec<GroundTrack> =
            c.tracks.drain(..).zip(1..).map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap()).collect();
        for _ in 0..80 {
            if foresees {
                tracks.iter_mut().for_each(|t| t.foresee_over(&c.world, terrain.world(), &Laid::default()));
            }
            step(&mut c, &mut tracks, &mut terrain);
        }
        (c.world.pose(c.frame).unwrap(), tracks)
    };
    let (at, tracks) = run(true);
    assert!(tracks.iter().flat_map(|t| &t.track().stations).any(|s| s.state.load > 0.0));
    assert_eq!((at, tracks), run(false));
}

/// A machine standing on end in soft ground presses it no deeper than its lowest station stands: a shoe's rut laid
/// along a face 80° off level fell 0.7 m a cell and ran down to the bedrock 5 m under it, whose stiffness then
/// threw the machine out (`docs/decisions.md` §537).
#[test]
fn a_track_on_end_presses_the_ground_no_deeper_than_it_stands() {
    let mut c = crawler(Radians::new(80f64.to_radians()));
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&LOAM)));
    let mut tracks: Vec<GroundTrack> =
        c.tracks.drain(..).zip(1..).map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap()).collect();
    let mut lowest = f64::INFINITY;
    for _ in 0..60 {
        let pose = c.world.pose(c.frame).unwrap();
        let bottoms = tracks.iter().flat_map(|t| t.track().stations.iter().map(|s| pose.transform_point(s.local).y));
        lowest = bottoms.fold(lowest, f64::min);
        step(&mut c, &mut tracks, &mut terrain);
    }
    let cells = (-24..=24).flat_map(|x| (-24..=24).map(move |z| CellPos::new(x, z)));
    let deepest = cells.map(|cell| terrain.world().surface(cell)).fold(f64::INFINITY, f64::min);
    let speed = c.world.velocity(c.frame).unwrap().0.length();
    eprintln!("the ground stands down to {deepest:.3} m, the lowest station to {lowest:.3} m; {speed:.2} m/s");
    assert!(lowest < -0.5 && deepest > lowest - 0.05, "{deepest} against {lowest}");
    assert!(speed < 3.0, "{speed} m/s");
}

/// Spinning at a stand on gravel, a crawler's bars wear by Rabinowicz's law for its whole weight and all it slips, spread over every shoe of
/// its chains; and with them ground off it pulls less by the shear of the soil beside them.
#[test]
fn bars_grind_down_as_a_crawler_spins_and_it_pulls_less_without_them() {
    let gravel = [(SoilKind::Gravel, 125_000)];
    let bars = Grousers {
        chain: Meters::new(9.3),
        tip: Meters::new(0.03),
        hardness: Pascals::new(400.0 * 9.806_65e6),
        abrasion: 2e-3,
    };
    let pulled = |kind: [(SoilKind, i64); 1], height: Option<f64>, steps: u32| {
        let mut c = crawler(Radians::new(0.0));
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&kind)));
        let mut tracks: Vec<GroundTrack> = c
            .tracks
            .drain(..)
            .zip(1..)
            .map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap().wearing(bars))
            .collect();
        for t in &mut tracks {
            t.wear_bars_to(height.map(Meters::new));
        }
        let tie = RowSide::Body { body: c.frame, force: DVec3::X, point: c.at(), moment: DVec3::ZERO };
        let tie =
            c.world.add_external_row(&[tie], ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate: 0.0 }).unwrap();
        let engines: Vec<_> = tracks
            .iter()
            .map(|t| {
                let side = RowSide::Joint { joint: t.track().gear.hub, j: DVec3::X };
                c.world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).unwrap()
            })
            .collect();
        let (before, mut work, mut pull, mut n) = (tracks[0].bars().value(), 0.0, 0.0, 0.0);
        for k in 0..steps {
            if k == 240 {
                for (row, t) in engines.iter().zip(&tracks) {
                    let rate = -t.track().turn * 1.0 / t.track().gear.radius.value();
                    assert!(c.world.set_external_row(*row, ExternalKind::Bounded { cap: 1.0e6, slope: 0.0, rate }));
                }
            }
            step(&mut c, &mut tracks, &mut terrain);
            work += tracks[0].track().stations.iter().map(|s| s.state.load * s.state.slip / 240.0).sum::<f64>();
            if k + 60 >= steps {
                pull += c.world.external_row_force(tie).unwrap().abs();
                n += 1.0;
            }
        }
        (before - tracks[0].bars().value(), work, pull / n)
    };
    let (worn, work, _) = pulled(gravel, None, 720);
    let plate = crawler(Radians::new(0.0)).tracks[0].plate;
    let hand = 2e-3 * 0.9 * work / (400.0 * 9.806_65e6 * 0.03 * plate.width.value() * 9.3 / plate.pitch.value());
    println!("{:.3} um worn for {:.3} by {work:.0} J", worn * 1e6, hand * 1e6);
    assert!(work > 1e5 && (worn / hand - 1.0).abs() < 1e-6, "{worn} for {hand}");
    let ((.., new), (.., bare)) = (pulled(LOAM, None, 720), pulled(LOAM, Some(0.0), 720));
    println!("pulls {new:.0} N on new bars, {bare:.0} N bare");
    assert!(bare < 0.95 * new, "{bare} for {new}");
}

/// A station over a narrow shaft down to the bedrock stands on the loam beside it: it yields, at no more than the loam's
/// bearing capacity over its area, where the shaft's floor alone would answer as rock with no limit. Over bare rock all
/// round it stands on the rock.
#[test]
fn a_station_over_a_shaft_stands_on_the_soil_beside_it() {
    let c = crawler(Radians::new(0.0));
    let plate = c.tracks[0].plate;
    let footing = |cells: core::ops::Range<i64>| {
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&LOAM)));
        let shaft = cells.clone().flat_map(|x| cells.clone().map(move |z| CellPos::new(x, z))).zip(0u32..);
        let commits = shaft.map(|(cell, sub)| Commit { body: 9, sub, edit: Edit::Bank { cell, units: -125_000 } });
        let _ = terrain.step(commits.collect(), &Weather::default(), Seconds::new(1.0 / 240.0));
        let q = shoe_query((1, 0), (0.6, &plate), DVec3::new(0.05, -0.01, 0.05), (DVec3::X, DVec3::Z));
        let ground = terrain.world();
        let face = (DVec3::new(0.05, -0.01, 0.05), Some(DVec3::Y));
        (probe(ground, &q, face, (0.0, (1.0, None))), 0.6 * plate.width.value())
    };
    let (beside, area) = footing(0..1);
    let soil = beside.footing.soil.unwrap();
    let most = beside.found.sample.bearing.embedded.value() * area;
    assert!(soil.cap > 0.0 && soil.cap <= most, "{} N of {most}", soil.cap);
    let (rock, _) = footing(-8..8);
    assert!(rock.footing.soil.is_none());
}
