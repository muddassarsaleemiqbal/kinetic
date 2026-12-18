//! TR-01's sinkage and compaction resistance (`tracks.md` §8): the 20 t test crawler drawn over flat sandy loam
//! against Wong's continuous closed forms for a track under uniform pressure (Wong, *Theory of Ground Vehicles*, 4th
//! ed., 2008, ch. 4).

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{SoilKind, wetted};
use kn_terrain_world::{MacroMap, Strata};
use kn_units::{Meters, Radians, Seconds};

use super::GroundTrack;
use crate::track_rows::tests::crawler::{MASS, RUN, crawler};

/// The speed the frame is drawn at, m/s, and the steps it is brought up to it over: 0.5 s, so its acceleration
/// (2 m/s²) pitches it little on the rigid-plastic soil, which keeps any pitch it is pressed to.
const SPEED: f64 = 1.0;
const SPEED_UP: u32 = 120;

/// The crawler set down on flat loam over `lower` steps, a hand under its frame letting go by a half cosine so the
/// shoes come to their depth without the overshoot a sudden load would press into rigid-plastic soil, then drawn
/// along `+x` at [`SPEED`] by a bar at its frame's centre, its sprockets free. Returns the stations' mean sinkage, the
/// tracks' summed compaction resistance and Bekker's for the ruts they leave ([`compaction`] at each track's deepest
/// station's sinkage), means over the last 60 steps.
fn drawn(lower: u32, draw: u32) -> (f64, f64, f64) {
    let mut c = crawler(Radians::new(0.0));
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let mut tracks: Vec<GroundTrack> =
        c.tracks.drain(..).zip(1..).map(|(t, id)| GroundTrack::new(&mut c.world, t, id).unwrap()).collect();
    let width = tracks[0].track().plate.width.value();
    let weight = MASS * c.world.settings().gravity.length();
    let up = RowSide::Body { body: c.frame, force: DVec3::Y, point: c.at(), moment: DVec3::ZERO };
    let hand = c.world.add_external_row(&[up], ExternalKind::Bounded { cap: weight, slope: 0.0, rate: 0.0 }).unwrap();
    let (mut sunk, mut drag, mut wong, mut n) = (0.0, 0.0, 0.0, 0.0);
    let mut pull = None;
    let step = Seconds::new(c.world.settings().step.value());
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
            let rate = SPEED * (f64::from(k - lower) / f64::from(SPEED_UP)).min(1.0);
            assert!(c.world.set_external_row(bar, ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate }));
        }
        for t in &mut tracks {
            assert!(t.prepare(&mut c.world, terrain.world()));
        }
        c.world.step();
        let mut commits = Vec::new();
        for t in &mut tracks {
            t.finish(&c.world);
            commits.extend(t.commits(&c.world, terrain.world()));
        }
        if k >= lower + draw - 60 {
            let pose = c.world.pose(c.frame).unwrap();
            let bottoms: Vec<f64> = tracks
                .iter()
                .flat_map(|t| t.track().stations.iter().map(|s| pose.transform_point(s.local).y))
                .collect();
            sunk -= bottoms.iter().sum::<f64>() / f64::from(u32::try_from(bottoms.len()).unwrap());
            drag += tracks.iter().map(|t| t.compaction(&c.world).unwrap().value().abs()).sum::<f64>();
            let rut = |t: &GroundTrack| t.sinkage().into_iter().map(|z| z.value()).fold(0.0, f64::max);
            wong += tracks.iter().map(|t| compaction(width, rut(t))).sum::<f64>();
            n += 1.0;
        }
        let _ = terrain.step(commits, &Weather::default(), step);
    }
    (sunk / n, drag / n, wong / n)
}

/// Bekker's compaction resistance of a track `b` wide leaving a rut `z` deep in dry loam: the work of pressing the
/// ground to the rut's depth, `b k z^(n+1) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49 and ch. 4).
fn compaction(b: f64, z: f64) -> f64 {
    let law = wetted(SoilKind::Loam, 0.0);
    b * law.modulus(Meters::new(b)) * libm::pow(z, law.n + 1.0) / (law.n + 1.0)
}

/// TR-01 on sandy loam: under uniform pressure `p = W / (2 b L)` the tracks sink `z₀ = (p / k)^(1 / n)`,
/// `k = k_c / b + k_φ` (Wong 2008, §4.1, Bekker's law over the track as one plate), within TR-01's 5 %, and drawn on
/// they meet the compaction resistance of the ruts they leave (Wong 2008, eq. 2.49 and ch. 4), within 5 %: the front
/// stations press virgin ground and the ones behind run in their rut and press it only deeper. The machine's sprockets
/// sit at its rear, so its rear stations carry a little more and sink a little deeper than its front ones, and the rut
/// is their depth.
#[test]
fn tr01_drawn_over_loam_tracks_sink_and_compact_as_wong_has_it() {
    let (sunk, drag, resist) = drawn(240, 360);
    let law = wetted(SoilKind::Loam, 0.0);
    let b = 0.6;
    let k = law.modulus(Meters::new(b));
    let pressure = MASS * 9.806_65 / (2.0 * b * RUN);
    let want = libm::pow(pressure / k, 1.0 / law.n);
    eprintln!("sank {:.3} mm against {:.3} mm; compaction {drag:.1} N against {resist:.1} N", sunk * 1e3, want * 1e3);
    assert!((sunk - want).abs() < 0.05 * want, "sank {sunk} against {want}");
    assert!((drag - resist).abs() < 0.05 * resist, "compaction {drag} against {resist}");
}
