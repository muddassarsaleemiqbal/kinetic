//! A lattice crane's boom laid up in the yard (`weather-precip.md` §6, "glaze ice" on cranes): 30 m of it standing at 60° from its foot, unhooked,
//! while freezing rain builds round its bars and the wind blows on it ([`LatticeBoom::glaze`]). What that does to the crane is read as its
//! operator would: as tonnes hanging from a hook that has nothing on it.

use kn_couple_air_water::{Cut, LatticeBoom, Member};
use kn_couple_weather::glaze;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, PascalSeconds, Seconds};
use kn_weather_synoptic::Sample;

/// Its length, its width between chords, its bays' length, m, and its lean from level, rad.
const LONG: f64 = 30.0;
const WIDE: f64 = 1.2;
const BAY: f64 = 1.5;
const BAYS: u32 = 20;
const LEAN: f64 = core::f64::consts::FRAC_PI_3;
/// Its tubes, m across: chords and lacing.
const CHORD: Meters = Meters::new(0.076);
const LACING: Meters = Meters::new(0.038);
/// The air at 0 °C it stands in.
const AIR: (KilogramsPerCubicMeter, PascalSeconds) = (KilogramsPerCubicMeter::new(1.29), PascalSeconds::new(1.72e-5));
const G: f64 = 9.806_65;

/// How it stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Boom {
    /// The ice round its bars, its radial thickness.
    pub glaze: Meters,
    /// What that ice weighs.
    pub ice: Kilograms,
    /// What the ice is worth hung from its hook: the load there that turns the crane over as hard.
    pub worth: Kilograms,
    /// The wind on it now, broadside, and what it would be on the bare boom.
    pub wind: [Newtons; 2],
}

/// The boom.
pub(super) struct LaidUp {
    /// The boom as one body that nothing moves: what the wind and the ice do to it is only read.
    world: World,
    lattice: Option<LatticeBoom>,
    wind: MetersPerSecond,
    now: Boom,
}

/// Its bars, all on `body`, whose axes are the boom's own: along x from its foot.
fn bars(body: BodyId) -> Vec<Member> {
    let h = 0.5 * WIDE;
    let corners = [(-h, -h), (h, -h), (h, h), (-h, h)];
    let corner = |x: f64, (y, z): (f64, f64)| DVec3::new(x, y, z);
    let mut out = Vec::new();
    for bay in 0..BAYS {
        let x = BAY * f64::from(bay);
        for (at, next) in corners.into_iter().zip(corners.into_iter().cycle().skip(1)) {
            for (ends, breadth) in [
                ([corner(x, at), corner(x + BAY, at)], CHORD),
                ([corner(x + 0.5 * BAY, at), corner(x + 0.5 * BAY, next)], LACING),
                ([corner(x, at), corner(x + BAY, next)], LACING),
            ] {
                out.push(Member { body, ends, breadth, round: true });
            }
        }
    }
    out
}

impl LaidUp {
    pub(super) fn new() -> Self {
        let mut world = World::new(Settings::default());
        let pose = Pose::new(DVec3::ZERO, DQuat::from_rotation_z(LEAN));
        let desc = BodyDesc::fixed(Shape::cuboid(DVec3::splat(WIDE)), Material::STEEL, pose);
        let lattice = world.add_body(&desc).ok().and_then(|body| {
            let cut = Cut { axis: pose.rotation * DVec3::X, face: DVec3::Z, lengths: 6 };
            LatticeBoom::new(&world, &bars(body), &cut)
        });
        Self { world, lattice, wind: MetersPerSecond::new(0.0), now: Boom::default() }
    }

    /// `dt` of `sample` on it.
    pub(super) fn stand(&mut self, sample: &Sample, dt: Seconds) {
        self.wind = sample.wind.speed();
        if let Some(lattice) = &mut self.lattice {
            // The lacing is the thinner and has the more length: its melting is the boom's.
            lattice.glaze = glaze::stands(lattice.glaze, LACING, sample, self.wind, dt);
        }
        self.now = self.weigh();
    }

    /// How it stands.
    pub(super) const fn reads(&self) -> Boom {
        self.now
    }

    /// Puts it back as it stood in [`LaidUp::reads`]'s `was`.
    pub(super) fn restore(&mut self, was: Boom) {
        self.now = was;
        if let Some(lattice) = &mut self.lattice {
            lattice.glaze = was.glaze;
        }
    }

    fn weigh(&mut self) -> Boom {
        let Some(lattice) = &self.lattice else { return Boom::default() };
        let blows = DVec3::Z * self.wind.value();
        let still = lattice.load(&mut self.world, &|_| DVec3::ZERO, AIR);
        let mut bare = lattice.clone();
        bare.glaze = Meters::ZERO;
        let mut wind = |boom: &LatticeBoom| Newtons::new(boom.load(&mut self.world, &|_| blows, AIR).force.z);
        let wind = [wind(lattice), wind(&bare)];
        let reach = LONG * kn_math::det::cos(LEAN);
        Boom { glaze: lattice.glaze, ice: lattice.ice(), worth: Kilograms::new(-still.moment.z / (reach * G)), wind }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 20 mm of glaze by hand: 120 m of chord in 40 mm more than its ring and 249.8 m of lacing weigh `900 π 0.02 (120 · 0.096 + 249.8 · 0.058)` =
    /// 1,471 kg, half of it past the boom's middle and so worth half as much at its tip; and a side wind
    /// loads it half as hard again.
    #[test]
    fn ice_hangs_tonnes_on_an_empty_hook() {
        let mut boom = LaidUp::new();
        boom.restore(Boom { glaze: Meters::new(0.02), ..Boom::default() });
        boom.wind = MetersPerSecond::new(15.0);
        let reads = boom.weigh();
        println!("{reads:?}");
        let lacing = 80.0 * (WIDE + libm::hypot(WIDE, BAY));
        let ice = 900.0 * core::f64::consts::PI * 0.02 * (120.0 * 0.096 + lacing * 0.058);
        assert!((reads.ice.value() / ice - 1.0).abs() < 1e-9, "{reads:?} against {ice}");
        assert!((reads.worth.value() / (0.5 * ice) - 1.0).abs() < 1e-6, "{reads:?}");
        let [iced, bare] = reads.wind;
        assert!((1.45..1.55).contains(&(iced.value() / bare.value())), "{reads:?}");
    }
}
