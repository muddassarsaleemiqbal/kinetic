//! The boot on soft ground: how far it sinks, and the footprint it leaves (§2.4; PER-04 (b)).
//!
//! The sole is a plate of its own width `b` (the smaller side) under Bekker's pressure–sinkage law with Reece's
//! width correction, `kn-terrain-soil`'s [`Bekker`]: a foot carrying `W` over the sole's area `A` sinks to
//! `z₀ = (W / (A (k_c / b + k_φ (b / b_ref)^{1−n})))^{1/n}` in virgin ground (Bekker 1969; Reece 1965; Wong 2008,
//! §2.4).
//!
//! Walking on it costs the work of pressing each footprint down: Bekker's compaction resistance (Wong 2008, eq. 2.49,
//! `kn-terrain-soil`'s [`compaction_resistance`]) is that work per metre of a plate's travel, so a sole of length `l`
//! pays `R_c l` per step, `R_c l / s` per metre walked at steps of `s` (PER-04 (c); `docs/decisions.md` §379). A rigid
//! surface does not give, and costs none. In the world a walk pays it as a force against its heading at the pelvis
//! ([`crate::Person::drag_underfoot`]).
//!
//! The sunk boot leaves its footprint as a `kn-terrain-contact` [`PatchCommit`]: the sole's rectangle, its floor at
//! the sinkage, its pressure the sole's mean. `kn-terrain`'s `rut_edits` turn it into the terrain step's presses, which
//! move what stood above the floor to the berms, so the ground's soil is conserved to the tick.

use kn_math::DVec3;
use kn_person_balance::sole::BootSole;
use kn_terrain_contact::{ContactOwner, PatchCommit};
use kn_terrain_soil::{Bekker, Reload, RigidSurface, Rut, SoilParams, compaction_resistance};
use kn_units::{Meters, Newtons, Pascals, PascalsPerMeter};

/// The time over which the footprints' work is averaged into the drag, s: about two steps (estimate, §586).
const PAID_OVER: f64 = 1.0;

/// How far a boot of sole `sole` carrying `load` N sinks into virgin `soil`, m.
#[must_use]
pub fn sinkage(sole: &BootSole, soil: &SoilParams, load: f64) -> Meters {
    sinkage_in(sole, &soil.sinkage, load)
}

/// How far a boot of sole `sole` carrying `load` N sinks under the pressure–sinkage law `law`, m.
#[must_use]
pub fn sinkage_in(sole: &BootSole, law: &Bekker, load: f64) -> Meters {
    let b = kn_math::det::min(sole.width, sole.length);
    law.sinkage(Meters::new(b), Pascals::new(sole.pressure(load)))
}

/// What a boot walks on: a rigid surface, or soil under its pressure–sinkage law.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Underfoot<'a> {
    /// A surface that does not give.
    Rigid(RigidSurface),
    /// Soil under its pressure–sinkage law.
    Soil(&'a Bekker),
}

/// The drag of walking at steps of `step` on `ground` in boots of sole `sole`, each footprint pressed into virgin
/// ground by the whole of `load` N (single support): each step's compaction work over the step, N.
#[must_use]
pub fn walking_drag(sole: &BootSole, ground: Underfoot<'_>, load: f64, step: Meters) -> Newtons {
    let Underfoot::Soil(law) = ground else {
        return Newtons::new(0.0);
    };
    if step.value() <= 0.0 {
        return Newtons::new(0.0);
    }
    let b = Meters::new(kn_math::det::min(sole.width, sole.length));
    let sunk = sinkage_in(sole, law, load);
    // Virgin ground: the reloading line is never reached, so its stiffness does not enter.
    let reload = Reload { k_0: PascalsPerMeter::new(0.0), a_u: 0.0 };
    let work = compaction_resistance(law, &reload, &Rut::new(), b, sunk);
    Newtons::new(work.value() * kn_math::det::max(sole.length, sole.width) / step.value())
}

impl crate::Person {
    /// While a walk is under way on `ground`, the drag of walking there (`walking_drag`, each footprint pressed under
    /// the whole weight, what they carry included, at the walk's step length) applied for this step of the world against the heading
    /// `heading` at the pelvis, the body's motion paying the soil's compaction work (PER-04 (c)); the force applied,
    /// N (none standing, or on rigid ground).
    ///
    /// Footprints are pressed one at a time and none before the first step lands, so the drag is their mean over about
    /// [`PAID_OVER`]. The walk leans into it as into its ground's own acceleration (§586).
    pub fn drag_underfoot(&mut self, world: &mut kn_physics::World, ground: Underfoot<'_>, heading: DVec3) -> Newtons {
        let Some(walk) = self.walk else { return Newtons::new(0.0) };
        let sole = BootSole::of(&self.layout);
        let mass = self.layout.build.mass().value() + self.carried_mass();
        let weight = mass * kn_person_balance::lipm::G;
        // No footprint is pressed before the first step lands.
        let print =
            if walk.footfalls > 0 { walking_drag(&sole, ground, weight, walk.cadence.length).value() } else { 0.0 };
        let k = 1.0 - kn_math::det::exp(-world.settings().step.value() / PAID_OVER);
        let drag = Newtons::new(walk.drag + (print - walk.drag) * k);
        if let Some(w) = self.walk.as_mut() {
            w.drag = drag.value();
        }
        let along = DVec3::new(heading.x, 0.0, heading.z).normalize_or(DVec3::ZERO);
        if let Some((pelvis, at)) =
            self.body(kn_person_body::Segment::Pelvis).and_then(|b| Some((b, world.pose(b)?.position)))
        {
            world.apply_force(pelvis, -along * drag.value(), at);
            self.support.drag += along * (drag.value() / mass);
        }
        drag
    }
}

/// The footprint of a boot of sole `sole` carrying `load` N, sunk `sunk` into the ground: `at` is the sole's centre
/// on the surface before it sank and `forward` its heel-to-toe direction (both world; east, up, south), `owner` and
/// `sub_id` whose it is. No slip, its soil split evenly between the berms.
#[must_use]
pub fn footprint(
    owner: ContactOwner,
    sub_id: u16,
    sole: &BootSole,
    (at, forward): (DVec3, DVec3),
    load: f64,
    sunk: Meters,
) -> PatchCommit {
    let forward = DVec3::new(forward.x, 0.0, forward.z).normalize_or(DVec3::X);
    let right = forward.cross(DVec3::Y);
    let floor = at - DVec3::Y * sunk.value();
    PatchCommit {
        owner,
        sub_id,
        centre: [Meters::new(floor.x), Meters::new(floor.y), Meters::new(floor.z)],
        forward: forward.to_array(),
        right: right.to_array(),
        length: Meters::new(sole.length),
        width: Meters::new(sole.width),
        peak_pressure: Pascals::new(sole.pressure(load)),
        plastic_sinkage: sunk,
        slip_displacement: [Meters::new(0.0); 2],
        lateral_berm_bias: 0.0,
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_person_balance::lipm::G;
    use kn_person_balance::sole::BootSole;
    use kn_person_body::{Build, Layout};
    use kn_terrain::world::{CellPos, MacroMap, Strata};
    use kn_terrain::{Commit, Terrain, Weather, rut_edits, rut_floor, rut_height};
    use kn_terrain_contact::ContactOwner;
    use kn_terrain_soil::SoilKind;
    use kn_units::{Meters, Seconds};

    use kn_terrain_soil::{RigidSurface, wetted};

    use super::{Underfoot, footprint, sinkage, walking_drag};

    /// PER-04 (b): the reference person on one boot in fresh snow (`terrain.md` §3.5, b = 0.105 m) sinks
    /// 0.218 m ± 5 %; on both, by `2^{−1/n}` as far.
    #[test]
    fn per04b_snow() {
        let layout = Layout::standing(Build::REFERENCE);
        let sole = BootSole::of(&layout);
        let weight = layout.build.mass().value() * G;
        let snow = SoilKind::Snow.params();
        let one = sinkage(&sole, snow, weight).value();
        let two = sinkage(&sole, snow, 0.5 * weight).value();
        eprintln!("snow: b {:.3} m, one boot {one:.4} m, two {two:.4} m", sole.width);
        assert!((sole.width - 0.105).abs() < 0.002, "{}", sole.width);
        assert!((one / 0.218 - 1.0).abs() < 0.05, "{one}");
        // Snow's n is 1.5: half the load sinks by 2^(−2/3).
        assert!((snow.sinkage.n - 1.5).abs() < 1e-12);
        assert!((two / one - 0.629_960_524_947_436_6).abs() < 1e-9);
    }

    /// PER-04 (b): one boot's footprint in a snowpack. The terrain step presses the cells under the sole to the
    /// sinkage's floor and moves what stood there to the berms: the soil dug equals the loose soil laid down, to
    /// the tick.
    #[test]
    fn per04b_snow_footprint() {
        let layout = Layout::standing(Build::REFERENCE);
        let sole = BootSole::of(&layout);
        let weight = layout.build.mass().value() * G;
        let sunk = sinkage(&sole, SoilKind::Snow.params(), weight);
        // The sole's centre over a cell's centre, heading east: its length covers three cells' centres.
        let at = DVec3::new(0.0625, 0.0, 0.0625);
        let print = footprint(ContactOwner(7), 0, &sole, (at, DVec3::X), weight, sunk);
        // Two metres of snowpack, in 40 µm units.
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Snow, 2 * 25_000)])));
        let commits: Vec<Commit> =
            rut_edits(&print).into_iter().zip(0u32..).map(|(edit, sub)| Commit { body: 7, sub, edit }).collect();
        eprintln!("snow footprint: sunk {:.4} m, {} cells pressed", sunk.value(), commits.len());
        assert_eq!(commits.len(), 3);
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(1.0 / 240.0));
        let world = terrain.world();
        let floor = rut_floor(Meters::new(-sunk.value()));
        for x in -1..=1 {
            assert_eq!(rut_height(world.solid_units(CellPos::new(x, 0))), floor, "cell {x}");
        }
        let dug = world.dug().expect("dug");
        assert_eq!(world.total(), dug);
        assert!(dug.ticks(SoilKind::Snow) > 0);
    }

    /// PER-04 (c): walking in 40 % moisture clay mud (Wong's Table 2.3 row, saturation 0.88) drags more than on
    /// asphalt, and more than on the same clay at 25 %. The steps are 0.7 m (estimate, §379).
    #[test]
    fn per04c_mud_drags_more_than_asphalt() {
        let layout = Layout::standing(Build::REFERENCE);
        let sole = BootSole::of(&layout);
        let weight = layout.build.mass().value() * G;
        let step = Meters::new(0.7);
        let mud = wetted(SoilKind::Clay, 0.88);
        let firm = wetted(SoilKind::Clay, 0.55);
        let in_mud = walking_drag(&sole, Underfoot::Soil(&mud), weight, step).value();
        let on_clay = walking_drag(&sole, Underfoot::Soil(&firm), weight, step).value();
        let on_asphalt = walking_drag(&sole, Underfoot::Rigid(RigidSurface::Asphalt), weight, step).value();
        let snow = walking_drag(&sole, Underfoot::Soil(&SoilKind::Snow.params().sinkage), weight, step).value();
        eprintln!(
            "walking drag: mud {in_mud:.4} N, clay at 25 % {on_clay:.3e} N, asphalt {on_asphalt} N, snow {snow:.1} N"
        );
        assert!(on_asphalt == 0.0);
        assert!(in_mud > on_asphalt && in_mud > on_clay, "{in_mud} {on_clay}");
        assert!(snow > in_mud, "{snow} {in_mud}");
    }
}
