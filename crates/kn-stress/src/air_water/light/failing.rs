//! What breaks the light helicopter's rotor (`air-water-aero.md` §4.4, §7.2): its blades meeting something, a blade lost,
//! and its mast, a steel tube that carries what the hub hands it down to its bearing, broken by either or by the blades'
//! teeter stops.
//!
//! The mast is a 50 mm tube with a 6 mm wall in 4340 steel heat treated to 1.24 GPa (MIL-HDBK-5J, table 2.3.1.0), so it
//! breaks at about 10 kN·m of bending. A blade's section bends through edgewise at about 4 kN·m of plastic moment
//! (0.5 mm skins and a leading-edge spar in 2024-T3) and parts at a third of a radian or so, hence 1.5 kJ. Both are
//! this project's figures for a generic machine, not a maker's.

#[cfg(test)]
mod tests;

use kn_couple_air_water::{AeroBody, Piece, Strike};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Member, Pose, Section, Shape};
use kn_units::{Joules, KilogramsPerCubicMeter, Meters, Pascals};

use super::{AeroShape, LightHelicopter, PAD};

/// The mast's bearing under the hub, m.
pub(super) const BEARING: f64 = 0.3;
/// The work that bends a main blade through, and a tail rotor's.
const THROUGH: [Joules; 2] = [Joules::new(1_500.0), Joules::new(300.0)];
/// The post it can fly into: its thickness and height, m.
const POST: (f64, f64) = (0.2, 14.0);

/// The mast's section and steel.
pub(super) const fn mast() -> Member {
    let steel =
        Material { yield_strength: Pascals::new(1.12e9), ultimate_strength: Pascals::new(1.24e9), ..Material::STEEL };
    let section = Section::Tube { outer_diameter: Meters::new(0.05), wall: Meters::new(0.006) };
    Member { section, material: steel }
}

impl LightHelicopter {
    /// Sweeps both rotors' blades over the coming step; what breaks off them flies loose.
    pub(super) fn sweep(&mut self) {
        for (mount, through) in [&mut self.main, &mut self.tail].into_iter().zip(THROUGH) {
            let struck = mount.strike(&mut self.world, through, None, &[]);
            self.struck.extend(struck);
        }
        let new: Vec<Piece> = self.struck.iter().skip(self.flown).filter_map(|s| s.thrown).collect();
        self.flown = self.struck.len();
        for piece in new {
            self.fling(&piece);
        }
    }

    /// Breaks main blade `blade` off at `at` of its radius, and lets what flies off go.
    pub fn lose(&mut self, blade: u32, at: f64) -> Option<BodyId> {
        let piece = self.main.cut(&mut self.world, blade, at)?;
        self.fling(&piece)
    }

    /// Puts a broken length of blade in the world, in the air.
    fn fling(&mut self, piece: &Piece) -> Option<BodyId> {
        let id = self.world.add_body(&piece.body(Material::ALUMINIUM)).ok()?;
        let Shape::Box { half_extents } = piece.shape else { return None };
        self.loose.push(AeroBody::new(id, AeroShape::cuboid(half_extents * 2.0, Meters::new(0.0)), Vec::new()));
        Some(id)
    }

    /// Every blow its blades have struck.
    #[must_use]
    pub fn struck(&self) -> &[Strike] {
        &self.struck
    }

    /// Whether its mast has broken and its rotor gone.
    #[must_use]
    pub fn beheaded(&self) -> bool {
        self.world.is_broken(self.main.shaft)
    }

    /// Stands a steel post on the ground at `(x, z)`, set in it.
    pub fn post(&mut self, (x, z): (f64, f64)) -> Option<BodyId> {
        let (thick, tall) = POST;
        let shape = Shape::cuboid(DVec3::new(thick, tall, thick));
        let at = Pose::at(DVec3::new(x, PAD + 0.5 * tall, z));
        let steel = Material { density: KilogramsPerCubicMeter::new(7_850.0), ..Material::STEEL };
        self.world.add_body(&BodyDesc::fixed(shape, steel, at)).ok()
    }
}
