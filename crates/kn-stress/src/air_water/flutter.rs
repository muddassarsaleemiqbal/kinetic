//! The tunnel's sprung wing (`docs/catalogue/aero.md`, `wing`; decisions §867): a foam wing on a flat aluminium spar, stood on the floor by its root, that
//! bends and twists as the wind likes ([`SprungWing`]).
//!
//! Its spar is 28 % of the chord behind the nose and its weight 45 %, so a twist swings the weight and the weight twists it: past some wind the two feed
//! each other, it flutters, and the spar breaks. A lead rod in its nose brings the weight up to the spar, as every aileron and many a wing carries,
//! and it stands in any wind the tunnel has. Then an aileron on its outer panels, left free, whose weight is behind its hinge, sets the leaded wing going
//! again at a lower wind yet; lead ahead of its hinge puts that off, and a taut cable stops it (§868).

use kn_aero_surface::{Flap, Section, Strip, Wing};
use kn_couple_air_water::{Medium, SprungWing};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, Bushing, JointDesc, JointId, JointKind, MassProperties, Material, Member, Pose, Shape, World,
};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian,
    NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter, PascalSeconds, Radians,
};

use super::fleet::PER_FRAME;

/// Its height, chord and thickness, m, and the pieces it is cut in.
pub(super) const WING: (f64, f64, f64, u32) = (2.0, 0.5, 0.045, 8);
/// Its spar, a flat bar, m, and where it stands behind the nose, a share of the chord.
const SPAR: ([f64; 2], f64) = ([0.08, 0.008], 0.28);
/// The foam and its skin, kg/m, and where the wing's weight is with them, a share of the chord.
const FOAM: (f64, f64) = (1.5, 0.45);
/// The lead rod: kg/m, and where it lies, a share of the chord.
const LEAD: (f64, f64) = (1.8, 0.02);
/// The aileron: the panels it spans, its share of the chord, its mass, kg, where that is behind its hinge, m, and its lead, kg, on an arm ahead of it, m.
const AILERON: (core::ops::Range<usize>, f64, (f64, f64), (f64, f64)) = (5..8, 0.25, (0.4, 0.045), (0.36, 0.05));

/// How far the aileron's stops let it turn, rad, and how stiffly its cable holds it, N·m/rad and N·m·s/rad.
const STOPS: f64 = 0.45;
const CABLE: (f64, f64) = (40.0, 0.01);

/// How the wing is balanced.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Leaded {
    /// Nowhere: its weight is behind its spar.
    #[default]
    Bare,
    /// In its nose.
    Nose,
    /// In its nose, with a free aileron that has none.
    Loose,
    /// In its nose and ahead of the aileron's hinge.
    Both,
    /// In its nose, the aileron without lead held by its cable.
    Held,
}

impl Leaded {
    /// The `n`th, round and round.
    #[must_use]
    pub const fn nth(n: u32) -> Self {
        match n % 5 {
            0 => Self::Bare,
            1 => Self::Nose,
            2 => Self::Loose,
            3 => Self::Both,
            _ => Self::Held,
        }
    }
}

/// The share of critical its spar and skin damp it by, at the rate it flutters at, rad/s.
const DAMPED: (f64, f64) = (0.01, 36.0);
/// How much the tunnel's wind wanders from side to side, a share of it, and how fast, rad/s.
const WANDERS: (f64, [f64; 2]) = (0.003, [2.3, 23.0]);

/// The wing on its stand.
pub(super) struct Sprung {
    pub(super) world: World,
    /// The wing, and each piece of it that has broken off, by the place of its lowest panel.
    wings: Vec<(usize, SprungWing)>,
    pieces: Vec<BodyId>,
    joints: Vec<JointId>,
    steps: u32,
    /// The tip's farthest sway each way over the last second and the one before, m.
    sways: [f64; 2],
}

/// The panels' mass a metre, kg, its middle behind the nose, a share of the chord, and its moment about its middle, kg·m.
fn weight(leaded: bool) -> (f64, f64, f64) {
    let [wide, thick] = SPAR.0;
    let bar = Material::ALUMINIUM.density.value() * wide * thick;
    let plain = bar + FOAM.0;
    let lead = if leaded { LEAD.0 } else { 0.0 };
    let mass = plain + lead;
    let middle = (plain * FOAM.1 + lead * LEAD.1) / mass;
    let chord = WING.1;
    // The foam and skin spread along the chord, the bar and the lead where they are.
    let about = |m: f64, at: f64| m * (at - middle) * (at - middle) * chord * chord;
    let foam = (plain * FOAM.1 - bar * SPAR.1) / FOAM.0;
    let own = FOAM.0 * chord * chord / 12.0 + bar * wide * wide / 12.0;
    (mass, middle, own + about(FOAM.0, foam) + about(bar, SPAR.1) + about(lead, LEAD.1))
}

/// The spar's stiffness, N·m²: twisting, bending with the lift and bending edgeways.
fn stiffness() -> [f64; 3] {
    let [wide, thick] = SPAR.0;
    let (e, nu) = (Material::ALUMINIUM.youngs_modulus.value(), Material::ALUMINIUM.poissons_ratio);
    let flat = wide * thick * thick * thick;
    [0.94 * flat / 3.0 * e / (2.0 * (1.0 + nu)), e * flat / 12.0, e * thick * wide * wide * wide / 12.0]
}

/// Hangs the aileron on the middle one of the `pieces` it spans, its hinge `behind` the wing's quarter chord, m.
fn hang_aileron(
    world: &mut World,
    wing: &mut SprungWing,
    pieces: &[BodyId],
    behind: f64,
    leaded: Leaded,
) -> Option<()> {
    let (spans, share, (mass, middle), (lead, arm)) = AILERON;
    let on = *pieces.get((spans.start + spans.end) / 2)?;
    let pose = world.pose(on)?;
    let (deep, long) = (share * WING.1, WING.0 / f64::from(WING.3) * f64::from(u32::try_from(spans.len()).ok()?));
    let lead = if leaded == Leaded::Both { lead } else { 0.0 };
    let all = mass + lead;
    let at = (mass * middle - lead * arm) / all;
    let about = |m: f64, x: f64| m * (x - at) * (x - at);
    let pitch = mass * deep * deep / 18.0 + about(mass, middle) + about(lead, -arm);
    let thin = all * long * long / 12.0;
    let shape = Shape::cuboid(DVec3::new(2.0 * (deep - at), long, 0.4 * WING.2));
    let props = MassProperties {
        mass: Kilograms::new(all),
        inertia: [thin, pitch, thin + pitch].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let hinge = behind - pose.position.x;
    let place = Pose::at(DVec3::new(behind + at, pose.position.y, 0.0));
    let body = world.add_body(&BodyDesc::dynamic(shape, Material::ALUMINIUM, place).with_mass(props)).ok()?;
    world.set_group(body, 7);
    let stops = Some([-STOPS, STOPS].map(Radians::new));
    let mut desc = JointDesc::new(JointKind::Hinge { limits: stops }, DVec3::X * hinge, DVec3::X * -at, DVec3::Y);
    if leaded == Leaded::Held {
        desc.compliance.angular_stiffness = NewtonMetersPerRadian::new(CABLE.0);
        desc.compliance.angular_damping = NewtonMeterSecondsPerRadian::new(CABLE.1);
    }
    world.add_joint(on, body, &desc).ok()?;
    spans.for_each(|i| {
        wing.hinge(world, i, body);
    });
    Some(())
}

impl Sprung {
    /// The wing on the tunnel's `floor`.
    pub(super) fn new(mut world: World, floor: BodyId, leaded: Leaded) -> Option<Self> {
        let (high, chord, thick, count) = WING;
        let long = high / f64::from(count);
        let foot = world.pose(floor)?.position;
        let (mass, middle, pitch) = weight(leaded != Leaded::Bare);
        let behind = |share: f64| (share - 0.25) * chord;
        let place = Pose::at(DVec3::Y * 0.05);
        let (mut last, mut from) = (floor, place.transform_point(DVec3::X * behind(SPAR.1)) - foot);
        let (mut pieces, mut joints, mut strips) = (Vec::new(), Vec::new(), Vec::new());
        let flapped = !matches!(leaded, Leaded::Bare | Leaded::Nose);
        for i in 0..count {
            let at = long * f64::from(i);
            let flap = (flapped && AILERON.0.contains(&pieces.len())).then_some(Flap::new(AILERON.1));
            // As far as the aileron's hinge where there is one.
            let deep = if flap.is_some() { 2.0 * (1.0 - AILERON.1 - middle) * chord } else { chord };
            let shape = Shape::cuboid(DVec3::new(deep, long, thick));
            let (m, thin) = (mass * long, mass * long * long * long / 12.0);
            let props = MassProperties {
                mass: Kilograms::new(m),
                inertia: [thin, pitch * long, thin + pitch * long].map(KilogramMetersSquared::new),
                volume: shape.volume(),
            };
            let pose =
                Pose::new(place.transform_point(DVec3::new(behind(middle), at + 0.5 * long, 0.0)), DQuat::IDENTITY);
            let piece = world.add_body(&BodyDesc::dynamic(shape, Material::ALUMINIUM, pose).with_mass(props)).ok()?;
            world.set_group(piece, 7);
            // Half a piece's bend and twist at the root, a whole one's between two.
            let share = if i == 0 { 2.0 } else { 1.0 } / long;
            let springs = stiffness().map(|k| k * share);
            let pins = 1.0e7;
            let bushing = Bushing {
                linear: [NewtonsPerMeter::new(pins); 3],
                linear_damping: [NewtonSecondsPerMeter::new(0.2 * det::sqrt(pins * m)); 3],
                // The joint's x goes up the span, its y to the nose and its z to the lift's side.
                angular: springs.map(NewtonMetersPerRadian::new),
                angular_damping: springs.map(|k| NewtonMeterSecondsPerRadian::new(2.0 * DAMPED.0 / DAMPED.1 * k)),
                ..Bushing::default()
            };
            let to = DVec3::new(behind(SPAR.1) - behind(middle), -0.5 * long, 0.0);
            let desc = JointDesc::new(JointKind::Bushing(bushing), from, to, DVec3::Y).with_member(Member {
                section: kn_physics::Section::Rectangle { y: Meters::new(SPAR.0[0]), z: Meters::new(SPAR.0[1]) },
                material: Material::ALUMINIUM,
            });
            joints.push(world.add_joint(last, piece, &desc).ok()?);
            strips.push(Strip {
                start: DVec3::Y * at,
                end: DVec3::Y * (at + long),
                control: 0.5,
                chord: Meters::new(chord),
                twist: Radians::new(0.0),
                section: section(),
                flap,
                ice: kn_aero_surface::Ice::default(),
            });
            pieces.push(piece);
            (last, from) = (piece, DVec3::new(to.x, 0.5 * long, 0.0));
        }
        let mut wing = SprungWing::new(&world, Wing::new(strips, DVec3::X), place, &pieces)?;
        if flapped {
            hang_aileron(&mut world, &mut wing, &pieces, behind(1.0 - AILERON.1), leaded)?;
        }
        Some(Self { world, wings: vec![(0, wing)], pieces, joints, steps: 0, sways: [0.0; 2] })
    }

    /// One 60 fps frame in a wind of `speed` along x.
    pub(super) fn frame(&mut self, speed: f64, (density, viscosity, sound): (f64, f64, f64)) {
        for _ in 0..PER_FRAME {
            let t = f64::from(self.steps) * self.world.settings().step.value();
            let (share, [slow, fast]) = WANDERS;
            let across = share * speed * (det::sin(slow * t) + det::sin(fast * t));
            let medium = Medium {
                wind: DVec3::new(speed, 0.0, across),
                density: KilogramsPerCubicMeter::new(density),
                viscosity: PascalSeconds::new(viscosity),
                sound: MetersPerSecond::new(sound),
            };
            for (_, wing) in &mut self.wings {
                wing.load(&mut self.world, &medium, &|_| DVec3::ZERO);
            }
            self.world.step();
            self.part();
            self.steps += 1;
            if self.steps.is_multiple_of(240) {
                self.sways = [0.0, self.sways[0]];
            }
            if let Some((sway, _)) = self.tip() {
                self.sways[0] = det::max(self.sways[0], sway.abs());
            }
        }
    }

    /// Parts the wing where its spar has just broken.
    fn part(&mut self) {
        for (at, &joint) in self.joints.iter().enumerate() {
            if self.world.is_broken(joint)
                && let Some(k) = self.wings.iter().rposition(|(from, _)| *from < at)
                && !self.wings.iter().any(|(from, _)| *from == at)
                && let Some((from, wing)) = self.wings.get_mut(k)
            {
                let off = wing.split_off(at - *from);
                self.wings.insert(k + 1, (at, off));
            }
        }
    }

    /// How far its tip stands to the side, m, and how far it is twisted, rad; `None` once it has broken.
    pub(super) fn tip(&self) -> Option<(f64, f64)> {
        let pose = self.world.pose(*self.pieces.last()?).filter(|_| !self.broken())?;
        let nose = pose.rotation * DVec3::NEG_X;
        Some((pose.position.z, det::asin(nose.z)))
    }

    /// The farthest its tip has swayed over the last second or so, m.
    pub(super) fn sway(&self) -> f64 {
        det::max(self.sways[0], self.sways[1])
    }

    /// Whether its spar has broken.
    pub(super) fn broken(&self) -> bool {
        self.joints.iter().any(|&j| self.world.is_broken(j))
    }

    /// The most its spar is loaded, a share of what breaks it.
    pub(super) fn loaded(&self) -> f64 {
        self.joints
            .iter()
            .filter(|&&j| !self.world.is_broken(j))
            .filter_map(|&j| self.world.joint_stress(j))
            .map(|s| s.utilisation)
            .fold(0.0, det::max)
    }
}

/// Its section, 9 % thick and symmetric.
fn section() -> Section {
    Section {
        lift_max: 1.1,
        lift_min: -1.1,
        drag_min: 0.01,
        drag_lift: 0.008,
        thickness: 0.09,
        aspect: 4.0,
        ..Section::thin(0.01)
    }
}

#[cfg(test)]
mod tests;
