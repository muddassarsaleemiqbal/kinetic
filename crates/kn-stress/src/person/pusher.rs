//! Pushing a rolling load on concrete and on ice (`person-motion-interaction.md` §3.3's PER-13 (b), bench 4 of `person.md` §8.2): a worker leans into the push bar of a loaded platform truck of [`LOADED`] on four wheels that roll.
//! On dry concrete the push is the muscles', more than its wheels resist, and it rolls away as far as their arms reach; on ice their boots slide first and it stays.

use kn_couple_person::Person;
use kn_couple_person::hands::Press;
use kn_math::{DQuat, DVec3, det};
use kn_person::balance::lipm::G;
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Joint, Layout, Segment};
use kn_person::interact::push::push;
use kn_person::interact::reach::Grip;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, MassProperties, Material, Pose, RowSide, Shape, World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, Newtons, Radians};

use super::walker::SiteError;

/// What the platform truck weighs loaded, kg: PER-13 (b)'s pickup.
pub const LOADED: f64 = 1_500.0;
/// Its wheels' rolling resistance: solid rubber on concrete, by 0.01 to 0.015 (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §1.2, for a tyre's; the design's case takes a car's 0.013).
const ROLLING: f64 = 0.013;
/// The friction of a boot on dry concrete and on wet ice (§3.3).
const GRIPS: [f64; 2] = [0.80, 0.10];
/// Its bed, m: long, thick and wide; how high its middle stands; its wheels' radius, breadth, and place under it ahead and across.
const BED: DVec3 = DVec3::new(1.6, 0.4, 0.8);
const STANDS: f64 = 0.5;
const WHEEL: (f64, f64) = (0.15, 0.06);
const PLACE: (f64, f64) = (0.55, 0.45);
/// Its push bar's plate, m, and the height the palms are at on it.
const PLATE: DVec3 = DVec3::new(0.03, 0.8, 0.7);
const HANDS: f64 = 1.0;
/// Its near face ahead of the ankles, m, and half the palms' distance apart.
const FACE: f64 = 0.45;
const APART: f64 = 0.2;
/// Ice, by its density.
pub const ICE: Material = Material { density: KilogramsPerCubicMeter::new(917.0), ..Material::CONCRETE };
/// Steps stood before the hands come up, reached before they push, over which the push comes, and in all, before a fresh worker stands behind a truck put back.
const STOOD: u32 = 240;
const REACHED: u32 = 480;
const RISES: u32 = 240;
const WHOLE: u32 = 1_800;

/// A worker who pushes a platform truck.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Pusher {
    /// The body.
    pub person: Person,
    /// Whether they stand on ice.
    pub ice: bool,
    /// Its bed, its push bar, and its wheels.
    truck: [BodyId; 6],
    presses: [Option<Press>; 2],
    /// Where they stand, and the truck stood, world, m.
    at: DVec3,
    from: f64,
    /// Where the feet's middle was as they stood there first.
    stood: f64,
    group: u32,
    steps: u32,
    /// The furthest the truck has been rolled and the boots have slid in a push so far, m.
    pub best: (f64, f64),
}

/// The feet's middle ahead, m.
fn feet(world: &World, person: &Person) -> f64 {
    let [l, r] = [Segment::FootLeft, Segment::FootRight]
        .map(|s| person.body(s).and_then(|b| world.pose(b)).map_or(0.0, |p| p.position.x));
    0.5 * (l + r)
}

fn solid(m: f64, s: DVec3) -> MassProperties {
    let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
    MassProperties {
        mass: Kilograms::new(m),
        inertia: [i(s.y, s.z), i(s.x, s.z), i(s.x, s.y)],
        volume: CubicMeters::new(s.x * s.y * s.z),
    }
}

impl Pusher {
    /// A worker standing at `at`, the ground under them, facing `+x` and the truck; the strip both stand on is laid here, concrete or ice.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(world: &mut World, at: DVec3, ice: bool, group: u32) -> Result<Self, SiteError> {
        let pair = GRIPS.get(usize::from(ice)).copied().unwrap_or(1.0);
        let friction = pair * pair / kn_couple_person::BOOT.friction;
        let material = if ice { ICE } else { Material::CONCRETE };
        let strip = Shape::cuboid(DVec3::new(5.0, 1.0, 1.6));
        let under = Pose::at(at + DVec3::new(1.0, -0.5, 0.0));
        world.add_body(&BodyDesc::fixed(strip, Material { friction, ..material }, under)).map_err(|_| SiteError)?;
        Self::ready(world, (at, ice, group))
    }

    /// The worker and the truck in their places.
    fn ready(world: &mut World, (at, ice, group): (DVec3, bool, u32)) -> Result<Self, SiteError> {
        let person = Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(at), DVec3::Y, group)
            .map_err(|_| SiteError)?;
        let bed_at = at + DVec3::new(FACE + PLATE.x + 0.5 * BED.x, STANDS, 0.0);
        let (radius, broad) = WHEEL;
        let light = 4.0 * 6.0 + 15.0;
        let bed = world
            .add_body(
                &BodyDesc::dynamic(Shape::cuboid(BED), Material::STEEL, Pose::at(bed_at))
                    .with_mass(solid(LOADED - light, BED)),
            )
            .map_err(|_| SiteError)?;
        let plate_at = at + DVec3::new(FACE + 0.5 * PLATE.x, STANDS + 0.5 * PLATE.y, 0.0);
        let plate = world
            .add_body(
                &BodyDesc::dynamic(
                    Shape::cuboid(PLATE),
                    Material { friction: 0.5, ..Material::STEEL },
                    Pose::at(plate_at),
                )
                .with_mass(solid(15.0, PLATE)),
            )
            .map_err(|_| SiteError)?;
        let mut weld = JointDesc::new(JointKind::Fixed, plate_at - bed_at, DVec3::ZERO, DVec3::X);
        (weld.frame_parent, weld.frame_child) = (DQuat::IDENTITY, DQuat::IDENTITY);
        world.add_joint(bed, plate, &weld).map_err(|_| SiteError)?;
        world.set_group(plate, group);
        world.set_group(bed, group);
        let shape = Shape::Cylinder { half_length: Meters::new(0.5 * broad), radius: Meters::new(radius) };
        let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let mut truck = [bed, plate, bed, bed, bed, bed];
        for (slot, (x, z)) in truck.iter_mut().skip(2).zip([(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)]) {
            let hub = DVec3::new(x * PLACE.0, radius - STANDS, z * PLACE.1);
            let wheel = world
                .add_body(
                    &BodyDesc::dynamic(shape, Material::RUBBER, Pose::new(bed_at + hub, turn))
                        .with_mass(solid(6.0, DVec3::new(broad, 2.0 * radius, 2.0 * radius))),
                )
                .map_err(|_| SiteError)?;
            world.ignore_contacts(bed, wheel);
            let mut pin = JointDesc::new(JointKind::Hinge { limits: None }, hub, DVec3::ZERO, DVec3::X);
            pin.frame_parent = turn;
            pin.frame_child = DQuat::IDENTITY;
            let pin = world.add_joint(bed, wheel, &pin).map_err(|_| SiteError)?;
            let cap = 0.25 * ROLLING * LOADED * G * radius;
            let row = [RowSide::Joint { joint: pin, j: DVec3::X }];
            world
                .add_external_row(&row, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 })
                .map_err(|_| SiteError)?;
            *slot = wheel;
        }
        let (from, stood) = (bed_at.x, feet(world, &person));
        Ok(Self { person, ice, truck, presses: [None; 2], at, from, stood, group, steps: 0, best: (0.0, 0.0) })
    }

    /// How far the truck has rolled, m.
    #[must_use]
    pub fn rolled(&self, world: &World) -> f64 {
        let [bed, ..] = self.truck;
        world.pose(bed).map_or(0.0, |p| p.position.x - self.from)
    }

    /// How hard the hands push, N.
    #[must_use]
    pub fn pushing(&self, world: &World) -> f64 {
        self.presses.iter().flatten().map(|p| p.force(world)).sum()
    }

    /// Sets the drives for the next step.
    pub fn control(&mut self, world: &mut World) {
        let weight = Newtons::new(self.person.layout().build.mass().value() * G);
        // They push as on concrete: what their boots hold is for the ice to say.
        let most = push(GRIPS.first().copied().unwrap_or(1.0), weight, 1.0).sustained.value();
        let since = self.steps.saturating_sub(REACHED);
        let share = det::min(f64::from(since) / f64::from(RISES), 1.0);
        let [_, plate, ..] = self.truck;
        let rolled = self.rolled(world);
        let sides = [Side::Left, Side::Right];
        let place = |side: Side, depth: f64| {
            let z = if side == Side::Left { -APART } else { APART };
            self.at + DVec3::new(FACE + rolled + depth, HANDS, z)
        };
        let down = self.person.pelvis(world).is_none_or(|p| p.y - self.at.y < 0.6);
        let mut posture = self.person.balance_posture(world, DVec3::X);
        if self.steps >= STOOD && !down {
            let deep = -0.02 + 0.07 * share;
            let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
            for side in sides {
                for d in [deep, 0.03, 0.015, 0.0, -0.02] {
                    let grip = Grip { point: place(side, det::min(d, deep)), hand };
                    if self.person.reach_posture(world, side, &grip, Radians::new(0.3), &mut posture).is_ok() {
                        break;
                    }
                }
            }
            if since > 0 && self.presses.iter().any(Option::is_none) {
                let to = sides.map(|s| self.person.press(world, s, plate, place(s, 0.0), (DVec3::X, 0.5 * most)).ok());
                self.presses = to;
            }
            let lift = self.person.layout().joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
            let ground = self.person.ankles(world).map_or(self.at.y, |a| a.y - lift);
            posture.hands = self.person.brace(world, DVec3::X, &self.presses, (ground, most * share));
        }
        self.person.hold(world, &posture);
    }

    /// After a step: how far it has come, and, once the push is over, a fresh worker behind the truck put back.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn advance(&mut self, world: &mut World) -> Result<(), SiteError> {
        self.steps += 1;
        let slid = (feet(world, &self.person) - self.stood).abs();
        self.best = (det::max(self.best.0, self.rolled(world)), det::max(self.best.1, slid));
        if self.steps < WHOLE {
            return Ok(());
        }
        let people = Segment::ALL.iter().filter_map(|s| self.person.body(*s));
        for body in people.chain(self.truck) {
            world.remove_body(body);
        }
        let best = self.best;
        *self = Self::ready(world, (self.at, self.ice, self.group))?;
        self.best = best;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::Pusher;
    use kn_math::DVec3;
    use kn_physics::{Settings, World};

    /// PER-13 (b) with a truck on its own wheels: on concrete it rolls off under 250 N against the 191 N its wheels resist, and the boots hold; on ice the boots slide away and it stays. Both stand there again for the next push.
    #[test]
    fn a_loaded_truck_rolls_on_concrete_and_not_on_ice() {
        let got = [false, true].map(|ice| {
            let mut world = World::new(Settings::default());
            let mut p = Pusher::new(&mut world, DVec3::ZERO, ice, 1).unwrap();
            let mut most = 0.0_f64;
            for k in 0..2_000 {
                p.control(&mut world);
                world.step();
                most = most.max(p.pushing(&world));
                p.advance(&mut world).unwrap();
                if k % 240 == 239 {
                    println!(
                        "ice {ice}, {} s: {:.1} N, rolled {:.4} m, {:.3?}",
                        k / 240 + 1,
                        p.pushing(&world),
                        p.rolled(&world),
                        p.best
                    );
                }
            }
            assert!(p.rolled(&world).abs() < 1e-3 && p.steps == 200);
            (most, p.best)
        });
        println!("{got:.3?}");
        let [(dry, (far, held)), (_, (stays, slides))] = got;
        assert!((dry - 250.0).abs() < 5.0 && far > 0.2 && held < 0.02, "{got:?}");
        assert!(stays < 0.01 && slides > 0.05, "{got:?}");
    }
}
