//! The one owner of drawn bodies (`docs/design/look-stability.md`, MS-12).
//!
//! A lab says which bodies it has and where, after every beat; [`Cast`] draws those and no others. A body that came in
//! is dressed and drawn in that very picture, one that is there is moved, and one that went is taken away: none is drawn
//! twice and none is left behind. One whose shape changes wears a mesh of its own that is changed in its place (MS-11):
//! taken away and made again, it could miss a picture between the two.

use core::any::Any;
use core::hash::Hash;
use std::sync::Arc;

use bevy::ecs::system::SystemParam;
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use kn_body::Material;
use kn_geom::Shape;

use crate::beat::{Before, Leap};
use crate::draw::{drum, f32_of, shape_mesh};
use crate::slim::Slim;
use crate::stage::Placed;

/// A drawn body, by what its lab calls it.
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Actor<K: Send + Sync + 'static>(pub K);

/// What a body is drawn with: its mesh and its paint, and a mark on it if it has one.
#[derive(Clone, Debug)]
pub struct Dress {
    /// Its mesh.
    pub mesh: Handle<Mesh>,
    /// Its paint.
    pub paint: Handle<StandardMaterial>,
    /// A small part fixed to it, with its own paint.
    pub mark: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    /// How far it may go in a beat and still be on its way there.
    pub leap: Leap,
}

/// A paint: its colour, and whether it is bare metal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Paint {
    /// Its colour, sRGB.
    pub rgb: [u8; 3],
    /// Bare metal shines; anything else is dull.
    pub metal: bool,
}

impl Paint {
    /// Aluminium's colour.
    pub const ALUMINIUM: [u8; 3] = [190, 196, 204];

    /// Iron's, steel's, glass's, wood's and ice's.
    const IRON: [u8; 3] = [118, 122, 130];
    const STEEL: [u8; 3] = [150, 158, 170];
    const GLASS: [u8; 3] = [178, 204, 212];
    const WOOD: [u8; 3] = [176, 128, 78];
    const ICE: [u8; 3] = [214, 230, 240];

    /// A material's own look: steel, iron, aluminium, glass, ice, wood, concrete, rubber.
    #[must_use]
    pub fn of(material: &Material) -> Self {
        Self::named(material).1
    }

    /// What a material is, near enough for a label, and its own look. Metals, glass, ice and wood are known by their stiffness, for a hollow body of theirs is a
    /// solid one of a thinned metal to the solver, as light as wood; the rest by their density.
    #[must_use]
    pub fn named(material: &Material) -> (&'static str, Self) {
        let (stiff, dense) = (material.youngs_modulus.value(), material.density.value());
        let dull = |rgb| Self { rgb, metal: false };
        let bare = |rgb| Self { rgb, metal: true };
        if dense > 12_000.0 {
            ("something dense", bare(Self::STEEL))
        } else if stiff > 150e9 || dense > 7_000.0 && stiff < 60e9 {
            ("steel", bare(Self::STEEL))
        } else if stiff > 90e9 {
            ("iron", bare(Self::IRON))
        } else if stiff > 60e9 && material.crushes.is_some() {
            ("glass", dull(Self::GLASS))
        } else if stiff > 60e9 {
            ("aluminium", bare(Self::ALUMINIUM))
        } else if stiff > 5e9 && material.ultimate_strength.value() < 2e6 && dense < 1_000.0 {
            ("ice", dull(Self::ICE))
        } else if (5e9..20e9).contains(&stiff) {
            // A full crate may weigh what it likes.
            ("wood", dull(Self::WOOD))
        } else if dense > 1_500.0 {
            ("concrete", dull([160, 156, 148]))
        } else if dense > 800.0 {
            ("rubber or plastic", dull([40, 40, 44]))
        } else if dense > 100.0 {
            ("wood", dull(Self::WOOD))
        } else {
            ("foam", dull(Self::WOOD))
        }
    }

    /// The same, of another colour.
    #[must_use]
    pub const fn coloured(self, rgb: [u8; 3]) -> Self {
        Self { rgb, ..self }
    }
}

/// How much lighter than a dark paint a cylinder's mark is, and how much darker than a light one, in linear light.
const LIGHTER: f32 = 6.0;
const DARKER: f32 = 0.3;

/// The steps a mark fades in.
const FADES: u8 = 3;

/// A mesh wanted: its shape, and for a marked cylinder whether its mark is lighter than its paint, and how many of [`FADES`] of it are left.
type Cut = (Shape, Option<(bool, u8)>);

/// A marked cylinder's meshes, its mark whole and [`FADES`] steps fainter down to none.
#[derive(Component, Clone, Debug)]
pub(crate) struct Marks([Handle<Mesh>; 4]);

/// How many of [`FADES`] steps of its mark are left on a drum that turns by `turn` rad from one picture to the next. Its mark is a sixth of a radian either
/// way of its middle: past a radian a picture it no longer moves but shows here and there, a flash where an eye sees a ring, and by two it is gone.
fn left(turn: f64) -> u8 {
    let share = f32_of(2.0 - turn).clamp(0.0, 1.0) * f32::from(FADES);
    (0..FADES).filter(|k| share > f32::from(*k) + 0.5).map(|k| k + 1).max().unwrap_or(0)
}

/// A drum whose mark fades: where it is and was, its meshes and the one it wears.
type Fading = (&'static Placed, &'static Before, &'static Marks, &'static mut Mesh3d);

/// Marks go as fast as an eye loses them. A drum that says no rate goes by how far it turned in the last beat.
pub(crate) fn fade(clock: Res<Time<Virtual>>, mut drums: Query<Fading, Changed<Placed>>) {
    let speed = clock.relative_speed_f64();
    for (placed, before, marks, mut mesh) in &mut drums {
        let said = placed.whirl.rate.length() * crate::beat::BEAT.as_secs_f64();
        let went = before.0.map_or(0.0, |b| b.rotation.angle_between(placed.rotation));
        let left = left(said.max(went) * speed);
        if let Some(worn) = marks.0.get(usize::from(FADES.saturating_sub(left))) {
            mesh.set_if_neq(Mesh3d(worn.clone()));
        }
    }
}

/// The meshes and paints made so far, each shared by every body that wears it, so that Bevy draws them together.
#[derive(Resource, Default)]
pub(crate) struct Made {
    shapes: Vec<(Cut, Handle<Mesh>)>,
    paints: Vec<(Paint, Handle<StandardMaterial>)>,
    /// How many meshes it may come to before those that nothing wears are let go of.
    full: usize,
}

/// How many meshes are kept whether anything wears them or not: a bench built again finds its own.
const KEEPS: usize = 512;

impl Made {
    /// Keeps `mesh` for `cut`. A hose, a flame or a jet is another shape at every beat, so past [`KEEPS`] the meshes that nothing but
    /// this holds are let go of, and are not looked through again until there are twice as many as were left.
    fn keep(&mut self, cut: Cut, mesh: Handle<Mesh>) {
        self.shapes.push((cut, mesh));
        if self.shapes.len() > self.full.max(KEEPS) {
            self.shapes.retain(|(_, h)| !matches!(h, Handle::Strong(held) if Arc::strong_count(held) == 1));
            self.full = 2 * self.shapes.len();
        }
    }
}

/// Where a body's dress comes from.
#[derive(SystemParam)]
pub struct Wardrobe<'w> {
    made: ResMut<'w, Made>,
    /// The meshes, for one made for this body.
    pub meshes: ResMut<'w, Assets<Mesh>>,
    /// The materials, for one mixed for this body.
    pub materials: ResMut<'w, Assets<StandardMaterial>>,
}

impl Wardrobe<'_> {
    /// A solver's shape, painted. A cylinder has a mark by which its turning shows ([`drum`]), lighter on a dark paint.
    pub fn plain(&mut self, shape: Shape, paint: Paint) -> Dress {
        let round = matches!(shape, Shape::Cylinder { .. });
        let dark = paint.rgb.iter().all(|c| *c < 90);
        let mesh = self.made((shape, round.then_some((dark, FADES))));
        Dress { mesh, paint: self.paint(paint), mark: None, leap: Leap::default() }
    }

    /// The meshes a marked cylinder that wears `mesh` fades by, if it is one of those.
    fn marks(&mut self, mesh: &Handle<Mesh>) -> Option<Marks> {
        let &((shape, mark), _) = self.made.shapes.iter().find(|(_, h)| h == mesh)?;
        let (dark, FADES) = mark? else { return None };
        Some(Marks([3, 2, 1, 0].map(|left| self.made((shape, Some((dark, left)))))))
    }

    /// The mesh of a solver's shape, unmarked.
    pub fn shape(&mut self, shape: Shape) -> Handle<Mesh> {
        self.made((shape, None))
    }

    /// The mesh of a shape, marked lighter or darker than its paint if it is a marked cylinder, made once.
    fn made(&mut self, wanted: Cut) -> Handle<Mesh> {
        if let Some((_, h)) = self.made.shapes.iter().find(|(s, _)| *s == wanted) {
            return h.clone();
        }
        let mesh = match wanted {
            (Shape::Cylinder { half_length, radius }, Some((dark, left))) => {
                let mark = if dark { LIGHTER } else { DARKER };
                let faded = 1.0 + (mark - 1.0) * f32::from(left) / f32::from(FADES);
                drum([f32_of(half_length.value()), f32_of(radius.value())], faded)
            }
            (shape, _) => shape_mesh(shape),
        };
        let h = self.meshes.add(mesh);
        self.made.keep(wanted, h.clone());
        h
    }

    /// How slim the shape that `mesh` is of is, if it is one of the solver's and slim.
    fn slim(&self, mesh: &Handle<Mesh>) -> Option<Slim> {
        self.made.shapes.iter().find(|(_, h)| h == mesh).and_then(|((s, _), _)| Slim::of(s))
    }

    /// A paint.
    pub fn paint(&mut self, paint: Paint) -> Handle<StandardMaterial> {
        if let Some((_, h)) = self.made.paints.iter().find(|(p, _)| *p == paint) {
            return h.clone();
        }
        let [r, g, b] = paint.rgb.map(|c| f32::from(c) / 255.0);
        let h = self.materials.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            perceptual_roughness: if paint.metal { 0.45 } else { 0.85 },
            metallic: if paint.metal { 0.6 } else { 0.0 },
            ..default()
        });
        self.made.paints.push((paint, h.clone()));
        h
    }
}

/// A body that is on.
struct On {
    entity: Entity,
    /// The showing it was last in; none for a sheet, which stays until the stage is cleared.
    last: Option<u64>,
    /// The mesh that is its own, once it has worn one.
    own: Option<Handle<Mesh>>,
    /// What its lab said of it when it was dressed, and how often it has been dressed again since.
    what: Box<dyn Any + Send + Sync>,
    again: u32,
}

/// How often a body may be dressed again before it is said, once: each new shape is a mesh that is made and sent to the card, so one that changes at every beat
/// should be scaled ([`Placed::scale`]) or wear a mesh of its own ([`Cast::wear`]).
const AGAIN: u32 = 240;

/// Who is on.
#[derive(Resource)]
pub struct Roll<K: Send + Sync + 'static> {
    on: HashMap<K, On>,
    showing: u64,
}

impl<K: Send + Sync + 'static> Default for Roll<K> {
    fn default() -> Self {
        Self { on: HashMap::default(), showing: 0 }
    }
}

/// What of a body changes while it is on.
type Worn =
    (&'static mut Placed, &'static mut Before, &'static mut Mesh3d, &'static mut MeshMaterial3d<StandardMaterial>);

/// The bodies a lab draws, known by `K`.
#[derive(SystemParam)]
pub struct Cast<'w, 's, K: Copy + Eq + Hash + Send + Sync + 'static> {
    commands: Commands<'w, 's>,
    roll: ResMut<'w, Roll<K>>,
    wardrobe: Wardrobe<'w>,
    worn: Query<'w, 's, Worn, With<Actor<K>>>,
}

/// Gives a body just dressed what goes with its mesh.
fn accessories(
    body: &mut EntityCommands,
    slim: Option<Slim>,
    marks: Option<Marks>,
    mark: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
) {
    if let Some(slim) = slim {
        body.insert(slim);
    }
    if let Some(marks) = marks {
        body.insert(marks);
    }
    if let Some((mesh, paint)) = mark {
        body.with_child((Mesh3d(mesh), MeshMaterial3d(paint)));
    }
}

/// Something said of a body only for when it is first dressed: that it is another later changes nothing.
#[derive(Clone, Copy, Debug)]
pub struct Once<T>(pub T);

impl<T> PartialEq for Once<T> {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl<K: Copy + Eq + Hash + Send + Sync + 'static> Cast<'_, '_, K> {
    /// Draws `bodies` and no others, each where it is; `dress` is asked for each that is new, from what its lab says of
    /// it, and again for one of which its lab says something else than it did. That one changes in its place.
    pub fn show<T: PartialEq + Clone + Send + Sync + 'static>(
        &mut self,
        bodies: impl IntoIterator<Item = (K, Placed, T)>,
        mut dress: impl FnMut(T, &mut Wardrobe) -> Option<Dress>,
    ) {
        let roll = &mut *self.roll;
        roll.showing += 1;
        for (key, place, what) in bodies {
            if let Some(on) = roll.on.get_mut(&key) {
                on.last = Some(roll.showing);
                if let Ok((mut placed, ..)) = self.worn.get_mut(on.entity) {
                    placed.set_if_neq(place);
                }
                if on.own.is_some() || on.what.downcast_ref::<T>() == Some(&what) {
                    continue;
                }
                let Some(d) = dress(what.clone(), &mut self.wardrobe) else { continue };
                on.what = Box::new(what);
                let (slim, marks) = (self.wardrobe.slim(&d.mesh), self.wardrobe.marks(&d.mesh));
                let Ok((_, mut before, mut mesh, mut paint)) = self.worn.get_mut(on.entity) else { continue };
                paint.set_if_neq(MeshMaterial3d(d.paint));
                if mesh.0 == d.mesh {
                    continue;
                }
                // Another thing in its place does not come from where that one was.
                (mesh.0, *before) = (d.mesh, Before(None));
                on.again = on.again.saturating_add(1);
                debug!("another shape, the {}th: {}", on.again, core::any::type_name::<K>());
                if on.again == AGAIN {
                    warn!("a body has changed its shape {AGAIN} times: {}", core::any::type_name::<K>());
                }
                let mut body = self.commands.entity(on.entity);
                body.remove::<(Slim, Marks)>().despawn_children();
                body.insert(d.leap);
                accessories(&mut body, slim, marks, d.mark);
                continue;
            }
            let Some(d) = dress(what.clone(), &mut self.wardrobe) else { continue };
            let (slim, marks) = (self.wardrobe.slim(&d.mesh), self.wardrobe.marks(&d.mesh));
            let mut body = self.commands.spawn((Actor(key), Mesh3d(d.mesh), MeshMaterial3d(d.paint), d.leap, place));
            accessories(&mut body, slim, marks, d.mark);
            let on = On { entity: body.id(), last: Some(roll.showing), own: None, what: Box::new(what), again: 0 };
            roll.on.insert(key, on);
        }
        let (showing, commands) = (roll.showing, &mut self.commands);
        roll.on.retain(|_, on| {
            let stays = on.last.is_none_or(|last| last == showing);
            if !stays {
                commands.entity(on.entity).despawn();
            }
            stays
        });
    }

    /// Puts `mesh` on a body that is on, for no other to wear, where its last one was.
    pub fn wear(&mut self, key: K, mesh: Mesh) {
        let Some(on) = self.roll.on.get_mut(&key) else { return };
        if let Some(own) = &on.own {
            // The handle is held here, so its place in the store is still there.
            let _ = self.wardrobe.meshes.insert(own, mesh);
            return;
        }
        let made = self.wardrobe.meshes.add(mesh);
        self.commands.entity(on.entity).remove::<Marks>();
        if let Ok((_, _, mut worn, _)) = self.worn.get_mut(on.entity) {
            worn.0 = made.clone();
        } else {
            // It came on in this very run of the lab's systems.
            self.commands.entity(on.entity).insert(Mesh3d(made.clone()));
        }
        on.own = Some(made);
    }

    /// Paints a body that is on. Taken away and dressed again in another colour, it would not be on its way from where
    /// it was, and would jump.
    pub fn paint(&mut self, key: K, paint: Paint) {
        let Some(on) = self.roll.on.get(&key) else { return };
        if let Ok((.., mut worn)) = self.worn.get_mut(on.entity) {
            let made = self.wardrobe.paint(paint);
            worn.set_if_neq(MeshMaterial3d(made));
        }
    }

    /// Lays a sheet, a mesh that stands somewhere of its own (ground, water, a map), at `place`: the first time with
    /// `paint`, and after that in the place of the last one, all at once.
    pub fn lay(
        &mut self,
        key: K,
        place: Placed,
        mesh: Mesh,
        paint: impl FnOnce(&mut Wardrobe) -> Handle<StandardMaterial>,
    ) {
        if let Some(on) = self.roll.on.get(&key) {
            if let Ok((mut placed, mut before, ..)) = self.worn.get_mut(on.entity) {
                // It does not go there from where it was.
                (*placed, *before) = (place, Before(None));
            }
            self.wear(key, mesh);
            return;
        }
        let paint = paint(&mut self.wardrobe);
        let own = self.wardrobe.meshes.add(mesh);
        let entity = self.commands.spawn((Actor(key), Mesh3d(own.clone()), MeshMaterial3d(paint), place)).id();
        self.roll.on.insert(key, On { entity, last: None, own: Some(own), what: Box::new(()), again: 0 });
    }

    /// Whether `key` is on.
    #[must_use]
    pub fn has(&self, key: K) -> bool {
        self.roll.on.contains_key(&key)
    }

    /// Takes every body away: another bench comes on, whose bodies may be called the same.
    pub fn clear(&mut self) {
        for (_, on) in self.roll.on.drain() {
            self.commands.entity(on.entity).despawn();
        }
    }
}

/// Takes away what was drawn of the last bench, before the pieces of the next that are called the same are drawn: kept, they would be on
/// their way from where the last bench had them.
pub fn swept<K: Copy + Eq + Hash + Send + Sync + 'static>(mut cast: Cast<K>) {
    cast.clear();
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_math::DVec3;
    use kn_units::Meters;

    /// A material is known for what it is, and a thinned metal, a hollow part's, still for that metal.
    #[test]
    fn a_hollow_metal_part_is_no_wood() {
        let named = |m: Material| Paint::named(&m).0;
        let thinned = |m: Material, d: f64| Material { density: kn_units::KilogramsPerCubicMeter::new(d), ..m };
        let whole = [Material::STEEL, Material::IRON, Material::ALUMINIUM, Material::CONCRETE, Material::RUBBER];
        assert_eq!(whole.map(named), ["steel", "iron", "aluminium", "concrete", "rubber or plastic"]);
        assert_eq!(named(Material::WOOD), "wood");
        assert_eq!(named(thinned(Material::STEEL, 450.0)), "steel");
        assert_eq!(named(thinned(Material::ALUMINIUM, 630.0)), "aluminium");
        assert_eq!(named(thinned(Material::WOOD, 990.0)), "wood");
        assert_eq!(named(thinned(Material::RUBBER, 40.0)), "foam");
        assert!(Paint::of(&thinned(Material::STEEL, 450.0)).metal);
    }

    #[derive(Resource)]
    struct Spin(f64);

    fn draws(spin: Res<Spin>, mut cast: Cast<u8>) {
        let drum = Shape::Cylinder { radius: Meters::new(0.3), half_length: Meters::new(0.05) };
        let placed = Placed::at(DVec3::X * spin.0).whirling(DVec3::X * spin.0);
        let paint = Paint { rgb: [214, 92, 64], metal: false };
        cast.show([(0, placed, ())], |(), wardrobe| Some(wardrobe.plain(drum, paint)));
    }

    #[derive(Resource, Clone, Copy)]
    struct Said(Shape, Paint, DVec3);

    /// A body whose lab says another shape of it wears that in its place, where it is now and not on its way from where the first was; another paint alone
    /// leaves it on its way.
    #[test]
    fn a_body_wears_what_is_said_of_it_now() {
        let mut app = App::new();
        let (red, green) = (Paint { rgb: [214, 92, 64], metal: false }, Paint { rgb: [74, 128, 46], metal: false });
        let (tall, low) = (Shape::cuboid(DVec3::new(0.4, 0.5, 0.1)), Shape::cuboid(DVec3::new(0.4, 0.05, 0.1)));
        app.insert_resource(Time::<Virtual>::default())
            .init_resource::<Assets<Mesh>>()
            .init_resource::<Assets<StandardMaterial>>()
            .init_resource::<Made>()
            .init_resource::<Roll<u8>>()
            .insert_resource(Said(tall, red, DVec3::ZERO))
            .add_systems(Update, |said: Res<Said>, mut cast: Cast<u8>| {
                cast.show([(0, Placed::at(said.2), (said.0, said.1))], |(s, p), wardrobe| Some(wardrobe.plain(s, p)));
            });
        let mut look = |said: Said| {
            app.insert_resource(said);
            app.update();
            let mut worn = app.world_mut().query::<(Entity, &Mesh3d, &MeshMaterial3d<StandardMaterial>, &mut Before)>();
            let (entity, mesh, paint, mut before) = worn.single_mut(app.world_mut()).unwrap();
            let seen = (entity, mesh.0.clone(), paint.0.clone(), before.0);
            before.0 = Some(Placed::at(said.2));
            seen
        };
        let first = look(Said(tall, red, DVec3::ZERO));
        let same = look(Said(tall, red, DVec3::X));
        assert!((&first.0, &first.1, &first.2) == (&same.0, &same.1, &same.2) && same.3.is_some());
        let painted = look(Said(tall, green, DVec3::X * 2.0));
        assert!(painted.0 == first.0 && painted.1 == first.1 && painted.2 != first.2 && painted.3.is_some());
        let cut = look(Said(low, green, DVec3::X * 3.0));
        assert!(cut.0 == first.0 && cut.1 != first.1 && cut.2 == painted.2 && cut.3.is_none());
        let back = look(Said(tall, green, DVec3::X * 4.0));
        assert!(back.1 == first.1);
    }

    /// A wheel of the next bench stands where that bench has it, in the first picture too, and not on its way from where the last one's was.
    #[test]
    fn a_swept_lab_draws_the_next_bench_where_it_is() {
        for sweeps in [false, true] {
            let mut app = App::new();
            app.insert_resource(Time::<Virtual>::default())
                .init_resource::<Assets<Mesh>>()
                .init_resource::<Assets<StandardMaterial>>()
                .init_resource::<Made>()
                .init_resource::<Roll<u8>>()
                .insert_resource(Spin(1.0))
                .add_systems(Update, (swept::<u8>.run_if(move || sweeps), draws).chain());
            app.update();
            let mut worn = app.world_mut().query::<(&Placed, &mut Before)>();
            let (placed, mut before) = worn.single_mut(app.world_mut()).unwrap();
            before.0 = Some(*placed);
            app.insert_resource(Spin(5.0));
            app.update();
            let (placed, before) = worn.single(app.world()).unwrap();
            assert!((placed.position.x - 5.0).abs() < 1e-12 && before.0.is_none() == sweeps, "{sweeps}");
        }
    }

    /// A hose's end that is another length at every beat leaves no more meshes behind than are kept anyway, and wears its own all the while.
    #[test]
    fn a_shape_that_changes_at_every_beat_leaves_no_meshes_behind() {
        let mut app = App::new();
        app.insert_resource(Time::<Virtual>::default())
            .init_resource::<Assets<Mesh>>()
            .init_resource::<Assets<StandardMaterial>>()
            .init_resource::<Made>()
            .init_resource::<Roll<u8>>()
            .insert_resource(Spin(0.0))
            .add_systems(Update, |spin: Res<Spin>, mut cast: Cast<u8>| {
                let hose = |long: f64| Shape::Cylinder { radius: Meters::new(0.01), half_length: Meters::new(long) };
                let paint = Paint { rgb: [34, 34, 38], metal: false };
                let both =
                    [(0, 1.0), (1, 0.1 + 1e-4 * spin.0)].map(|(k, long)| (k, Placed::at(DVec3::ZERO), hose(long)));
                cast.show(both, |shape, wardrobe| Some(wardrobe.plain(shape, paint)));
            });
        for n in 0..2_000 {
            app.insert_resource(Spin(f64::from(n)));
            app.update();
        }
        let made = app.world().resource::<Made>().shapes.clone();
        assert!(made.len() <= KEEPS, "{} meshes", made.len());
        let mut worn = app.world_mut().query::<&Mesh3d>();
        assert!(worn.iter(app.world()).all(|m| made.iter().any(|(_, h)| *h == m.0)));
    }

    /// The least and the greatest shade of the drum that is on.
    fn shades(app: &mut App) -> (f32, f32) {
        let worn = app.world_mut().query::<&Mesh3d>().single(app.world()).unwrap().0.clone();
        let mesh = app.world().resource::<Assets<Mesh>>().get(&worn).unwrap();
        let Some(bevy::mesh::VertexAttributeValues::Float32x4(colours)) = mesh.attribute(Mesh::ATTRIBUTE_COLOR) else {
            panic!("no colours")
        };
        colours.iter().fold((f32::MAX, f32::MIN), |(lo, hi), c| (lo.min(c[0]), hi.max(c[0])))
    }

    /// A wheel's mark at 30 rad/s, half a radian a picture, is whole; at 84 a third of it has gone, at 100 two thirds; a propeller's hub at 250 has none, and has it back as it slows. In its
    /// very first picture too: it comes on as it turns.
    #[test]
    fn a_mark_fades_as_its_drum_goes_too_fast_to_follow() {
        let mut app = App::new();
        app.insert_resource(Time::<Virtual>::default())
            .init_resource::<Assets<Mesh>>()
            .init_resource::<Assets<StandardMaterial>>()
            .init_resource::<Made>()
            .init_resource::<Roll<u8>>()
            .insert_resource(Spin(250.0))
            .add_systems(Update, draws)
            .add_systems(PostUpdate, fade);
        for (rate, darkest) in
            [(250.0, 1.0), (30.0, DARKER), (84.0, 0.533), (100.0, 0.767), (130.0, 1.0), (0.0, DARKER)]
        {
            app.insert_resource(Spin(rate));
            app.update();
            let (lo, hi) = shades(&mut app);
            assert!((lo - darkest).abs() < 0.05 && (hi - 1.0).abs() < 1e-6, "{rate}: {lo} to {hi}");
        }
    }
}
