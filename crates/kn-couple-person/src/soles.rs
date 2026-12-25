//! What lies on a boot's sole, and how gently a body is pushed off what it overlaps (`person-body-balance.md` §2.3,
//! §2.4).
//!
//! - **The sole.** A boot that comes down on a wet or an oily floor has as much on its sole as the floor, and one that
//!   wades has water on it. It carries that onto the next floor and leaves some of it there with every footfall: a
//!   quarter of the water, so that a track of wet prints fades over a dozen steps, and a tenth of the oil (estimates).
//!   Its grip is the pair's by [`kn_physics::friction`]'s measured shares, so a clean steel deck is slippery to someone
//!   who has just waded, or who stepped in oil. Ice stays where it is.
//! - **The grip.** A person feels through each boot how hard its floor holds it, [`Person::grip`], and asks no more of the
//!   ground than that: on ice they go carefully ([`crate::walk`], `docs/decisions.md` §966).
//! - **The push-out.** What has got into a body moves it off at [`PUSHED`] and no faster; the blow itself is the
//!   velocities' own.

use kn_math::det;
use kn_person_body::Segment;
use kn_physics::Film;
use kn_physics::World;
use kn_units::MetersPerSecond;

use crate::hold::Order;
use crate::rig::Person;

/// How fast a person's body is pushed out of what overlaps it, m/s: the design's.
pub const PUSHED: MetersPerSecond = MetersPerSecond::new(0.5);
/// What a sole leaves at each footfall of its water and of its oil over the floor's own share.
const LEAVES: (f64, f64) = (0.25, 0.10);
/// The grip of a boot on a dry hard floor, the most one is counted on for.
const DRY: f64 = 0.7;
/// Under this share a sole counts as clean.
const CLEAN: f64 = 0.02;

/// The films on the two soles, and whether each was down at the last step.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Soles {
    films: [Film; 2],
    down: [bool; 2],
    /// Whether a foot is under water.
    wades: bool,
    /// The friction each boot last stood on its floor by, left then right.
    grips: [Option<f64>; 2],
    /// The least grip the ground looks to have on the way of one who walks.
    pub(crate) sees: Option<f64>,
    /// Whether they go a careful step at a time, one foot ahead of the other, until the feet are side by side again.
    pub(crate) careful: bool,
}

/// A sole with `sole` on it after a footfall on a floor with `floor` on it.
fn treads(sole: Film, floor: Film) -> Film {
    let share = |own: f64, its: f64, leaves: f64| {
        let left = if its >= own { its } else { own - leaves * (own - its) };
        if left < CLEAN { 0.0 } else { left }
    };
    Film { wet: share(sole.wet, floor.wet, LEAVES.0), greased: share(sole.greased, floor.greased, LEAVES.1), iced: 0.0 }
}

impl Person {
    /// The films on the left and the right sole.
    #[must_use]
    pub const fn soles(&self) -> [Film; 2] {
        self.soles.films
    }

    /// How much of the slicker sole is wet or oily on dry land; none in the water, where the walk is a wader's.
    pub(crate) fn slick(&self) -> f64 {
        if self.soles.wades {
            return 0.0;
        }
        self.soles.films.iter().map(|f| f.wet.max(f.greased)).fold(0.0, f64::max)
    }

    /// The friction coefficient under the slicker of the two boots, as each last stood; a dry hard floor's before they have
    /// stood on any.
    #[must_use]
    pub fn grip(&self) -> f64 {
        self.soles.grips.iter().flatten().copied().fold(f64::INFINITY, det::min).min(DRY)
    }

    /// Takes up what lies under the feet as they come down, and orders what is on the soles.
    pub(crate) fn tread(&mut self, world: &World, orders: &mut Vec<Order>) {
        let wades =
            self.wading.filter(|(_, step)| world.steps().saturating_sub(*step) <= 1).map(|(water, _)| water.level);
        self.soles.wades = false;
        let mut touches = Vec::new();
        for (side, foot) in [Segment::FootLeft, Segment::FootRight].into_iter().enumerate() {
            let Some(body) = self.body(foot) else { continue };
            world.touches(body, &mut touches);
            let under = touches.iter().find(|t| !self.bodies.contains(&t.other)).map(|t| t.other);
            let (Some(film), Some(down)) = (self.soles.films.get_mut(side), self.soles.down.get_mut(side)) else {
                continue;
            };
            let was = *film;
            if let (Some(floor), false) = (under, *down) {
                *film = treads(was, world.film(floor).unwrap_or_default());
            }
            *down = under.is_some();
            if wades.is_some_and(|level| world.pose(body).is_some_and(|p| p.position.y < level)) {
                film.wet = 1.0;
                self.soles.wades = true;
            }
            if *film != was {
                orders.push(Order::Film(body, *film));
            }
            // Felt anew at every step of the world: a floor may freeze or thaw under one who stands on it.
            if let (Some(floor), Some(grip)) = (under, self.soles.grips.get_mut(side))
                && let (Some(boot), Some(of)) = (world.material(body), world.material(floor))
            {
                let on = world.film(floor).unwrap_or_default();
                *grip = Some(kn_physics::friction((&boot, film), (&of, &on)));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_physics::{BodyDesc, Material, Pose, Shape};

    use super::*;
    use crate::tests::{stand, standing_on};

    /// Wet soles leave a quarter of their water at each step on a dry floor: 24 % is left after five, and they are
    /// clean after fourteen. Oil goes far slower, 59 % after five.
    #[test]
    fn wet_prints_fade_and_oily_ones_last() {
        let after = |mut sole: Film, steps: usize| {
            for _ in 0..steps {
                sole = treads(sole, Film::DRY);
            }
            sole
        };
        assert!((after(Film::WET, 5).wet - 0.237).abs() < 1e-3 && after(Film::WET, 14) == Film::DRY);
        assert!((after(Film::GREASED, 5).greased - 0.590).abs() < 1e-3);
        assert_eq!(treads(Film::DRY, Film::GREASED), Film::GREASED);
    }

    /// Someone who comes down on an oiled floor has oil on both soles, and grips as an oiled pair does until they have
    /// walked it off.
    #[test]
    fn a_boot_takes_up_what_it_stands_in() {
        let (mut world, mut person) = standing_on(DVec3::Y);
        let ground = world.bodies().last().unwrap();
        assert!(world.set_film(ground, Film::GREASED));
        stand(&mut world, &mut person, 60);
        assert_eq!(person.soles(), [Film::GREASED; 2]);
        let foot = person.body(Segment::FootLeft).unwrap();
        assert_eq!(world.film(foot), Some(Film::GREASED));
    }

    /// A block of 2 t that a machine has pushed 60 mm into a chest moves them off it at half a metre a second, and at 3
    /// without the cap.
    #[test]
    fn what_is_in_a_body_pushes_it_out_gently() {
        let gone = |capped: bool| {
            let (mut world, mut person) = standing_on(DVec3::Y);
            stand(&mut world, &mut person, 60);
            if !capped {
                person.bodies.iter().for_each(|b| assert!(world.set_push_out(*b, None)));
            }
            let torso = person.body(Segment::Torso).unwrap();
            let at = world.pose(torso).unwrap().position;
            let size = DVec3::new(1.0, 0.4, 1.0);
            let block = BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at - DVec3::X * 0.55));
            world.add_body(&block).unwrap();
            let mut most = 0.0_f64;
            for _ in 0..6 {
                stand(&mut world, &mut person, 1);
                most = most.max(world.velocity(torso).unwrap().0.x);
            }
            most
        };
        let (gently, hard) = (gone(true), gone(false));
        println!("pushed at {gently:.2} m/s, {hard:.2} without the cap");
        assert!(gently < 0.6 && hard > 1.5 * gently, "{gently} {hard}");
    }
}
