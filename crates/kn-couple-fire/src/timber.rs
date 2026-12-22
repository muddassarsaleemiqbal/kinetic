//! Conifers standing on a field that burns (`damage-wear-impacts.md` §7.3): their crowns take fire from the front under them, or from the next tree's flame, by [`kn_fire::crown`], burn
//! whole in half a minute, and throw flakes of burning bark that the wind carries on ahead, over roads that would have stopped the grass.
//!
//! Where a flake comes down and whether it takes is drawn from its number and not from chance, so two runs burn alike: thicknesses, sideways throw and luck each step on by the golden
//! ratio's fraction, which spreads any count of them evenly.

use kn_fire::{Brand, Crown};
use kn_math::{DVec3, det};
use kn_units::{Kelvin, Meters, Seconds, Watts};

use crate::field::Field;
use crate::flame::Flame;

/// How many flakes that could light something a burning crown throws, by the kilogram of what burns (estimate: S. L. Manzello's burning firs of 2.6 to 5.2 m threw hundreds, most
/// of them too small to land alight, NIST 2007), and how thick, m.
const FLAKES: f64 = 1.0;
const THICK: [f64; 2] = [1e-3, 10e-3];
/// How far sideways gusts throw one, as a share of the way (estimate, the sideways gusts of an open country's wind).
const ASIDE: f64 = 0.15;
/// The golden ratio's fraction, and two more that step evenly beside it (its plastic number's powers).
const STEPS: [f64; 3] = [0.618_033_988_749_895, 0.754_877_666_246_693, 0.569_840_290_998_053];

/// A conifer.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Conifer {
    /// Where it stands, on the ground.
    pub at: DVec3,
    /// Its crown.
    pub crown: Crown,
    /// How wide that is, and how high from its base to its tip.
    pub size: [Meters; 2],
    /// How long its fire has to go, once it has one: nothing once that is over.
    pub burns: Option<Seconds>,
}

impl Conifer {
    /// One at `at` whose crown is `wide` at its foot, `base` up, and `high`, with `water` in its needles.
    #[must_use]
    pub fn new(at: DVec3, base: Meters, [wide, high]: [Meters; 2], water: f64) -> Self {
        let cone = wide * wide * high * (core::f64::consts::PI / 12.0);
        Self { at, crown: Crown::conifer(base, cone, water), size: [wide, high], burns: None }
    }

    /// Whether its crown burns now.
    #[must_use]
    pub fn alight(&self) -> bool {
        self.burns.is_some_and(|s| s.value() > 0.0)
    }

    /// Its flame, if it has one.
    fn flame(&self, wind: DVec3) -> Option<Flame> {
        let foot = self.at + DVec3::Y * self.crown.base.value();
        self.alight().then(|| Flame::new(foot, self.crown.burns().0, self.size[0].value(), wind))
    }
}

/// A burning flake in the air.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flake {
    /// Where it let go.
    pub from: DVec3,
    /// Where it comes down.
    pub to: DVec3,
    /// How long it flies.
    pub flies: Seconds,
    /// How long it still has to.
    pub left: Seconds,
    /// Its number.
    number: u32,
}

/// The trees on a field, and their flakes in the air.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timber {
    /// The trees.
    pub trees: Vec<Conifer>,
    /// The flakes that will land glowing.
    pub flakes: Vec<Flake>,
    thrown: u32,
    /// How many fires they have started.
    pub started: u32,
}

/// The `number`th of an even spread over 0 to 1, of the three there are.
fn spread(number: u32, of: usize) -> f64 {
    (f64::from(number) + 1.0) * STEPS.get(of).copied().unwrap_or(0.0) % 1.0
}

impl Timber {
    /// `trees` standing, none alight.
    #[must_use]
    pub fn new(trees: Vec<Conifer>) -> Self {
        Self { trees, ..Self::default() }
    }

    /// The flames of the crowns that burn, leaning in `wind`.
    pub fn flames(&self, wind: DVec3) -> impl Iterator<Item = Flame> + '_ {
        self.trees.iter().filter_map(move |t| t.flame(wind))
    }

    /// Burns for `dt` over `field` in `wind`, 10 m up, and air at `air`, and gives all its heat.
    pub fn step(&mut self, field: &mut Field, wind: DVec3, air: Kelvin, dt: Seconds) -> Watts {
        let flames: Vec<Flame> = self.flames(wind).collect();
        let fronts: Vec<(DVec3, f64)> = field.squares().filter_map(|(at, s)| Some((at, s.fire?.line))).collect();
        let mut heat = 0.0;
        for k in 0..self.trees.len() {
            let Some(tree) = self.trees.get_mut(k) else { continue };
            match tree.burns {
                Some(left) if left.value() > 0.0 => {
                    let goes = det::min(left.value(), dt.value());
                    heat += tree.crown.burns().0.value() * goes / dt.value();
                    tree.burns = Some(Seconds::new(left.value() - goes));
                }
                Some(_) => {}
                None => {
                    let reach = det::max(0.5 * tree.size[0].value(), field.side().value());
                    let under = fronts.iter().filter(|(p, _)| det::hypot(p.x - tree.at.x, p.z - tree.at.z) <= reach);
                    let middle = tree.at + DVec3::Y * (tree.crown.base.value() + 0.3 * tree.size[1].value());
                    // The next one's flame lights it wherever it reaches into it.
                    let next = flames.iter().any(|f| f.touches(middle, 0.4 * tree.size[0].value()));
                    if next || tree.crown.lights(under.map(|(_, line)| *line).fold(0.0, f64::max)) {
                        let (_, lasts) = tree.crown.burns();
                        tree.burns = Some(lasts);
                        let tree = *tree;
                        self.throws(&tree, wind);
                    }
                }
            }
        }
        let (mut landed, mut flying) = (Vec::new(), Vec::new());
        for mut flake in core::mem::take(&mut self.flakes) {
            flake.left -= dt;
            if flake.left.value() > 0.0 { flying.push(flake) } else { landed.push(flake) }
        }
        self.flakes = flying;
        for flake in landed {
            let takes = field.at(flake.to).filter(|s| s.bed.is_some()).map_or(0.0, |s| Brand::takes(s.moisture, air));
            if spread(flake.number, 2) < takes && field.light(flake.to) {
                self.started += 1;
            }
        }
        Watts::new(heat)
    }

    /// The flakes `tree` throws as it takes fire that will come down glowing.
    fn throws(&mut self, tree: &Conifer, wind: DVec3) {
        let (heat, lasts) = tree.crown.burns();
        let along = DVec3::new(wind.x, 0.0, wind.z);
        let mut count = tree.crown.fuel.value() * FLAKES;
        while count >= 0.5 {
            count -= 1.0;
            let number = self.thrown;
            self.thrown = self.thrown.wrapping_add(1);
            let brand = Brand { thick: Meters::new(THICK[0] + (THICK[1] - THICK[0]) * spread(number, 0)) };
            // They let go all the while it burns, so one that is late has less of the plume left to ride.
            let rides = Seconds::new(lasts.value() * spread(number, 1));
            let Some(flies) = brand.flies(tree.crown.base, heat, rides) else { continue };
            let aside = DVec3::new(-along.z, 0.0, along.x) * (ASIDE * (2.0 * spread(number.wrapping_mul(7), 1) - 1.0));
            let to = tree.at + (along + aside) * flies.value();
            let from = tree.at + DVec3::Y * (tree.crown.base.value() + tree.size[1].value());
            self.flakes.push(Flake { from, to, flies, left: flies, number });
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_fire::Bed;

    use super::*;
    use crate::Square;

    /// Grass runs under a row of spruces to a road it cannot cross. Their crowns take fire, and the flakes they throw light the grass on its far side; old pines whose crowns begin 20 m up stay green, and
    /// the road holds.
    #[test]
    fn a_crown_throws_the_fire_over_a_road() {
        let wind = DVec3::X * 8.0;
        let air = Kelvin::from_celsius(30.0).unwrap();
        let run = |base: f64, water: f64| {
            let mut field = Field::new(DVec3::ZERO, Meters::new(1.0), [260, 40], |p| Square {
                bed: (!(30.0..45.0).contains(&p.x)).then_some(Bed::TALL_GRASS),
                moisture: 0.06,
                ..Square::default()
            });
            let trees = (0..5).map(|k| DVec3::new(24.0, 0.0, 4.0 + 8.0 * f64::from(k)));
            let trees =
                trees.map(|at| Conifer::new(at, Meters::new(base), [4.0, 10.0].map(Meters::new), water)).collect();
            let mut timber = Timber::new(trees);
            for z in 0..40 {
                field.light(DVec3::new(0.5, 0.0, f64::from(z) + 0.5));
            }
            let mut thrown = 0;
            for _ in 0..1_500 {
                field.step(wind, Seconds::new(0.1));
                timber.step(&mut field, wind, air, Seconds::new(0.1));
                thrown = thrown.max(timber.flakes.len());
            }
            let burnt = timber.trees.iter().filter(|t| t.burns.is_some()).count();
            let beyond = field.squares().filter(|(p, s)| p.x > 45.0 && s.left < 1.0).count();
            println!(
                "base {base} m: {burnt} crowns burnt, {thrown} flakes in the air at once, {} fires started, {beyond} squares beyond",
                timber.started
            );
            (burnt, timber.started, beyond)
        };
        let (low, high) = (run(1.5, 1.0), run(20.0, 1.0));
        assert!(low.0 == 5 && low.1 > 0 && low.2 > 0, "{low:?}");
        assert_eq!(high, (0, 0, 0));
    }
}
