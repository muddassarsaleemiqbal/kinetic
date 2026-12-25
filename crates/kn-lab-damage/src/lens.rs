//! What a person sees of a load, a tired weld or a fault that the eye does not (`damage-wear.md` §8.2): `X` steps through the lenses, each of which paints every body by how much of what it can take it
//! has had, from blue through yellow to red; and whatever the pointer is on is read out beside it.
//!
//! - **Stress:** the most of its strength in use at any member that joins it to another ([`kn_physics::World::joint_stress`]).
//! - **Fatigue:** what its weld toes have used of their lives (Miner's sum) or a bearing of its own.
//! - **Faults:** a body with something broken, bent, worn out, dented or holed is red.
//!
//! A body a lens has nothing to say of stays grey.

use std::collections::BTreeMap;

use bevy::prelude::*;
use kn_impact::Pane;
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_shell::Paint;
use kn_shell::text::words;
use kn_shell::tip::{Pointer, hit_shape};
use kn_units::Kilograms;

use crate::sim::{Lab, Rig};

/// What the bench's bodies are painted by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Lens {
    /// What they are made of.
    #[default]
    Off,
    /// Stress.
    Stress,
    /// Fatigue.
    Fatigue,
    /// Faults.
    Faults,
}

/// How many colours a lens has from none to all, and the one for a body that it has nothing to say of.
pub(crate) const STEPS: u8 = 12;
const SILENT: [u8; 3] = [96, 98, 102];

/// What there is to say of a body: how much of a life of its own it has used, and its faults.
#[derive(Clone, Debug, Default, PartialEq)]
struct Told {
    tired: Option<f64>,
    faults: Vec<String>,
}

impl Lens {
    /// The next one.
    pub(crate) const fn next(self) -> Self {
        match self {
            Self::Off => Self::Stress,
            Self::Stress => Self::Fatigue,
            Self::Fatigue => Self::Faults,
            Self::Faults => Self::Off,
        }
    }

    /// What the panel calls it.
    pub(crate) const fn called(self) -> &'static str {
        match self {
            Self::Off => "X stress, fatigue, faults",
            Self::Stress => "stress: blue little, red all of its strength in use  X on",
            Self::Fatigue => "fatigue: blue fresh, red its life used up  X on",
            Self::Faults => "faults: red has one, point at it to read it  X on",
        }
    }

    /// How each body stands under it, by its step from 0 to [`STEPS`]; those it says nothing of left out.
    pub(crate) fn steps(self, rig: &Rig) -> BTreeMap<BodyId, u8> {
        let world = rig.world();
        let shares: BTreeMap<BodyId, f64> = match self {
            Self::Off => BTreeMap::new(),
            Self::Stress => stressed(world),
            Self::Fatigue => told(rig).into_iter().filter_map(|(b, t)| Some((b, t.tired?))).collect(),
            Self::Faults => {
                let hurt = told(rig).into_iter().filter(|(_, t)| !t.faults.is_empty()).map(|(b, _)| (b, 1.0));
                hurt.chain(world.bodies().filter(|&b| !marks(world, b).is_empty()).map(|b| (b, 1.0))).collect()
            }
        };
        shares.into_iter().map(|(b, share)| (b, step(share))).collect()
    }
}

/// The step `share` is painted at.
fn step(share: f64) -> u8 {
    (0..STEPS).take_while(|&k| (f64::from(k) + 0.5) / f64::from(STEPS) <= share).fold(0, |_, k| k + 1)
}

/// The colour of a step: blue, green, yellow, red.
pub(crate) fn colour(step: Option<u8>) -> [u8; 3] {
    let Some(step) = step else { return SILENT };
    let ends = [[40, 80, 220], [60, 190, 110], [240, 215, 60], [225, 35, 30]];
    let at = u16::from(step.min(STEPS)) * 3;
    let (k, rest) = (usize::from(at / u16::from(STEPS)).min(2), at);
    let part = rest - u16::try_from(k).unwrap_or(0) * u16::from(STEPS);
    let (from, to) = (ends.get(k).copied().unwrap_or(SILENT), ends.get(k + 1).copied().unwrap_or(SILENT));
    let mut out = SILENT;
    for ((c, a), b) in out.iter_mut().zip(from).zip(to) {
        let mix = (u16::from(a) * (u16::from(STEPS) - part) + u16::from(b) * part) / u16::from(STEPS);
        *c = u8::try_from(mix).unwrap_or(*c);
    }
    out
}

/// The most of its strength in use at any member joined to each body.
fn stressed(world: &World) -> BTreeMap<BodyId, f64> {
    let mut out: BTreeMap<BodyId, f64> = BTreeMap::new();
    for joint in world.joints() {
        let (Some(stress), Some((a, b))) = (world.joint_stress(joint), world.joint_bodies(joint)) else { continue };
        for body in [a, b].into_iter().filter(|&b| world.mass(b).is_some()) {
            let most = out.entry(body).or_default();
            *most = most.max(stress.utilisation);
        }
    }
    out
}

/// What the world itself shows wrong with a body: a member that has bent for good, a skin that is dented.
fn marks(world: &World, body: BodyId) -> Vec<String> {
    let on = |j| world.joint_bodies(j).is_some_and(|(a, b)| a == body || b == body);
    let bent = world.joints().filter(|&j| on(j)).filter_map(|j| world.joint_bend(j));
    let turn = bent.map(|b| b.turn.length()).fold(0.0, f64::max);
    let mut out = Vec::new();
    if turn > 1e-3 {
        out.push(format!("bent {:.1} degrees for good", turn.to_degrees()));
    }
    out
}

/// What each bench's own gauges know of its bodies.
fn told(rig: &Rig) -> BTreeMap<BodyId, Told> {
    let mut out: BTreeMap<BodyId, Told> = BTreeMap::new();
    match rig {
        Rig::Fatigue(rig) => {
            let read = rig.reading();
            let mut faults = Vec::new();
            if read.damage >= 0.75 {
                faults.push(format!("its weld toe is cracked: {}", words(read.stage)));
            }
            out.insert(rig.boom(), Told { tired: Some(read.damage), faults });
        }
        Rig::Worn(yard) => {
            let (read, [rams, wheels, bars]) = (yard.reading(), yard.on());
            let [_, worn] = rams;
            let through = "its ram's seal is worn through: it sinks".to_owned();
            let faults = if yard.worn() { vec![through] } else { Vec::new() };
            out.insert(worn, Told { tired: None, faults });
            for (body, (_, spent, seized)) in wheels.into_iter().zip(read.wheels) {
                let faults = if seized { vec!["its bearing has seized".to_owned()] } else { Vec::new() };
                out.insert(body, Told { tired: Some(spent), faults });
            }
            for (body, (side, _, broken)) in bars.into_iter().zip(read.bars) {
                let mut faults = Vec::new();
                if broken {
                    faults.push(format!("its bar, rusted to {side:.2} mm, has broken"));
                }
                out.insert(body, Told { tired: None, faults });
            }
        }
        Rig::Crash(rig) => {
            if let (Some(car), Some(hit)) = (rig.body(), rig.impact()) {
                let mut faults = Vec::new();
                let mut has = |is: bool, what: String| {
                    if is {
                        faults.push(what);
                    }
                };
                has(hit.crushed > 1e-3, format!("its front is folded by {:.0} mm", hit.crushed * 1e3));
                has(hit.radiator, "its radiator is holed".to_owned());
                has(hit.fuse, "its starter cable's fuse is blown".to_owned());
                has(!matches!(hit.windscreen, Pane::Intact), "its windscreen is cracked".to_owned());
                has(hit.sides > 0, format!("{} of its side windows are gone", hit.sides));
                has(hit.dent > 1.0, format!("its bonnet is dented {:.0} mm deep", hit.dent));
                out.insert(car, Told { tired: None, faults });
            }
        }
        _ => {}
    }
    out
}

/// Reads out the body the pointer is on.
pub(crate) fn point(lab: Res<Lab>, mut pointer: Pointer) {
    let reading = pointer.ray().and_then(|ray| read(&lab.rig, ray));
    pointer.say(reading);
}

/// What there is to read of the nearest body along `ray`.
fn read(rig: &Rig, ray: (DVec3, DVec3)) -> Option<String> {
    let world = rig.world();
    let near = |b: BodyId| {
        let at = rig.drawn(b)?;
        hit_shape(ray, world.shape(b)?, at.position, at.rotation).map(|far| (far, b))
    };
    let (_, body) = world.bodies().filter_map(near).min_by(|a, b| a.0.total_cmp(&b.0))?;
    let made = world.material(body)?;
    let mut out = match world.mass(body) {
        Some(mass) => format!("{} of {}", weight(mass.mass), Paint::named(&made).0),
        None => format!("fixed, of {}", Paint::named(&made).0),
    };
    let on = |&j: &kn_physics::JointId| world.joint_bodies(j).is_some_and(|(a, b)| a == body || b == body);
    let worst = world
        .joints()
        .filter(on)
        .filter_map(|j| Some((world.joint_stress(j)?, world.joint_load(j)?)))
        .max_by(|a, b| a.0.utilisation.total_cmp(&b.0.utilisation));
    if let Some((stress, load)) = worst {
        out += &format!(
            "\nstress {:.0} MPa, {:.0} % of its strength{}\ncarries {:.1} kN and {:.1} kNm",
            stress.von_mises.value() / 1e6,
            100.0 * stress.utilisation,
            if stress.yielded { ", past yield" } else { "" },
            load.force.length() / 1e3,
            load.moment.length() / 1e3
        );
    }
    let all = told(rig).remove(&body).unwrap_or_default();
    if let Some(tired) = all.tired {
        out += &format!("\n{:.1} % of its life used", 100.0 * tired);
    }
    for fault in all.faults.into_iter().chain(marks(world, body)) {
        out += &format!("\n{fault}");
    }
    Some(out)
}

/// A mass, in the unit that suits it.
fn weight(mass: Kilograms) -> String {
    let kg = mass.value();
    if kg >= 1e3 {
        format!("{:.2} t", kg / 1e3)
    } else if kg >= 1.0 {
        format!("{kg:.1} kg")
    } else {
        format!("{:.0} g", kg * 1e3)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_stress::damage::{FatigueRig, WornYard};

    /// Little in use is blue, half between green and yellow, all of it or more red.
    #[test]
    fn a_share_has_its_colour() {
        assert_eq!([0.0, 0.03, 0.5, 1.0, 7.0].map(step), [0, 0, 6, STEPS, STEPS]);
        assert_eq!(colour(Some(0)), [40, 80, 220]);
        assert_eq!(colour(Some(STEPS)), [225, 35, 30]);
        let [r, g, b] = colour(Some(6));
        assert!(r > 100 && g > 150 && b < 130, "{r} {g} {b}");
        assert_eq!(colour(None), SILENT);
    }

    /// On the worn yard the bars' loads show a stress, the worn flywheel more of its life used than the sound one, and only what is worn a fault; pointed at, the worn ram's load tells of its seal, and the sky of nothing.
    #[test]
    fn the_worn_yard_is_read() {
        let mut yard = WornYard::new(false).unwrap();
        for _ in 0..30 {
            yard.frame();
        }
        let [[sound, worn], wheels, bars] = yard.on();
        let rig = Rig::Worn(Box::new(yard));
        let stress = Lens::Stress.steps(&rig);
        assert!(bars.iter().all(|b| stress.contains_key(b)), "{stress:?}");
        let tired = told(&rig);
        let [fresh, spent] = wheels.map(|w| tired[&w].tired.unwrap());
        assert!(spent > fresh && fresh < 0.01, "{fresh} {spent}");
        let faults = Lens::Faults.steps(&rig);
        assert!(faults.contains_key(&worn) && !faults.contains_key(&sound), "{faults:?}");
        let at = rig.world().pose(worn).unwrap().position;
        let said = read(&rig, (at + DVec3::Z * 5.0, DVec3::NEG_Z)).unwrap();
        assert!(said.contains("2.00 t of steel") && said.contains("seal"), "{said}");
        assert_eq!(read(&rig, (at + DVec3::Y * 100.0, DVec3::Y)), None);
    }

    /// With new parts fitted nothing there has a fault.
    #[test]
    fn a_yard_with_new_parts_has_no_faults() {
        let mut yard = WornYard::new(true).unwrap();
        for _ in 0..30 {
            yard.frame();
        }
        let faults = Lens::Faults.steps(&Rig::Worn(Box::new(yard)));
        assert!(faults.is_empty(), "{faults:?}");
    }

    /// The fatigue rig's boom has used more of its life after a year.
    #[test]
    fn a_tired_weld_is_seen() {
        let mut rig = FatigueRig::new().unwrap();
        // Its duty is what it has worked so far.
        for _ in 0..240 {
            rig.frame();
        }
        rig.skip(12);
        let boom = rig.boom();
        let rig = Rig::Fatigue(Box::new(rig));
        assert!(told(&rig)[&boom].tired.unwrap() > 0.0 && Lens::Fatigue.steps(&rig).contains_key(&boom));
    }
}
