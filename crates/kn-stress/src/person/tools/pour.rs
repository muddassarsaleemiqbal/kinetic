//! One fills a machine's tank: takes the nozzle from the pump, puts its spout in the neck, holds the trigger until it shuts itself off, and hangs it up again.

use kn_couple_machines::{Neck, Nozzle, NozzleSpec};
use kn_couple_person::Person;
use kn_couple_person::stoop::AtWork;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Meters, SquareMeters};

use super::drawn::{self, ToolPart, slung};
use super::glide::Carried;
use super::{fixed, person, rest};
use crate::person::walker::SiteError;
use crate::rig::cylinder;

/// The nozzle: how long and how thick, m; where along it the palm is; and what hangs on it by its hose, N (an estimate: a metre and a half of full 21 mm hose).
const LONG: f64 = 0.3;
const THICK: f64 = 0.016;
const PALM: f64 = -0.10;
const HOSE: f64 = 12.0;
/// Where it hangs from the ankles' middle, m, and the neck's mouth, and how far the spout goes in.
const HANGS: DVec3 = DVec3::new(0.52, 1.05, 0.40);
const MOUTH: DVec3 = DVec3::new(0.60, 0.92, 0.10);
const IN: f64 = 0.07;
/// How far before the mouth and over its holster it is carried in line, m, and how steeply the neck goes down, rad.
const CLEAR: f64 = 0.12;
const DOWN: f64 = 0.7;
/// The tank's surface, m², and what it lacks at the start, litres.
const TANK: f64 = 0.25;
const LACKS: f64 = 12.0;

/// What the one at the pump is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Filling {
    /// Taking the nozzle.
    Taking,
    /// On the way to the neck, by its place on the way.
    There(u8),
    /// Holding the trigger.
    Pouring,
    /// On the way back.
    Back(u8),
    /// Done, the nozzle hung up.
    Done,
}

/// The one at the pump.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Filler {
    /// The body.
    pub person: Person,
    nozzle: Nozzle,
    neck: Neck,
    hand: Carried,
    /// The places on the way: hung up, over that, before the mouth, in it.
    way: [Pose; 4],
    /// What they are at.
    pub filling: Filling,
    lacks: f64,
    time: f64,
}

/// What the one at the pump has done.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Filled {
    /// What they are at.
    pub filling: Filling,
    /// What has gone into the tank, L, what it still lacks, and what has run down the side.
    pub litres: f64,
    /// See `litres`.
    pub lacks: f64,
    /// See `litres`.
    pub spilled: f64,
    /// Whether the nozzle has shut itself off.
    pub tripped: bool,
}

impl Filler {
    /// The one at `at`, facing +x, the pump at their right hand and the machine before them.
    pub(super) fn new(world: &mut World, at: DVec3, group: u32) -> Result<Self, SiteError> {
        let person = person(world, at, group)?;
        let from = DVec3::new(person.ankles(world).ok_or(SiteError)?.x, at.y, at.z);
        let hung = Pose::at(from + HANGS);
        // The pump behind the nozzle's holster, and the machine's flank round the neck's mouth.
        let pump = DVec3::new(0.3, 1.5, 0.5);
        let behind =
            DVec3::new(hung.position.x + 0.5 * LONG + 0.5 * pump.x - 0.1, at.y + 0.5 * pump.y, hung.position.z + 0.15);
        fixed(world, pump, behind, group)?;
        let flank = DVec3::new(0.8, 0.9, 1.0);
        fixed(world, flank, from + DVec3::new(MOUTH.x + 0.02 + 0.5 * flank.x, 0.25 + 0.5 * flank.y, -0.30), group)?;
        let mut desc = BodyDesc::dynamic(cylinder(THICK, LONG), Material::ALUMINIUM, hung);
        desc.material.friction = 0.4;
        let tool = world.add_body(&desc).map_err(|_| SiteError)?;
        world.set_group(tool, group);
        rest(world, hung.position + DVec3::X * 0.03, THICK)?;
        let into = DQuat::from_rotation_z(-DOWN);
        let mouth = |further: f64| {
            let tip = from + MOUTH + into * DVec3::X * further;
            Pose::new(tip - into * DVec3::X * (0.5 * LONG), into)
        };
        let way = [hung, Pose::at(hung.position + DVec3::Y * CLEAR), mouth(-CLEAR), mouth(IN)];
        let forward = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let bore = SquareMeters::new(core::f64::consts::PI * 0.0225 * 0.0225);
        Ok(Self {
            person,
            nozzle: Nozzle::new(NozzleSpec::petrol()),
            neck: Neck { mouth: Meters::new(0.0236), bore, rise: Meters::new(0.15) },
            hand: Carried::new(tool, (DVec3::X * PALM, forward), true),
            way,
            filling: Filling::Taking,
            lacks: LACKS,
            time: 0.0,
        })
    }

    /// What there is to read.
    #[must_use]
    pub fn read(&self) -> Filled {
        Filled {
            filling: self.filling,
            litres: LACKS - self.lacks,
            lacks: self.lacks,
            spilled: 1e3 * self.nozzle.spilled().value(),
            tripped: self.nozzle.tripped(),
        }
    }

    /// Its hose, from the pump's top.
    pub(super) fn parts(&self, world: &World) -> Vec<(ToolPart, Shape, Pose)> {
        let Some(end) = drawn::on(world, self.hand.tool, -0.5 * LONG) else { return Vec::new() };
        let from = self.way[0].position + DVec3::new(0.5 * LONG - 0.1, 0.42, 0.15);
        slung(ToolPart::Hose, [from, end], DVec3::new(0.0, -0.25, 0.12), 0.011)
    }

    pub(super) fn control(&mut self, world: &mut World) {
        let h = world.settings().step;
        self.time += h.value();
        let mut posture = self.person.balance_posture(world, DVec3::X);
        let mut hands = AtWork::default();
        let load = DVec3::NEG_Y * HOSE;
        let place = |k: u8| self.way.get(usize::from(k)).copied().unwrap_or(self.way[0]);
        if self.time >= super::STARTS {
            self.filling = match self.filling {
                Filling::Taking => {
                    if self.hand.take(world, &self.person, &mut hands) {
                        Filling::There(1)
                    } else {
                        Filling::Taking
                    }
                }
                Filling::There(k) => match (self.hand.carry(world, (place(k), load), &mut hands), k) {
                    (true, 3) => Filling::Pouring,
                    (true, _) => Filling::There(k + 1),
                    (false, _) => self.filling,
                },
                Filling::Pouring => {
                    let _ = self.hand.carry(world, (place(3), load), &mut hands);
                    self.nozzle.squeeze(1.0);
                    if self.nozzle.tripped() { Filling::Back(2) } else { Filling::Pouring }
                }
                Filling::Back(k) => match (self.hand.carry(world, (place(k), load), &mut hands), k) {
                    (true, 0) => {
                        self.hand.drop(world);
                        Filling::Done
                    }
                    (true, _) => Filling::Back(k - 1),
                    (false, _) => self.filling,
                },
                Filling::Done => Filling::Done,
            };
        }
        if self.hand.held()
            && let Some(at) = world.pose(self.hand.tool)
        {
            world.apply_force(self.hand.tool, load, at.position);
        }
        self.person.work(world, &hands, &mut posture);
        // Out of the neck it pours nothing, and what stands in the neck drains down.
        let below = Meters::new(1e-3 * self.lacks / TANK);
        let poured = self.nozzle.pour(&self.neck, below, h);
        self.lacks -= 1e3 * poured.into.value() * h.value();
        self.person.hold(world, &posture);
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{alone, stands};
    use super::*;

    /// They take the nozzle, put it in the neck and hold it till it shuts itself off, within half a litre of full and not a drop beside it; then it hangs in its place again, 40 litres a minute later.
    #[test]
    fn a_tank_is_filled_until_the_nozzle_shuts_off() {
        let (mut world, mut filler) = alone(Filler::new);
        let mut poured = 0_u32;
        for _ in 0..240 * 32 {
            filler.control(&mut world);
            world.step();
            poured += u32::from(filler.filling == Filling::Pouring);
            assert!(stands(&filler.person, &world));
        }
        let read = filler.read();
        println!("{read:?} poured {poured}");
        assert!(read.filling == Filling::Done && read.tripped && read.spilled <= 0.0 && read.lacks < 0.5, "{read:?}");
        assert!((f64::from(poured) / 240.0 - read.litres * 60.0 / 40.0).abs() < 1.0);
        let hung = world.pose(filler.hand.tool).unwrap().position;
        assert!((hung - filler.way[0].position).length() < 0.02, "{hung}");
    }
}
