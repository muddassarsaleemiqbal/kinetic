//! The weather lab's mast yard (`weather.md` §8.2, bench 5; WTH-15a): two earthed 40 m masts, each 25 m from a shed
//! 10 m tall, one on a rod in dry soil and one on a rod in wet, with a mobile crane's 45 m boom standing between them
//! under neither, and off to one side two petrol tanks, one roofed in 3 mm steel and one in 5. Past them two small sailing boats
//! lie, one on a lake and one on the sea, and a helicopter hovers on composite blades. A round brings one stroke down
//! straight over each shed, each tank, the crane, each boat, the helicopter and open ground, all of one current; the rolling sphere
//! (`kn_weather_lightning::attach`) says what each goes to, the rod what it does to the mast it goes down, and the flash's
//! charge what it burns through (`kn_weather_lightning::harm`), and `kn_weather_lightning::craft` what it does to the boats, to a
//! blade and to the balls of the crane's slewing ring, whose spalling stays until the ring is renewed. Two people stand on the open ground, 5 m and 20 m from where
//! the stroke enters it, and two lorries are parked 20 m the other way ([`TRUCKS`]), one of them with suppressors on its trailer's lead ([`Loom`]).

use kn_fire::{Fuel, Source, ignites};
use kn_units::{Amps, Coulombs, Henries, Joules, Meters, Newtons, Ohms, SquareMeters, Volts};
use kn_wear::{Bearing, Rolling};
use kn_weather_lightning::{
    Attachment, Boat, Driven, Earth, Earthed, GroundRise, Loom, Metal, Rod, Shock, Strip, Stroke, Suppressor, Target,
    TargetKind, Water, attach, cratered, ground_rise,
};

use super::town::BOOM;

/// A mast's height and its shed's, and how far the shed stands from it, m (WTH-15a).
pub const MAST: f64 = 40.0;
pub const SHED: f64 = 10.0;
pub const BESIDE: f64 = 25.0;
/// Where the dry mast, the crane and the wet mast stand along the yard, m, and the open ground a stroke is let fall on:
/// so far off that even a 100 kA stroke reaches the ground before a mast.
const DRY: f64 = 0.0;
const CRANE: f64 = 150.0;
const WET: f64 = 300.0;
const OPEN: f64 = 430.0;
/// The tanks: where they stand, clear of the masts' shelter, their height and their roofs' steel, m.
const THIN: f64 = -130.0;
const THICK: f64 = -190.0;
pub const TANK: f64 = 5.0;
const ROOFS: [f64; 2] = [3.0e-3, 5.0e-3];
/// The boats: where they lie, and how high their masts stand over the water.
const LAKE: f64 = -260.0;
const SEA: f64 = -320.0;
/// See [`LAKE`].
pub const SAILS: f64 = 12.0;
/// Where the helicopter hovers and how high: far enough off that no stroke let fall on the others goes to it.
const HOVERS: (f64, f64) = (-500.0, 60.0);
/// Its main and its tail rotor's speeds, rad/s: 27.7 and 134, a Super Puma's 265 and 1,279 rpm.
pub const ROTORS: [f64; 2] = [27.7, 134.0];
/// The crane's slewing ring: 1.2 m across, 200 kN and 12 kN of ratings, a third of whose hundred balls carry it.
const RING: Bearing = Bearing::ball(Newtons::new(200.0e3), Newtons::new(12.0e3)).of(Rolling::Slewing(Meters::new(1.2)));
const LOADED: u32 = 33;
/// How far from the stroke on the open ground the two people stand, m.
pub const PEOPLE: [f64; 2] = [5.0, 20.0];
/// Where the two lorries stand from that stroke, along the yard and to either side of it, m.
pub const TRUCKS: (f64, f64) = (-20.0, 6.0);
/// The lead from a lorry's brake unit to its trailer's: 12 m, a hand off the frame, 1 mm wire, outside the steel. The unit is tested to
/// ISO 7637-2's pulse 2a at its highest level, 112 V for 50 µs.
const LEAD: Loom = Loom {
    long: Meters::new(12.0),
    wide: Meters::new(0.1),
    wire: Meters::new(1.0e-3),
    open: 1.0,
    stands: Volts::new(112.0),
    guard: None,
};
/// The suppressor on the second's: a 5 kW diode of 50 V, which takes about 5 J of so short a pulse.
const DIODE: Suppressor = Suppressor { clamps: Volts::new(50.0), rated: Joules::new(5.0) };
/// The air's share of oxygen.
const OXYGEN: f64 = 0.209;
/// The rounds' currents, A (WTH-15a), the last a positive flash's, whose charge is ten times a negative one's.
const PEAKS: [(f64, bool); 3] = [(10.0e3, false), (31.0e3, false), (100.0e3, true)];
/// Each mast's rod: 3 m of 16 mm.
const ROD: Rod = Rod { length: Meters::new(3.0), diameter: Meters::new(0.016) };
/// Its down conductor's inductance, about a microhenry a metre (an estimate for one round wire).
const DOWN: Henries = Henries::new(1.0e-6 * MAST);
/// What an 11 kV service beside the mast stands (IEC 60071-1, table 2: 95 kV).
const SERVICE: Volts = Volts::new(95.0e3);

/// What stands in the yard.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Thing {
    /// The mast on dry soil, or on wet.
    Mast(Earth),
    /// The shed beside it.
    Shed(Earth),
    /// The crane.
    Crane,
    /// The petrol tank with the thin roof, or with the thick.
    Tank {
        /// Whether its roof is the thin one.
        thin: bool,
    },
    /// The sailing boat on this water.
    Boat(Water),
    /// The helicopter.
    Helicopter,
    /// Open ground.
    Open,
}

impl Thing {
    /// Everything a stroke can go to, in the order the targets have.
    pub const TALL: [Self; 10] = [
        Self::Mast(Earth::Dry),
        Self::Shed(Earth::Dry),
        Self::Crane,
        Self::Mast(Earth::Wet),
        Self::Shed(Earth::Wet),
        Self::Tank { thin: true },
        Self::Tank { thin: false },
        Self::Boat(Water::Fresh),
        Self::Boat(Water::Sea),
        Self::Helicopter,
    ];

    /// What a round's strokes come down over.
    const UNDER: [Self; 9] = [
        Self::Shed(Earth::Dry),
        Self::Crane,
        Self::Shed(Earth::Wet),
        Self::Open,
        Self::Tank { thin: true },
        Self::Tank { thin: false },
        Self::Boat(Water::Fresh),
        Self::Boat(Water::Sea),
        Self::Helicopter,
    ];

    /// How far along the yard it stands and how tall it is, m.
    #[must_use]
    pub const fn stands(self) -> (f64, f64) {
        match self {
            Self::Mast(Earth::Dry) => (DRY, MAST),
            Self::Mast(_) => (WET, MAST),
            Self::Shed(Earth::Dry) => (DRY + BESIDE, SHED),
            Self::Shed(_) => (WET + BESIDE, SHED),
            Self::Crane => (CRANE, BOOM),
            Self::Tank { thin: true } => (THIN, TANK),
            Self::Tank { .. } => (THICK, TANK),
            Self::Boat(Water::Fresh) => (LAKE, SAILS),
            Self::Boat(Water::Sea) => (SEA, SAILS),
            Self::Helicopter => HOVERS,
            Self::Open => (OPEN, 0.0),
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Mast(Earth::Dry) => "the mast on dry soil",
            Self::Mast(_) => "the mast on wet soil",
            Self::Shed(Earth::Dry) => "the dry mast's shed",
            Self::Shed(_) => "the wet mast's shed",
            Self::Crane => "the crane",
            Self::Tank { thin: true } => "the petrol tank under 3 mm of steel",
            Self::Tank { .. } => "the petrol tank under 5 mm",
            Self::Boat(Water::Fresh) => "the boat on the lake",
            Self::Boat(Water::Sea) => "the boat on the sea",
            Self::Helicopter => "the helicopter",
            Self::Open => "open ground",
        }
    }
}

/// What one stroke of a round did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Struck {
    /// What it came down over.
    pub over: Thing,
    /// What it went to.
    pub went: Thing,
    /// On a mast, its rod's resistance under the stroke and how far the mast rose.
    pub rise: Option<(Ohms, GroundRise)>,
    /// On a tank, the hole it burnt through the roof, if it did, and whether the vapour under it lit.
    pub burnt: Option<(Option<SquareMeters>, bool)>,
    /// On the open ground, the shock to each of the people on it.
    pub shocks: Option<[Shock; 2]>,
    /// On the open ground, what it drove round the lead of each of the lorries there, the unguarded one's first.
    pub leads: Option<[Driven; 2]>,
    /// On the crane, how deep it cratered its slewing ring's track under each ball.
    pub cratered: Option<Meters>,
    /// On a boat, what it did to that.
    pub boat: Option<Boat>,
    /// On the helicopter, whether its struck blade's strip carried it; if not, the tip is gone.
    pub blade: Option<bool>,
}

/// The yard and its last round.
#[derive(Clone, Debug)]
pub struct MastYard {
    rounds: usize,
    struck: Vec<Struck>,
    ring: Bearing,
    turned: [f64; 2],
    /// Whether each lorry's brake unit is dead.
    dead: [bool; 2],
}

impl Default for MastYard {
    fn default() -> Self {
        Self { rounds: 0, struck: Vec::new(), ring: RING, turned: [0.0; 2], dead: [false; 2] }
    }
}

impl MastYard {
    /// The stroke the last round had, or the first round will.
    #[must_use]
    pub fn stroke(&self) -> Stroke {
        let n = self.rounds.saturating_sub(1) % PEAKS.len();
        let (peak, positive) = PEAKS.get(n).copied().unwrap_or((0.0, false));
        Stroke { peak: Amps::new(peak), positive }
    }

    /// The charge of that stroke's flash: the median for its sign.
    #[must_use]
    pub fn charge(&self) -> Coulombs {
        self.stroke().flash_charge(0.0)
    }

    /// The yard's things as the rolling sphere sees them, the ground at nought.
    fn targets() -> Vec<Target> {
        let of = |(id, thing): (u32, Thing)| {
            let (east, top) = thing.stands();
            let kind = match thing {
                Thing::Crane | Thing::Boat(_) | Thing::Helicopter => TargetKind::Machine,
                Thing::Mast(_) => TargetKind::Mast,
                Thing::Shed(_) | Thing::Tank { .. } | Thing::Open => TargetKind::Building,
            };
            Target { id, kind, east: Meters::new(east), north: Meters::new(0.0), top: Meters::new(top) }
        };
        (0u32..).zip(Thing::TALL).map(of).collect()
    }

    /// The next round: a stroke of the next current over each shed, the crane, each craft and the open ground.
    pub fn round(&mut self) -> &[Struck] {
        self.rounds = self.rounds.wrapping_add(1);
        let (stroke, charge, targets) = (self.stroke(), self.charge(), Self::targets());
        let one = |over: Thing| {
            let (east, _) = over.stands();
            let zero = Meters::new(0.0);
            let went = match attach(stroke.striking_distance(), Meters::new(east), zero, zero, &targets) {
                Attachment::Target(n) => Thing::TALL.get(n).copied().unwrap_or(Thing::Open),
                Attachment::Ground => Thing::Open,
            };
            let rise = if let Thing::Mast(earth) = went {
                let rod = ROD.struck(earth, stroke.peak);
                Some((rod, ground_rise(&stroke, rod, DOWN, SERVICE)))
            } else {
                None
            };
            let burnt = if let Thing::Tank { thin } = went {
                let [weak, strong] = ROOFS;
                let hole = Metal::STEEL.hole(charge, Meters::new(if thin { weak } else { strong }));
                Some((hole, hole.is_some() && ignites(&Fuel::PETROL, Source::Lightning, OXYGEN)))
            } else {
                None
            };
            let shocks =
                (went == Thing::Open).then(|| PEOPLE.map(|away| Shock::step(&stroke, Earth::Moist, Meters::new(away))));
            let leads = (went == Thing::Open).then(|| {
                let (along, aside) = TRUCKS;
                let away = Meters::new(kn_math::det::hypot(along, aside));
                [LEAD, Loom { guard: Some(DIODE), ..LEAD }].map(|lead| lead.near(&stroke, away))
            });
            let cratered = (went == Thing::Crane).then(|| cratered(&Metal::STEEL, charge, LOADED));
            let boat =
                if let Thing::Boat(water) = went { Some(Earthed::SMALL.struck(&stroke, charge, water)) } else { None };
            let blade = (went == Thing::Helicopter).then(|| Strip::BRASS.carries(&stroke));
            Struck { over, went, rise, burnt, shocks, leads, cratered, boat, blade }
        };
        self.struck = Thing::UNDER.map(one).to_vec();
        for deep in self.struck.iter().filter_map(|s| s.cratered) {
            self.ring.crater(deep);
        }
        for leads in self.struck.iter().filter_map(|s| s.leads) {
            for (dead, lead) in self.dead.iter_mut().zip(leads) {
                *dead |= lead.dead;
            }
        }
        &self.struck
    }

    /// One 60 fps frame passes: the helicopter's rotors turn.
    pub fn beat(&mut self) {
        for (turned, rate) in self.turned.iter_mut().zip(ROTORS) {
            *turned = (*turned + rate / 60.0).rem_euclid(core::f64::consts::TAU);
        }
    }

    /// How far the helicopter's main and tail rotor have turned, rad.
    #[must_use]
    pub const fn turned(&self) -> [f64; 2] {
        self.turned
    }

    /// Whether the last round took a tip off its tail rotor.
    #[must_use]
    pub fn tipped(&self) -> bool {
        self.struck.iter().any(|s| s.blade == Some(false))
    }

    /// Whether each lorry's brake unit is dead, the one whose lead has no suppressor first: its lamps stay out.
    #[must_use]
    pub const fn dead(&self) -> [bool; 2] {
        self.dead
    }

    /// The crane's slewing ring.
    #[must_use]
    pub const fn ring(&self) -> &Bearing {
        &self.ring
    }

    /// How many rounds it has had.
    #[must_use]
    pub const fn rounds(&self) -> usize {
        self.rounds
    }

    /// The last round's strokes; none before the first.
    #[must_use]
    pub fn struck(&self) -> &[Struck] {
        &self.struck
    }

    /// How far from a mast's foot the ground lies in its shelter from the stroke's sphere, √(2 r H − H²), or r under a
    /// mast taller than r (IEC 62305-3).
    #[must_use]
    pub fn shelter(&self) -> Meters {
        let r = self.stroke().striking_distance().value();
        let h = MAST.min(r);
        Meters::new(kn_math::det::sqrt(2.0 * r * h - h * h))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_weather_lightning::Harm;

    /// WTH-15a's geometry with the earths beside it: at 10, 31 and 100 kA each mast takes the stroke over its shed and
    /// the crane its own. By hand 31 kA over 3 m of rod in dry soil has 44.91 Ω (`Rod`'s test) and lifts the foot
    /// 1.392 MV; in wet soil 3.3493 Ω / √(1 + 31,000 / 56,750) = 2.694 Ω and 83.5 kV, and the conductor's
    /// 40 µH × 11.96 kA/µs = 478 kV rides on both. The positive 100 kA flash's 80 C burn 12.6 mm² through 3 mm of roof and
    /// light the tank; 7.5 C, and 5 mm, leave both whole. At 31 kA the one 5 m off falls and the one 20 m off does not.
    #[test]
    fn a_mast_shields_its_shed_and_its_earth_says_how_far_it_rises() {
        let mut yard = MastYard::default();
        for _ in PEAKS {
            let went: Vec<Thing> = yard.round().iter().map(|s| s.went).collect();
            let [dry, wet] = [Earth::Dry, Earth::Wet].map(Thing::Mast);
            let tanks = [true, false].map(|thin| Thing::Tank { thin });
            let [lake, sea] = [Water::Fresh, Water::Sea].map(Thing::Boat);
            let all = [dry, Thing::Crane, wet, Thing::Open, tanks[0], tanks[1], lake, sea, Thing::Helicopter];
            assert_eq!(went, all, "{:?}", yard.stroke());
        }
        let burnt = |yard: &MastYard| [4, 5].map(|n| yard.struck()[n].burnt.unwrap());
        let [(hole, lit), whole] = burnt(&yard);
        assert!((hole.unwrap().value() / 12.63e-6 - 1.0).abs() < 1e-3 && lit && whole == (None, false));
        yard.round();
        yard.round();
        let foot = |n: usize| yard.struck()[n].rise.unwrap().1;
        assert!((foot(0).foot.value() / 1.392e6 - 1.0).abs() < 0.005, "{:?}", foot(0));
        assert_eq!(burnt(&yard), [(None, false); 2]);
        assert_eq!(yard.struck()[3].shocks.unwrap().map(|s| s.harm()), [Harm::Falls, Harm::Felt]);
        assert!((foot(2).foot.value() / 83.5e3 - 1.0).abs() < 0.005, "{:?}", foot(2));
        assert!((foot(2).top.value() - foot(2).foot.value() - 478.5e3).abs() < 1e3 && foot(2).backflash);
    }
    /// 7.5 C through a third of the crane's hundred balls melt 4 mm × (0.227 / 109)^⅓ = 0.51 mm into its ring's track: it spalls from
    /// the first round on. The boat on the lake is holed by the 10 kA stroke already and the one on the sea by none; the
    /// helicopter's blade loses its tip to the positive 100 kA one alone.
    #[test]
    fn the_crane_s_ring_pits_the_lake_boat_is_holed_and_a_strong_flash_takes_a_blade_s_tip() {
        let mut yard = MastYard::default();
        assert_eq!(yard.ring().stage(), kn_wear::BearingStage::Sound);
        let of = |yard: &MastYard| {
            let holes = [6, 7].map(|n: usize| yard.struck()[n].boat.unwrap().hole.is_some());
            (holes, yard.struck()[8].blade.unwrap())
        };
        let _ = yard.round();
        assert!((yard.struck()[1].cratered.unwrap().value() / 0.51e-3 - 1.0).abs() < 0.01);
        assert_eq!((yard.ring().stage(), of(&yard)), (kn_wear::BearingStage::Spalling, ([true, false], true)));
        let _ = yard.round();
        assert_eq!(of(&yard), ([true, false], true));
        let _ = yard.round();
        assert_eq!(of(&yard), ([true, false], false));
    }

    /// The two lorries stand 20.88 m from the stroke on the open ground. By hand its lead has 1.2 m² × 2e-7 / 20.88 = 11.49 nH: 10 kA, 3.86 kA/µs, put 44 V across it, 31 kA 137 V, past the
    /// 112 its unit was tested to, and 100 kA 443 V. The one with a diode is alive after all three.
    #[test]
    fn a_near_stroke_kills_the_lorry_s_unit_that_has_no_suppressor() {
        let mut yard = MastYard::default();
        for (volts, dead) in [(44.4, false), (137.5, true), (443.5, true)] {
            let _ = yard.round();
            let [bare, kept] = yard.struck()[3].leads.unwrap();
            assert!((bare.volts.value() / volts - 1.0).abs() < 0.01, "{bare:?}");
            assert!(kept.took.is_some() == dead && yard.dead() == [dead, false], "{kept:?}");
        }
    }
}
