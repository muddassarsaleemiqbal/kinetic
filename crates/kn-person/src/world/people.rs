//! The people, the crowd and the schedule that steps them.

use kn_math::DVec3;
use kn_person_body::Build;
use kn_person_crowd::{AgentId, Crowd, Lod, Transition};
use kn_person_motion::gait::Ground;
use kn_person_physio::thermal::{Surroundings, Wet};
use kn_person_physio::vibration::SeatAcceleration;
use kn_person_physio::{Activity, Physio, Readout};
use kn_units::{Kelvin, Seconds};

use super::snapshot::{CrowdInstance, PersonView, Snapshot};
use crate::input::{Intent, Look, Pace, PersonInput};

/// The physics steps a second.
const STEPS_PER_SECOND: u64 = 240;
/// The physics steps between crowd ticks: 30 Hz.
const CROWD_EVERY: u64 = 8;
/// FNV-1a's offset basis.
const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
/// FNV-1a's prime.
const FNV_PRIME: u64 = 0x0100_0000_01b3;

/// A person's dense index in the world: the player first, then the full and reduced bodies `kn-couple-person` adds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct PersonId(pub u32);

/// One person the world steps.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Person {
    physio: Physio,
    look: Look,
    pace: Pace,
    intent: Intent,
    activity: Activity,
    around: Surroundings,
    readout: Readout,
}

/// The people with bodies and the crowd around them, stepped on the fixed schedule.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PersonWorld {
    step: u64,
    people: Vec<Person>,
    crowd: Crowd,
}

fn mix(hash: u64, word: u64) -> u64 {
    word.to_le_bytes().iter().fold(hash, |h, b| (h ^ u64::from(*b)).wrapping_mul(FNV_PRIME))
}

impl PersonWorld {
    /// A world of no people yet and `crowd`, at step zero.
    #[must_use]
    pub fn new(crowd: Crowd) -> Self {
        Self { step: 0, people: Vec::new(), crowd }
    }

    /// Adds a rested person of `build`, standing in still air at 20 °C until the coupling says otherwise.
    pub fn add(&mut self, build: Build) -> PersonId {
        let physio = Physio::new(build);
        let air = Kelvin::STANDARD_AMBIENT;
        self.people.push(Person {
            physio,
            look: Look::default(),
            pace: Pace::default(),
            intent: Intent::default(),
            activity: Activity::STANDING,
            around: Surroundings::still_air(air),
            readout: physio.readout(),
        });
        PersonId(u32::try_from(self.people.len() - 1).unwrap_or(u32::MAX))
    }

    fn person(&self, id: PersonId) -> Option<&Person> {
        usize::try_from(id.0).ok().and_then(|i| self.people.get(i))
    }

    fn person_mut(&mut self, id: PersonId) -> Option<&mut Person> {
        usize::try_from(id.0).ok().and_then(|i| self.people.get_mut(i))
    }

    /// The step count.
    #[must_use]
    pub fn step_index(&self) -> u64 {
        self.step
    }

    /// The crowd.
    #[must_use]
    pub fn crowd(&self) -> &Crowd {
        &self.crowd
    }

    /// The crowd, for the coupling's body reports.
    pub fn crowd_mut(&mut self) -> &mut Crowd {
        &mut self.crowd
    }

    /// Phase 1: latches a person's input for this step: the look turned 1:1, the pace stepped by the wheel, and
    /// the intent the balance controller takes on this very step, no faster than fatigue allows.
    pub fn latch(&mut self, id: PersonId, input: &PersonInput) {
        if let Some(p) = self.person_mut(id) {
            p.look = p.look.turned(input);
            p.pace = p.pace.stepped(input.wheel_delta);
            p.intent = Intent::of(input, p.look, p.pace, p.readout.effects.top_speed);
        }
    }

    /// What a person did and where they are, as the coupling reads it from the body, the weather and the cab.
    pub fn expose(&mut self, id: PersonId, activity: Activity, around: Surroundings) {
        if let Some(p) = self.person_mut(id) {
            p.activity = activity;
            p.around = around;
        }
    }

    /// The rain or the water a person is in from now on.
    pub fn wet(&mut self, id: PersonId, wet: Wet) {
        if let Some(p) = self.person_mut(id) {
            p.physio.wet(wet);
        }
    }

    /// A seated person's seat acceleration this 240 Hz step.
    pub fn sample_seat(&mut self, id: PersonId, a: SeatAcceleration) {
        if let Some(p) = self.person_mut(id) {
            p.physio.sample_seat(a);
        }
    }

    /// Phase 5, after the physics step: the step counted, the crowd ticked on every eighth with the player at
    /// `observer`, and every person's physiology stepped a second on every 240th, in id order.
    pub fn step(&mut self, observer: DVec3, ground: &(impl Ground + Sync), changes: &mut Vec<Transition>) {
        self.step += 1;
        if self.step.is_multiple_of(CROWD_EVERY) {
            self.crowd.tick(observer, ground, changes);
        }
        if self.step.is_multiple_of(STEPS_PER_SECOND) {
            for p in &mut self.people {
                p.readout = p.physio.step(&p.activity, &p.around, Seconds::new(1.0));
            }
        }
    }

    /// A person's look.
    #[must_use]
    pub fn look(&self, id: PersonId) -> Option<Look> {
        self.person(id).map(|p| p.look)
    }

    /// A person's intent this step.
    #[must_use]
    pub fn intent(&self, id: PersonId) -> Option<Intent> {
        self.person(id).map(|p| p.intent)
    }

    /// A person's physiology as last stepped.
    #[must_use]
    pub fn readout(&self, id: PersonId) -> Option<Readout> {
        self.person(id).map(|p| p.readout)
    }

    /// The read-only snapshot for the renderer and the sound.
    #[must_use]
    pub fn snapshot(&self, ground: &impl Ground) -> Snapshot {
        let people = self.people.iter().map(|p| PersonView { look: p.look, intent: p.intent, readout: p.readout });
        let crowd = (0..u32::try_from(self.crowd.len()).unwrap_or(u32::MAX)).map(AgentId).filter_map(|id| {
            if self.crowd.lod(id) != Some(Lod::Kinematic) {
                return None;
            }
            let s = self.crowd.state(id, ground)?;
            Some(CrowdInstance { id, position: s.position, heading: s.heading, phase: s.phase })
        });
        Snapshot { step: self.step, people: people.collect(), crowd: crowd.collect() }
    }

    /// A hash of what the person world shows: each person's look, pace, intent and readings, and the crowd's. What works behind them (how soaked
    /// the clothes are, the seat meter's filters, what was last exposed) is in the save, which a scene's check on several threads hashes with it.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = mix(FNV_OFFSET, self.step);
        for p in &self.people {
            let r = p.readout;
            let words = [
                p.look.yaw,
                p.look.pitch,
                p.intent.velocity.x,
                p.intent.velocity.z,
                r.metabolic.value(),
                r.reserve.value(),
                r.core.value(),
                r.skin.value(),
                r.ride.value(),
            ];
            for w in words {
                h = mix(h, w.to_bits());
            }
            let pace = match p.pace {
                Pace::Slow => 0,
                Pace::Walk => 1,
                Pace::Jog => 2,
            };
            h = mix(h, pace);
        }
        mix(h, self.crowd.hash())
    }
}
