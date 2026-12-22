//! The deterministic off-thread preparation pool (`lod.md` §4.2, decided in §8.2 item 4): heavy builds (a vehicle's
//! frame, its factorisation, its compiled tables) run on a low-priority pool, and each result is taken up at a tick
//! fixed when it was asked for, `take_up_tick = asked + delay(kind)`, in ascending job order, never earlier however
//! fast the worker and only later by blocking when a grossly overloaded machine missed the window. So what the
//! simulation sees is the same on any machine and under any load.

use std::sync::mpsc::{Receiver, channel};
use std::sync::{Mutex, PoisonError};

use kn_lod_core::SimEntityId;

/// What is being prepared, which sets its lead time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PrepKind {
    /// A standard vehicle of up to 200 parts, or its LOD2 to LOD1 symbolic preparation: 12 ticks, 50 ms.
    Standard,
    /// A heavy machine of 200 to 2,000 parts: 24 ticks, 100 ms.
    Heavy,
    /// A 100,000-part vehicle's whole frame and factorisation: 480 ticks, 2 s.
    Monster,
}

impl PrepKind {
    /// Its lead time, 240 Hz ticks.
    #[must_use]
    pub const fn delay(self) -> u64 {
        match self {
            Self::Standard => 12,
            Self::Heavy => 24,
            Self::Monster => 480,
        }
    }
}

/// A job's identity: its number, in the order asked, its entity and when it is taken up.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Job {
    /// Its number: jobs are numbered in the order they are asked for.
    pub id: u64,
    /// The entity it prepares for.
    pub entity: SimEntityId,
    /// The tick its result is taken up at.
    pub take_up: u64,
}

/// A job's result: still to come, or here ([`PrepPool::wait`]). The lock is never waited for: it lets a scene with builds
/// under way be shared between threads, as a game's resource is.
enum Outcome<T> {
    Coming(Mutex<Receiver<T>>),
    Here(Option<T>),
}

impl<T> Outcome<T> {
    /// The result, waited for if it is still to come; `None` if its work panicked.
    fn get(self) -> Option<T> {
        match self {
            Self::Coming(receive) => receive.into_inner().unwrap_or_else(PoisonError::into_inner).recv().ok(),
            Self::Here(result) => result,
        }
    }
}

/// The pool, preparing results of type `T`.
pub struct PrepPool<T: Send + 'static> {
    pool: Option<rayon::ThreadPool>,
    waiting: Vec<(Job, Outcome<T>)>,
    next: u64,
}

impl<T: Send + 'static> PrepPool<T> {
    /// A pool of `threads` workers; with none (or none that could be started) each job runs where it is asked, which
    /// gives the same results at the same ticks.
    #[must_use]
    pub fn new(threads: usize) -> Self {
        let pool = (threads > 0)
            .then(|| {
                rayon::ThreadPoolBuilder::new()
                    .num_threads(threads)
                    .thread_name(|i| format!("lod-prep-{i}"))
                    .build()
                    .ok()
            })
            .flatten();
        Self { pool, waiting: Vec::new(), next: 0 }
    }

    /// Asks for `work` for `entity` at tick `now`; gives the job, taken up at `now + kind.delay()`.
    pub fn ask(
        &mut self,
        entity: SimEntityId,
        kind: PrepKind,
        now: u64,
        work: impl FnOnce() -> T + Send + 'static,
    ) -> Job {
        let job = Job { id: self.next, entity, take_up: now.saturating_add(kind.delay()) };
        self.next += 1;
        let receive = self.start(work);
        self.waiting.push((job, Outcome::Coming(Mutex::new(receive))));
        job
    }

    /// The results due by tick `now`, in ascending job order, waiting for any not yet finished. A job whose work
    /// panicked gives `None`.
    pub fn take_up(&mut self, now: u64) -> Vec<(Job, Option<T>)> {
        let (due, later): (Vec<_>, Vec<_>) = self.waiting.drain(..).partition(|(job, _)| job.take_up <= now);
        self.waiting = later;
        let mut due = due;
        due.sort_by_key(|(job, _)| job.id);
        due.into_iter().map(|(job, outcome)| (job, outcome.get())).collect()
    }

    /// Waits for every job due by tick `by`, keeping its result to be taken up at its tick. For a bench, which steps
    /// through a job's lead time in less than the time it stands for: what it then waits for is not the game's.
    pub fn wait(&mut self, by: u64) {
        for (_, outcome) in self.waiting.iter_mut().filter(|(job, _)| job.take_up <= by) {
            let result = core::mem::replace(outcome, Outcome::Here(None)).get();
            *outcome = Outcome::Here(result);
        }
    }

    /// The jobs not yet taken up, in the order asked, and the next job's number: what a save keeps of the pool.
    #[must_use]
    pub fn waiting(&self) -> (Vec<Job>, u64) {
        (self.waiting.iter().map(|(job, _)| *job).collect(), self.next)
    }

    /// Puts back jobs a save kept ([`PrepPool::waiting`]), each with its work to run again, in place of any waiting:
    /// taken up at the ticks they were to be, they give what they would have.
    pub fn resume(&mut self, jobs: Vec<(Job, Box<dyn FnOnce() -> T + Send>)>, next: u64) {
        self.waiting.clear();
        for (job, work) in jobs {
            let receive = self.start(work);
            self.waiting.push((job, Outcome::Coming(Mutex::new(receive))));
        }
        self.next = next;
    }

    /// Runs `work` on the pool, or here without one; where its result comes.
    fn start(&self, work: impl FnOnce() -> T + Send + 'static) -> Receiver<T> {
        let (send, receive) = channel();
        let run = move || {
            // The receiver is only gone if the pool was dropped: then nobody wants the result.
            let _ = send.send(work());
        };
        match &self.pool {
            Some(pool) => pool.spawn(run),
            None => run(),
        }
        receive
    }

    /// Jobs not yet taken up.
    #[must_use]
    pub fn pending(&self) -> usize {
        self.waiting.len()
    }
}
