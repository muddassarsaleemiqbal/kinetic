//! The stand-in threads and the simulation's pool.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use kn_platform_mac::Qos;

/// A 60 fps frame.
const FRAME: Duration = Duration::from_micros(16_667);
/// A Core Audio block of 128 frames at 48 kHz.
const AUDIO_BLOCK: Duration = Duration::from_micros(2_667);

/// One stand-in: a thread busy for `busy` of every `period`, at `qos`.
#[derive(Clone, Copy, Debug)]
pub struct Standin {
    /// What it stands in for.
    pub name: &'static str,
    /// Its QoS class.
    pub qos: Qos,
    /// How long it works each period.
    pub busy: Duration,
    /// Its period.
    pub period: Duration,
}

/// The rest of the frame as `docs/design/rendering.md` §3.5 budgets it, each at its class in the thread plan: the main
/// thread's game systems and extraction (2 ms a frame) and the render thread's prepare, queue and encoding (6 ms), both
/// user-interactive; the engine's compute pool, two threads at user-initiated, each taken at 1.5 ms a frame (the
/// plan does not budget it; this is the share left of the main and render schedules' parallel systems); audio at
/// 0.2 of a core (0.53 ms a 2.67 ms block); and streaming, two background threads busy throughout (the plan's cap of
/// two efficiency cores). Their budgets are the plan's averages: the harness loads the machine as the game would on a
/// typical frame.
pub const STANDINS: [Standin; 7] = [
    Standin { name: "main", qos: Qos::UserInteractive, busy: Duration::from_micros(2_000), period: FRAME },
    Standin { name: "render", qos: Qos::UserInteractive, busy: Duration::from_micros(6_000), period: FRAME },
    Standin { name: "compute 1", qos: Qos::UserInitiated, busy: Duration::from_micros(1_500), period: FRAME },
    Standin { name: "compute 2", qos: Qos::UserInitiated, busy: Duration::from_micros(1_500), period: FRAME },
    Standin { name: "audio", qos: Qos::UserInteractive, busy: Duration::from_micros(533), period: AUDIO_BLOCK },
    Standin { name: "streaming 1", qos: Qos::Background, busy: FRAME, period: FRAME },
    Standin { name: "streaming 2", qos: Qos::Background, busy: FRAME, period: FRAME },
];

/// The running stand-ins; dropping it stops them, [`Harness::finish`] too and reports what each did.
pub struct Harness {
    stop: Arc<AtomicBool>,
    threads: Vec<(Standin, JoinHandle<Option<f64>>)>,
}

/// What a stand-in did: the share of a core it worked (its thread's CPU time over the wall time it ran), against
/// the share it was set (`busy / period`); `None` where the thread's CPU time cannot be read (off macOS).
#[derive(Clone, Copy, Debug)]
pub struct Share {
    /// Its name.
    pub name: &'static str,
    /// The share it worked.
    pub worked: Option<f64>,
    /// The share it was set.
    pub set: f64,
}

impl Harness {
    /// Starts `standins`, each on a thread of its own at its class.
    #[must_use]
    pub fn start(standins: &[Standin]) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let threads = standins
            .iter()
            .filter_map(|&s| {
                let stop = Arc::clone(&stop);
                std::thread::Builder::new().name(s.name.to_owned()).spawn(move || run(s, &stop)).ok().map(|t| (s, t))
            })
            .collect();
        Self { stop, threads }
    }

    /// Stops the stand-ins and reports the share of a core each worked.
    #[must_use]
    pub fn finish(mut self) -> Vec<Share> {
        self.stop.store(true, Ordering::Relaxed);
        core::mem::take(&mut self.threads)
            .into_iter()
            .map(|(s, t)| Share {
                name: s.name,
                worked: t.join().ok().flatten(),
                set: s.busy.as_secs_f64() / s.period.as_secs_f64(),
            })
            .collect()
    }
}

impl Drop for Harness {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for (_, t) in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

/// A stand-in's loop: from each period's start it works until its thread has used its budget of CPU time (a thread
/// preempted works less in the same wall time, and a budget of wall time shrank the load as the machine got busier:
/// the round 17 review, finding 7), or the period is over, then sleeps until the next. Where the CPU time cannot be
/// read it budgets wall time. Returns the share of a core it worked.
fn run(s: Standin, stop: &AtomicBool) -> Option<f64> {
    let _ = kn_platform_mac::set_current_thread(s.qos);
    let (began, began_cpu) = (Instant::now(), kn_platform_mac::thread_cpu_time());
    let mut next = Instant::now();
    let mut x = 1.0_f64;
    while !stop.load(Ordering::Relaxed) {
        let (start, cpu) = (Instant::now(), kn_platform_mac::thread_cpu_time());
        let end = next + s.period;
        loop {
            // Floating-point work the compiler cannot drop, in short bursts between clock reads.
            for _ in 0..256 {
                x = (x * 1.000_000_1 + 1e-9).sqrt();
            }
            std::hint::black_box(x);
            let used = match (kn_platform_mac::thread_cpu_time(), cpu) {
                (Some(now), Some(then)) => now.saturating_sub(then),
                _ => start.elapsed(),
            };
            if used >= s.busy || Instant::now() >= end || stop.load(Ordering::Relaxed) {
                break;
            }
        }
        next = end;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else {
            next = now;
        }
    }
    let wall = began.elapsed().as_secs_f64();
    kn_platform_mac::thread_cpu_time().zip(began_cpu).map(|(now, then)| (now - then).as_secs_f64() / wall.max(1e-9))
}

/// The thread plan's hot threads in each pool the simulation steps on (`plan_pool`).
static HOT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

/// The class the thread plan gives thread `i` of a simulation pool: the first [`HOT`] user-interactive, the rest
/// utility. Every pool a step may run on takes it: the global pool, and the physics' own pools of half and all the
/// threads (`kn_physics::set_thread_start`; the round 17 review, finding 3: most scenes stepped on the half pool,
/// whose threads had no class set).
#[must_use]
pub fn planned(i: usize) -> Qos {
    if i < HOT.load(Ordering::Relaxed) { Qos::UserInteractive } else { Qos::Utility }
}

/// Sets thread `i`'s class as [`planned`].
fn start_planned(i: usize, _threads: usize) {
    let _ = kn_platform_mac::set_current_thread(planned(i));
}

/// Makes the global thread pool the simulation's as the thread plan has it: `hot` threads at user-interactive (the
/// simulation thread's workers) and `cold` at utility, and the calling thread, which runs the steps, at
/// user-interactive; and has the physics' own pools take the same classes. Returns the classes the pool's threads
/// report, in order (`None` where macOS gives none), or `None` if the global pool was already made.
#[must_use]
pub fn plan_pool(hot: usize, cold: usize) -> Option<Vec<Option<Qos>>> {
    let _ = kn_platform_mac::set_current_thread(Qos::UserInteractive);
    HOT.store(hot, Ordering::Relaxed);
    if !kn_physics::set_thread_start(start_planned) {
        return None;
    }
    rayon::ThreadPoolBuilder::new()
        .num_threads(hot + cold)
        .start_handler(|i| start_planned(i, 0))
        .build_global()
        .ok()?;
    Some(classes())
}

/// The classes the threads of the pool the calling code runs on report, in order.
#[must_use]
pub fn classes() -> Vec<Option<Qos>> {
    let seen = std::sync::Mutex::new(vec![None; rayon::current_num_threads()]);
    rayon::broadcast(|ctx| {
        if let Ok(mut s) = seen.lock()
            && let Some(slot) = s.get_mut(ctx.index())
        {
            *slot = kn_platform_mac::current_thread();
        }
    });
    seen.into_inner().unwrap_or_default()
}
