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

/// The running stand-ins; dropping it stops them.
pub struct Harness {
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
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
                std::thread::Builder::new().name(s.name.to_owned()).spawn(move || run(s, &stop)).ok()
            })
            .collect();
        Self { stop, threads }
    }
}

impl Drop for Harness {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

/// A stand-in's loop: busy from each period's start for its budget, then asleep until the next.
fn run(s: Standin, stop: &AtomicBool) {
    let _ = kn_platform_mac::set_current_thread(s.qos);
    let mut next = Instant::now();
    let mut x = 1.0_f64;
    while !stop.load(Ordering::Relaxed) {
        let start = Instant::now();
        while start.elapsed() < s.busy && !stop.load(Ordering::Relaxed) {
            // Floating-point work the compiler cannot drop, in short bursts between clock reads.
            for _ in 0..256 {
                x = (x * 1.000_000_1 + 1e-9).sqrt();
            }
            std::hint::black_box(x);
        }
        next += s.period;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else {
            next = now;
        }
    }
}

/// Makes the global thread pool the simulation's as the thread plan has it: `hot` threads at user-interactive (the
/// simulation thread's workers) and `cold` at utility, and the calling thread, which runs the steps, at
/// user-interactive. Returns the classes the pool's threads report, in order (`None` where macOS gives none), or
/// `None` if the global pool was already made.
#[must_use]
pub fn plan_pool(hot: usize, cold: usize) -> Option<Vec<Option<Qos>>> {
    let _ = kn_platform_mac::set_current_thread(Qos::UserInteractive);
    rayon::ThreadPoolBuilder::new()
        .num_threads(hot + cold)
        .start_handler(move |i| {
            let _ = kn_platform_mac::set_current_thread(if i < hot { Qos::UserInteractive } else { Qos::Utility });
        })
        .build_global()
        .ok()?;
    let n = hot + cold;
    let seen = std::sync::Mutex::new(vec![None; n]);
    rayon::broadcast(|ctx| {
        if let Ok(mut s) = seen.lock()
            && let Some(slot) = s.get_mut(ctx.index())
        {
            *slot = kn_platform_mac::current_thread();
        }
    });
    seen.into_inner().ok()
}
