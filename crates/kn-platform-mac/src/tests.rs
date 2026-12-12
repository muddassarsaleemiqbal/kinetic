use super::{Qos, current_thread, set_current_thread, thread_cpu_time};

/// On macOS a spawned thread takes each class and reads it back, and the calls are no-ops that say so elsewhere.
#[test]
fn a_thread_takes_each_class() {
    let set = std::thread::spawn(|| {
        [Qos::Background, Qos::Utility, Qos::UserInitiated, Qos::UserInteractive]
            .map(|q| set_current_thread(q) && current_thread() == Some(q))
    })
    .join()
    .unwrap_or([false; 4]);
    assert_eq!(set, [cfg!(target_os = "macos"); 4]);
}

/// A thread's CPU time grows by about the work it does, and not while it sleeps (macOS; none elsewhere).
#[test]
fn a_threads_cpu_time_counts_its_work_alone() {
    let (worked, slept) = std::thread::spawn(|| {
        let start = thread_cpu_time();
        let wall = std::time::Instant::now();
        let mut x = 1.0_f64;
        while wall.elapsed() < std::time::Duration::from_millis(50) {
            x = (x * 1.000_000_1 + 1e-9).sqrt();
        }
        std::hint::black_box(x);
        let mid = thread_cpu_time();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let end = thread_cpu_time();
        (mid.zip(start).map(|(m, s)| m - s), end.zip(mid).map(|(e, m)| e - m))
    })
    .join()
    .unwrap_or((None, None));
    if cfg!(target_os = "macos") {
        let (worked, slept) = (worked.unwrap(), slept.unwrap());
        assert!(worked > std::time::Duration::from_millis(5), "{worked:?} of work");
        assert!(slept < std::time::Duration::from_millis(5), "{slept:?} asleep");
    } else {
        assert_eq!((worked, slept), (None, None));
    }
}
