use super::{Qos, current_thread, set_current_thread};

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
