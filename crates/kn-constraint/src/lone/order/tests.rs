use std::sync::Mutex;

use super::Order;

/// Blocks over things, each block's things as a list.
fn order(touch: &[&[usize]], things: usize) -> Order {
    Order::new(touch.len(), things, |i, f| {
        for &t in touch.get(i).copied().unwrap_or(&[]) {
            f(t);
        }
    })
}

#[test]
fn a_block_waits_for_the_last_earlier_block_of_each_thing_it_touches_once() {
    // Things 0 and 1: block 2 touches both, last touched by 0 and 1; block 3 touches 0 twice and 1, both last by 2.
    let o = order(&[&[0], &[1], &[0, 1], &[0, 0, 1], &[2]], 3);
    assert!(o.waits(0).is_empty());
    assert!(o.waits(1).is_empty());
    assert_eq!(o.waits(2), &[0, 1]);
    assert_eq!(o.waits(3), &[2]);
    assert!(o.waits(4).is_empty());
    // A thing past the count is not waited on.
    assert!(order(&[&[5], &[5]], 3).waits(1).is_empty());
}

/// Runs `touch`'s blocks on `threads` threads, each block sleeping `slow(i)` µs, and returns, for each thing, the
/// blocks that touched it in the order they ran.
fn run(touch: &[&[usize]], things: usize, threads: usize, slow: impl Fn(usize) -> u64 + Sync) -> Vec<Vec<usize>> {
    let o = order(touch, things);
    let seen: Vec<Mutex<Vec<usize>>> = (0..things).map(|_| Mutex::new(Vec::new())).collect();
    let runs: Vec<Mutex<u32>> = touch.iter().map(|_| Mutex::new(0)).collect();
    let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
    pool.install(|| {
        o.run(threads, |i| {
            *runs[i].lock().unwrap() += 1;
            std::thread::sleep(std::time::Duration::from_micros(slow(i)));
            for &t in touch[i] {
                seen[t].lock().unwrap().push(i);
            }
        });
    });
    assert!(runs.iter().all(|r| *r.lock().unwrap() == 1), "every block runs once");
    seen.into_iter().map(|s| s.into_inner().unwrap()).collect()
}

#[test]
fn every_thing_sees_its_blocks_in_the_stages_order_on_any_number_of_threads() {
    // Three stages of colours over eight bodies (no two blocks of a stage share one), then a stage over them all, as
    // the packed solver's passes and its integration are; one block in each stage far slower than the rest.
    let mut touch: Vec<Vec<usize>> = Vec::new();
    for pass in 0..3 {
        for colour in 0..3 {
            for b in 0..4 {
                let a = (b * 2 + colour + pass) % 8;
                touch.push(vec![a, (a + 1 + colour) % 8]);
            }
        }
        touch.push((0..8).collect());
    }
    let refs: Vec<&[usize]> = touch.iter().map(Vec::as_slice).collect();
    let want = run(&refs, 8, 1, |_| 0);
    for threads in [2, 3, 4, 8] {
        let got = run(&refs, 8, threads, |i| if i % 5 == 0 { 400 } else { 5 });
        assert_eq!(got, want, "{threads} threads");
    }
    // In the stages' order: each thing's blocks ascending.
    for s in &want {
        assert!(s.windows(2).all(|w| w[0] < w[1]));
    }
}

#[test]
fn blocks_that_share_nothing_run_side_by_side_past_a_slow_one() {
    // Block 0 touches thing 0 and does not end until all forty blocks after it, on thing 1 alone, have run; block 41
    // touches thing 0 again. With a barrier after each block, block 0 would never end; here the second thread runs
    // the forty past it.
    let mut touch: Vec<Vec<usize>> = vec![vec![0]];
    touch.extend((0..40).map(|_| vec![1]));
    touch.push(vec![0]);
    let refs: Vec<&[usize]> = touch.iter().map(Vec::as_slice).collect();
    let o = order(&refs, 2);
    let log = Mutex::new(Vec::new());
    let pool = rayon::ThreadPoolBuilder::new().num_threads(2).build().unwrap();
    pool.install(|| {
        o.run(2, |i| {
            if i == 0 {
                let start = std::time::Instant::now();
                while log.lock().unwrap().len() < 40 {
                    assert!(start.elapsed().as_secs() < 10, "the forty did not run beside block 0");
                    std::thread::yield_now();
                }
            }
            log.lock().unwrap().push(i);
        });
    });
    let log = log.into_inner().unwrap();
    assert_eq!(log.get(40..), Some(&[0, 41][..]), "block 0, then the block after it on thing 0: {log:?}");
}
