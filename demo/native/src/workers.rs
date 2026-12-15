//! Shared-memory workers run borrowed Box2D batches. Only workers sleep on
//! atomics. The browser UI thread participates and reclaims unstarted jobs.
use box2d_rust::tasks::{Task, TaskExecutor, TaskType};
use std::sync::atomic::{AtomicI32, AtomicPtr, AtomicU32, Ordering::*};
use wasm_bindgen::prelude::*;

const MAX: usize = 7;
struct Slot {
    state: AtomicI32,
    job: AtomicPtr<()>,
}
const IDLE: i32 = 0;
const READY: i32 = 1;
const RUNNING: i32 = 2;
static SLOTS: [Slot; MAX] = [const {
    Slot {
        state: AtomicI32::new(IDLE),
        job: AtomicPtr::new(std::ptr::null_mut()),
    }
}; MAX];
static EXECUTED: AtomicU32 = AtomicU32::new(0);

#[wasm_bindgen]
pub fn worker_jobs() -> u32 {
    EXECUTED.load(Relaxed)
}

#[wasm_bindgen]
pub fn run_worker(index: usize) {
    let slot = &SLOTS[index];
    loop {
        if slot
            .state
            .compare_exchange(READY, RUNNING, Acquire, Relaxed)
            .is_ok()
        {
            // SAFETY: Only this worker can claim READY. The producer lent
            // one exclusive task until the release store below, and waits
            // for that store before returning the batch to its caller.
            let job = slot.job.load(Relaxed).cast::<Task<'_>>();
            unsafe { (*job).run() };
            EXECUTED.fetch_add(1, Relaxed);
            slot.state.store(IDLE, Release);
        } else {
            // SAFETY: state is a naturally aligned, static shared atomic.
            unsafe {
                std::arch::wasm32::memory_atomic_wait32(slot.state.as_ptr(), IDLE, -1);
            }
        }
    }
}

struct BrowserPool(usize);
impl TaskExecutor for BrowserPool {
    fn execute(&self, _: TaskType, tasks: &mut [Task<'_>]) {
        for batch in tasks.chunks_mut(self.0 + 1) {
            let (first, others) = batch.split_first_mut().unwrap();
            let slots = &SLOTS[..others.len()];
            // Threaded WASM uses panic=abort. No unwinding can let a
            // borrowed task escape its scope while a worker still owns it.
            for (slot, job) in slots.iter().zip(others.iter_mut()) {
                slot.job.store(std::ptr::from_mut(job).cast(), Relaxed);
                slot.state.store(READY, Release);
                // SAFETY: same address used by run_worker above.
                unsafe {
                    std::arch::wasm32::memory_atomic_notify(slot.state.as_ptr(), 1);
                }
            }
            first.run();
            for slot in slots {
                if slot
                    .state
                    .compare_exchange(READY, IDLE, Acquire, Acquire)
                    .is_err()
                {
                    while slot.state.load(Acquire) != IDLE {
                        std::hint::spin_loop()
                    }
                }
            }
            // All borrows have ended. Task::run skips already completed jobs.
            for task in others {
                task.run()
            }
        }
    }
}

#[wasm_bindgen]
pub fn configure_workers(count: usize) {
    assert!((1..=MAX).contains(&count));
    box2d_rust::tasks::set_browser_executor(std::sync::Arc::new(BrowserPool(count)), count + 1);
}
