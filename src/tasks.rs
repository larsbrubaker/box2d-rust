//! Work stealing within a stage. The calling thread participates, so the
//! background pool only needs worker_count - 1 threads. Publication and
//! callbacks remain on the caller in simulation order.
use std::{cell::RefCell, sync::Arc};

/// Identifies the work in one scheduler callback.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TaskType {
    Pairs,
    Collide,
    TreeRebuild,
    IslandSplit,
    Solver,
    Finalize,
    Continuous,
    Sensors,
}

/// A single-use task borrowing only its own batch's simulation data.
/// The lifetime prevents a scheduler from retaining work past its join point.
pub struct Task<'a>(Option<Box<dyn FnOnce() + Send + 'a>>);
impl<'a> Task<'a> {
    fn new(job: impl FnOnce() + Send + 'a) -> Self {
        Self(Some(Box::new(job)))
    }
    /// Claim and execute this task. Repeated calls are harmless.
    pub fn run(&mut self) {
        if let Some(job) = self.0.take() {
            job();
        }
    }
}

/// Integrate with a host scheduler. A batch may be reordered or distributed
/// over scoped threads. Unclaimed tasks run on the caller before publication.
pub trait TaskExecutor: Send + Sync {
    fn execute(&self, kind: TaskType, tasks: &mut [Task<'_>]);

    /// Overlap a tree rebuild or island split with the foreground phase.
    /// Run foreground on the calling thread and join the side task before
    /// returning. Foreground may in turn submit ordinary batches.
    fn join(&self, kind: TaskType, side: &mut Task<'_>, foreground: &mut dyn FnMut()) {
        self.execute(kind, std::slice::from_mut(side));
        foreground();
    }
}

thread_local! {
    static EXECUTOR: RefCell<Option<Arc<dyn TaskExecutor>>> = const { RefCell::new(None) };
}

/// Route parallel work submitted on this thread to a host scheduler during
/// the closure. Wrap a world_step call or a sequence of world_continue_step
/// calls. Nested overrides and unwinding restore the previous scheduler.
pub fn with_executor<R>(executor: Arc<dyn TaskExecutor>, run: impl FnOnce() -> R) -> R {
    struct Restore(Option<Arc<dyn TaskExecutor>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            EXECUTOR.with(|slot| slot.replace(self.0.take()));
        }
    }
    let _guard = Restore(EXECUTOR.with(|slot| slot.replace(Some(executor))));
    run()
}
fn host() -> Option<Arc<dyn TaskExecutor>> {
    EXECUTOR.with(|slot| slot.borrow().clone())
}

#[cfg(not(target_arch = "wasm32"))]
fn pool(workers: usize) -> Option<std::sync::Arc<rayon_core::ThreadPool>> {
    use std::{cell::RefCell, sync::Arc};
    thread_local! {
        static CACHE: RefCell<Option<Arc<rayon_core::ThreadPool>>> = const { RefCell::new(None) };
    }
    if workers < 2 {
        return None;
    }
    CACHE.with(|cache| {
        let mut cache = cache.borrow_mut();
        if let Some(pool) = cache.as_ref() {
            if pool.current_num_threads() == workers - 1 {
                return Some(pool.clone());
            }
        }
        let pool = Arc::new(
            rayon_core::ThreadPoolBuilder::new()
                .num_threads(workers - 1)
                .thread_name(|index| format!("box2d-{}", index + 1))
                .build()
                .ok()?,
        );
        *cache = Some(pool.clone());
        Some(pool)
    })
}

pub(crate) fn for_jobs<T: Send>(
    kind: TaskType,
    _workers: usize,
    jobs: impl Iterator<Item = T>,
    run: impl Fn(T) + Sync,
) {
    if let Some(host) = host() {
        let run = &run;
        let mut batch: Vec<_> = jobs.map(|item| Task::new(move || run(item))).collect();
        // The browser shares one pool across worlds with different Solver limits.
        #[cfg(target_arch = "wasm32")]
        for group in batch.chunks_mut(_workers.max(1)) {
            host.execute(kind, group);
        }
        #[cfg(not(target_arch = "wasm32"))]
        host.execute(kind, &mut batch);
        for task in &mut batch {
            task.run();
        }
        return;
    }
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(pool) = pool(_workers) {
        let mut jobs = jobs;
        let Some(first) = jobs.next() else { return };
        pool.in_place_scope(|scope| {
            let run = &run;
            for job in jobs {
                scope.spawn(move |_| run(job));
            }
            run(first);
        });
        return;
    }
    jobs.for_each(run);
}

pub(crate) fn join<T: Send>(
    kind: TaskType,
    _workers: usize,
    compute: impl FnOnce() -> T + Send,
    solve: impl FnOnce(),
) -> T {
    if let Some(host) = host() {
        let mut result = None;
        {
            let mut side = Task::new(|| result = Some(compute()));
            let mut work = Some(solve);
            let mut foreground = || {
                if let Some(f) = work.take() {
                    f();
                }
            };
            host.join(kind, &mut side, &mut foreground);
            side.run();
            foreground();
        }
        return result.unwrap();
    }
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(pool) = pool(_workers) {
        let mut result = None;
        pool.in_place_scope(|scope| {
            let out = &mut result;
            scope.spawn(move |_| *out = Some(compute()));
            solve();
        });
        return result.unwrap();
    }
    let result = compute();
    solve();
    result
}

#[cfg(target_arch = "wasm32")]
thread_local! {
    static BROWSER_LIMIT: std::cell::Cell<usize> = const { std::cell::Cell::new(1) };
}

/// Register an already initialized browser scheduler on the calling thread.
/// Count includes the caller. Web hosts without an executor stay serial.
#[cfg(target_arch = "wasm32")]
pub fn set_browser_executor(executor: Arc<dyn TaskExecutor>, count: usize) {
    EXECUTOR.with(|slot| slot.replace(Some(executor)));
    BROWSER_LIMIT.with(|limit| limit.set(count.clamp(1, crate::constants::MAX_WORKERS as usize)));
}

pub fn worker_limit() -> i32 {
    #[cfg(target_arch = "wasm32")]
    return BROWSER_LIMIT.with(|n| n.get() as i32);
    #[cfg(not(target_arch = "wasm32"))]
    crate::constants::MAX_WORKERS
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    #[test]
    fn reuse_across_stages() {
        let caller = std::thread::current().id();
        let mut ids = [caller; 2];
        let mut stage = || {
            for_jobs(TaskType::Solver, 2, ids.iter_mut(), |slot| {
                *slot = std::thread::current().id()
            });
            ids
        };
        let first = stage();
        assert_eq!(first[0], caller);
        assert_ne!(first[1], caller);
        assert_eq!(stage(), first);
        assert_eq!(
            join(
                TaskType::IslandSplit,
                2,
                || std::thread::current().id(),
                || {}
            ),
            first[1]
        );
        assert_eq!(pool(4).unwrap().current_num_threads(), 3);
    }
}
