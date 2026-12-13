//! Work stealing within a stage. The calling thread participates, so the
//! background pool only needs worker_count - 1 threads. Publication and
//! callbacks remain on the caller in simulation order.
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
    _workers: usize,
    jobs: impl Iterator<Item = T>,
    run: impl Fn(T) + Sync,
) {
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
    _workers: usize,
    compute: impl FnOnce() -> T + Send,
    solve: impl FnOnce(),
) -> T {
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

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    #[test]
    fn reuse_across_stages() {
        let caller = std::thread::current().id();
        let mut ids = [caller; 2];
        let mut stage = || {
            for_jobs(2, ids.iter_mut(), |slot| {
                *slot = std::thread::current().id()
            });
            ids
        };
        let first = stage();
        assert_eq!(first[0], caller);
        assert_ne!(first[1], caller);
        assert_eq!(stage(), first);
        assert_eq!(join(2, || std::thread::current().id(), || {}), first[1]);
        assert_eq!(pool(4).unwrap().current_num_threads(), 3);
    }
}
