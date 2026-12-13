//! Instantiate the same contact math and stage order with eight lanes.
use super::{continuous, integrate, StepContext};
const LANES: usize = 8;
#[path = "solve.rs"]
#[cfg(target_arch = "x86_64")]
mod driver;
#[cfg(not(target_arch = "x86_64"))]
#[path = "solve.rs"]
pub(super) mod driver;
#[path = "../contact_solver/wide.rs"]
mod wide;
#[path = "../contact_solver/wide_kernels.rs"]
mod wide_kernels;

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2")]
pub(super) unsafe fn avx2(world: &mut crate::world::World, context: &StepContext) {
    driver::solve(world, context);
}
