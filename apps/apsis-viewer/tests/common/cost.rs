//! What a test that has a time limit measures.

use rustix::time::{ClockId, clock_gettime};
use std::time::Duration;

/// The CPU time this thread takes for `work`, without the time that other work on the machine has the CPU.
pub fn cost(work: impl FnOnce()) -> Duration {
    let now = || clock_gettime(ClockId::ThreadCPUTime).try_into().expect("positive");
    let from: Duration = now();
    work();
    now().saturating_sub(from)
}
