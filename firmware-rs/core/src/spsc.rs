//! Lock free ring buffer between the FDCAN interrupt (producer) and thread mode (consumer).
//!
//! The hardware Rx FIFOs have only 3 elements. At 1 / 5 Mbaud a short CAN FD frame lasts 36 µs, so a
//! FIFO is full after 110 µs. The interrupt moves the frames into this larger ring buffer.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

/// `N` must be a power of 2. The indexes are free running counters: count = head - tail.
pub struct SpscRing<T: Copy, const N: usize> {
    buf: UnsafeCell<[T; N]>,
    head: AtomicU32,
    tail: AtomicU32,
}

// SAFETY: Only one producer and one consumer use the ring, see the contract of the methods.
unsafe impl<T: Copy + Send, const N: usize> Sync for SpscRing<T, N> {}

impl<T: Copy, const N: usize> SpscRing<T, N> {
    const SIZE_OK: () = assert!(N.is_power_of_two());

    /// `init` is only used to initialize the memory.
    pub const fn new(init: T) -> Self {
        #[allow(clippy::let_unit_value)]
        let _ = Self::SIZE_OK;
        Self {
            buf: UnsafeCell::new([init; N]),
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
        }
    }

    /// Must only be called while the producer is inactive.
    pub fn reset(&self) {
        self.head.store(0, Ordering::Relaxed);
        self.tail.store(0, Ordering::Relaxed);
    }

    /// Producer: returns false if the ring is full.
    /// `fill` writes the element in place, so a CAN frame is copied only once.
    /// It sees the old content of the element. If `fill` returns false the element is discarded.
    ///
    /// # Safety
    /// There must be only one producer, which is not preempted by another producer.
    pub unsafe fn push_with(&self, fill: impl FnOnce(&mut T) -> bool) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) as usize >= N {
            return false;
        }
        // SAFETY: The consumer does not access this element until head is incremented.
        let slot = unsafe { &mut (*self.buf.get())[head as usize & (N - 1)] };
        if fill(slot) {
            self.head.store(head.wrapping_add(1), Ordering::Release);
        }
        true
    }

    /// Consumer: returns the oldest element.
    ///
    /// # Safety
    /// There must be only one consumer, which is not preempted by another consumer.
    pub unsafe fn pop(&self) -> Option<T> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        // SAFETY: The producer has finished this element before it incremented head.
        let item = unsafe { (*self.buf.get())[tail as usize & (N - 1)] };
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(item)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_thread_behaviour() {
        let ring = SpscRing::<u32, 4>::new(0);
        unsafe {
            assert_eq!(ring.pop(), None);
            for i in 0..4 {
                assert!(ring.push_with(|slot| {
                    *slot = i;
                    true
                }));
            }
            assert!(!ring.push_with(|_| true), "full");
            assert_eq!(ring.pop(), Some(0));
            assert!(ring.push_with(|slot| {
                *slot = 99;
                true
            }));
            assert_eq!(ring.pop(), Some(1));
            // A discarded element is not visible
            assert_eq!(ring.pop(), Some(2));
            assert!(ring.push_with(|_| false));
            assert_eq!(ring.pop(), Some(3));
            assert_eq!(ring.pop(), Some(99));
            assert_eq!(ring.pop(), None);
        }
    }

    #[test]
    fn two_threads() {
        let ring = SpscRing::<u32, 16>::new(0);
        std::thread::scope(|scope| {
            scope.spawn(|| {
                let mut value = 0;
                while value < 100_000 {
                    let pushed = unsafe {
                        ring.push_with(|slot| {
                            *slot = value;
                            true
                        })
                    };
                    if pushed {
                        value += 1;
                    }
                }
            });
            let mut expected = 0;
            while expected < 100_000 {
                if let Some(value) = unsafe { ring.pop() } {
                    assert_eq!(value, expected);
                    expected += 1;
                }
            }
        });
    }
}
