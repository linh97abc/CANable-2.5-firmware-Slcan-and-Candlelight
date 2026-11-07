//! FIFOs used in thread mode (no interrupt access, see [`crate::spsc`] for that).

use core::mem::MaybeUninit;

/// FIFO for `Copy` elements. The first element is the oldest one.
pub struct Fifo<T: Copy, const N: usize> {
    buf: [MaybeUninit<T>; N],
    read: u16,
    count: u16,
}

impl<T: Copy, const N: usize> Fifo<T, N> {
    pub const fn new() -> Self {
        Self { buf: [const { MaybeUninit::uninit() }; N], read: 0, count: 0 }
    }

    pub const fn capacity(&self) -> usize {
        N
    }

    pub const fn len(&self) -> usize {
        self.count as usize
    }

    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    pub const fn is_full(&self) -> bool {
        self.count as usize == N
    }

    pub fn clear(&mut self) {
        self.read = 0;
        self.count = 0;
    }

    /// Returns false if the FIFO is full.
    pub fn push(&mut self, item: &T) -> bool {
        if self.is_full() {
            return false;
        }
        let write = (self.read as usize + self.count as usize) % N;
        self.buf[write].write(*item);
        self.count += 1;
        true
    }

    pub fn pop(&mut self) -> Option<T> {
        if self.is_empty() {
            return None;
        }
        // SAFETY: Elements between read and read + count have been initialized in push().
        let item = unsafe { self.buf[self.read as usize].assume_init() };
        self.read = ((self.read as usize + 1) % N) as u16;
        self.count -= 1;
        Some(item)
    }
}

impl<T: Copy, const N: usize> Default for Fifo<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Maximum size of one message for the host: the legacy Candlelight frame has 80 bytes.
pub const HOST_FRAME_SIZE: usize = 80;

/// FIFO for messages with a variable length up to [`HOST_FRAME_SIZE`] bytes.
pub struct HostFifo<const N: usize> {
    buf: [[u8; HOST_FRAME_SIZE]; N],
    lens: [u8; N],
    read: u16,
    count: u16,
}

impl<const N: usize> HostFifo<N> {
    pub const fn new() -> Self {
        Self { buf: [[0; HOST_FRAME_SIZE]; N], lens: [0; N], read: 0, count: 0 }
    }

    pub const fn len(&self) -> usize {
        self.count as usize
    }

    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    pub const fn is_full(&self) -> bool {
        self.count as usize == N
    }

    pub fn clear(&mut self) {
        self.read = 0;
        self.count = 0;
    }

    /// Returns false if the FIFO is full or the message is too long.
    pub fn push(&mut self, data: &[u8]) -> bool {
        if self.is_full() || data.len() > HOST_FRAME_SIZE {
            return false;
        }
        let write = (self.read as usize + self.count as usize) % N;
        self.buf[write][..data.len()].copy_from_slice(data);
        self.lens[write] = data.len() as u8;
        self.count += 1;
        true
    }

    /// Copies the oldest message to `dest` and returns its length.
    pub fn pop_into(&mut self, dest: &mut [u8]) -> Option<usize> {
        if self.is_empty() {
            return None;
        }
        let read = self.read as usize;
        let len = self.lens[read] as usize;
        if len > dest.len() {
            return None;
        }
        dest[..len].copy_from_slice(&self.buf[read][..len]);
        self.read = ((read + 1) % N) as u16;
        self.count -= 1;
        Some(len)
    }

    /// Copies as many messages as possible to `dest`, without any gap between them.
    /// Stops when the FIFO is empty, `max_frames` is reached or the next message does not fit.
    /// Returns the count of messages and the count of bytes.
    pub fn read_blob(&mut self, dest: &mut [u8], max_frames: usize) -> (usize, usize) {
        let mut frames = 0;
        let mut bytes = 0;
        while frames < max_frames && !self.is_empty() {
            let len = self.lens[self.read as usize] as usize;
            if bytes + len >= dest.len() {
                break;
            }
            match self.pop_into(&mut dest[bytes..]) {
                Some(copied) => {
                    bytes += copied;
                    frames += 1;
                }
                None => break,
            }
        }
        (frames, bytes)
    }
}

impl<const N: usize> Default for HostFifo<N> {
    fn default() -> Self {
        Self::new()
    }
}

/// Byte ring for the Slcan ASCII data to the host.
pub struct ByteRing<const N: usize> {
    buf: [u8; N],
    read: u16,
    count: u16,
}

impl<const N: usize> ByteRing<N> {
    pub const fn new() -> Self {
        Self { buf: [0; N], read: 0, count: 0 }
    }

    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    pub const fn free(&self) -> usize {
        N - self.count as usize
    }

    /// Stores all bytes, or nothing if they do not fit.
    pub fn push_all(&mut self, data: &[u8]) -> bool {
        if data.len() > N - self.count as usize {
            return false;
        }
        for &byte in data {
            let write = (self.read as usize + self.count as usize) % N;
            self.buf[write] = byte;
            self.count += 1;
        }
        true
    }

    /// Returns the count of bytes copied to `dest`.
    pub fn pop_into(&mut self, dest: &mut [u8]) -> usize {
        let len = dest.len().min(self.count as usize);
        for slot in &mut dest[..len] {
            *slot = self.buf[self.read as usize];
            self.read = ((self.read as usize + 1) % N) as u16;
        }
        self.count -= len as u16;
        len
    }
}

impl<const N: usize> Default for ByteRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fifo_keeps_order_and_wraps_around() {
        let mut fifo = Fifo::<u32, 3>::new();
        assert!(fifo.pop().is_none());
        for round in 0..10 {
            assert!(fifo.push(&round));
            assert!(fifo.push(&(round + 100)));
            assert_eq!(fifo.pop(), Some(round));
            assert_eq!(fifo.pop(), Some(round + 100));
        }
        assert!(fifo.push(&1) && fifo.push(&2) && fifo.push(&3));
        assert!(fifo.is_full());
        assert!(!fifo.push(&4));
        fifo.clear();
        assert!(fifo.is_empty());
    }

    #[test]
    fn host_fifo_stores_real_length() {
        let mut fifo = HostFifo::<2>::new();
        assert!(fifo.push(&[1, 2, 3]));
        assert!(fifo.push(&[4]));
        assert!(!fifo.push(&[5]));
        assert!(!HostFifo::<2>::new().push(&[0; 81]));

        let mut dest = [0; 80];
        assert_eq!(fifo.pop_into(&mut dest), Some(3));
        assert_eq!(&dest[..3], &[1, 2, 3]);
        assert_eq!(fifo.pop_into(&mut dest), Some(1));
        assert_eq!(fifo.pop_into(&mut dest), None);
    }

    #[test]
    fn blob_respects_all_limits() {
        let mut fifo = HostFifo::<8>::new();
        for i in 0..8u8 {
            assert!(fifo.push(&[i; 10]));
        }
        // The frame limit stops first
        let mut dest = [0; 100];
        assert_eq!(fifo.read_blob(&mut dest, 2), (2, 20));
        assert_eq!(&dest[10..20], &[1; 10]);
        // The size limit stops next: 25 bytes hold 2 frames, the 3rd does not fit
        assert_eq!(fifo.read_blob(&mut dest[..25], 100), (2, 20));
        assert_eq!(fifo.len(), 4);
        // The FIFO gets empty
        assert_eq!(fifo.read_blob(&mut dest, 100), (4, 40));
        assert_eq!(fifo.read_blob(&mut dest, 100), (0, 0));
    }

    #[test]
    fn byte_ring() {
        let mut ring = ByteRing::<4>::new();
        assert!(ring.push_all(b"abc"));
        assert!(!ring.push_all(b"de"), "all or nothing");
        let mut dest = [0; 2];
        assert_eq!(ring.pop_into(&mut dest), 2);
        assert_eq!(&dest, b"ab");
        assert!(ring.push_all(b"def"));
        let mut dest = [0; 8];
        assert_eq!(ring.pop_into(&mut dest), 4);
        assert_eq!(&dest[..4], b"cdef");
        assert!(ring.is_empty());
    }
}
