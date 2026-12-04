//! The guest's audio output on the host's HD Audio controller
//! (`--guest-audio`): macOS plays to a USB Audio Class 2 speaker on the
//! native hub (`stela_soc::usb::audio`), and each service turn copies what it
//! sent into a cyclic playback ring the host's controller reads as it plays.
//!
//! The ring is [`RING_BYTES`] of 48 kHz 16-bit stereo, the format the
//! guest's function streams, which every HD Audio codec takes. The
//! controller reads it at its own clock; the turns are not timed to it, so
//! [`Cursor`] keeps the guest's audio [`LEAD_BYTES`] ahead of the
//! controller's position, as Linux's `snd_pcm` keeps an application's
//! samples ahead of the hardware pointer (`sound/core/pcm_lib.c`
//! `snd_pcm_update_hw_ptr0`), and fills the rest of the ring with silence,
//! so a late turn plays silence and never a ring of old audio again. Writes
//! stay [`GUARD_BYTES`] clear of the position, the bytes the controller's
//! FIFO may already have fetched.
//!
//! The position the controller reports wraps every ring; a turn that comes
//! a ring or more after the last cannot tell how many wraps it missed, so it
//! starts over from the position: the guest's audio that was queued is
//! given up and the ring rewritten with silence.

/// The ring's sample rate, as the guest's function streams.
pub const RATE: u32 = 48_000;
/// Bits per sample in the host's ring.
pub const BITS: u8 = 16;
pub const CHANNELS: u8 = 2;
/// Bytes per stereo frame of the host's ring.
pub const FRAME_BYTES: usize = 4;
/// Ring bytes the controller plays per millisecond.
pub const BYTES_PER_MILLI: usize = RATE as usize / 1000 * FRAME_BYTES;
/// One descriptor's bytes: 16 ms, a multiple of the 128-byte packets an HD
/// Audio buffer is made of.
pub const PERIOD_BYTES: usize = 16 * BYTES_PER_MILLI;
pub const PERIODS: usize = 16;
/// The ring: 256 ms.
pub const RING_BYTES: usize = PERIOD_BYTES * PERIODS;
/// How far ahead of the controller the guest's audio is kept: 60 ms, more
/// than the 20 ms a turn may be left for when another core holds the host
/// drivers, and short enough not to be heard as a delay.
pub const LEAD_BYTES: usize = 60 * BYTES_PER_MILLI;
/// What is never written just past the controller's position: 8 ms.
pub const GUARD_BYTES: usize = 8 * BYTES_PER_MILLI;

const _: () = assert!(PERIOD_BYTES.is_multiple_of(128));
const _: () = assert!(LEAD_BYTES + 2 * GUARD_BYTES < RING_BYTES);

/// A span of the ring to write, from `offset`, going on at the ring's start
/// past its end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    pub offset: usize,
    pub bytes: usize,
}

/// What one turn found of the controller's progress.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// The guest's audio was still ahead of the controller.
    Kept,
    /// The controller reached the end of the guest's audio: the next is
    /// written from just past its position.
    Underrun,
    /// The turn came too late to know where the controller is in the
    /// ring: the queued audio is given up.
    Lost,
}

/// Where the guest's audio and the silence after it end, in bytes the
/// controller has played since the stream started.
#[derive(Clone, Debug)]
pub struct Cursor {
    /// The ring offset the stream started at: byte 0 of what it played.
    origin: usize,
    /// The controller's position at the last turn, in the ring.
    last: usize,
    /// Bytes the controller played.
    played: u64,
    /// The end of the guest's audio.
    written: u64,
    /// The end of the silence written after it.
    cleared: u64,
    pub underruns: u64,
    pub lost: u64,
}

impl Cursor {
    /// A cursor for a ring that was filled with silence before the stream
    /// started at `position`.
    pub fn new(position: usize) -> Self {
        let position = position % RING_BYTES;
        Self {
            origin: position,
            last: position,
            played: 0,
            written: GUARD_BYTES as u64,
            cleared: (RING_BYTES - GUARD_BYTES) as u64,
            underruns: 0,
            lost: 0,
        }
    }

    /// Take the controller's `position` in the ring, `elapsed_us` after the
    /// last turn. `streaming` is whether the guest sends audio: a controller
    /// that reaches the end of the audio while it does not is only playing
    /// silence, and no underrun is counted.
    pub fn observe(&mut self, position: usize, elapsed_us: u64, streaming: bool) -> Progress {
        let position = position % RING_BYTES;
        let moved = (position + RING_BYTES - self.last) % RING_BYTES;
        self.last = position;
        self.played += moved as u64;
        // A wrap the turn cannot see: the controller plays a ring in
        // `RING_BYTES / BYTES_PER_MILLI` ms.
        let ring_us = (RING_BYTES / BYTES_PER_MILLI) as u64 * 1000;
        let guard_us = (GUARD_BYTES / BYTES_PER_MILLI) as u64 * 1000;
        if elapsed_us >= ring_us - guard_us {
            self.lost += 1;
            self.written = self.played + GUARD_BYTES as u64;
            self.cleared = self.written;
            return Progress::Lost;
        }
        let floor = self.played + GUARD_BYTES as u64;
        if self.written < floor {
            self.written = floor;
            self.cleared = self.cleared.max(floor);
            if streaming {
                self.underruns += 1;
                return Progress::Underrun;
            }
        }
        Progress::Kept
    }

    /// How many bytes of the guest's audio the ring takes now: up to
    /// [`LEAD_BYTES`] ahead of the controller, whole frames.
    pub fn room(&self) -> usize {
        let target = self.played + LEAD_BYTES as u64;
        let room = target.saturating_sub(self.written) as usize;
        room - room % FRAME_BYTES
    }

    /// The span for `bytes` of the guest's audio, at most [`Self::room`].
    pub fn audio(&self, bytes: usize) -> Span {
        let bytes = bytes.min(self.room());
        Span {
            offset: self.offset(self.written),
            bytes: bytes - bytes % FRAME_BYTES,
        }
    }

    /// `bytes` of the guest's audio were written at [`Self::audio`]'s span.
    pub fn wrote_audio(&mut self, bytes: usize) {
        self.written += bytes as u64;
        self.cleared = self.cleared.max(self.written);
    }

    /// The silence still to write after the guest's audio, up to
    /// [`GUARD_BYTES`] short of the controller's position a ring on; none
    /// when it is all there.
    pub fn silence(&self) -> Option<Span> {
        let from = self.cleared.max(self.written);
        let to = self.played + (RING_BYTES - GUARD_BYTES) as u64;
        let bytes = to.saturating_sub(from) as usize;
        let bytes = bytes - bytes % FRAME_BYTES;
        (bytes != 0).then_some(Span {
            offset: self.offset(from),
            bytes,
        })
    }

    /// The span [`Self::silence`] gave was written.
    pub fn wrote_silence(&mut self, bytes: usize) {
        self.cleared = self.cleared.max(self.written) + bytes as u64;
    }

    /// Where byte `at` of what the stream plays sits in the ring.
    fn offset(&self, at: u64) -> usize {
        ((self.origin as u64 + at) % RING_BYTES as u64) as usize
    }

    /// Bytes of the guest's audio queued ahead of the controller.
    pub fn queued(&self) -> u64 {
        self.written
            .saturating_sub(self.played + GUARD_BYTES as u64)
    }
}

/// The guest's frames, 32-bit samples MSB-aligned as its function keeps
/// them, as the ring's 16-bit little-endian stereo.
pub fn ring_bytes(frames: &[[i32; 2]], out: &mut alloc::vec::Vec<u8>) {
    out.clear();
    out.reserve(frames.len() * FRAME_BYTES);
    for frame in frames {
        for sample in frame {
            out.extend_from_slice(&((sample >> 16) as i16).to_le_bytes());
        }
    }
}

/// Why a boot that asks for the guest's audio (`--guest-audio`) gets none,
/// as its log line; `None` when nothing stops it. The guest's speaker sits
/// on the native hub, which a boot without `--input` does not cable, and it
/// takes a port the hub may have given to every disk.
pub fn refusal(input: bool, port_free: bool) -> Option<&'static str> {
    if !input {
        return Some(
            "AUDIO guest output off: the boot has no --input, so the guest has no USB hub for its \
             speaker\n",
        );
    }
    (!port_free).then_some(
        "AUDIO guest output off: every port of the guest's USB hub is taken by its keyboard, \
         network, Bluetooth and disks\n",
    )
}

#[cfg(test)]
mod tests;
