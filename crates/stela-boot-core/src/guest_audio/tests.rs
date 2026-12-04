use super::*;
use alloc::vec::Vec;

/// A ring the controller plays and a turn writes, as bytes, with the
/// controller's reads recorded.
struct Ring {
    bytes: Vec<u8>,
    position: usize,
    played: Vec<u8>,
}

impl Ring {
    fn new(position: usize) -> Self {
        Self {
            bytes: alloc::vec![0; RING_BYTES],
            position,
            played: Vec::new(),
        }
    }

    fn play(&mut self, bytes: usize) {
        for _ in 0..bytes {
            self.played.push(self.bytes[self.position]);
            self.position = (self.position + 1) % RING_BYTES;
        }
    }

    /// Write `span`, refused as the driver refuses a span over the position.
    fn write(&mut self, span: Span, value: impl Fn(usize) -> u8) {
        let ahead = (self.position + RING_BYTES - span.offset) % RING_BYTES;
        assert!(
            ahead >= span.bytes + GUARD_BYTES || span.bytes == 0,
            "{span:?} reaches {}",
            self.position
        );
        for index in 0..span.bytes {
            self.bytes[(span.offset + index) % RING_BYTES] = value(index);
        }
    }
}

/// One turn: the audio the guest has, then the silence after it.
fn turn(cursor: &mut Cursor, ring: &mut Ring, elapsed_us: u64, audio: u8, have: usize) -> Progress {
    let progress = cursor.observe(ring.position, elapsed_us, have != 0);
    let span = cursor.audio(have);
    ring.write(span, |_| audio);
    cursor.wrote_audio(span.bytes);
    if let Some(silence) = cursor.silence() {
        ring.write(silence, |_| 0);
        cursor.wrote_silence(silence.bytes);
    }
    progress
}

#[test]
fn the_ring_is_a_whole_number_of_hd_audio_periods() {
    assert_eq!(RING_BYTES, 49_152);
    assert_eq!(PERIOD_BYTES % 128, 0);
    assert_eq!(LEAD_BYTES % FRAME_BYTES, 0);
}

#[test]
fn audio_is_kept_its_lead_ahead_and_plays_in_order() {
    let start = 1000;
    let mut ring = Ring::new(start);
    let mut cursor = Cursor::new(start);
    // Turns every 5 ms, the guest's audio counting up a byte value per turn.
    for step in 0..200u32 {
        let value = (step % 250) as u8 + 1;
        assert_eq!(
            turn(
                &mut cursor,
                &mut ring,
                5_000,
                value,
                5 * BYTES_PER_MILLI * 2
            ),
            Progress::Kept
        );
        assert!(cursor.queued() as usize <= LEAD_BYTES);
        ring.play(5 * BYTES_PER_MILLI);
    }
    assert_eq!(cursor.underruns, 0);
    // Once the first audio arrived, nothing played was silence.
    let first = ring.played.iter().position(|&byte| byte != 0).unwrap();
    assert!(first <= GUARD_BYTES);
    assert!(ring.played[first..].iter().all(|&byte| byte != 0));
    // And it played in the order it was written.
    let mut previous = 0;
    for &byte in &ring.played[first..] {
        assert!(byte >= previous || previous == 250);
        previous = byte;
    }
}

#[test]
fn a_guest_that_stops_leaves_silence_and_never_old_audio() {
    let mut ring = Ring::new(0);
    let mut cursor = Cursor::new(0);
    for _ in 0..20 {
        turn(&mut cursor, &mut ring, 5_000, 9, LEAD_BYTES);
        ring.play(5 * BYTES_PER_MILLI);
    }
    let before = ring.played.len();
    // The guest stops; the controller plays on for two rings.
    for _ in 0..100 {
        assert_eq!(turn(&mut cursor, &mut ring, 5_000, 9, 0), Progress::Kept);
        ring.play(5 * BYTES_PER_MILLI);
    }
    let after = &ring.played[before..];
    let audio = after.iter().take_while(|&&byte| byte == 9).count();
    assert!(audio <= LEAD_BYTES);
    assert!(after[audio..].iter().all(|&byte| byte == 0));
    assert_eq!(cursor.underruns, 0);
}

#[test]
fn a_late_turn_is_an_underrun_and_starts_again_past_the_position() {
    let mut ring = Ring::new(0);
    let mut cursor = Cursor::new(0);
    turn(&mut cursor, &mut ring, 5_000, 3, LEAD_BYTES);
    // 100 ms with no turn: past the 60 ms lead.
    ring.play(100 * BYTES_PER_MILLI);
    assert_eq!(
        turn(&mut cursor, &mut ring, 100_000, 4, LEAD_BYTES),
        Progress::Underrun
    );
    assert_eq!(cursor.underruns, 1);
    ring.play(LEAD_BYTES);
    // The silence after the first audio, then the new audio.
    assert!(ring.played.iter().filter(|&&byte| byte == 3).count() <= LEAD_BYTES);
    assert!(ring.played.contains(&4));
}

#[test]
fn a_turn_a_ring_late_gives_its_audio_up() {
    let mut ring = Ring::new(0);
    let mut cursor = Cursor::new(0);
    turn(&mut cursor, &mut ring, 5_000, 3, LEAD_BYTES);
    ring.play(RING_BYTES + 4 * BYTES_PER_MILLI);
    assert_eq!(
        turn(&mut cursor, &mut ring, 300_000, 4, LEAD_BYTES),
        Progress::Lost
    );
    assert_eq!(cursor.lost, 1);
    // Outside the guard on each side of the position, which the controller
    // may already have fetched, the ring holds the new audio and silence.
    let kept = (0..RING_BYTES).filter(|&at| {
        let ahead = (at + RING_BYTES - ring.position) % RING_BYTES;
        (GUARD_BYTES..RING_BYTES - GUARD_BYTES).contains(&ahead)
    });
    assert!(kept.into_iter().all(|at| ring.bytes[at] != 3));
    assert!(ring.bytes.contains(&4));
}

#[test]
fn the_room_is_whole_frames() {
    let cursor = Cursor::new(0);
    assert_eq!(cursor.room() % FRAME_BYTES, 0);
    assert_eq!(cursor.audio(7).bytes, 4);
}

#[test]
fn the_guest_samples_reach_the_ring_as_their_top_sixteen_bits() {
    let mut out = Vec::new();
    ring_bytes(
        &[[0x1234_5678, -0x1234_5678], [i32::MIN, i32::MAX]],
        &mut out,
    );
    assert_eq!(out, [0x34, 0x12, 0xcb, 0xed, 0x00, 0x80, 0xff, 0x7f]);
}

#[test]
fn a_boot_without_input_or_a_free_port_says_why_it_has_no_audio() {
    assert!(refusal(false, true).unwrap().contains("--input"));
    assert!(refusal(true, false).unwrap().contains("taken"));
    assert_eq!(refusal(true, true), None);
}
