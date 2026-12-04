//! The guest's speaker on the host's HD Audio controller (`--guest-audio`,
//! `stela_boot_core::guest_audio`): macOS plays to a USB Audio Class 2
//! speaker on the native hub (`stela_soc::usb::audio`), and each service
//! turn moves what it sent into the playback ring of the first host
//! controller whose codec setup succeeded, on that codec's best analog
//! output (`stela_drivers::probe::native::hda::output_rank`).
//!
//! The stream starts at the first turn, so a boot that never gets to the
//! desktop never starts it, and plays silence until the guest streams. A
//! turn reads the controller's position and writes the guest's audio ahead
//! of it, then silence after the audio (`guest_audio::Cursor`); it reaches
//! the controller only through the host drivers' lock, and the guest's
//! devices only between those, never holding both. A turn that finds the
//! lock held leaves the controller to the next.
//!
//! A controller that fails, to start or later, is reported once and left:
//! the guest's speaker stays, and what it is sent is dropped.
use super::{output, parallel::Board, storage::RestoreRoot};
use alloc::{vec, vec::Vec};
use stela_boot_core::guest_audio::{self as plan, Cursor, Progress};
use stela_drivers::{
    audio::{self, PcmFormat},
    probe::native::hda::{Host, Playback, RetirementError},
};

/// The ring's format, as the guest's function streams.
const FORMAT: PcmFormat = PcmFormat {
    rate: plan::RATE,
    bits: plan::BITS,
    channels: plan::CHANNELS,
};

/// How often underruns are reported: at each doubling, as the Bluetooth
/// service reports the guest's commands.
fn worth_reporting(count: u64) -> bool {
    count.is_power_of_two()
}

pub struct HostAudio {
    host: Host,
    root: u64,
    playback: Option<(Playback, Cursor)>,
    /// When the last turn read the controller's position, in counter ticks.
    last_turn: Option<u64>,
    frames: Vec<[i32; 2]>,
    bytes: Vec<u8>,
    failed: bool,
    /// Whether the guest streamed at the last turn, to report its starts
    /// and stops.
    streaming: bool,
}

impl HostAudio {
    /// The host controller for the guest's speaker: the first of `hosts`
    /// with a codec whose setup succeeded. The others stay attached and
    /// idle for the boot, as every controller did before.
    pub fn first(hosts: Vec<Host>, root: u64) -> Option<Self> {
        let mut hosts = hosts.into_iter();
        let host = hosts
            .by_ref()
            .find(|host| host.codecs.iter().any(|codec| codec.setup.is_ok()));
        // The rest keep their mappings and DMA for the boot.
        Vec::leak(hosts.collect::<Vec<_>>());
        let Some(host) = host else {
            output::arguments(format_args!(
                "AUDIO guest output off: no host HD Audio controller has a codec that started\n"
            ));
            return None;
        };
        output::arguments(format_args!(
            "AUDIO guest output on {}: macOS plays to a USB speaker, at 48 kHz 16-bit stereo\n",
            host.location
        ));
        Some(Self {
            host,
            root,
            playback: None,
            last_turn: None,
            frames: vec![[0; 2]; plan::LEAD_BYTES / plan::FRAME_BYTES],
            bytes: Vec::with_capacity(plan::LEAD_BYTES),
            failed: false,
            streaming: false,
        })
    }

    fn fail(&mut self, step: &str, error: impl core::fmt::Debug) {
        self.failed = true;
        output::arguments(format_args!(
            "AUDIO guest output failed {step} on {}: {error:?}; the guest's speaker plays nowhere \
             for the rest of the boot\n",
            self.host.location
        ));
    }

    /// One service turn at counter `now` (`hz` ticks a second).
    pub fn turn(&mut self, devices: &Board, now: u64, hz: u64) {
        if self.failed {
            // What the guest sends goes nowhere, and is not left to fill
            // its function's ring.
            devices.with(|devices| while devices.audio_take(&mut self.frames) != 0 {});
            return;
        }
        let elapsed_us = self
            .last_turn
            .map_or(0, |last| now.wrapping_sub(last) / (hz / 1_000_000).max(1));
        // The controller's position, under the host drivers' lock.
        let position = {
            // SAFETY: the loader root `storage::open` captured, which maps
            // the controller's registers and DMA pages for the whole run.
            let Some(_root) = (unsafe { RestoreRoot::try_enter(self.root) }) else {
                return;
            };
            if self.playback.is_none() {
                match self
                    .host
                    .start_playback(FORMAT, plan::PERIOD_BYTES, plan::PERIODS)
                {
                    Ok(playback) => {
                        output::arguments(format_args!(
                            "AUDIO guest output plays on codec {} pin {:#x} ({:?}, {:?}) through \
                             converter {:#x}\n",
                            playback.codec,
                            playback.pin,
                            playback.device,
                            playback.connection,
                            playback.converter
                        ));
                        self.playback = Some((playback, Cursor::new(0)));
                    }
                    Err(error) => return self.fail("to start", error),
                }
            }
            let (playback, _) = self.playback.as_ref().expect("started above");
            match self.host.playback_position(playback) {
                Ok(position) => position,
                Err(error) => return self.fail("reading its position", error),
            }
        };
        self.last_turn = Some(now);
        // The guest's frames, under the devices' lock alone.
        let (playback, cursor) = self.playback.as_mut().expect("started above");
        let streaming = devices.with(|devices| devices.audio_streaming());
        let progress = cursor.observe(position, elapsed_us, streaming);
        let room = cursor.room() / plan::FRAME_BYTES;
        let frames = &mut self.frames[..room.min(self.frames.len())];
        let taken = if frames.is_empty() {
            0
        } else {
            devices.with(|devices| devices.audio_take(&mut *frames))
        };
        plan::ring_bytes(&frames[..taken], &mut self.bytes);
        let audio = cursor.audio(self.bytes.len());
        let silence = {
            let mut after = cursor.clone();
            after.wrote_audio(audio.bytes);
            after.silence()
        };
        let playback = *playback;
        // The writes, under the host drivers' lock again.
        let written = {
            // SAFETY: as above.
            let Some(_root) = (unsafe { RestoreRoot::try_enter(self.root) }) else {
                // The guest's frames are given up: the next turn finds the
                // controller past where they were due.
                return;
            };
            self.host
                .write_playback(&playback, audio.offset, &self.bytes[..audio.bytes])
                .and_then(|()| match silence {
                    Some(span) => {
                        let zeros = [0u8; 1024];
                        let mut done = 0;
                        while done < span.bytes {
                            let bytes = (span.bytes - done).min(zeros.len());
                            self.host.write_playback(
                                &playback,
                                (span.offset + done) % plan::RING_BYTES,
                                &zeros[..bytes],
                            )?;
                            done += bytes;
                        }
                        Ok(())
                    }
                    None => Ok(()),
                })
        };
        let (_, cursor) = self.playback.as_mut().expect("started above");
        match written {
            Ok(()) => {
                cursor.wrote_audio(audio.bytes);
                if let Some(span) = silence {
                    cursor.wrote_silence(span.bytes);
                }
            }
            // The controller passed where this turn wrote, as a turn held
            // up between reading its position and writing can find: the
            // span is refused whole and the next turn starts again past
            // the position, as for an underrun.
            Err(RetirementError::Controller(audio::Error::PlaybackUnderrun)) => {
                cursor.underruns += 1;
                if worth_reporting(cursor.underruns) {
                    output::arguments(format_args!(
                        "AUDIO guest output underrun: {} so far, a turn was held up past the                          controller
",
                        cursor.underruns
                    ));
                }
                return;
            }
            Err(error) => return self.fail("writing its ring", error),
        }
        match progress {
            Progress::Underrun if worth_reporting(cursor.underruns) => {
                output::arguments(format_args!(
                    "AUDIO guest output underrun: {} so far, the turns came late\n",
                    cursor.underruns
                ));
            }
            Progress::Lost if worth_reporting(cursor.lost) => {
                output::arguments(format_args!(
                    "AUDIO guest output lost its place: {} so far, a turn came a ring late\n",
                    cursor.lost
                ));
            }
            _ => {}
        }
        if streaming != self.streaming {
            self.streaming = streaming;
            let status = devices.with(|devices| devices.audio_status());
            output::arguments(format_args!(
                "AUDIO guest {} streaming: {status:?}\n",
                if streaming { "started" } else { "stopped" }
            ));
        }
    }
}
