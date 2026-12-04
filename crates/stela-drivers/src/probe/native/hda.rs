//! Conventional HDA through one original-root/config/BAR/DMA lifetime.
use super::{Failure, NativeServices, ServiceError, map};
use crate::{
    Clock,
    audio::{
        self,
        hda::{self, CodecFailure, CodecGraph, CodecSetup},
    },
    bus::{
        mmio::{Mmio, owned::Mapping},
        pci::Address,
    },
    probe::Error,
};
use alloc::{boxed::Box, string::String, vec::Vec};
mod lifetime;
pub use lifetime::Error as RetirementError;
use lifetime::{Inputs, Native};

/// HD Audio BAR0 through its actual owned uncached mapping/native widths.
pub struct Bar0 {
    mmio: Mmio,
    bytes: usize,
    mapping: Mapping,
}
impl hda::Registers for Bar0 {
    fn region_bytes(&self) -> usize {
        self.bytes
    }
    fn read8(&mut self, o: usize) -> u8 {
        self.mmio.read8(o)
    }
    fn read16(&mut self, o: usize) -> u16 {
        self.mmio.read16(o)
    }
    fn read32(&mut self, o: usize) -> u32 {
        self.mmio.read32(o)
    }
    fn write8(&mut self, o: usize, v: u8) {
        self.mmio.write8(o, v);
    }
    fn write16(&mut self, o: usize, v: u16) {
        self.mmio.write16(o, v);
    }
    fn write32(&mut self, o: usize, v: u32) {
        self.mmio.write32(o, v);
    }
}
pub struct Codec {
    pub graph: CodecGraph,
    pub setup: Result<CodecSetup, audio::Error>,
}
/// The real register provider/core/DMA allocator never escape independently.
/// Discovery is metadata; a retained success alone is not guest audio readiness.
pub struct Host {
    pub location: String,
    owner: Native<Bar0, audio::Timing<Clock>>,
    pub codecs: Vec<Codec>,
    pub codec_failures: Vec<CodecFailure>,
    pub discovery_error: Option<audio::Error>,
}
/// The analog output the guest's audio plays on: a running playback
/// stream bound to one codec's pin.
#[derive(Clone, Copy, Debug)]
pub struct Playback {
    pub stream: hda::StreamId,
    pub codec: u8,
    pub pin: u8,
    pub converter: u8,
    pub device: hda::PinDevice,
    pub connection: hda::PinConnection,
    /// The ring's bytes.
    pub ring: usize,
}

/// How much a pin is preferred as the one output a single stream plays
/// on, lowest first, as Linux's auto-parser takes its primary outputs
/// (`sound/hda/common/auto_parser.c` `snd_hda_parse_pin_defcfg`): line-outs,
/// then speakers, then headphones. A PC's rear line-out is where its
/// speakers are plugged; a laptop has no line-out, and its speakers come
/// before its headphone jack. A pin cabled to a jack comes before one
/// firmware calls fixed but unconnected (`PinConnection::None` pins are
/// not endpoints at all).
pub fn output_rank(configuration: hda::PinConfiguration) -> u8 {
    let device = match configuration.device() {
        hda::PinDevice::LineOut => 0,
        hda::PinDevice::Speaker => 2,
        _ => 4,
    };
    let connection = match configuration.connection() {
        hda::PinConnection::Jack | hda::PinConnection::Fixed => 0,
        _ => 1,
    };
    device + connection
}

impl Host {
    /// Start a playback stream of `format` on the best analog output
    /// ([`output_rank`]) of the first codec whose setup succeeded, its ring
    /// silent: `periods` descriptors of `period_bytes`. The stream runs from
    /// here; [`Self::write_playback`] keeps it fed.
    pub fn start_playback(
        &mut self,
        format: audio::PcmFormat,
        period_bytes: usize,
        periods: usize,
    ) -> Result<Playback, RetirementError> {
        let chosen = self
            .codecs
            .iter()
            .filter(|codec| codec.setup.is_ok())
            .find_map(|codec| {
                let endpoints = codec
                    .graph
                    .analog_endpoints(audio::Direction::Playback, format)
                    .ok()?;
                let endpoint = endpoints
                    .into_iter()
                    .enumerate()
                    .min_by_key(|(order, endpoint)| (output_rank(endpoint.configuration), *order))?
                    .1;
                Some((codec.graph.clone(), endpoint))
            })
            .ok_or(RetirementError::Controller(
                audio::Error::UnsupportedTopology,
            ))?;
        let (graph, endpoint) = chosen;
        let device = endpoint.configuration.device();
        let silence = alloc::vec![0; period_bytes * periods];
        let stream = self.owner.with_controller(|controller, dma| {
            let stream = controller.allocate_stream(
                audio::Direction::Playback,
                format,
                period_bytes,
                periods,
                dma,
            )?;
            controller.write_pcm(stream, 0, &silence)?;
            controller.configure_analog_route(
                &graph,
                &endpoint.route,
                stream,
                0,
                hda::PinOptions::Playback {
                    headphone: device == hda::PinDevice::Headphone,
                    eapd: None,
                },
            )?;
            controller.start(stream)?;
            Ok(stream)
        })?;
        Ok(Playback {
            stream,
            codec: graph.address,
            pin: endpoint.route.pin(),
            converter: endpoint.route.converter(),
            device,
            connection: endpoint.configuration.connection(),
            ring: silence.len(),
        })
    }

    /// Where the controller reads `playback`'s ring now, and whether its
    /// stream still runs; a DMA fault stops it and is returned.
    pub fn playback_position(&mut self, playback: &Playback) -> Result<usize, RetirementError> {
        self.owner.with_controller(|controller, _| {
            let status = controller.status(playback.stream)?;
            if !status.running {
                return Err(audio::Error::StreamStopped);
            }
            Ok(status.position_bytes as usize)
        })
    }

    /// Write `bytes` into `playback`'s running ring from `offset`, ahead of
    /// the controller (`hda::Controller::write_running_pcm`).
    pub fn write_playback(
        &mut self,
        playback: &Playback,
        offset: usize,
        bytes: &[u8],
    ) -> Result<(), RetirementError> {
        self.owner.with_controller(|controller, _| {
            controller.write_running_pcm(playback.stream, offset, bytes)
        })
    }

    /// Explicit one-shot hardware/root/lease/Attachment/mapping retirement.
    /// Failure and unwind keep the complete graph and permanently close entry.
    pub fn shutdown(&mut self) -> Result<(), RetirementError> {
        self.owner.close()
    }
}
struct ColdOwner {
    requester: Option<crate::bus::pci::requester::preparation::PreparingRequester>,
    mapping: Option<Mapping>,
    minimum: Option<alloc::rc::Rc<dyn crate::bus::pci::power::Timer>>,
}
impl Drop for ColdOwner {
    fn drop(&mut self) {
        core::mem::forget(self.requester.take());
        core::mem::forget(self.mapping.take());
        core::mem::forget(self.minimum.take());
    }
}
/// # Safety
/// NativeServices ownership, calibrated clock and original D0/decode/power
/// hold. Conventional identity alone cannot exclude firmware/AML/SMM/DSP users.
/// Their original root/backing and competing-owner exclusions remain required.
/// The separate original IRQ/work retirement producer is currently unavailable:
/// this factory performs source containment, then retains/refuses before bind.
#[expect(
    clippy::result_large_err,
    reason = "A failed HDA attach keeps its typed cause and all original resource owners"
)]
pub(in crate::probe) unsafe fn attach(
    services: &dyn NativeServices,
    address: Address,
    clock: Clock,
    minimum: alloc::rc::Rc<dyn crate::bus::pci::power::Timer>,
) -> Result<Host, Failure> {
    minimum.check().map_err(|error| {
        (
            Error::HdaNative(RetirementError::Controller(audio::Error::MinimumDelay(
                error,
            ))),
            None,
        )
    })?;
    // Check the largest selected conventional-core wait before any config or
    // vendor effect. Generic clock metadata alone does not qualify a timer.
    clock
        .check_duration(1_000_000)
        .map_err(|error| (Error::HdaNative(RetirementError::Clock(error)), None))?;
    let requester = services
        .prepare_requester(address)
        .map_err(|e| (Error::Native(e), None))?;
    let mut cold = ColdOwner {
        requester: Some(requester),
        mapping: None,
        minimum: Some(minimum),
    };
    // Linux `azx_probe` -> `pci_enable_device`: D0 first (`pci_power_up`,
    // which also restores BARs a D3hot soft reset cleared), then memory
    // decode, with Bus Master left as it was. Firmware that never used the
    // controller may leave it in D3hot or with decode off (an AMD laptop's
    // 1022:15e3 behind its GPU's bridge), which the cold preflight refused
    // as PowerNotReady.
    if let Err(error) = enable_memory(
        cold.requester.as_mut().unwrap().function_mut(),
        cold.minimum.as_deref().unwrap(),
    ) {
        return Err((error, Some(Box::new(cold))));
    }
    let bars = match cold.requester.as_mut().unwrap().function_mut().bars() {
        Ok(bars) => bars,
        Err(error) => return Err((error.into(), Some(Box::new(cold)))),
    };
    let mapping = match map(services, address, &bars, 0) {
        Ok(m) => m,
        Err(e) => return Err((Error::Native(e), Some(Box::new(cold)))),
    };
    cold.mapping = Some(mapping);
    let bar = bars[0].expect("map checked BAR0");
    let window = (|| {
        let mapping = cold.mapping.as_ref().unwrap();
        let bytes = mapping.bytes()?;
        Ok((mapping.address(0, bytes)?, bytes))
    })();
    let (window, bytes) = match window {
        Ok(v) => v,
        Err(e) => {
            return Err((
                Error::Native(ServiceError::Mapping(e)),
                Some(Box::new(cold)),
            ));
        }
    };
    let registers = Bar0 {
        // SAFETY: exactly this original owned UC BAR0; Native outer owner
        // keeps actual mapping across constructor error and callback unwind.
        mmio: unsafe { Mmio::new(window.as_ptr() as u64, bytes) },
        bytes,
        mapping: cold.mapping.take().unwrap(),
    };
    let inputs = Inputs {
        requester: cold.requester.take().unwrap(),
        registers,
        clock: audio::Timing::new(clock, cold.minimum.take().unwrap()),
        pages: services.pages(),
        bar,
        // No native original-owner IRQ/CPU/EOI/service/work completion producer
        // exists. Post-EBS serialization, source masks or polled operation do
        // not construct one; Native retains/refuses before root drain/bind.
        original_users: None,
    };
    let mut owner = match Native::new(inputs) {
        Ok(owner) => owner,
        Err(failure) => {
            let error = failure
                .construction_error()
                .cloned()
                .map_or(Error::HdaNative(failure.error), Error::Device);
            return Err((error, Some(Box::new(failure))));
        }
    };
    let discovery = match owner.discover_and_setup() {
        Ok(d) => d,
        Err(error) => return Err((Error::HdaNative(error), Some(Box::new(owner)))),
    };
    Ok(Host {
        location: alloc::format!("{address}"),
        owner,
        codecs: discovery.codecs,
        codec_failures: discovery.codec_failures,
        discovery_error: discovery.discovery_error,
    })
}

/// D0, then memory decode on, as Linux `pci_enable_device` leaves a
/// function before `azx_probe` maps BAR0. Bus Master and INTx are left as
/// they are: the cold stage stops inherited engines before any of its own.
#[expect(
    clippy::result_large_err,
    reason = "The probe's shared error keeps the exact PCI cause, as the other attaches' do"
)]
fn enable_memory<C: crate::bus::pci::ConfigSpace>(
    function: &mut crate::bus::pci::Function<C>,
    minimum: &dyn crate::bus::pci::power::Timer,
) -> Result<(), Error> {
    use crate::bus::pci::regs;
    function.power_up(minimum)?;
    let config = function.config();
    let command = config.read16(regs::COMMAND)?;
    if command == u16::MAX {
        return Err(Error::HdaNative(RetirementError::Pci(
            hda::pci::AttachError::PowerNotReady,
        )));
    }
    if command & regs::COMMAND_MEMORY == 0 {
        config.write16(regs::COMMAND, command | regs::COMMAND_MEMORY)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests;
