//! USB raw HID transport, an embassy-usb class in the style of `CdcAcmClass`: allocate a
//! [`State`], register with [`VialUsb::new`], and drive [`VialUsb::process`] from your own task.

use embassy_usb::class::hid::{self, HidBootProtocol, HidReader, HidReaderWriter, HidSubclass, HidWriter, ReadError};
use embassy_usb::driver::{Driver, EndpointError};
use embassy_usb::Builder;

use usbd_hid::descriptor::SerializedDescriptor;

use crate::hid::ViaReport;
use crate::{PacketHandler, PACKET_SIZE};

pub struct State<'d> {
    hid: hid::State<'d>,
}

impl State<'_> {
    pub const fn new() -> Self {
        Self { hid: hid::State::new() }
    }
}

impl Default for State<'_> {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum UsbError {
    /// Not configured or stopped: wait with [`VialUsb::wait_connection`]
    Disabled,
    /// The host sent something other than one 32-byte report
    BadReport,
}

impl From<ReadError> for UsbError {
    fn from(e: ReadError) -> Self {
        match e {
            ReadError::Disabled => UsbError::Disabled,
            ReadError::BufferOverflow | ReadError::Sync(_) => UsbError::BadReport,
        }
    }
}

impl From<EndpointError> for UsbError {
    fn from(e: EndpointError) -> Self {
        match e {
            EndpointError::Disabled => UsbError::Disabled,
            EndpointError::BufferOverflow => UsbError::BadReport,
        }
    }
}

/// A raw HID interface answering requests with `H`, usually a [`crate::VialDevice`].
pub struct VialUsb<'d, D: Driver<'d>, H: PacketHandler> {
    reader: HidReader<'d, D, PACKET_SIZE>,
    writer: HidWriter<'d, D, PACKET_SIZE>,
    handler: H,
}

impl<'d, D: Driver<'d>, H: PacketHandler> VialUsb<'d, D, H> {
    pub fn new(builder: &mut Builder<'d, D>, state: &'d mut State<'d>, handler: H) -> Self {
        let config = hid::Config {
            report_descriptor: ViaReport::desc(),
            request_handler: None,
            poll_ms: 1,
            max_packet_size: PACKET_SIZE as u16,
            hid_subclass: HidSubclass::No,
            hid_boot_protocol: HidBootProtocol::None,
        };
        let (reader, writer) = HidReaderWriter::new(builder, &mut state.hid, config).split();
        Self { reader, writer, handler }
    }

    pub async fn wait_connection(&mut self) {
        self.reader.ready().await
    }

    /// Answers one request.
    pub async fn process(&mut self) -> Result<(), UsbError> {
        let mut packet = [0; PACKET_SIZE];
        if self.reader.read(&mut packet).await? != PACKET_SIZE {
            return Err(UsbError::BadReport);
        }
        self.handler.process(&mut packet);
        self.writer.write(&packet).await?;
        Ok(())
    }

    pub fn handler(&self) -> &H {
        &self.handler
    }

    pub fn handler_mut(&mut self) -> &mut H {
        &mut self.handler
    }
}
