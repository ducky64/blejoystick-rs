//! Optional protocol features. A [`Capability`] claims the commands it implements before the
//! engine sees them; capabilities compose as pairs, built up by [`crate::VialDevice::with`].

use crate::Packet;

pub trait Capability {
    /// Answers `packet` in place and returns true if it is this capability's command.
    fn process(&mut self, packet: &mut Packet) -> bool;
}

impl Capability for () {
    fn process(&mut self, _packet: &mut Packet) -> bool {
        false
    }
}

impl<A: Capability, B: Capability> Capability for (A, B) {
    fn process(&mut self, packet: &mut Packet) -> bool {
        self.0.process(packet) || self.1.process(packet)
    }
}
