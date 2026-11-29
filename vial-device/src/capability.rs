//! Optional protocol features. A [`Capability`] claims the commands it implements before the
//! engine sees them. A tuple of capabilities is one too, so several are passed to
//! [`crate::VialDevice::new`] as a flat list.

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

/// The first capability, in tuple order, that claims a command answers it.
macro_rules! impl_tuple {
    ($($c:ident),+) => {
        impl<$($c: Capability),+> Capability for ($($c,)+) {
            fn process(&mut self, packet: &mut Packet) -> bool {
                #[allow(non_snake_case)]
                let ($($c,)+) = self;
                $($c.process(packet))||+
            }
        }
    };
}
impl_tuple!(A);
impl_tuple!(A, B);
impl_tuple!(A, B, C);
impl_tuple!(A, B, C, D);
impl_tuple!(A, B, C, D, E);
impl_tuple!(A, B, C, D, E, F);
impl_tuple!(A, B, C, D, E, F, G);
impl_tuple!(A, B, C, D, E, F, G, H);
