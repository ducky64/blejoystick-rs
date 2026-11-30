//! The combined HID report map of the reports this device sends, each under its own report ID.
//!
//! The reports are generated without report IDs, so they keep their `serialize` (usbd-hid has
//! none for reports with IDs); the IDs are spliced into their descriptors here. Report data is
//! sent without the ID byte where the transport carries the ID out of band, as BLE HID does in
//! each report's Report Reference descriptor.

use crate::{ConsumerReport, KeyboardReport, MouseReport};

pub const MOUSE_REPORT_ID: u8 = 1;
pub const KEYBOARD_REPORT_ID: u8 = 2;
pub const CONSUMER_REPORT_ID: u8 = 3;

/// The reports in the map, in order: each one's descriptor, and the report ID spliced into it
pub const REPORTS: &[(&[u8], u8)] = &[
    (&MouseReport::DESC, MOUSE_REPORT_ID),
    (&KeyboardReport::DESC, KEYBOARD_REPORT_ID),
    (&ConsumerReport::DESC, CONSUMER_REPORT_ID),
];

pub const REPORT_MAP_SIZE: usize = map_size(REPORTS);
pub const REPORT_MAP: [u8; REPORT_MAP_SIZE] = report_map(REPORTS);

/// The size of the map of `reports`: each descriptor, plus a 2-byte Report ID item
pub const fn map_size(reports: &[(&[u8], u8)]) -> usize {
    let mut size = 0;
    let mut i = 0;
    while i < reports.len() {
        size += reports[i].0.len() + 2;
        i += 1;
    }
    size
}

/// The map of `reports`, of [`map_size`]`(reports)` bytes. Report IDs must be nonzero (0 is
/// reserved) and distinct.
pub const fn report_map<const N: usize>(reports: &[(&[u8], u8)]) -> [u8; N] {
    let mut map = [0; N];
    let mut end = 0;
    let mut i = 0;
    while i < reports.len() {
        let (desc, id) = reports[i];
        assert!(id != 0, "report ID 0 is reserved");
        let mut j = 0;
        while j < i {
            assert!(reports[j].1 != id, "report IDs must be distinct");
            j += 1;
        }
        end = splice_report_id(desc, id, &mut map, end);
        i += 1;
    }
    assert!(end == N, "N must be map_size(reports)");
    map
}

/// Copies `desc` to `out[at..]`, with a Report ID item right after its first (top-level)
/// Collection item, and returns where the copy ends.
const fn splice_report_id(desc: &[u8], id: u8, out: &mut [u8], at: usize) -> usize {
    // short items: a prefix byte, whose low 2 bits give 0, 1, 2 or 4 data bytes
    const COLLECTION: u8 = 0xA0;
    const REPORT_ID: u8 = 0x85;
    let mut i = 0;
    let mut o = at;
    let mut spliced = false;
    while i < desc.len() {
        let prefix = desc[i];
        assert!(prefix != 0xFE, "long items are not supported");
        let len = 1 + [0, 1, 2, 4][(prefix & 0x03) as usize];
        let mut j = 0;
        while j < len {
            out[o] = desc[i + j];
            o += 1;
            j += 1;
        }
        i += len;
        if !spliced && prefix & 0xFC == COLLECTION {
            out[o] = REPORT_ID;
            out[o + 1] = id;
            o += 2;
            spliced = true;
        }
    }
    assert!(spliced, "no collection");
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_follow_each_application_collection() {
        // Usage Page (Generic Desktop), Usage (Mouse), Collection (Application), Report ID (1)
        assert_eq!(
            REPORT_MAP[..8],
            [0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, MOUSE_REPORT_ID]
        );
        let keyboard = &REPORT_MAP[MouseReport::DESC_SIZE + 2..];
        // Usage Page (Generic Desktop), Usage (Keyboard), Collection (Application), Report ID (2)
        assert_eq!(
            keyboard[..8],
            [0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, KEYBOARD_REPORT_ID]
        );
        assert_eq!(&keyboard[8..KeyboardReport::DESC_SIZE + 2], &KeyboardReport::DESC[6..]);
        let consumer = &keyboard[KeyboardReport::DESC_SIZE + 2..];
        // Usage Page (Consumer), Usage (Consumer Control), Collection (Application), Report ID (3)
        assert_eq!(
            consumer[..8],
            [0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, CONSUMER_REPORT_ID]
        );
        assert_eq!(&consumer[8..], &ConsumerReport::DESC[6..]);
    }
}
