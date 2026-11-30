use logic::report_map::{CONSUMER_REPORT_ID, KEYBOARD_REPORT_ID, MOUSE_REPORT_ID, REPORT_MAP, REPORT_MAP_SIZE};
use logic::{ConsumerReport, KeyboardReport, MouseReport};
use trouble_host::prelude::*;

pub const DEVICE_NAME: &str = "Ducky RingJoystick";

#[gatt_service(uuid = service::DEVICE_INFORMATION)]
pub(crate) struct DeviceInformationService {
    #[characteristic(uuid = characteristic::MANUFACTURER_NAME_STRING, read, value = *b"Ducky")]
    pub manufacturer: [u8; 5],
    #[characteristic(uuid = characteristic::MODEL_NUMBER_STRING, read, value = *b"RingJoystick")]
    pub model: [u8; 12],
    #[characteristic(uuid = characteristic::PNP_ID, read, value = [0x01, 0x0d, 0x00, 0x47, 0x00, 0x01, 0x00])]
    pub pnp_id: [u8; 7],
}

#[gatt_service(uuid = service::BATTERY)]
pub(crate) struct BatteryService {
    /// Battery Level
    #[descriptor(uuid = descriptors::VALID_RANGE, read, value = [0, 100])]
    #[descriptor(uuid = descriptors::MEASUREMENT_DESCRIPTION, read, value = "Battery Level")]
    #[characteristic(uuid = characteristic::BATTERY_LEVEL, read, notify, value = 10)]
    pub(crate) level: u8,
}

/// HID over GATT: mouse, keyboard and consumer control input reports, each told apart by the report ID in its
/// Report Reference descriptor (`2908`: report ID, then 1 for input). Hosts cache the report
/// map, so changing it requires re-pairing.
#[gatt_service(uuid = service::HUMAN_INTERFACE_DEVICE)]
pub(crate) struct HidService {
    #[characteristic(uuid = "2a4a", read, value = [0x01, 0x01, 0x00, 0x03])]
    pub(crate) hid_info: [u8; 4],
    #[characteristic(uuid = "2a4b", read, value = REPORT_MAP)]
    pub(crate) report_map: [u8; REPORT_MAP_SIZE],
    #[characteristic(uuid = "2a4c", write_without_response)]
    pub(crate) hid_control_point: u8,
    #[characteristic(uuid = "2a4e", read, write_without_response, value = 1)]
    pub(crate) protocol_mode: u8,
    #[descriptor(uuid = "2908", read, value = [MOUSE_REPORT_ID, 1u8])]
    #[characteristic(uuid = "2a4d", read, notify)]
    pub(crate) mouse_report: [u8; MouseReport::SIZE],
    #[descriptor(uuid = "2908", read, value = [KEYBOARD_REPORT_ID, 1u8])]
    #[characteristic(uuid = "2a4d", read, notify)]
    pub(crate) keyboard_report: [u8; KeyboardReport::SIZE],
    #[descriptor(uuid = "2908", read, value = [CONSUMER_REPORT_ID, 1u8])]
    #[characteristic(uuid = "2a4d", read, notify)]
    pub(crate) consumer_report: [u8; ConsumerReport::SIZE],
}

// GATT Server definition
#[gatt_server]
#[allow(dead_code)]
pub(crate) struct Server {
    pub(crate) _device_information: DeviceInformationService,
    pub(crate) battery_service: BatteryService,
    pub(crate) hid_service: HidService,
}
