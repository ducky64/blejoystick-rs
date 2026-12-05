use embassy_futures::join::join;
use embassy_futures::select::{select, select3, Either};
use embassy_time::{with_timeout, Duration, Timer};
use defmt::Format;
use logic::{ConsumerReport, KeyboardReport, MouseReport};
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};
use tinyvec::ArrayVec;
use trouble_host::prelude::*;
use usbd_hid::descriptor::AsInputReport;

use crate::ble_descriptors::{Server, DEVICE_NAME};
use crate::bus::GlobalBus;
use crate::prelude::*;
use crate::settings::Settings;

/// Max number of connections
const CONNECTIONS_MAX: usize = 1;

/// Max number of L2CAP channels.
const L2CAP_CHANNELS_MAX: usize = 4; // Signal + att

const STORED_CCCD_MAX: usize = 8;

/// Max number of remembered bonds / number profiles to cycle across.
pub const BLE_BOMDS_MAX: usize = 2;

/// Persistent bond information, stored in [`crate::settings::Settings`].
/// Holds the fields of `BondInformation` (which is not `Copy`, as required by settings) directly.
#[derive(Debug, PartialEq, Clone, Copy, Serialize, Deserialize, Format)]
pub struct StoredBondInformation {
    ltk: LongTermKey,
    identity: Identity,
    is_bonded: bool,
    security_level: SecurityLevel,
    cccds: ArrayVec<[(u16, u16); STORED_CCCD_MAX]>, // (handle, value)
}

impl MaxSize for StoredBondInformation {
    // TrouBLE types do not implement MaxSize, so this mirrors their (derived) serde layout
    const POSTCARD_MAX_SIZE: usize = u128::POSTCARD_MAX_SIZE  // ltk: LongTermKey(u128)
        + u8::POSTCARD_MAX_SIZE + <[u8; 6]>::POSTCARD_MAX_SIZE  // identity.addr: Address { AddrKind(u8), BdAddr([u8; 6]) }
        + <Option<core::num::NonZeroU128>>::POSTCARD_MAX_SIZE  // identity.irk: Option<IdentityResolvingKey(NonZeroU128)>
        + bool::POSTCARD_MAX_SIZE  // is_bonded
        + u8::POSTCARD_MAX_SIZE  // security_level: 3-variant enum, 1-byte varint discriminant
        + usize::POSTCARD_MAX_SIZE + STORED_CCCD_MAX * <(u16, u16)>::POSTCARD_MAX_SIZE; // cccds: length + elements
}

impl StoredBondInformation {
    pub fn from_bond_info(bond_info: BondInformation) -> Self {
        Self {
            ltk: bond_info.ltk,
            identity: bond_info.identity,
            is_bonded: bond_info.is_bonded,
            security_level: bond_info.security_level,
            cccds: ArrayVec::new(),
        }
    }

    pub fn added_cccd(&self, handle: u16, value: u16) -> Self {
        let mut new = *self;
        if let Some(entry) = new.cccds.iter_mut().find(|(h, _)| *h == handle) {
            entry.1 = value;
        } else if new.cccds.try_push((handle, value)).is_some() {
            warn!("cccd table full, dropping {} = {}", handle, value);
        }
        new
    }

    pub fn bond_info(&self) -> BondInformation {
        BondInformation::new(self.identity, self.ltk, self.security_level, self.is_bonded)
    }

    pub fn cccds(&self) -> &[(u16, u16)] {
        &self.cccds
    }
}

/// Run the BLE stack.
pub async fn run<'a, C>(bus: &'static GlobalBus, controller: C)
where
    C: Controller + 'a,
{
    // Using a fixed "random" address can be useful for testing. In real scenarios, one would
    // use e.g. the MAC 6 byte array as the address (how to get that varies by the platform).
    let address: Address = Address::random([0xff, 0x8f, 0x08, 0x05, 0xe4, 0xff]);
    info!("Our address = {}", address);

    let mut resources: HostResources<DefaultPacketPool, CONNECTIONS_MAX, L2CAP_CHANNELS_MAX> =
        HostResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_random_address(address)
        .build();

    // Load all stored bonds, allowing hosts of a different bond to connect without failing and
    // possibly deleting the bond.
    for (slot, stored_bond_info) in bus.settings.get().bonds.iter().enumerate() {
        if let Some(stored_bond_info) = stored_bond_info {
            info!("Loaded bond information for slot {}: {}", slot, stored_bond_info);
            stack.add_bond_information(stored_bond_info.bond_info()).unwrap();
        }
    }

    let runner = stack.runner();
    let mut peripheral = stack.peripheral();

    info!("Starting advertising and GATT service");
    let server = Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: DEVICE_NAME,
        appearance: &appearance::human_interface_device::GENERIC_HUMAN_INTERFACE_DEVICE,
    }))
    .unwrap();

    let mut active_bond_reader = unwrap!(bus.ble_active_bond.receiver());
    let _ = join(ble_task(runner), async {
        loop {
            match advertise(DEVICE_NAME, &mut peripheral, &server).await {
                Ok(conn) => {
                    // the active bond for this connection (marked seen, so `changed` below is a switch)
                    let active_bond = active_bond_reader.get().await as usize;
                    let peer = conn.raw().peer_address();
                    if !accepts(&bus.settings.get(), active_bond, &peer) {
                        info!("[conn] rejecting {}: non-active bond slot", peer);
                        disconnect(&conn).await;
                        continue;
                    }
                    // Bondable, so a new host can pair into the active bond (replacing its host), or its host re-pair.
                    conn.raw().set_bondable(true).unwrap();
                    // set up tasks when the connection is established to a central, so they don't run when no one is connected.
                    let a = gatt_events_task(bus, &server, &conn, active_bond, &stack);
                    let b = joystick_task(bus, &server, &conn, &stack);
                    let c = battery_task(bus, &server, &conn);
                    // run until any task ends (usually because the connection has been closed), or the
                    // active bond changes, then return to advertising state.
                    match select(select3(a, b, c), active_bond_reader.changed()).await {
                        Either::First(_) => info!("Connection dropped"),
                        Either::Second(next) => {
                            info!("[conn] switching to active bond {}: disconnecting", next);
                            disconnect(&conn).await;
                        }
                    }
                }
                Err(e) => {
                    error!("[adv] error: {:?}", defmt::Debug2Format(&e));
                    Timer::after_millis(100).await; // wait a bit before retrying
                }
            }
        }
    })
    .await;
}

/// Whether the incoming connection is allowed:
/// - the active bond
/// - any host other than the active bond (pair to replace)
fn accepts(settings: &Settings, active_bond: usize, peer: &Address) -> bool {
    settings.bonds.iter().enumerate().all(|(other, bond)| {
        other == active_bond || !bond.is_some_and(|bond| bond.identity.match_address(peer))
    })
}

/// Disconnects, and waits (briefly) until the connection is closed, so its slot is free to advertise
async fn disconnect(conn: &GattConnection<'_, '_, DefaultPacketPool>) {
    conn.raw().disconnect();
    let closed = async {
        while !matches!(conn.next().await, GattConnectionEvent::Disconnected { .. }) {}
    };
    if with_timeout(Duration::from_secs(2), closed).await.is_err() {
        warn!("[conn] timed out waiting for disconnection");
    }
}

/// This is a background task that is required to run forever alongside any other BLE tasks.
///
/// ## Alternative
///
/// If you didn't require this to be generic for your application, you could statically spawn this with i.e.
///
/// ```rust,ignore
///
/// #[embassy_executor::task]
/// async fn ble_task(mut runner: Runner<'static, SoftdeviceController<'static>>) {
///     runner.run().await;
/// }
///
/// spawner.must_spawn(ble_task(runner));
/// ```
async fn ble_task<C: Controller, P: PacketPool>(mut runner: Runner<'_, C, P>) {
    loop {
        if let Err(e) = runner.run().await {
            panic!("[ble_task] error: {:?}", defmt::Debug2Format(&e));
        }
    }
}

/// Stream Events until the connection closes.
///
/// This function will handle the GATT events and process them.
/// This is how we interact with read and write requests.
async fn gatt_events_task<C: Controller>(
    bus: &'static GlobalBus,
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, DefaultPacketPool>,
    active_bond: usize,
    stack: &Stack<'_, C, DefaultPacketPool>,
) -> Result<(), Error> {
    let mut stored_bond_info = bus.settings.get().bonds[active_bond]
        .filter(|value| {
            value
                .bond_info()
                .identity
                .match_address(&conn.raw().peer_address())
        });

    // TODO delay restoring cccd until encryption confirmed
    stored_bond_info.as_ref().map(|stored_bond_info| {
        info!("[gatt] restoring stored bond info: {:?}", stored_bond_info);
        let mut att_table = server.get_client_att_table(conn.raw()).unwrap();
        stored_bond_info.cccds().iter().for_each(|(handle, value)| {
            att_table.write(*handle, 0, &value.to_le_bytes()).inspect_err(|e| 
                error!("error restoring cccd {} = {}: {:?}", handle, value, e)).ok();
        });
        server.set_client_att_table(conn.raw(), &att_table.view());
    });

    let reason = loop {
        let conn_event = conn.next().await;
        let mut new_stored_bond_info: Option<StoredBondInformation> = None;

        match conn_event {
            GattConnectionEvent::Disconnected { reason } => {
                info!("[gatt] disconnected: {}", reason);
                break reason;
            }
            GattConnectionEvent::PairingComplete {
                security_level,
                bond,
            } => {
                info!("[gatt] pairing complete: {:?}", security_level);
                if let Some(bond) = bond {
                    new_stored_bond_info = Some(StoredBondInformation::from_bond_info(bond));
                }
            }
            GattConnectionEvent::PairingFailed(err) => {
                error!("[gatt] pairing error: {:?}", err);
            }
            GattConnectionEvent::Gatt { event } => {
                let mut cccd_changed_handle: Option<u16> = None;

                let result = match &event {
                    GattEvent::Read(event) => {
                        info!("[gatt] Read Event to Characteristic {}", event.handle());

                        if conn.raw().security_level()?.encrypted() {
                            None
                        } else {
                            Some(AttErrorCode::INSUFFICIENT_ENCRYPTION)
                        }
                    }
                    GattEvent::Write(event) => {
                        info!("[gatt] Write Event to Characteristic {}", event.handle());

                        const CLIENT_CHARACTERISTIC_CONFIGURATION: Uuid = Uuid::Uuid16(
                            bt_hci::uuid::descriptors::CLIENT_CHARACTERISTIC_CONFIGURATION
                                .to_le_bytes(),
                        );
                        if Some(CLIENT_CHARACTERISTIC_CONFIGURATION)
                            == server.table().uuid(event.handle())
                        {
                            cccd_changed_handle = Some(event.handle());
                        }

                        if conn.raw().security_level()?.encrypted() {
                            None
                        } else {
                            Some(AttErrorCode::INSUFFICIENT_ENCRYPTION)
                        }
                    }
                    _ => None,
                };

                let reply_result = if let Some(code) = result {
                    event.reject(code)
                } else {
                    event.accept()
                };
                match reply_result {
                    Ok(reply) => reply.send().await,
                    Err(e) => warn!("[gatt] error sending response: {:?}", e),
                }

                // This needs to be processed after event.accept, otherwise the new values aren't ready
                if let Some(cccd_handle) = cccd_changed_handle {
                    if let Some(stored_bond_info) = stored_bond_info.as_ref() {
                        let att_table = server.get_client_att_table(conn.raw()).unwrap();
                        let value = att_table.get(cccd_handle);
                        if let Some([b0, b1]) = value {
                            let value_u16 = u16::from_le_bytes([*b0, *b1]);
                            info!("cccd changed => {}={}", cccd_handle, value_u16);
                            new_stored_bond_info =
                                Some(stored_bond_info.added_cccd(cccd_handle, value_u16));
                        }
                    }
                }
            }
            _ => {} // ignore other Gatt Connection Events
        }

        if let Some(updated_bond_info) = new_stored_bond_info.as_ref() {
            // check for a potential bond change
            if Some(updated_bond_info) == stored_bond_info.as_ref() {
                continue; // data not changed
            }
            let updated_bond_info = *updated_bond_info;
            let mut previous = None;
            bus.settings.update(|mut s| {
                previous = s.bonds[active_bond].replace(updated_bond_info);
                s
            });
            // if the previous bond is a different host, drop it from the stack
            if let Some(previous) = previous.filter(|p| !p.identity.match_identity(&updated_bond_info.identity)) {
                stack
                    .remove_bond_information(previous.identity)
                    .inspect_err(|e| warn!("[gatt] failed to remove replaced bond: {:?}", e))
                    .ok();
            }
            match bus.settings.commit().await {
                Ok(()) => info!("[gatt] wrote updated bond info: {}", updated_bond_info),
                // the settings cache remains dirty, so the next commit retries
                Err(e) => error!("[gatt] failed to write updated bond info: {}", defmt::Debug2Format(&e)),
            }
            stored_bond_info = new_stored_bond_info;
        }
    };
    info!("[gatt] disconnected: {:?}", reason);
    Ok(())
}

/// Create an advertiser to use to connect to a BLE Central, and wait for it to connect.
async fn advertise<'values, 'server, C: Controller>(
    name: &'values str,
    peripheral: &mut Peripheral<'values, C, DefaultPacketPool>,
    server: &'server Server<'values>,
) -> Result<GattConnection<'values, 'server, DefaultPacketPool>, BleHostError<C::Error>> {
    let mut advertiser_data = [0; 31];
    let len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::IncompleteServiceUuids16(&[
                service::BATTERY.to_le_bytes(),
                service::HUMAN_INTERFACE_DEVICE.to_le_bytes(),
            ]),
            AdStructure::CompleteLocalName(name.as_bytes()),
        ],
        &mut advertiser_data[..],
    )?;
    let advertiser = peripheral
        .advertise(
            &Default::default(),
            Advertisement::ConnectableScannableUndirected {
                adv_data: &advertiser_data[..len],
                scan_data: &[],
            },
        )
        .await?;
    info!("[adv] advertising");
    let conn = advertiser.accept().await?.with_attribute_server(server)?;
    info!("[adv] connection established");
    Ok(conn)
}

async fn joystick_task<C: Controller, P: PacketPool>(
    bus: &'static GlobalBus,
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    stack: &Stack<'_, C, P>,
) {
    let hid = &server.hid_service;
    let (mouse_report, keyboard_report, consumer_report) = (hid.mouse_report, hid.keyboard_report, hid.consumer_report);

    let mut last_mouse = MouseReport::default();
    let mut last_keyboard = KeyboardReport::default();
    let mut last_consumer = ConsumerReport::default();

    // reports queued from before this connection are stale
    bus.reports.clear();
    loop {
        // the inputs mapped through the (Vial-configurable) keymap, by crate::input::input_task
        let reports = bus.reports.receive().await;
        
        // keyboard first: a key held with a click (eg Ctrl) is down by the time the click lands
        if reports.keyboard.needs_send(&last_keyboard) {
            let mut buf = [0u8; KeyboardReport::SIZE];
            reports.keyboard.serialize(&mut buf).unwrap();
            let _ = keyboard_report
                .notify(conn, &buf, false)
                .await
                .inspect_err(|e| error!("failed to notify keyboard: {}", e));
            last_keyboard = reports.keyboard;
        }

        if reports.consumer.needs_send(&last_consumer) {
            let mut buf = [0u8; ConsumerReport::SIZE];
            reports.consumer.serialize(&mut buf).unwrap();
            let _ = consumer_report
                .notify(conn, &buf, false)
                .await
                .inspect_err(|e| error!("failed to notify consumer: {}", e));
            last_consumer = reports.consumer;
        }

        if reports.mouse.needs_send(&last_mouse) {
            let mut buf = [0u8; MouseReport::SIZE];
            reports.mouse.serialize(&mut buf).unwrap();
            let _ = mouse_report
                .notify(conn, &buf, false)
                .await
                .inspect_err(|e| error!("failed to notify mouse: {}", e));

            last_mouse = reports.mouse;
        }
        
        // read RSSI (Received Signal Strength Indicator) of the connection.
        if let Ok(rssi) = conn.raw().rssi(stack).await {
            debug!("[custom_task] RSSI: {:?}", rssi);
        } else {
            info!("[custom_task] error getting RSSI");
            break;
        };
    }
}

async fn battery_task<P: PacketPool>(
    bus: &'static GlobalBus,
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
) {
    let level = server.battery_service.level;
    let mut vbat_soc_reader = bus.vbat_soc.receiver().unwrap();

    loop {
        let vbat_soc = vbat_soc_reader.changed().await;
        let _ = level
            .notify(conn, &vbat_soc, true)
            .await
            .inspect_err(|e| error!("failed to notify: {}", e));
    }
}
