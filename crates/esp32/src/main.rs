mod host_link;
mod http;
mod hub;
mod i2c_bus;
mod state;
mod wifi;

use std::sync::Arc;

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys::link_patches;

fn main() -> anyhow::Result<()> {
    link_patches();
    EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let sys_loop = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;

    let wifi = wifi::start_ap(peripherals.modem, sys_loop, nvs)?;

    // Recovered V3 wiring on classic ESP32: SDA=GPIO21, SCL=GPIO22.
    // ESP32-S3 has no GPIO22, so its SCL is GPIO18; SDA stays GPIO21.
    #[cfg(esp32)]
    let scl = peripherals.pins.gpio22.into();
    #[cfg(esp32s3)]
    let scl = peripherals.pins.gpio18.into();

    let bus = i2c_bus::open(peripherals.i2c0, peripherals.pins.gpio21.into(), scl)?;

    let hub = Arc::new(hub::TelemetryHub::default());
    let state = Arc::new(state::RunState::new());

    let server = http::start(bus.clone(), hub.clone(), state.clone())?;

    let poll_bus = bus.clone();
    let poll_hub = hub.clone();
    let poll_state = state.clone();
    let i2c_poller = std::thread::Builder::new()
        .name("i2c-poller".into())
        .stack_size(8 * 1024)
        .spawn(move || {
            i2c_bus::run_telemetry_poller(poll_bus, poll_hub, poll_state);
        })?;

    #[cfg(all(feature = "native-usb", esp32s3))]
    let usb = {
        use esp_idf_svc::hal::usb_serial::{UsbSerialConfig, UsbSerialDriver};
        UsbSerialDriver::new(
            peripherals.usb_serial,
            peripherals.pins.gpio19,
            peripherals.pins.gpio20,
            // The command-line REPL rejects lines over 512 bytes only after it
            // has seen the whole line; the default 256-byte RX ring would drop
            // the tail.
            &UsbSerialConfig::new().rx_buffer_size(1024),
        )?
    };

    let host = std::thread::Builder::new()
        .name("host-link".into())
        .stack_size(16 * 1024)
        .spawn(move || {
            #[cfg(all(feature = "native-usb", esp32s3))]
            let result = host_link::run(bus, hub, state, usb);
            #[cfg(not(all(feature = "native-usb", esp32s3)))]
            let result = host_link::run(bus, hub, state);

            if let Err(error) = result {
                log::error!("host link stopped: {error:?}");
            }
        })?;

    // Dropping these would stop Wi-Fi, the HTTP server, and the worker threads.
    let _keepalive = (wifi, server, i2c_poller, host);

    loop {
        std::thread::sleep(std::time::Duration::from_secs(3600));
    }
}
