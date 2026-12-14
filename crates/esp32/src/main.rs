mod host_link;
mod http;
mod hub;
mod i2c_slave;
mod state;
mod uart;
mod wifi;

use std::sync::{Arc, Mutex};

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

    let uart = uart::open(
        peripherals.uart1,
        peripherals.pins.gpio17,
        peripherals.pins.gpio16,
    )?;
    let shared = Arc::new(Mutex::new(uart));

    let hub = Arc::new(hub::TelemetryHub::default());
    let state = Arc::new(state::RunState::new());

    let server = http::start(shared.clone(), hub.clone(), state.clone())?;

    // Lab wiring not recorded yet: fail fast until SDA/SCL are set.
    let i2c_hub = hub.clone();
    let i2c_state = state.clone();
    let i2c = std::thread::Builder::new()
        .name("i2c-slave".into())
        .stack_size(8 * 1024)
        .spawn(#[expect(unreachable_code)] move || {
            #[cfg(not(doc))]
            compile_error!("Set I2C SDA/SCL pins in crates/esp32/src/main.rs (from lab wiring) before building.");

            if let Err(error) = i2c_slave::run(
                peripherals.i2c0,
                peripherals.pins.gpio21.into(),
                peripherals.pins.gpio18.into(),
                i2c_hub,
                i2c_state,
            ) {
                log::error!("I2C telemetry slave stopped: {error:?}");
            }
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
            let result = host_link::run(shared, hub, state, usb);
            #[cfg(not(all(feature = "native-usb", esp32s3)))]
            let result = host_link::run(shared, hub, state);

            if let Err(error) = result {
                log::error!("host link stopped: {error:?}");
            }
        })?;

    // Dropping these would stop Wi-Fi, the HTTP server, and the worker threads.
    let _keepalive = (wifi, server, i2c, host);

    loop {
        std::thread::sleep(std::time::Duration::from_secs(3600));
    }
}
