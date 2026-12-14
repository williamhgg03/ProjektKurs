// Motor deadband test firmware for the Segway (Arduino Nano ESP32, ESP32-S3).
//
// Nothing but the TB6612 and WiFi: the main thread long-polls GET /device/motors on the server
// and puts the duty the /deadband page asks for straight on the motors, without any deadband
// compensation. Any network error stops the motors. Use it with the wheels in the air.

mod comm;
mod config;
mod motors;

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::wifi::{BlockingWifi, EspWifi};

use crate::motors::{Channel, Tb6612};

fn main() -> anyhow::Result<()> {
    // Required patching for esp-idf runtime
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let sysloop = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;

    // Same wiring as the Segway branch's PIN BLOCK. The motors start in standby
    let pins = peripherals.pins;
    let timer = motors::pwm_timer(peripherals.ledc.timer0)?;
    let left = Channel::new(
        peripherals.ledc.channel0,
        &timer,
        pins.gpio1, // TB6612 PWMA (A0)
        pins.gpio7, // TB6612 AIN1 (D4)
        pins.gpio8, // TB6612 AIN2 (D5)
        config::MOTOR_LEFT_INVERT,
    )?;
    let right = Channel::new(
        peripherals.ledc.channel1,
        &timer,
        pins.gpio2,  // TB6612 PWMB (A1)
        pins.gpio9,  // TB6612 BIN1 (D6)
        pins.gpio10, // TB6612 BIN2 (D7)
        config::MOTOR_RIGHT_INVERT,
    )?;
    let motors = Tb6612::new(timer, pins.gpio6 /* TB6612 STBY (D3) */, left, right)?;

    let mut wifi = BlockingWifi::wrap(
        EspWifi::new(peripherals.modem, sysloop.clone(), Some(nvs))?,
        sysloop,
    )?;
    comm::wifi::start(&mut wifi)?;

    comm::motors::run(wifi, motors)
}
