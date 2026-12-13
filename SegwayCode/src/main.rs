// Segway firmware for the Arduino Nano ESP32 (ESP32-S3), std Rust on ESP-IDF.
//
// The two cores have separate jobs:
//
//   core 0  networking, best effort   WiFi + lwIP (ESP-IDF), comm::setpoints (this main thread,
//                                     long-polls the server and designs the LQR gains),
//                                     comm::telemetry ("net-tx" thread, uploads samples and
//                                     logs the control status), buzzer ("buzzer" thread, a
//                                     tune for boot, WiFi, server link and mode changes, and
//                                     the /piano page's notes, which comm::sound ("net-sound")
//                                     long-polls for), comm::leds ("net-led", the LED strip
//                                     page's frames to the WS2812 strip)
//   core 1  control, hard real time   control ("control" thread): MPU-6050 -> Kalman filter
//                                     -> LQR -> TB6612, at the IMU's 200 Hz. Below it the
//                                     "tof" thread reads the VL53L4CX; the control thread turns
//                                     its ranges into a wall distance (control::wall)
//
// They only talk through shared.rs (latest-value mailboxes, an atomic heartbeat) and one
// telemetry channel, all non-blocking on the control side. sdkconfig.defaults keeps the ESP-IDF
// system tasks off core 1.

mod buzzer;
mod comm;
mod config;
mod control;
mod led;
mod led_frame;
mod music;
mod rtos;
mod shared;

use std::sync::mpsc;

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::wifi::{BlockingWifi, EspWifi};

use crate::buzzer::{BuzzerHw, Signal};
use crate::control::ControlHw;
use crate::control::lqr::Tuning;
use crate::control::model::Model;
use crate::control::tof::TofHw;
use crate::shared::SHARED;

fn main() -> anyhow::Result<()> {
    // Required patching for esp-idf runtime
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let sysloop = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;

    // ============================================================================================
    // PIN BLOCK: every GPIO the firmware uses. The only place to edit when the wiring changes.
    //
    // !!! PLACEHOLDERS: these are NOT the Segway's wiring yet. Set them before connecting motors.
    //
    // Arduino Nano ESP32 label -> GPIO:
    //   D2=5 D3=6 D4=7 D5=8 D6=9 D7=10 D8=17 D9=18 D10=21 D11=38 D12=47 D13=48
    //   A0=1 A1=2 A2=3 A3=4 A4=11 A5=12 A6=13 A7=14
    // Avoid: GPIO43/44 (D1/D0, UART console), GPIO19/20 (USB), GPIO0/45/46 (strapping, RGB LED).
    // ============================================================================================
    let pins = peripherals.pins;
    let control_hw = ControlHw {
        i2c: peripherals.i2c0,
        imu_sda: pins.gpio47.into(), // MPU-6050 SDA  (D12)  
        imu_scl: pins.gpio21.into(), // MPU-6050 SCL  (D10)  
        imu_int: pins.gpio38.into(),  // MPU-6050 INT (D11)  

        pwm_timer: peripherals.ledc.timer0,
        left_pwm_channel: peripherals.ledc.channel0,
        right_pwm_channel: peripherals.ledc.channel1,
        left_pwm: pins.gpio1.into(),    // TB6612 PWMA (A0)  
        left_in1: pins.gpio7.into(),    // TB6612 AIN1 (D4)  
        left_in2: pins.gpio8.into(),    // TB6612 AIN2 (D5)  
        right_pwm: pins.gpio2.into(),   // TB6612 PWMB (A1)  
        right_in1: pins.gpio9.into(),  // TB6612 BIN1 (D6)  
        right_in2: pins.gpio10.into(),  // TB6612 BIN2 (D7)  
        motor_stby: pins.gpio6.into(), // TB6612 STBY (D3)  
    };
    // VL53L4CX ToF, on its own I2C bus. !!! PLACEHOLDERS, set them to the actual wiring
    let tof_hw = TofHw {
        i2c: peripherals.i2c1,
        sda: pins.gpio11.into(),   // VL53L4CX SDA   (A4)
        scl: pins.gpio12.into(),   // VL53L4CX SCL   (A5)
        int: pins.gpio5.into(),    // VL53L4CX GPIO1 (D2)
        xshut: pins.gpio17.into(), // VL53L4CX XSHUT (D8)
    };
    // Passive buzzer, + to the pin, - to GND (a series resistor of ~100 Ω is kind to the pin).
    // GPIO3 is a strapping pin only for JTAG source selection, which needs an eFuse burned, so
    // it is free to drive
    let buzzer_hw = BuzzerHw {
        timer: peripherals.ledc.timer1,
        channel: peripherals.ledc.channel2,
        pin: pins.gpio3.into(), // Buzzer (A2)
    };
    // WS2812 LED strip data (driven by the RMT peripheral). From a 3.3 V pin this usually works
    // with a short wire; use a level shifter if the strip flickers
    let led_pin = pins.gpio14.into(); // LED strip data (A7)
    // ============================================================================================

    // First, so the boot tune plays while everything else starts up
    let (music_tx, music_rx) = mpsc::sync_channel(config::MUSIC_CHANNEL_CAP);
    buzzer::spawn(buzzer_hw, music_rx);
    buzzer::notify(Signal::Boot);

    // Everything that can fail on bad configuration happens before the control thread starts,
    // so an error here reboots before the motors were ever enabled
    let mut wifi = BlockingWifi::wrap(
        EspWifi::new(peripherals.modem, sysloop.clone(), Some(nvs))?,
        sysloop,
    )?;
    comm::wifi::start(&mut wifi)?;

    let (telemetry_tx, telemetry_rx) = mpsc::sync_channel(config::TELEMETRY_CHANNEL_CAP);

    // The robot model and the LQR gains for the default tuning, before anything can move. The
    // server's tuning replaces them once it is connected (comm::setpoints)
    let model = Model::new(&config::ROBOT, config::NOMINAL_DT as f64)
        .ok_or_else(|| anyhow::anyhow!("robot model: singular mass matrix, check config::ROBOT"))?;
    let gains = comm::setpoints::design_gains(&model, &Tuning::DEFAULT)?;
    SHARED.lqr.publish(gains);

    // Core 1. The ToF thread first, so every fallible step happens before the motor thread
    // exists. The control thread calibrates the gyro while core 0 connects to WiFi
    control::tof::spawn(tof_hw)?;
    control::spawn(control_hw, telemetry_tx, model)?;
    // Core 0
    comm::telemetry::spawn(telemetry_rx)?;
    if config::BUZZER_ENABLED {
        comm::sound::spawn(music_tx)?;
    }
    if config::LED_ENABLED {
        comm::leds::spawn(led_pin)?;
    }
    comm::setpoints::run(wifi, model)
}
