// VL53L4CX time-of-flight sensor: the "tof" thread on core 1.
//
// ST's bare driver (C, components/vl53l4cx) reads a histogram over I2C and processes it on the
// host, several milliseconds per measurement. That is too slow for the 5 ms control tick, so it
// runs in its own thread below the control thread's priority on the same core: the control
// thread preempts it on every IMU sample and picks up finished measurements from TOF_RAW with
// try_read. The geometry (pitch correction, rejection) happens on the control thread in
// control/wall.rs, because only it has the pitch history.
//
//   GPIO1 falling edge -> notify -> GetMultiRangingData -> ClearInterruptAndStartMeasurement
//                                -> TOF_RAW.try_publish
//
// The sensor is optional: any failure here is logged and retried, the control loop sees
// `up: false` and keeps balancing.

mod platform;

use std::mem::MaybeUninit;
use std::num::NonZeroU32;
use std::ptr::{self, NonNull};
use std::thread;
use std::time::Duration;

use anyhow::bail;
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::gpio::{
    AnyIOPin, AnyInputPin, AnyOutputPin, InterruptType, Output, PinDriver, Pull,
};
use esp_idf_svc::hal::i2c::{I2C1, I2cConfig, I2cDriver};
use esp_idf_svc::hal::task::notification::Notification;
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::vl53l4cx::{
    VL53LX_ClearInterruptAndStartMeasurement, VL53LX_DataInit, VL53LX_Dev_t, VL53LX_Error,
    VL53LX_GetMeasurementDataReady, VL53LX_GetMultiRangingData, VL53LX_MultiRangingData_t,
    VL53LX_SetMeasurementTimingBudgetMicroSeconds, VL53LX_StartMeasurement,
    VL53LX_StopMeasurement, VL53LX_WaitDeviceBooted,
};

use super::wall::{MAX_TARGETS, Target};
use crate::config::{TOF_I2C_BAUDRATE_HZ, TOF_PRIORITY, TOF_STACK, TOF_TIMING_BUDGET_US};
use crate::rtos;
use crate::shared::Mailbox;
use platform::{Device, ERROR_NONE};

/// The peripherals of the ToF sensor, from the PIN BLOCK in main.rs. Its own I2C bus, so the
/// long readouts never delay the MPU-6050.
pub struct TofHw {
    pub i2c: I2C1<'static>,
    pub sda: AnyIOPin<'static>,
    pub scl: AnyIOPin<'static>,
    /// VL53L4CX GPIO1: interrupt output, active low, open drain.
    pub int: AnyInputPin<'static>,
    /// VL53L4CX XSHUT: low = shut down. Used to reset the sensor before every init.
    pub xshut: AnyOutputPin<'static>,
}

/// One finished measurement, handed from the tof thread to the control thread.
#[derive(Debug, Clone, Copy)]
pub struct TofRaw {
    /// Increases with every measurement, so the control loop sees new ones.
    pub seq: u32,
    /// The sensor is initialised and ranging.
    pub up: bool,
    /// rtos::now_us() when the measurement finished (data-ready interrupt).
    pub t_end_us: i64,
    /// Length of the measurement window before `t_end_us`.
    pub budget_us: u32,
    pub count: u8,
    pub targets: [Target; MAX_TARGETS],
}

impl TofRaw {
    const DOWN: Self = Self {
        seq: 0,
        up: false,
        t_end_us: 0,
        budget_us: 0,
        count: 0,
        targets: [Target::NONE; MAX_TARGETS],
    };
}

/// Latest measurement. Written by the tof thread, read by the control thread (both core 1).
pub static TOF_RAW: Mailbox<TofRaw> = Mailbox::new(TofRaw::DOWN);

/// Interrupt timeouts in a row before the sensor is reset.
const MAX_TIMEOUTS: u32 = 3;
const RETRY_DELAY: Duration = Duration::from_secs(1);

/// Start the tof thread on core 1. Returns once it is spawned; it runs forever.
pub fn spawn(hw: TofHw) -> anyhow::Result<()> {
    rtos::spawn_pinned(c"tof", Core::Core1, TOF_PRIORITY, TOF_STACK, move || {
        if let Err(e) = run(hw) {
            // Only setup of the ESP32's own peripherals ends up here, the sensor is retried
            log::error!("ToF thread stopped: {e:?}");
        }
        TOF_RAW.publish(TofRaw::DOWN);
    })?;
    Ok(())
}

fn run(hw: TofHw) -> anyhow::Result<()> {
    // Created on this thread, so the I2C and GPIO interrupts are installed on core 1 and the
    // notification wakes this thread
    let i2c = I2cDriver::new(
        hw.i2c,
        hw.sda,
        hw.scl,
        &I2cConfig::new().baudrate(Hertz(TOF_I2C_BAUDRATE_HZ)),
    )?;
    let mut xshut = PinDriver::output(hw.xshut)?;
    let mut int = PinDriver::input(hw.int, Pull::Up)?;
    int.set_interrupt_type(InterruptType::NegEdge)?;
    let notification = Notification::new();
    let notifier = notification.notifier();
    // SAFETY: notifying a task is ISR-safe, and `int` (which unsubscribes on drop) lives no
    // longer than this thread
    unsafe {
        int.subscribe(move || {
            notifier.notify_and_yield(NonZeroU32::MIN);
        })?;
    }

    let mut sensor = Vl53l4cx::new(i2c);
    let mut seq = 0u32;
    let mut attempts = 0u32;
    let mut logged_stack = false;
    let wait = TickType::from(Duration::from_micros(TOF_TIMING_BUDGET_US as u64 * 3)).ticks();

    loop {
        if let Err(e) = sensor.start(&mut xshut, TOF_TIMING_BUDGET_US) {
            if attempts % 10 == 0 {
                log::error!("VL53L4CX not responding ({e:#}), check SDA/SCL/XSHUT/power. Retrying...");
            }
            attempts += 1;
            TOF_RAW.publish(TofRaw::DOWN);
            thread::sleep(RETRY_DELAY);
            continue;
        }
        attempts = 0;
        log::info!("VL53L4CX ranging, timing budget {} ms", TOF_TIMING_BUDGET_US / 1000);

        let mut timeouts = 0;
        let error = loop {
            // The driver disables the interrupt each time it fires
            if let Err(e) = int.enable_interrupt() {
                break anyhow::Error::from(e);
            }
            let woke = notification.wait(wait).is_some();
            // Also covers a missed edge or a GPIO1 that isn't wired: poll the sensor itself
            match sensor.data_ready() {
                Ok(true) => {}
                Ok(false) if woke => continue,
                Ok(false) => {
                    timeouts += 1;
                    if timeouts >= MAX_TIMEOUTS {
                        break anyhow::anyhow!("no measurement for {MAX_TIMEOUTS} timing budgets");
                    }
                    continue;
                }
                Err(e) => break e,
            }
            let t_end_us = rtos::now_us();
            timeouts = 0;

            let (count, targets) = match sensor.read_and_restart() {
                Ok(result) => result,
                Err(e) => break e,
            };
            seq = seq.wrapping_add(1);
            // Never blocks; if the control thread is reading right now this one is skipped
            TOF_RAW.try_publish(TofRaw {
                seq,
                up: true,
                t_end_us,
                budget_us: TOF_TIMING_BUDGET_US,
                count,
                targets,
            });

            if !logged_stack {
                logged_stack = true;
                let free = unsafe { esp_idf_svc::sys::uxTaskGetStackHighWaterMark(ptr::null_mut()) };
                log::info!("ToF thread stack: {free} of {TOF_STACK} bytes never used");
            }
        };

        log::warn!("VL53L4CX stopped ({error:#}), restarting");
        TOF_RAW.publish(TofRaw::DOWN);
        sensor.stop();
    }
}

/// ST's driver state for one sensor. Lives on the heap (several KB) at a fixed address, because
/// the driver keeps pointers into it between calls.
struct Vl53l4cx {
    device: NonNull<Device>,
}

impl Vl53l4cx {
    fn new(i2c: I2cDriver<'static>) -> Self {
        let mut boxed = Box::<Device>::new_uninit();
        let p = boxed.as_mut_ptr();
        // Field by field: `Device` is too big to build on this thread's stack and move
        unsafe {
            // All-zero is the driver's expected starting state (DataInit fills it in)
            ptr::addr_of_mut!((*p).dev).write_bytes(0, 1);
            ptr::addr_of_mut!((*p).i2c).write(i2c);
        }
        let device = Box::into_raw(unsafe { boxed.assume_init() });
        Self {
            device: NonNull::new(device).unwrap(),
        }
    }

    /// The pointer handed to the driver. Derived from the Box, so the platform callbacks may
    /// reach the `i2c` field through it.
    fn dev(&mut self) -> *mut VL53LX_Dev_t {
        self.device.as_ptr().cast()
    }

    /// Reset the sensor with XSHUT, initialise it and start continuous ranging.
    fn start(&mut self, xshut: &mut PinDriver<'static, Output>, budget_us: u32) -> anyhow::Result<()> {
        xshut.set_low()?;
        thread::sleep(Duration::from_millis(10));
        xshut.set_high()?;
        // Boot takes about 1.2 ms, WaitDeviceBooted polls for the rest
        thread::sleep(Duration::from_millis(2));

        let dev = self.dev();
        unsafe {
            // Fresh driver state for every init
            dev.write_bytes(0, 1);
            (*dev).i2c_slave_address = platform::ADDR << 1;
            (*dev).comms_type = 1; // I2C
            (*dev).comms_speed_khz = (TOF_I2C_BAUDRATE_HZ / 1000) as u16;

            check("WaitDeviceBooted", VL53LX_WaitDeviceBooted(dev))?;
            check("DataInit", VL53LX_DataInit(dev))?;
            check(
                "SetMeasurementTimingBudgetMicroSeconds",
                VL53LX_SetMeasurementTimingBudgetMicroSeconds(dev, budget_us),
            )?;
            check("StartMeasurement", VL53LX_StartMeasurement(dev))?;
        }
        Ok(())
    }

    fn data_ready(&mut self) -> anyhow::Result<bool> {
        let mut ready = 0u8;
        check("GetMeasurementDataReady", unsafe {
            VL53LX_GetMeasurementDataReady(self.dev(), &mut ready)
        })?;
        Ok(ready != 0)
    }

    /// Read the finished measurement and start the next one.
    fn read_and_restart(&mut self) -> anyhow::Result<(u8, [Target; MAX_TARGETS])> {
        let dev = self.dev();
        let mut data = MaybeUninit::<VL53LX_MultiRangingData_t>::zeroed();
        check("GetMultiRangingData", unsafe {
            VL53LX_GetMultiRangingData(dev, data.as_mut_ptr())
        })?;
        let data = unsafe { data.assume_init() };
        check("ClearInterruptAndStartMeasurement", unsafe {
            VL53LX_ClearInterruptAndStartMeasurement(dev)
        })?;

        let count = (data.NumberOfObjectsFound as usize).min(MAX_TARGETS);
        let mut targets = [Target::NONE; MAX_TARGETS];
        for (out, r) in targets.iter_mut().zip(&data.RangeData[..count]) {
            *out = Target {
                range_mm: r.RangeMilliMeter,
                status: r.RangeStatus,
                sigma_mm: fix1616(r.SigmaMilliMeter),
                signal_mcps: fix1616(r.SignalRateRtnMegaCps),
            };
        }
        Ok((count as u8, targets))
    }

    fn stop(&mut self) {
        unsafe { VL53LX_StopMeasurement(self.dev()) };
    }
}

impl Drop for Vl53l4cx {
    fn drop(&mut self) {
        drop(unsafe { Box::from_raw(self.device.as_ptr()) });
    }
}

fn check(what: &str, status: VL53LX_Error) -> anyhow::Result<()> {
    if status == ERROR_NONE {
        Ok(())
    } else {
        bail!("VL53LX_{what} failed with error {status}")
    }
}

/// ST's 16.16 fixed point.
fn fix1616(v: u32) -> f32 {
    v as f32 / 65536.0
}
