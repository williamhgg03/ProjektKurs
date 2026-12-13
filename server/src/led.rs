// LED strip state held by the server. In `Frame` mode the chip only ever sees `output_frame()`:
// exactly `num_leds` colours with brightness already applied, so the firmware can feed it
// straight into `LedStrip::write`.
//
// The distance modes are drawn by the Segway itself from its ToF wall distance (0 m..
// `max_distance_m`, farther = more), many times a second; the server only tells it which mode,
// the strip length, brightness and scale:
//   DistanceColor  the whole strip green, 0..255
//   DistanceBar    LEDs 0..num_leds lit green, a bar that grows with the distance

use std::fmt;

use serde::{Deserialize, Serialize};

/// Upper bound on strip length, keeps request sizes and chip RAM use sane.
pub const MAX_LEDS: usize = 1024;
/// Range of the distance modes' full scale, m.
pub const MIN_DISTANCE_M: f32 = 0.1;
pub const MAX_DISTANCE_M: f32 = 20.0;

/// What the strip shows.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LedMode {
    /// The frame painted on the page.
    #[default]
    Frame,
    /// Whole strip green, brightness by the wall distance.
    DistanceColor,
    /// A green bar whose length is the wall distance.
    DistanceBar,
}

fn default_max_distance() -> f32 {
    8.0
}

/// Same shape as `Rgb` in the firmware's led_driver.rs.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const OFF: Rgb = Rgb { r: 0, g: 0, b: 0 };

    fn scaled(self, brightness: u8) -> Rgb {
        let s = |c: u8| (c as u16 * brightness as u16 / 255) as u8;
        Rgb {
            r: s(self.r),
            g: s(self.g),
            b: s(self.b),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LedConfig {
    pub num_leds: usize,
    pub brightness: u8,
    #[serde(default)]
    pub mode: LedMode,
    /// Distance that fills the strip in the distance modes, m.
    #[serde(default = "default_max_distance")]
    pub max_distance_m: f32,
}

impl Default for LedConfig {
    fn default() -> Self {
        Self {
            num_leds: 40,
            brightness: 255,
            mode: LedMode::Frame,
            max_distance_m: default_max_distance(),
        }
    }
}

/// Partial config update, omitted fields are left unchanged.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct ConfigUpdate {
    pub num_leds: Option<usize>,
    pub brightness: Option<u8>,
    pub mode: Option<LedMode>,
    pub max_distance_m: Option<f32>,
}

#[derive(Debug, PartialEq)]
pub enum LedError {
    InvalidLength(usize),
    FrameTooLong { got: usize, num_leds: usize },
    InvalidDistance(f32),
}

impl fmt::Display for LedError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LedError::InvalidLength(n) => {
                write!(f, "num_leds must be between 1 and {MAX_LEDS}, got {n}")
            }
            LedError::FrameTooLong { got, num_leds } => {
                write!(f, "frame has {got} LEDs but the strip is configured for {num_leds}")
            }
            LedError::InvalidDistance(d) => {
                write!(f, "max_distance_m must be between {MIN_DISTANCE_M} and {MAX_DISTANCE_M}, got {d}")
            }
        }
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct LedState {
    pub config: LedConfig,
    /// Raw frame as sent by the user, may be shorter than `num_leds`.
    pub frame: Vec<Rgb>,
    /// Bumped on every change so clients can detect updates.
    pub version: u64,
}

impl LedState {
    pub fn apply_config(&mut self, update: ConfigUpdate) -> Result<(), LedError> {
        // Check everything before changing anything
        if let Some(n) = update.num_leds {
            if n == 0 || n > MAX_LEDS {
                return Err(LedError::InvalidLength(n));
            }
        }
        if let Some(d) = update.max_distance_m {
            // NaN fails the range check too
            if !(MIN_DISTANCE_M..=MAX_DISTANCE_M).contains(&d) {
                return Err(LedError::InvalidDistance(d));
            }
            self.config.max_distance_m = d;
        }
        if let Some(n) = update.num_leds {
            self.config.num_leds = n;
        }
        if let Some(b) = update.brightness {
            self.config.brightness = b;
        }
        if let Some(m) = update.mode {
            self.config.mode = m;
        }
        self.version += 1;
        Ok(())
    }

    pub fn set_frame(&mut self, leds: Vec<Rgb>) -> Result<(), LedError> {
        if leds.len() > self.config.num_leds {
            return Err(LedError::FrameTooLong {
                got: leds.len(),
                num_leds: self.config.num_leds,
            });
        }
        self.frame = leds;
        // Sending a frame means showing it
        self.config.mode = LedMode::Frame;
        self.version += 1;
        Ok(())
    }

    pub fn fill(&mut self, color: Rgb) {
        self.frame = vec![color; self.config.num_leds];
        self.config.mode = LedMode::Frame;
        self.version += 1;
    }

    /// Exactly `num_leds` colours, padded with black and brightness-scaled.
    pub fn output_frame(&self) -> Vec<Rgb> {
        let n = self.config.num_leds;
        self.frame
            .iter()
            .copied()
            .chain(std::iter::repeat(Rgb::OFF))
            .take(n)
            .map(|c| c.scaled(self.config.brightness))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RED: Rgb = Rgb { r: 255, g: 0, b: 0 };

    fn state(num_leds: usize, brightness: u8) -> LedState {
        LedState {
            config: LedConfig {
                num_leds,
                brightness,
                ..Default::default()
            },
            ..Default::default()
        }
    }

    #[test]
    fn output_pads_with_black() {
        let mut s = state(3, 255);
        s.set_frame(vec![RED]).unwrap();
        assert_eq!(s.output_frame(), vec![RED, Rgb::OFF, Rgb::OFF]);
    }

    #[test]
    fn output_truncates_after_shrinking_strip() {
        let mut s = state(3, 255);
        s.fill(RED);
        s.apply_config(ConfigUpdate {
            num_leds: Some(2),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(s.output_frame(), vec![RED, RED]);
    }

    #[test]
    fn output_applies_brightness() {
        let mut s = state(1, 128);
        s.set_frame(vec![Rgb { r: 255, g: 100, b: 0 }]).unwrap();
        assert_eq!(s.output_frame(), vec![Rgb { r: 128, g: 50, b: 0 }]);
    }

    #[test]
    fn rejects_oversize_frame() {
        let mut s = state(1, 255);
        assert_eq!(
            s.set_frame(vec![RED, RED]),
            Err(LedError::FrameTooLong { got: 2, num_leds: 1 })
        );
        assert_eq!(s.version, 0);
    }

    #[test]
    fn distance_mode_and_back() {
        let mut s = state(3, 255);
        s.apply_config(ConfigUpdate {
            mode: Some(LedMode::DistanceBar),
            max_distance_m: Some(4.0),
            ..Default::default()
        })
        .unwrap();
        assert_eq!(s.config.mode, LedMode::DistanceBar);
        assert_eq!(s.config.max_distance_m, 4.0);
        // Filling (or sending a frame) shows it again
        s.fill(RED);
        assert_eq!(s.config.mode, LedMode::Frame);
        assert_eq!(s.config.max_distance_m, 4.0);
    }

    #[test]
    fn rejects_invalid_distance_without_changing_anything() {
        let mut s = state(3, 255);
        for d in [0.0, -1.0, 25.0, f32::NAN] {
            let update = ConfigUpdate {
                num_leds: Some(10),
                max_distance_m: Some(d),
                ..Default::default()
            };
            assert!(matches!(s.apply_config(update), Err(LedError::InvalidDistance(_))));
        }
        assert_eq!(s.config.num_leds, 3);
        assert_eq!(s.version, 0);
    }

    #[test]
    fn config_json_has_defaults() {
        let c: LedConfig = serde_json::from_str(r#"{"num_leds": 5, "brightness": 9}"#).unwrap();
        assert_eq!((c.mode, c.max_distance_m), (LedMode::Frame, 8.0));
        let u: ConfigUpdate = serde_json::from_str(r#"{"mode": "distance_color"}"#).unwrap();
        assert_eq!(u.mode, Some(LedMode::DistanceColor));
    }

    #[test]
    fn rejects_invalid_length() {
        let mut s = state(1, 255);
        for n in [0, MAX_LEDS + 1] {
            let update = ConfigUpdate {
                num_leds: Some(n),
                ..Default::default()
            };
            assert_eq!(s.apply_config(update), Err(LedError::InvalidLength(n)));
        }
    }
}
