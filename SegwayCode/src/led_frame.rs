// What the LED strip shows in the wall distance modes (set on the server's LED strip page). The
// robot draws these itself from its validated ToF wall distance (SHARED.wall), many times a
// second, rather than the server sending frames:
//
//   DistanceColor  the whole strip green, 0..255 for 0 m..max_distance_m (farther = brighter)
//   DistanceBar    LEDs from the first one lit green: none at 0 m, all at max_distance_m
//
// No reading (none valid for a while, or none yet): everything off except the first LED, dim red,
// so "no data" doesn't look like "0 m". The page's brightness scales all of it.
//
// Pure, no crate imports: test on the host with
//   rustc --edition 2024 --test src/led_frame.rs -o /tmp/led_frame && /tmp/led_frame

/// One LED. GRB order on the wire is the driver's business (led.rs).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(not(test), derive(serde::Deserialize))]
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

/// What the strip shows, as the server's `/device/led` sends it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(not(test), derive(serde::Deserialize))]
#[cfg_attr(not(test), serde(rename_all = "snake_case"))]
pub enum Mode {
    /// The server's frame, as is.
    #[default]
    Frame,
    DistanceColor,
    DistanceBar,
}

/// The "no reading" LED, before brightness.
const NO_READING: Rgb = Rgb { r: 40, g: 0, b: 0 };

/// Fill `out` with `num_leds` colours for a distance mode. `distance` in m, None = no reading.
/// Frame mode leaves `out` empty (the server's frame is shown instead).
pub fn distance_frame(
    mode: Mode,
    distance: Option<f32>,
    num_leds: usize,
    brightness: u8,
    max_distance_m: f32,
    out: &mut Vec<Rgb>,
) {
    out.clear();
    if mode == Mode::Frame || num_leds == 0 {
        return;
    }
    out.resize(num_leds, Rgb::OFF);
    let Some(d) = distance.filter(|d| d.is_finite()) else {
        out[0] = NO_READING.scaled(brightness);
        return;
    };
    let fraction = if max_distance_m > 0.0 {
        (d / max_distance_m).clamp(0.0, 1.0)
    } else {
        1.0
    };
    match mode {
        Mode::DistanceColor => {
            let green = Rgb {
                r: 0,
                g: (fraction * 255.0).round() as u8,
                b: 0,
            }
            .scaled(brightness);
            out.fill(green);
        }
        Mode::DistanceBar => {
            let lit = ((fraction * num_leds as f32).round() as usize).min(num_leds);
            let green = Rgb { r: 0, g: 255, b: 0 }.scaled(brightness);
            out[..lit].fill(green);
        }
        Mode::Frame => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(mode: Mode, d: Option<f32>, n: usize, brightness: u8) -> Vec<Rgb> {
        let mut out = Vec::new();
        distance_frame(mode, d, n, brightness, 8.0, &mut out);
        out
    }

    const G: fn(u8) -> Rgb = |g| Rgb { r: 0, g, b: 0 };

    #[test]
    fn colour_scales_with_distance() {
        assert_eq!(frame(Mode::DistanceColor, Some(0.0), 3, 255), [G(0); 3]);
        assert_eq!(frame(Mode::DistanceColor, Some(4.0), 3, 255), [G(128); 3]);
        assert_eq!(frame(Mode::DistanceColor, Some(8.0), 3, 255), [G(255); 3]);
        // Beyond full scale stays full, and brightness scales it
        assert_eq!(frame(Mode::DistanceColor, Some(20.0), 2, 128), [G(128); 2]);
    }

    #[test]
    fn bar_fills_from_the_first_led() {
        let bar = frame(Mode::DistanceBar, Some(2.0), 460, 255);
        assert_eq!(bar.len(), 460);
        assert_eq!(bar.iter().filter(|&&c| c == G(255)).count(), 115);
        assert_eq!(bar[114], G(255));
        assert_eq!(bar[115], Rgb::OFF);
        assert!(
            frame(Mode::DistanceBar, Some(0.0), 460, 255)
                .iter()
                .all(|&c| c == Rgb::OFF)
        );
        assert!(
            frame(Mode::DistanceBar, Some(9.0), 460, 255)
                .iter()
                .all(|&c| c == G(255))
        );
        assert!(
            frame(Mode::DistanceBar, Some(-0.5), 10, 255)
                .iter()
                .all(|&c| c == Rgb::OFF)
        );
    }

    #[test]
    fn no_reading_is_one_dim_red_led() {
        for mode in [Mode::DistanceColor, Mode::DistanceBar] {
            for d in [None, Some(f32::NAN)] {
                let f = frame(mode, d, 4, 255);
                assert_eq!(f[0], NO_READING);
                assert!(f[1..].iter().all(|&c| c == Rgb::OFF));
            }
        }
    }

    #[test]
    fn frame_mode_and_empty_strip_draw_nothing() {
        assert!(frame(Mode::Frame, Some(3.0), 10, 255).is_empty());
        assert!(frame(Mode::DistanceBar, Some(3.0), 0, 255).is_empty());
    }
}
