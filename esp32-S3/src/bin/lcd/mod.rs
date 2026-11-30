pub mod display;
pub mod ui;

use embassy_futures::select::{Either, select};

use crate::controller::{BUTTON_SIGNAL, LINK_SIGNAL, Link};

#[embassy_executor::task]
pub async fn display_task(mut lcd: display::Lcd) {
    lcd.init();

    let mut pressed = None;
    let mut link = Link::NoWifi;

    ui::draw_all(&mut lcd, pressed).expect("Failed to draw the buttons");
    ui::draw_status(&mut lcd, link).expect("Failed to draw the status");
    lcd.flush();

    loop {
        match select(BUTTON_SIGNAL.wait(), LINK_SIGNAL.wait()).await {
            Either::First(next) => {
                if next == pressed {
                    continue;
                }
                // Only the buttons that changed are redrawn, so the flush stays small
                if let Some(direction) = pressed {
                    ui::draw_button(&mut lcd, direction, false).expect("Failed to draw a button");
                }
                if let Some(direction) = next {
                    ui::draw_button(&mut lcd, direction, true).expect("Failed to draw a button");
                }
                pressed = next;
            }
            Either::Second(next) => {
                if next == link {
                    continue;
                }
                link = next;
            }
        }

        // Drawing a button clears the middle, so the dot always goes on last
        ui::draw_status(&mut lcd, link).expect("Failed to draw the status");
        lcd.flush();
    }
}
