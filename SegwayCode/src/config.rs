// Motor deadband test: the few constants that are left.

use std::time::Duration;

// ---------------------------------------------------------------------------------------------
// Motors (TB6612FNG). Left motor = channel A, right motor = channel B.
// ---------------------------------------------------------------------------------------------

/// 20 kHz is above hearing range; 80 MHz / 20 kHz leaves room for 10 bits (1024 steps).
/// Same as on the Segway branch: the deadband depends on the PWM frequency, so keep them equal.
pub const PWM_FREQUENCY_HZ: u32 = 20_000;
/// Positive duty must drive the robot forward. Flip these instead of rewiring.
pub const MOTOR_LEFT_INVERT: bool = false;
pub const MOTOR_RIGHT_INVERT: bool = false;

// ---------------------------------------------------------------------------------------------
// Networking
// ---------------------------------------------------------------------------------------------

/// The server holds `/device/motors?since=` open for up to 1 s, so a working link answers at
/// least that often. A request that takes longer than this fails, and the motors stop.
pub const HTTP_TIMEOUT: Duration = Duration::from_secs(2);
pub const RETRY_DELAY: Duration = Duration::from_secs(1);
