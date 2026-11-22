// The firmware's pure control modules, under the same paths as in the firmware (crate::control::…)
// so their `super::` and `crate::` references resolve the same way. See controller.rs.

#[path = "../src/control/controller.rs"]
pub mod controller;
#[path = "../src/control/kalman.rs"]
pub mod kalman;
#[path = "../src/control/linalg.rs"]
pub mod linalg;
#[path = "../src/control/lqr.rs"]
pub mod lqr;
#[path = "../src/control/model.rs"]
pub mod model;
