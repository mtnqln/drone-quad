#![no_std]
#![forbid(unsafe_code)]
//! Driver logic of the flight controller: radio, inertial sensor, motor frames and arming.
//! No register of the microcontroller is used here. The board code gives bytes, times and a bus.
//! Nothing allocates, nothing waits, and every call takes a bounded time.
pub mod arming;
pub mod dshot;
pub mod flight;
pub mod ibus;
pub mod icm42688;
pub mod mpu6xxx;
pub mod oneshot125;
pub mod radio;
pub mod sbus;
