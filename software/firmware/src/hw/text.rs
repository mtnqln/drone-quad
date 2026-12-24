//! Place of the future USB driver. Nothing is connected: no byte comes in, answers are lost.
pub fn receive() -> Option<u8> {
    None
}
/// Must wait until the answer has left, with a limit: a restart may follow.
pub fn send(_: &str) {}
