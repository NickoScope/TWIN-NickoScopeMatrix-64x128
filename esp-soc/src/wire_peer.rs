//! Something outside the chip on the other end of one of its UARTs: it takes the bytes the chip sent and
//! gives its own, at the machine's time. The panel's Sense module is one (`--sense`, the `vsense` crate).
pub trait WirePeer {
    /// The chip's bytes since the last turn; the peer's answer goes into `to_chip`. `ms`: the machine's time.
    fn exchange(&mut self, ms: u32, from_chip: &[u8], to_chip: &mut Vec<u8>);
    /// A verb of the page or of a script (`knob cw 2`, `sw down`, `sense temp 25.5`). false: not this peer's.
    fn input(&mut self, cmd: &str, args: &str) -> bool;
    /// LEDs it lights, for the page: from left to right.
    fn strip(&mut self) -> Vec<[u8; 3]>;
    /// What the page shows of it: a JSON object.
    fn state(&mut self) -> String;
}
