//! The panel's Sense module, not there: `sense/vsense.cpp` behind the machine's `WirePeer`.
use std::ffi::{c_char, c_int, c_void, CString};

extern "C" {
    fn vsense_new() -> *mut c_void;
    fn vsense_free(s: *mut c_void);
    fn vsense_feed(s: *mut c_void, p: *const u8, n: usize);
    fn vsense_tick(s: *mut c_void, ms: u32, out: *mut u8, cap: usize) -> usize;
    fn vsense_strip(s: *mut c_void, rgb: *mut u8, cap: c_int) -> c_int;
    fn vsense_knob(s: *mut c_void, turns: c_int, press: c_int, hold: c_int);
    fn vsense_sw(s: *mut c_void, down: c_int);
    fn vsense_set(s: *mut c_void, key: *const c_char, v: f32) -> c_int;
    fn vsense_state(s: *mut c_void, json: *mut c_char, cap: usize) -> usize;
}

pub struct Sense(*mut c_void);
impl Sense {
    pub fn new() -> Self { Sense(unsafe { vsense_new() }) }
}
impl Default for Sense { fn default() -> Self { Self::new() } }
impl Drop for Sense { fn drop(&mut self) { unsafe { vsense_free(self.0) } } }

impl esp_soc::wire_peer::WirePeer for Sense {
    fn exchange(&mut self, ms: u32, from_chip: &[u8], to_chip: &mut Vec<u8>) {
        let mut out = [0u8; 4096];
        unsafe {
            if !from_chip.is_empty() { vsense_feed(self.0, from_chip.as_ptr(), from_chip.len()); }
            let n = vsense_tick(self.0, ms, out.as_mut_ptr(), out.len());
            to_chip.extend_from_slice(&out[..n]);
        }
    }
    fn input(&mut self, cmd: &str, args: &str) -> bool {
        let a: Vec<&str> = args.split_whitespace().collect();
        match (cmd, a.as_slice()) {
            ("knob", [dir @ ("cw" | "ccw" | "right" | "left"), rest @ ..]) => {
                let n: i32 = rest.first().and_then(|x| x.parse().ok()).unwrap_or(1).clamp(1, 64);
                unsafe { vsense_knob(self.0, if matches!(*dir, "cw" | "right") { n } else { -n }, 0, 0) };
                true
            }
            ("sw", ["down"]) => { unsafe { vsense_sw(self.0, 1) }; true }
            ("sw", ["up"]) => { unsafe { vsense_sw(self.0, 0) }; true }
            ("press", _) => { unsafe { vsense_knob(self.0, 0, 1, 0) }; true }
            ("hold", _) => { unsafe { vsense_knob(self.0, 0, 0, 1) }; true }
            ("sense", [key, v]) => {
                let (Ok(k), Ok(v)) = (CString::new(*key), v.parse::<f32>()) else { return true };
                unsafe { vsense_set(self.0, k.as_ptr(), v) };
                true
            }
            _ => false,
        }
    }
    fn strip(&mut self) -> Vec<[u8; 3]> {
        let mut rgb = [0u8; 144 * 3];
        let n = unsafe { vsense_strip(self.0, rgb.as_mut_ptr(), 144) }.max(0) as usize;
        rgb[..n * 3].chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect()
    }
    fn state(&mut self) -> String {
        let mut b = [0u8; 400];
        let n = unsafe { vsense_state(self.0, b.as_mut_ptr() as *mut c_char, b.len()) };
        String::from_utf8_lossy(&b[..n]).into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use esp_soc::wire_peer::WirePeer;
    #[test]
    fn says_hello_and_shows_its_three_colours() {
        let mut s = Sense::new();
        let mut out = Vec::new();
        for ms in (1000..1500).step_by(5) { s.exchange(ms, &[], &mut out); }
        assert!(out.windows(3).any(|w| w == [0xA7, 0x5C, 1]), "a HELLO frame");
        assert_eq!(s.strip().len(), 15);
        assert_eq!(s.strip()[0], [60, 0, 0]);
        assert!(s.input("knob", "cw 2") && s.input("sense", "temp 30") && !s.input("ir", "ok"));
        assert!(s.state().contains("\"temp\":30.0"));
    }
}
