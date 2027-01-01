//! ESP32-S3 peripherals. The IP shared with other chips lives in `esp-periph`; here are the
//! S3-only blocks (interrupt matrix, WiFi MAC, PCNT, GP-SPI, LCD_CAM, EXTMEM, WDEV, regi2c) and
//! the `Peripherals` set whose one table (`ENTRIES`) drives dispatch, sources, ticks and deadlines.
use emu_core::{ClockDomain, ClockTree};
use esp_periph::GpSpi;
use esp_periph::{device_set, mmio, Device, DeviceSet, Dispatch, Misc, WriteEffect};
pub use esp_periph::{read_desc, reset_cause_name, Aes, DirtyMem, DmaDesc, Efuse, Gdma, GdmaInCh, GdmaOutCh, Gpio, I2s, RegRam, Rmt, RmtTxCh, Rsa, RtcCntl, Sha, SpiMem, SystemRegs, Systimer, Timer, TimerGroup, Uart, UartLayout, UsbSerialJtag,
                    APB_HZ, DMA_ADDR_BASE, GDMA_CHANNELS, GDMA_CH_STRIDE, RMT_MEM_WORDS, RST_POWERON, RST_RTCWDT_CPU, RST_RTCWDT_RTC, RST_RTCWDT_SYS, RST_SW_CPU, RST_SW_SYS, RTC_SLOW_HZ, SYSTIMER_HZ, XTAL_HZ};
use std::collections::HashMap;

pub const PERIPH_BASE: u32 = 0x6000_0000;
pub const PERIPH_END: u32 = 0x600D_0000;

// interrupt sources (soc/interrupts.h, with the enum's explicit gaps)
pub const SRC_GPIO: usize = 16;
pub const SRC_UART0: usize = 27;
pub const SRC_UART1: usize = 28;
pub const SRC_SPI2: usize = 21;
pub const SRC_PCNT: usize = 41;
pub const SRC_AES: usize = 77;
pub const SRC_LCD_CAM: usize = 24;
pub const SRC_SDIO_HOST: usize = 30;   // ETS_SDIO_HOST_INTR_SOURCE (soc/esp32s3/include/soc/interrupts.h: LCD_CAM 24 .. UART2 29, SDIO_HOST next)
pub const SRC_I2S0: usize = 25;
pub const SRC_I2S1: usize = 26;
pub const SRC_RMT: usize = 40;
pub const SRC_I2C0: usize = 42;
pub const SRC_I2C1: usize = 43;
pub const SRC_TG0_T0: usize = 50;
pub const SRC_TG0_T1: usize = 51;
pub const SRC_TG0_WDT: usize = 52;
pub const SRC_TG1_T0: usize = 53;
pub const SRC_TG1_T1: usize = 54;
pub const SRC_TG1_WDT: usize = 55;
pub const SRC_SYSTIMER_T0: usize = 57;
pub const SRC_SYSTIMER_T1: usize = 58;
pub const SRC_SYSTIMER_T2: usize = 59;
pub const SRC_DMA_IN_CH0: usize = 66;
pub const SRC_DMA_OUT_CH0: usize = 71;
pub const SRC_FROM_CPU0: usize = 79;
pub const SRC_USB_SERIAL_JTAG: usize = 96;
pub const NUM_SOURCES: usize = 99;

pub const CPU_HZ: u64 = 240_000_000;

/// The strap latch (GPIO_STRAP_REG) selects a boot from SPI flash: ETS_IS_FLASH_BOOT(), IDF 4.4.7
/// soc/esp32s3/include/soc/boot_mode.h:20, 38, 57 (IS_1XXX || IS_0100).
pub fn flash_boot(strap: u32) -> bool { strap & 0x08 == 0x08 || strap & 0x0f == 0x04 }

// ------------------------------------------------------------------ Interrupt matrix
/// `status` is the live source state, refreshed by `Peripherals::pre_access` before a read.
pub struct IntMatrix { pub map: [[u32; NUM_SOURCES]; 2], ram: RegRam, pub status: [u32; 4] }
impl Default for IntMatrix { fn default() -> Self { Self::new() } }

impl IntMatrix {
    pub fn new() -> Self { IntMatrix { map: [[6; NUM_SOURCES]; 2], ram: RegRam::new(), status: [0; 4] } }
    pub fn read(&self, off: u32) -> u32 { let status = &self.status;
        let (core, o) = if off >= 0x800 { (1usize, off - 0x800) } else { (0usize, off) };
        let idx = (o >> 2) as usize;
        if idx < NUM_SOURCES { return self.map[core][idx]; }
        match o { 0x18c => status[0], 0x190 => status[1], 0x194 => status[2], 0x198 => status[3], 0x7fc => 0x2007210, _ => self.ram.read(off) }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        let (core, o) = if off >= 0x800 { (1usize, off - 0x800) } else { (0usize, off) };
        let idx = (o >> 2) as usize;
        if idx < NUM_SOURCES { self.map[core][idx] = v & 0x1f; } else { self.ram.write(off, v); }
    }
}

pub const SRC_RSA: usize = 76;
// ------------------------------------------------------------------ WiFi MAC (blocks 0x33/0x34)
pub const SRC_WIFI_MAC: usize = 0;
/// The 802.11 MAC the closed `libpp`/`libnet80211` drive. Undocumented by Espressif; the register
/// layout matches the classic ESP32's as reverse-engineered by esp32-open-mac (0x3ff73000 there,
/// 0x60033000 here). Modelled from the blob's own accesses — see docs/wifi-plan.md.
///   TX: 5 slots; slot n has TX_CONFIG at 0xd1c-8n and PLCP0 at 0xd20-8n; PLCP0 = (desc & 0xfffff) | 0x600000,
///       bits 31:30 start the transmission. Completion: TXQ_STATE_COMPLETE (0xcc8) bit n, cleared via 0xcc4;
///       DMA_INT_STATUS (0xc48) bit 7, cleared via 0xc4c.
///   RX: descriptor ring base at 0x088 (dma_list_item: size:12 length:12 _:6 has_data:1 owner:1, packet, next).
pub struct WifiMac { pub ram: RegRam, pub ram2: RegRam, pub log: bool,
                     /// TSF: 1 MHz counter (offset applied to the CPU cycle clock), latched into WDEV 0x18/0x1c
                     pub tsf_offset: i64, pub tsf_latched: u64, pub now_cycles: u64,
                     /// interrupt events (0xc3c; cleared by writing 0xc40): bit 7 = TX complete, bits 14/24 = RX data (libpp wDev_ProcessFiq)
                     pub events: u32, pub pwr_events: u32,
                     /// per-queue completion bitmap (0xca8 bits 10:0, cleared via 0xca4)
                     pub txq_complete: u32, pub txq_error: u32,
                     pub tx_pending: Vec<(u8, u32)>, pub tx_frames: u64,
                     /// RX descriptor ring: base written by the driver (0x088), the descriptor the hardware fills next, the last one filled
                     pub rx_base: u32, pub rx_next: u32, pub rx_last: u32, pub rx_frames: u64, pub rx_dropped: u64,
                     pub ap: Option<crate::wifi::VirtualAp>, pub eth_tx: Vec<Vec<u8>>, pub eth_rx: Vec<Vec<u8>>, pub last_rx_us: u64, pub net_polled_us: u64, pub last_rx_desc: u32, pub net: Option<crate::net::VirtualNet> }
impl Default for WifiMac { fn default() -> Self { Self::new() } }

impl WifiMac {
    pub fn new() -> Self { WifiMac { ram: RegRam::new(), ram2: RegRam::new(), log: false, tsf_offset: 0, tsf_latched: 0, now_cycles: 0, rx_base: 0, rx_next: 0, rx_last: 0, rx_frames: 0, rx_dropped: 0, ap: None, eth_tx: Vec::new(), eth_rx: Vec::new(), last_rx_us: 0, net_polled_us: 0, last_rx_desc: 0, net: None, events: 0, pwr_events: 0, txq_complete: 0, txq_error: 0, tx_pending: Vec::new(), tx_frames: 0 } }
    pub fn irq(&self) -> bool { self.events != 0 || self.pwr_events != 0 }
    /// TX queue n has its PLCP0 register at 0xd08 - 8n (hal_mac_txq_enable: (0x0c0067a1 - n) << 3).
    fn txq_of(off: u32) -> Option<u8> { if off <= 0xd08 && (0xd08 - off).is_multiple_of(8) && (0xd08 - off) / 8 < 16 { Some(((0xd08 - off) / 8) as u8) } else { None } }
    pub fn read(&mut self, block: u32, off: u32) -> u32 {
        let v = match (block, off) {
            (0x33, 0xd14) => self.ram.read(off) | 1,                 // hal_init: writes bit 1, waits for bit 0
            (0x33, 0xc3c) => self.events,
            (0x33, 0x088) => self.rx_base & 0xf_ffff, (0x33, 0x08c) => self.rx_next & 0xf_ffff, (0x33, 0x090) => self.rx_last,
            (0x33, 0xca8) => self.txq_error & 0x7ff,                 // txq state types 0/1 (errors/collisions)
            (0x33, 0xcb0) => self.txq_complete & 0xf,                    // txq state type 2: completed queues
            (0x35, 0x118) => self.pwr_events,
            (0x35, 0x18) => self.tsf_latched as u32,
            (0x35, 0x1c) => (self.tsf_latched >> 32) as u32,
            (0x35, 0x128) => self.ram2.read(off),
            (0x33, _) => self.ram.read(off),
            (_, _) => self.ram2.read(off),
        };
        if self.log { eprintln!("[wifi] rd {:#x}+{:#05x} -> {:#010x}", block, off, v); }
        v
    }
    pub fn write(&mut self, block: u32, off: u32, v: u32) {
        if self.log { eprintln!("[wifi] wr {:#x}+{:#05x} <- {:#010x}", block, off, v); }
        match (block, off) {
            (0x33, 0xc40) => { self.events &= !v; }
            (0x33, 0x088) => {
                // BASE_RX_DSCR: where the hardware restarts when the ring runs dry. Software rewrites it
                // every time it recycles descriptors, but that must NOT rewind the hardware's current
                // pointer — doing so re-delivers into descriptors the stack has already moved past.
                self.rx_base = DMA_ADDR_BASE | (v & 0xf_ffff);
                if self.rx_next == 0 { self.rx_next = self.rx_base; }
                self.ram.write(off, v);
            }
            (0x33, 0x084) => {
                // DSCR_RELOAD: software has appended recycled descriptors and asks the hardware to
                // re-read the chain.
                // Measured against the blob: rewinding here makes every second frame land in a
                // descriptor the stack has moved past, and it is recycled instead of indicated. The
                // hardware keeps its own pointer; base only matters once the ring has run dry.
                if v & 1 != 0 && self.rx_next == 0 { self.rx_next = self.rx_base; }
                self.ram.write(off, v & !1);
            }
            (0x35, 0x11c) => { self.pwr_events &= !v; }
            (0x35, 0x0c) => {
                let now = (self.now_cycles / (CPU_HZ / 1_000_000)) as i64;
                if v & 3 != 0 { self.tsf_latched = (now + self.tsf_offset) as u64; }                              // latch
                if v & (1 << 4) != 0 { let set = (self.ram2.read(0x10) as u64) | ((self.ram2.read(0x14) as u64) << 32); self.tsf_offset = set as i64 - now; }   // load
                self.ram2.write(off, v);
            }
            (0x33, 0xca4) => { self.txq_error &= !(v & 0x7ff); }
            (0x33, 0xcac) => { self.txq_complete &= !(v & 0xf); }
            (0x33, o) if Self::txq_of(o).is_some() => {                                   // MAC_TX_PLCP0[queue]
                self.ram.write(off, v);
                if v & (1 << 31) != 0 { let q = Self::txq_of(o).unwrap(); self.tx_pending.push((q, DMA_ADDR_BASE | (v & 0xf_ffff))); }
            }
            (0x33, _) => self.ram.write(off, v),
            (_, _) => self.ram2.write(off, v),
        }
    }
    /// Hardware finished sending the frame in `queue`.
    pub fn tx_done(&mut self, queue: u8) {
        self.txq_complete |= 1 << queue; self.events |= 1 << 7; self.tx_frames += 1;
        let o = 0xd08 - 8 * queue as u32; let v = self.ram.read(o); self.ram.write(o, v & !(3 << 30));
        // result word (hal_mac_get_txq_pmd): bits 15:12 = status code, 0 = success (3 would trap the blob)
        let r = 0x320 - 76 * queue as u32; let w = self.ram2.read(r); self.ram2.write(r, w & !(0xf << 12));
    }
}

// ------------------------------------------------------------------ PCNT (pulse counter)
/// Four units, two channels each: a signal input counts on rising/falling edges (mode 0 ignore,
/// 1 increment, 2 decrement) and a control input modifies that (hctrl/lctrl mode 0 keep, 1 invert,
/// 2 disable). Inputs arrive through the GPIO matrix (signals 33 + 4*unit .. 36 + 4*unit).
/// Counters are 16-bit signed; high/low limits, thresholds and zero crossings raise the unit's interrupt.
pub struct Pcnt { pub conf: [[u32; 3]; 4], pub cnt: [i16; 4], pub status: [u32; 4], pub int_raw: u32, pub int_ena: u32, pub ctrl: u32, ram: RegRam, pub events: u64 }
impl Default for Pcnt { fn default() -> Self { Self::new() } }

impl Pcnt {
    pub fn new() -> Self { Pcnt { conf: [[0; 3]; 4], cnt: [0; 4], status: [0; 4], int_raw: 0, int_ena: 0, ctrl: 0, ram: RegRam::new(), events: 0 } }
    pub fn irq(&self) -> bool { self.int_raw & self.int_ena != 0 }
    pub fn read(&self, off: u32) -> u32 {
        match off {
            0x00..=0x2c => { let u = (off / 12) as usize; self.conf[u][((off % 12) / 4) as usize] }
            0x30..=0x3c => self.cnt[((off - 0x30) / 4) as usize] as u16 as u32,
            0x40 => self.int_raw, 0x44 => self.int_raw & self.int_ena, 0x48 => self.int_ena,
            0x50..=0x5c => self.status[((off - 0x50) / 4) as usize],
            0x60 => self.ctrl, 0xfc => 0x1912_0400,
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        match off {
            0x00..=0x2c => { let u = (off / 12) as usize; self.conf[u][((off % 12) / 4) as usize] = v; }
            0x48 => self.int_ena = v, 0x4c => self.int_raw &= !v,
            0x60 => { self.ctrl = v; for u in 0..4 { if v & (1 << (2 * u)) != 0 { self.cnt[u] = 0; } } }
            _ => self.ram.write(off, v),
        }
    }
    /// A GPIO input changed: `sig(idx)` gives the level of matrix input signal `idx` (None = not routed).
    pub fn gpio_edge(&mut self, pin: u8, level: bool, sig: &dyn Fn(u32) -> Option<(u8, bool)>) {
        for u in 0..4 {
            if self.ctrl & (1 << (2 * u)) != 0 || self.ctrl & (1 << (2 * u + 1)) != 0 { continue; }   // reset held / paused
            let conf0 = self.conf[u][0];
            for ch in 0..2u32 {
                let Some((sp, _)) = sig(33 + 4 * u as u32 + ch) else { continue };
                if sp != pin { continue; }
                let sh = 16 + 8 * ch;
                let mode = if level { (conf0 >> (sh + 2)) & 3 } else { (conf0 >> sh) & 3 };          // pos_mode / neg_mode
                let mut delta: i32 = match mode { 1 => 1, 2 => -1, _ => 0 };
                if delta != 0 {
                    let ctrl_level = sig(35 + 4 * u as u32 + ch).is_none_or(|(_, l)| l);
                    let cm = if ctrl_level { (conf0 >> (sh + 4)) & 3 } else { (conf0 >> (sh + 6)) & 3 };   // hctrl / lctrl
                    match cm { 1 => delta = -delta, 2 => delta = 0, _ => {} }
                }
                if delta != 0 { self.count(u, delta); }
            }
        }
    }
    fn count(&mut self, u: usize, delta: i32) {
        let conf0 = self.conf[u][0]; let conf1 = self.conf[u][1]; let conf2 = self.conf[u][2];
        let old = self.cnt[u] as i32; let mut new = old + delta;
        let mut ev = 0u32;
        if conf0 & (1 << 12) != 0 && new >= (conf2 & 0xffff) as i16 as i32 { ev |= 1 << 5; new = 0; }         // h_lim
        if conf0 & (1 << 13) != 0 && new <= (conf2 >> 16) as i16 as i32 { ev |= 1 << 4; new = 0; }             // l_lim
        if conf0 & (1 << 14) != 0 && new == (conf1 & 0xffff) as i16 as i32 { ev |= 1 << 3; }                   // thres0
        if conf0 & (1 << 15) != 0 && new == (conf1 >> 16) as i16 as i32 { ev |= 1 << 2; }                      // thres1
        if conf0 & (1 << 11) != 0 && new == 0 && old != 0 { ev |= if delta > 0 { 1 } else { 2 }; }             // zero (mode: 1 from negative, 2 from positive)
        self.cnt[u] = new as i16; self.events += 1;
        if ev != 0 { self.status[u] = ev; self.int_raw |= 1 << u; }
    }
}

// ------------------------------------------------------------------ LCD_CAM (camera side)
/// The camera engine of LCD_CAM: once started it pulls one frame per sensor period through the GDMA
/// channel bound to trigger 5 (CAM). Only the register semantics the DVP driver needs are modelled.
pub struct LcdCam { pub ram: RegRam, pub cam_ctrl: u32, pub cam_ctrl1: u32, pub int_raw: u32, pub int_ena: u32, pub running: bool,
                    pub frame_cycles: u64, pub acc: u64, pub frames: u64, pub dropped: u64,
                    // LCD side (RGB / DPI mode): the panel is refreshed from a GDMA out-channel on trigger 5
                    pub lcd_clock: u32, pub lcd_user: u32, pub lcd_ctrl: u32, pub lcd_ctrl1: u32, pub lcd_acc: u64, pub lcd_frames: u64, pub lcd_line: Vec<u8>, pub lcd_fifo: std::collections::VecDeque<u8>, pub lcd_log: bool,
                    // LCD side, i8080 mode with LCD_ALWAYS_OUT_EN: one bus word per PCLK for as long as the
                    // GDMA out-channel on trigger 5 feeds it (a HUB75 panel's looping descriptor chain).
                    // `i80_txn` counts the words of the current transaction (LCD_START to TRANS_DONE).
                    pub i80_frac: u64, pub i80_pending: u64, pub i80_words: u64, pub i80_txn: u64, pub i80_buf: Vec<u8> }
impl Default for LcdCam { fn default() -> Self { Self::new() } }

impl LcdCam {
    pub fn new() -> Self { LcdCam { ram: RegRam::new(), cam_ctrl: 0, cam_ctrl1: 0, int_raw: 0, int_ena: 0, running: false, frame_cycles: CPU_HZ / 10, acc: 0, frames: 0, dropped: 0,
                                    lcd_clock: 0, lcd_user: 0, lcd_ctrl: 0, lcd_ctrl1: 0, lcd_acc: 0, lcd_frames: 0, lcd_line: Vec::new(), lcd_fifo: std::collections::VecDeque::new(), lcd_log: false,
                                    i80_frac: 0, i80_pending: 0, i80_words: 0, i80_txn: 0, i80_buf: Vec::new() } }
    pub fn irq(&self) -> bool { self.int_raw & self.int_ena != 0 }
    /// LCD RGB mode running: LCD_START (USER bit 27) with LCD_RGB_MODE_EN (CTRL bit 31).
    pub fn lcd_running(&self) -> bool { self.lcd_user & (1 << 27) != 0 && self.lcd_ctrl & (1 << 31) != 0 }
    /// LCD i8080 mode running: LCD_START with LCD_RGB_MODE_EN clear.
    pub fn lcd_i8080_running(&self) -> bool { self.lcd_user & (1 << 27) != 0 && self.lcd_ctrl & (1 << 31) == 0 }
    /// Bytes per i8080 bus word: LCD_2BYTE_EN (USER bit 23) selects a 16-bit bus.
    pub fn lcd_bus_bytes(&self) -> usize { if self.lcd_user & (1 << 23) != 0 { 2 } else { 1 } }
    /// PCLK cycles of the phases before DOUT: LCD_CMD (bit 26) is 1 cycle, 2 with LCD_CMD_2_CYCLE_EN
    /// (bit 31); LCD_DUMMY (bit 25) is LCD_DUMMY_CYCLELEN (bits 29..30) + 1 (lcd_cam_struct.h, LCD_USER).
    pub fn lcd_preamble_cycles(&self) -> u64 {
        let u = self.lcd_user;
        (if u & (1 << 26) != 0 { 1 + u64::from(u >> 31) } else { 0 }) + if u & (1 << 25) != 0 { u64::from((u >> 29) & 3) + 1 } else { 0 }
    }
    /// The i8080 transaction is over: LCD_TRANS_DONE (LC_DMA_INT_RAW bit 1) rises and LCD_START clears.
    /// TRANS_DONE is what IDF waits on: v4.4.7 esp_lcd_panel_io_i80.c busy-waits for it after a
    /// dummy-only start in lcd_periph_trigger_quick_trans_done_event() and after each tx_param, and
    /// its ISR moves the i80 queue on it (lcd_ll.h: LCD_LL_EVENT_TRANS_DONE = 1 << 1). LCD_START
    /// clearing itself is inferred from drivers that poll it, `while (LCD_CAM.lcd_user.lcd_start);`
    /// in ESP32-HUB75-MatrixPanel-DMA 3.0.14 gdma_lcd_parallel16.cpp:280 and the Adafruit_Protomatter
    /// comment it carries ("The LCD peripheral stops transmitting at the end of the DMA xfer"), not
    /// read in the TRM (not checked). Returns whether the LCD_CAM interrupt line may have changed.
    pub fn i80_trans_done(&mut self) -> bool {
        self.lcd_user &= !(1 << 27); self.i80_pending = 0; self.i80_frac = 0;
        self.int_raw |= 1 << 1; self.int_ena & (1 << 1) != 0
    }
    /// The integer divider N of LCD_CLK. DIV_NUM holds N except at the ends of its 2..=256 range:
    /// 0 is 256 and 1 is 2 (ESP32-S3 TRM §29.3.3.1 "LCD Clock", Register 29.1; IDF lcd_ll.h
    /// lcd_ll_set_group_clock_coeff writes 0 for LCD_LL_CLK_FRAC_DIV_N_MAX = 256). The same mapping
    /// as hub75::timing::lcd_pclk_hz; both PCLK paths below go through this one helper.
    pub fn lcd_div_num(clock: u32) -> f64 { match (clock >> 9) & 0xff { 0 => 256.0, 1 => 2.0, v => v as f64 } }
    /// The pixel clock in Hz: source / (DIV_NUM + DIV_B/DIV_A), then / (CLKCNT_N + 1) unless
    /// CLK_EQU_SYSCLK (TRM, LCD_CAM clock). The HUB75 driver sets PLL_F160M, DIV_NUM 16 and
    /// CLK_EQU_SYSCLK: 10 MHz (gdma_lcd_parallel16.cpp).
    pub fn lcd_pclk_hz(&self) -> u64 {
        let src = match (self.lcd_clock >> 29) & 3 { 1 => 40_000_000f64, 2 => 240_000_000.0, _ => 160_000_000.0 };
        let div_num = Self::lcd_div_num(self.lcd_clock); let div_b = ((self.lcd_clock >> 17) & 0x3f) as f64; let div_a = ((self.lcd_clock >> 23) & 0x3f) as f64;
        let lcd_clk = src / (div_num + if div_a > 0.0 { div_b / div_a } else { 0.0 });
        let n = if self.lcd_clock & (1 << 6) != 0 { 1.0 } else { (self.lcd_clock & 0x3f) as f64 + 1.0 };
        (lcd_clk / n).max(1.0) as u64
    }
    /// (active width, active height, bytes per pixel, CPU cycles per frame) from the timing registers.
    pub fn lcd_geometry(&self) -> (u32, u32, u32, u64) {
        // the registers hold (value - 1): lcd_ll_set_horizontal/vertical_timing
        let ha = ((self.lcd_ctrl1 >> 8) & 0xfff) + 1; let ht = ((self.lcd_ctrl1 >> 20) & 0xfff) + 1;
        let va = ((self.lcd_ctrl >> 11) & 0x3ff) + 1; let vt = ((self.lcd_ctrl >> 21) & 0x3ff) + 1;
        let bpp = if self.lcd_user & (1 << 23) != 0 { 2 } else { 1 };
        // lcd_clk = src / (div_num + div_b/div_a); pclk = lcd_clk / (clkcnt_n + 1) unless CLK_EQU_SYSCLK
        let src = match (self.lcd_clock >> 29) & 3 { 1 => 40_000_000f64, 2 => 240_000_000.0, _ => 160_000_000.0 };
        let div_num = Self::lcd_div_num(self.lcd_clock); let div_b = ((self.lcd_clock >> 17) & 0x3f) as f64; let div_a = ((self.lcd_clock >> 23) & 0x3f) as f64;
        let lcd_clk = src / (div_num + if div_a > 0.0 { div_b / div_a } else { 0.0 });
        let n = if self.lcd_clock & (1 << 6) != 0 { 1.0 } else { (self.lcd_clock & 0x3f) as f64 + 1.0 };
        let pclk = (lcd_clk / n).max(1_000_000.0) as u64;
        let frame_px = (ht as u64) * (vt as u64);
        (ha, va, bpp, frame_px * CPU_HZ / pclk)
    }
    pub fn read(&self, off: u32) -> u32 {
        match off { 0x00 => self.lcd_clock, 0x04 => self.cam_ctrl, 0x08 => self.cam_ctrl1, 0x14 => self.lcd_user & !((1 << 20) | (1 << 28)), 0x1c => self.lcd_ctrl, 0x20 => self.lcd_ctrl1,
                    0x64 => self.int_ena, 0x68 => self.int_raw, 0x6c => self.int_raw & self.int_ena, _ => self.ram.read(off) }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        match off {
            0x00 => self.lcd_clock = v,
            0x14 => { let (was, was_i80) = (self.lcd_running(), self.lcd_i8080_running()); self.lcd_user = v;
                      // LCD_RESET: nothing collected before it streams out afterwards (the i8080 words too)
                      if v & (1 << 28) != 0 { self.lcd_line.clear(); self.lcd_fifo.clear(); self.lcd_acc = 0; self.i80_pending = 0; self.i80_frac = 0; self.i80_txn = 0; self.i80_buf.clear(); }
                      if !was && self.lcd_running() { self.lcd_line.clear(); self.lcd_acc = 0; }
                      if !was_i80 && self.lcd_i8080_running() { self.i80_pending = 0; self.i80_frac = 0; self.i80_txn = 0; }   // a new i8080 transaction
                      if self.lcd_log { eprintln!("[lcd] USER <- {:#010x} (start {} reset {} update {})", v, v >> 27 & 1, v >> 28 & 1, v >> 20 & 1); } }
            0x18 => { if v & (1 << 27) != 0 { self.lcd_fifo.clear(); if self.lcd_log { eprintln!("[lcd] AFIFO reset"); } } self.ram.write(off, v); }   // LCD_MISC.AFIFO_RESET
            0x1c => self.lcd_ctrl = v, 0x20 => self.lcd_ctrl1 = v,
            0x04 => { self.cam_ctrl = v & !(1 << 4); }                                                                          // CAM_UPDATE (self-clearing)
            0x08 => { self.cam_ctrl1 = v & !(3 << 30); self.running = v & (1 << 29) != 0; if v & (1 << 30) != 0 { self.acc = 0; } }   // CAM_START / CAM_RESET
            0x64 => self.int_ena = v, 0x70 => self.int_raw &= !v,
            _ => self.ram.write(off, v),
        }
    }
    /// True when a new frame is due (advances the frame clock while streaming).
    pub fn frame_due(&mut self, cycles: u64) -> bool { if !self.running { self.acc = 0; return false; } self.acc += cycles; if self.acc >= self.frame_cycles { self.acc -= self.frame_cycles; true } else { false } }
}

// ------------------------------------------------------------------ EXTMEM (cache controller; MMU table lives in the bus)
pub struct Extmem { pub ram: RegRam }
impl Default for Extmem { fn default() -> Self { Self::new() } }

impl Extmem {
    pub fn new() -> Self { Extmem { ram: RegRam::new() } }
    pub fn read(&self, off: u32) -> u32 {
        let v = self.ram.read(off);
        match off {
            0x28 => v | (1 << 3),                 // DCACHE_SYNC_CTRL: SYNC_DONE
            0x88 => v | (1 << 1),                 // ICACHE_SYNC_CTRL: SYNC_DONE
            0x40 | 0x94 => v | (1 << 1),          // *CACHE_PRELOAD_CTRL: PRELOAD_DONE
            0x4c | 0xa0 => v | (1 << 3),          // *CACHE_AUTOLOAD_CTRL: AUTOLOAD_DONE
            0x34 => v | (1 << 1),                 // DCACHE_OCCUPY_CTRL: OCCUPY_DONE
            0x150 | 0x154 => if v & 1 != 0 { v | (1 << 2) } else { v & !(1 << 2) },   // *CACHE_FREEZE: FREEZE_DONE follows FREEZE_ENA
            0x1c | 0x7c => v | (1 << 2),      // *CACHE_LOCK_CTRL: 0x1cONE
            0x130 => 0x1001,                      // CACHE_STATE: icache/dcache idle
            0x3fc => 0x2101070,
            _ => v,
        }
    }
    pub fn write(&mut self, off: u32, v: u32) { self.ram.write(off, v); }
}

// ------------------------------------------------------------------ WDEV (radio) block: only the hardware RNG register matters to us
pub struct Wdev { state: u64, ram: RegRam }
impl Default for Wdev { fn default() -> Self { Self::new() } }

impl Wdev {
    pub fn new() -> Self { Wdev { state: 0x9E37_79B9_7F4A_7C15, ram: RegRam::new() } }
    pub fn read(&mut self, off: u32) -> u32 {
        match off {
            0x7c => { let mut x = self.state; x ^= x << 13; x ^= x >> 7; x ^= x << 17; self.state = x; (x >> 16) as u32 }   // WDEV_RND_REG (xorshift64)
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) { self.ram.write(off, v); }
}

// ------------------------------------------------------------------ I2C_MST: analog "regi2c" master (PLL / SAR ADC trim registers)
pub struct I2cMst { pub ram: RegRam, pub ana: std::collections::HashMap<u32, u8> }
impl Default for I2cMst { fn default() -> Self { Self::new() } }

impl I2cMst {
    pub fn new() -> Self { I2cMst { ram: RegRam::new(), ana: Default::default() } }
    pub fn read(&mut self, off: u32) -> u32 {
        match off {
            0x0 => {   // I2C0_CTRL: [7:0] slave, [15:8] reg, [23:16] data, [24] write, [25] busy
                let c = self.ram.read(0);
                if c & (1 << 24) == 0 { let key = c & 0xffff; let d = *self.ana.get(&key).unwrap_or(&0) as u32; (c & !(0xff << 16) & !(1 << 25)) | (d << 16) } else { c & !(1 << 25) }
            }
            // analog-block handshakes (BBPLL cal, pkdet, txdc/rxdc comparators...): the blob writes a start bit and
            // polls a done bit in 26:24; comparator sign bits 31:30 read as 0 — enough for its search loops to run
            0x40..=0x5c => (self.ram.read(off) & 0x3fff_ffff) | (7 << 24),
            _ => self.ram.read(off),
        }
    }
    pub fn write(&mut self, off: u32, v: u32) {
        if off == 0 && v & (1 << 24) != 0 { self.ana.insert(v & 0xffff, (v >> 16) as u8); }
        self.ram.write(off, v);
    }
}


// ------------------------------------------------------------------ S3-only devices as `Device`
impl Device for IntMatrix {
    fn read(&mut self, off: u32) -> u32 { IntMatrix::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { IntMatrix::write(self, off, v); WriteEffect::INTMAP }
}
/// The MAC spans blocks 0x33..0x35; the table mounts it three times with `delta` = block index << 12.
impl Device for WifiMac {
    fn read(&mut self, off: u32) -> u32 { WifiMac::read(self, 0x33 + (off >> 12), off & 0xfff) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { WifiMac::write(self, 0x33 + (off >> 12), off & 0xfff, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { self.irq() as u64 }
    fn debug(&mut self, on: bool) { self.log = on; }
}
impl Device for Pcnt {
    fn read(&mut self, off: u32) -> u32 { Pcnt::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Pcnt::write(self, off, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { self.irq() as u64 }
}
impl Device for LcdCam {
    fn read(&mut self, off: u32) -> u32 { LcdCam::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { LcdCam::write(self, off, v); WriteEffect::NONE }
    fn irq_sources(&self) -> u64 { self.irq() as u64 }
    fn debug(&mut self, on: bool) { self.lcd_log = on; }
}
impl Device for Extmem {
    fn read(&mut self, off: u32) -> u32 { Extmem::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Extmem::write(self, off, v); WriteEffect::NONE }
}
impl Device for Wdev {
    fn read(&mut self, off: u32) -> u32 { Wdev::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { Wdev::write(self, off, v); WriteEffect::NONE }
}
impl Device for I2cMst {
    fn read(&mut self, off: u32) -> u32 { I2cMst::read(self, off) }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect { I2cMst::write(self, off, v); WriteEffect::NONE }
}
/// The FE (RF front end) block is otherwise unmodelled; the one bit the WiFi blob polls is the
/// "IQ estimation done" flag at +0x174, set once a virtual AP exists (`pre_access` keeps it current).
pub struct FeIq { word: u32, pub done: bool }
impl Device for FeIq {
    fn read(&mut self, _off: u32) -> u32 { self.word | if self.done { 1 << 16 } else { 0 } }
    fn write(&mut self, _off: u32, v: u32) -> WriteEffect { self.word = v; WriteEffect::NONE }
}

/// SD/MMC host (DesignWare, soc/esp32s3/register/soc/sdmmc_struct.h) with an empty card slot:
/// resets and clock updates complete at once, a command is sent and done, and a command that
/// expects a response times out (RINTSTS.RTO), as with no card in the socket. The IDF driver then
/// fails `sdmmc_card_init` with a timeout and the firmware carries on without a card, instead of
/// spinning forever in `sdmmc_host_reset` on reset bits no hardware clears.
///
/// The slot is empty but its card-detect switch is not wired, and the host does not know it is
/// empty: CDETECT (0x50) shows the card_detect_n inputs, active low, as the GPIO matrix routes them
/// (`cdetect`, kept current by `Peripherals::pre_access`). With no CD pin (SDMMC_SLOT_NO_CD, as
/// SD_MMC.setPins(CLK, CMD, D0) leaves it) IDF routes the input to GPIO_MATRIX_CONST_ZERO_INPUT,
/// "default to CD low (card present)" (IDF v4.4.7 driver/sdmmc_host.c:472-483). So commands go out
/// (sdmmc_host_start_command returns ESP_ERR_NOT_FOUND only on a set CDETECT bit, :264), time out,
/// and card init fails in sdmmc_init_ocr with ESP_ERR_TIMEOUT (0x107), as on hardware.
///
/// A response timeout reaches the CPU as two events, RTO and then CMD_DONE: IDF's process_events
/// takes an RTO in SENDING_CMD and then waits "for the CMD_DONE interrupt" (v4.4.7
/// driver/sdmmc_transaction.c), and an S3 whose card does not answer logs
/// "process_command_response: error 0x107  (status=00000100)", RTO alone (esp-idf issue #12986).
/// Given both in one event, IDF leaves CMD_DONE unhandled and sits out each command's 1 s event
/// timeout. So CMD_DONE (`cmd_done_due`) rises on the status read after the one that first sees RTO.
///
/// With a card in the slot (`card`, `--sd FILE`) a command gets the card's answer in RESP0..3 and CMD_DONE. Data
/// goes through the internal DMA as IDF's driver sets it up (sdmmc_host_dma_prepare before the command: DBADDR,
/// BYTCNT, PLDMND): the command leaves a transfer (`xfer`) which the SoC moves against its memory at once
/// (`WriteEffect::SD_DMA`), descriptor by descriptor while they are owned by the IDMAC; it clears that bit in each,
/// raises IDSTS RI or TI with NI when it has to wait for more of them (the driver fills four at a time and writes
/// PLDMND), and DATA_OVER when the last byte is through.
pub struct SdXfer { pub write: bool, pub lba: u64, pub data: Vec<u8>, pub done: usize, pub total: usize, pub desc: u32 }
pub struct Sdmmc { pub ram: RegRam, pub rintsts: u32, pub cmds: u64, pub cdetect: u32, pub cmd_done_due: bool,
                   pub card: Option<esp_periph::sdcard::SdCard>, pub resp: [u32; 4], pub idsts: u32, pub xfer: Option<SdXfer> }
impl Sdmmc {
    pub fn new() -> Self { Sdmmc { ram: RegRam::new(), rintsts: 0, cmds: 0, cdetect: 0, cmd_done_due: false, card: None, resp: [0; 4], idsts: 0, xfer: None } }
    /// A read of MINTSTS or RINTSTS: the value it saw goes back, then a CMD_DONE due behind an RTO rises.
    fn status_read(&mut self, v: u32) -> u32 { if self.cmd_done_due { self.cmd_done_due = false; self.rintsts |= 1 << 2; } v }
    fn int_on(&self) -> bool { self.ram.read(0x00) & (1 << 4) != 0 }               // CTRL.int_enable
    pub fn irq(&self) -> bool { self.int_on() && (self.rintsts & self.ram.read(0x24) != 0 || self.idsts & self.ram.read(0x90) != 0) }   // RINTSTS & INTMASK, IDSTS & IDINTEN
    /// A command for the card in the slot. True: data is to be moved.
    fn to_card(&mut self, v: u32) -> bool {
        let Some(card) = &mut self.card else { return false };
        let (reply, phase) = card.command((v & 0x3f) as u8, self.ram.read(0x28), self.ram.read(0x20) as usize);
        let Some(resp) = reply else {
            if v & (1 << 6) != 0 { self.rintsts |= 1 << 8; self.cmd_done_due = true; } else { self.rintsts |= 1 << 2; }
            return false;
        };
        self.resp = resp;
        self.rintsts |= 1 << 2;                                    // cmd_done
        if v & (1 << 9) == 0 { return false; }                     // no data expected
        use esp_periph::sdcard::Phase;
        let (write, desc) = (v & (1 << 10) != 0, self.ram.read(0x88));
        self.xfer = match phase {
            Phase::Read(data) if !write => Some(SdXfer { write, lba: 0, total: data.len().min(self.ram.read(0x20) as usize), data, done: 0, desc }),
            Phase::Write { lba, bytes } if write => Some(SdXfer { write, lba, data: Vec::with_capacity(bytes), done: 0, total: bytes, desc }),
            _ => { self.rintsts |= 1 << 9; None }                  // the card sends or takes nothing: data read timeout
        };
        self.xfer.is_some()
    }
}
impl Default for Sdmmc { fn default() -> Self { Self::new() } }
impl Device for Sdmmc {
    fn read(&mut self, off: u32) -> u32 {
        match off {
            0x00 => self.ram.read(0x00) & !0x7,                    // CTRL: controller/fifo/dma reset done
            0x2c => self.ram.read(0x2c) & !(1 << 31),             // CMD: start_command taken
            0x30..=0x3c => self.resp[((off - 0x30) / 4) as usize], // RESP0..3
            0x40 => { let v = if self.int_on() { self.rintsts & self.ram.read(0x24) } else { 0 }; self.status_read(v) }   // MINTSTS
            0x44 => self.status_read(self.rintsts),                // RINTSTS
            0x48 => 1 << 2,                                        // STATUS: FIFO empty, FSMs idle, no card on DAT3
            0x50 => self.cdetect,                                  // CDETECT, active low, from the GPIO matrix
            0x80 => self.ram.read(0x80) & !1,                      // BMOD: IDMAC software reset done
            0x8c => self.idsts,                                    // IDSTS
            _ => self.ram.read(off),
        }
    }
    fn write(&mut self, off: u32, v: u32) -> WriteEffect {
        match off {
            0x44 => self.rintsts &= !v,                            // write 1 to clear
            0x8c => self.idsts &= !v,                              // write 1 to clear
            0x84 if self.xfer.is_some() => return WriteEffect::SD_DMA,   // PLDMND: more descriptors are ready
            0x2c => {
                self.ram.write(0x2c, v);
                if v & (1 << 31) != 0 && v & (1 << 21) == 0 {     // start_command, not update_clk_reg
                    self.cmds += 1;
                    if self.card.is_some() { return if self.to_card(v) { WriteEffect::SD_DMA } else { WriteEffect::NONE }; }
                    if v & (1 << 6) != 0 { self.rintsts |= 1 << 8; self.cmd_done_due = true; }   // response_expect: RTO, then cmd_done
                    else { self.rintsts |= 1 << 2; }               // cmd_done
                }
            }
            _ => self.ram.write(off, v),
        }
        WriteEffect::NONE
    }
    fn irq_sources(&self) -> u64 { self.irq() as u64 }
}

// ------------------------------------------------------------------ all together
pub struct Peripherals {
    pub usb: UsbSerialJtag,
    pub uart: [Uart; 3],
    pub systimer: Systimer,
    pub timg: [TimerGroup; 2],
    pub intmatrix: IntMatrix,
    pub gpio: Gpio,
    pub rtc: RtcCntl,
    pub efuse: Efuse,
    pub system: SystemRegs,
    pub extmem: Extmem,
    pub spi0: SpiMem,
    pub spi1: SpiMem,
    pub i2c: [crate::i2c::I2c; 2],
    pub lcd_cam: LcdCam,
    pub sdmmc: Sdmmc,
    pub spi2: GpSpi,
    pub pcnt: Pcnt,
    pub wifi: WifiMac,
    pub fe: FeIq,
    pub aes: Aes,
    pub rsa: Rsa,
    pub sha: Sha,
    pub wdev: Wdev,
    pub i2c_mst: I2cMst,
    pub gdma: Gdma,
    pub i2s0: I2s,
    pub i2s1: I2s,
    pub rmt: Rmt,
    pub io_mux: RegRam,
    /// register RAM behind unmodelled blocks, first-touch logging, pc attribution
    pub misc: Misc,
    /// experiment hook: ESP_EMU_FAKE_READ=addr:or[:and],... applied to register reads
    pub fake_reads: HashMap<u32, (u32, u32)>,
    clock: ClockTree<4>,
    pub spi_exec: bool,       // SPI1 command pending execution against the flash array
    pub sd_dma: bool,         // the SD/MMC host has a transfer to move
    last_status: [u32; 4],
    pub intmatrix_dirty: bool,
    /// The chip is on its way out of reset through the ROM (`SocBus::rom_boot`): flash boot
    /// protection may run. Code the emulator places and enters itself never boots.
    pub rom_boot: bool,
}

// Every peripheral, where it sits, and its interrupt source numbers. Entries for one block are
// tried in order: a range-limited entry goes before the full-block one behind it.
device_set! { Peripherals; clock: (clock) CPU_HZ, [(ClockDomain::Systimer, 15), (ClockDomain::Apb, 3), (ClockDomain::RtcSlow, 1600), (ClockDomain::Cpu, 1)];
    0x00 "UART0" (uart[0]) => [SRC_UART0];
    0x10 "UART1" (uart[1]) => [SRC_UART1];
    0x2e "UART2" (uart[2]) => [];
    0x38 "USB_SERIAL_JTAG" (usb) => [SRC_USB_SERIAL_JTAG];
    0x23 "SYSTIMER" (systimer) => [SRC_SYSTIMER_T0, SRC_SYSTIMER_T1, SRC_SYSTIMER_T2];
    0x1f "TIMG0" (timg[0]) => [SRC_TG0_T0, SRC_TG0_T1, SRC_TG0_WDT];
    0x20 "TIMG1" (timg[1]) => [SRC_TG1_T0, SRC_TG1_T1, SRC_TG1_WDT];
    0xc2 "INTERRUPT" (intmatrix) => [];
    0x04 "GPIO" (gpio) => [SRC_GPIO];
    0x08 "RTC" (rtc) => [];
    0x07 "EFUSE" (efuse) => [];
    0xc0 "SYSTEM" (system) => [SRC_FROM_CPU0, SRC_FROM_CPU0 + 1, SRC_FROM_CPU0 + 2, SRC_FROM_CPU0 + 3];
    0xc4 "EXTMEM" (extmem) => [];
    0x09 "IO_MUX" (io_mux) => [];
    0x02 "SPI1" (spi1) => [];
    0x03 "SPI0" (spi0) => [];
    0x3b "SHA" (sha) => [];
    0x0e "I2C_MST" (i2c_mst) => [];
    0x3f "GDMA" (gdma) => [SRC_DMA_OUT_CH0, SRC_DMA_OUT_CH0 + 1, SRC_DMA_OUT_CH0 + 2, SRC_DMA_OUT_CH0 + 3, SRC_DMA_OUT_CH0 + 4,
                           SRC_DMA_IN_CH0, SRC_DMA_IN_CH0 + 1, SRC_DMA_IN_CH0 + 2, SRC_DMA_IN_CH0 + 3, SRC_DMA_IN_CH0 + 4];
    0x0f "I2S0" (i2s0) => [SRC_I2S0];
    0x2d "I2S1" (i2s1) => [SRC_I2S1];
    0x16 "RMT" (rmt) => [SRC_RMT];
    0x13 "I2C0" (i2c[0]) => [SRC_I2C0];
    0x27 "I2C1" (i2c[1]) => [SRC_I2C1];
    0x41 "LCD_CAM" (lcd_cam) => [SRC_LCD_CAM];
    0x28 "SDMMC" (sdmmc) => [SRC_SDIO_HOST];
    0x24 "SPI2" (spi2) => [SRC_SPI2];
    0x17 "PCNT" (pcnt) => [SRC_PCNT];
    0x33 "WIFI_MAC" (wifi) => [SRC_WIFI_MAC];
    0x34 "WIFI_MAC" alias (wifi) delta 0x1000 => [];
    // block 0x35 is the MAC's third block for a few registers (TSF, interrupts) and WDEV otherwise
    0x35 "WIFI_MAC" alias (wifi) delta 0x2000 @ 0x0c..=0x1f => [];
    0x35 "WIFI_MAC" alias (wifi) delta 0x2000 @ 0x118..=0x11f => [];
    0x35 "WIFI_MAC" alias (wifi) delta 0x2000 @ 0x128..=0x12b => [];
    0x35 "WDEV" (wdev) => [];
    0x3a "AES" (aes) => [SRC_AES];
    0x3c "RSA" (rsa) => [SRC_RSA];
    0x06 "FE" (fe) @ 0x174..=0x177 => [];
}

impl DeviceSet for Peripherals {
    const BASE: u32 = PERIPH_BASE;
    fn block_name(block: u32) -> &'static str { Peripherals::block_name(block) }
    fn misc(&self) -> &Misc { &self.misc }
    fn misc_mut(&mut self) -> &mut Misc { &mut self.misc }
    /// The registers whose value depends on another device.
    fn pre_access(&mut self, block: u32, _off: u32, write: bool) {
        match block {
            0xc2 if !write => self.intmatrix.status = self.source_status(),   // INTERRUPT_*_STATUS reads the live sources
            0x35 => self.wifi.now_cycles = self.clock.cycles(),               // TSF timestamps
            // IQ estimation is a calibration of the radio itself: silicon completes it with no AP in
            // range too (a panel with no network configured still boots into its setup portal).
            0x06 => self.fe.done = true,
            0x28 if !write => self.sdmmc.cdetect = self.sd_card_detect_n(),              // SDMMC CDETECT
            _ => {}
        }
    }
}

impl Peripherals {
    pub fn new(mac: [u8; 6]) -> Self {
        Peripherals {
            usb: UsbSerialJtag::new(CPU_HZ), uart: [Uart::new(UartLayout::S3), Uart::new(UartLayout::S3), Uart::new(UartLayout::S3)], systimer: Systimer::new(),
            timg: [TimerGroup::new_s3(0), TimerGroup::new_s3(1)], intmatrix: IntMatrix::new(), gpio: Gpio::new(), rtc: RtcCntl::new(),
            efuse: Efuse::new(mac), system: SystemRegs::new(0x30), extmem: Extmem::new(), spi0: SpiMem::new(false), spi1: SpiMem::new(true),
            i2c: [crate::i2c::I2c::new(), crate::i2c::I2c::new()], lcd_cam: LcdCam::new(), sdmmc: Sdmmc::new(), spi2: GpSpi::new(), pcnt: Pcnt::new(), wifi: WifiMac::new(), fe: FeIq { word: 0, done: false },
            aes: Aes::new(), rsa: Rsa::new(), sha: Sha::new(), wdev: Wdev::new(), i2c_mst: I2cMst::new(), gdma: Gdma::new(), i2s0: I2s::new(CPU_HZ), i2s1: I2s::new(CPU_HZ), rmt: Rmt::new(CPU_HZ),
            io_mux: RegRam::new(), misc: Misc::new(), fake_reads: std::env::var("ESP_EMU_FAKE_READ").ok().map(|v| v.split(',').filter_map(|e| { let mut p = e.split(':'); let a = u32::from_str_radix(p.next()?.trim_start_matches("0x"), 16).ok()?; let o = u32::from_str_radix(p.next().unwrap_or("0").trim_start_matches("0x"), 16).ok()?; let m = u32::from_str_radix(p.next().unwrap_or("ffffffff").trim_start_matches("0x"), 16).ok()?; Some((a, (o, m))) }).collect()).unwrap_or_default(),
            clock: Self::new_clock(),
            spi_exec: false, sd_dma: false, last_status: [0; 4], intmatrix_dirty: false, rom_boot: false,
        }
    }

    pub fn block_name_pub(block: u32) -> String { Self::block_name(block).to_string() }

    /// The level GPIO-matrix input signal `sig` sees. FUNCn_IN_SEL_CFG holds the source in IN_SEL
    /// (bits 0..5): a pad, or GPIO_MATRIX_CONST_ONE_INPUT 0x38 / CONST_ZERO_INPUT 0x3C
    /// (soc/esp32s3/include/soc/gpio_pins.h); IN_INV_SEL (bit 6) inverts. The ROM's gpio_matrix_in
    /// (0x40050014) writes `gpio | inv << 6 | 0x80`, the 0x80 (SIG_IN_SEL) left out only for 0x3A,
    /// the IO_MUX bypass. IN_SEL is read here whatever SIG_IN_SEL says: the signals asked about have
    /// no IO_MUX pad (not checked for the bypass case).
    pub fn matrix_input(&self, sig: usize) -> bool {
        let sel = self.gpio.func_in_sel.get(sig).copied().unwrap_or(0x3c);
        let level = match sel & 0x3f { 0x38 => true, 0x3c => false, p if p < 49 => self.gpio.input >> p & 1 != 0, _ => false };
        level ^ (sel & 0x40 != 0)
    }
    /// SDMMC CDETECT: bit n is slot n's card_detect_n input, SDHOST_CARD_DETECT_N_1_IDX 194 and
    /// _N_2_IDX 195 (soc/esp32s3/include/soc/gpio_sig_map.h; sdmmc_periph.c binds them to slots 0, 1).
    pub fn sd_card_detect_n(&self) -> u32 { self.matrix_input(194) as u32 | (self.matrix_input(195) as u32) << 1 }
    fn block_name(block: u32) -> &'static str {
        match block {
            0x00 => "UART0", 0x02 => "SPI1", 0x03 => "SPI0", 0x04 => "GPIO", 0x05 => "FE2", 0x06 => "FE", 0x07 => "EFUSE", 0x08 => "RTC", 0x09 => "IO_MUX",
            0x0b => "HINF", 0x0c => "UHCI1", 0x0f => "I2S0", 0x10 => "UART1", 0x11 => "BT", 0x13 => "I2C0", 0x14 => "UHCI0", 0x15 => "SLCHOST", 0x16 => "RMT", 0x17 => "PCNT",
            0x18 => "SLC", 0x19 => "LEDC", 0x1c => "NRX", 0x1d => "BB", 0x1e => "PWM0", 0x1f => "TIMG0", 0x20 => "TIMG1", 0x21 => "RTC_SLOWMEM", 0x23 => "SYSTIMER",
            0x24 => "SPI2", 0x25 => "SPI3", 0x26 => "APB_CTRL", 0x27 => "I2C1", 0x28 => "SDMMC", 0x2a => "PERI_BACKUP", 0x2b => "TWAI", 0x2c => "PWM1", 0x2d => "I2S1", 0x2e => "UART2", 0x33 => "WIFI_MAC", 0x34 => "WIFI_MAC2", 0x35 => "WDEV", 0x0e => "I2C_MST",
            0x38 => "USB_SERIAL_JTAG", 0x39 => "USB_WRAP", 0x3a => "AES", 0x3b => "SHA", 0x3c => "RSA", 0x3d => "DS", 0x3e => "HMAC", 0x3f => "GDMA", 0x40 => "APB_SARADC", 0x41 => "LCD_CAM",
            0xc0 => "SYSTEM", 0xc1 => "SENSITIVE", 0xc2 => "INTERRUPT", 0xc4 => "EXTMEM", 0xc5 => "MMU", 0xce => "ASSIST_DEBUG", 0xcf => "ASSIST_DEBUG2", 0xd0 => "WCL",
            _ => "?",
        }
    }

    pub fn read32(&mut self, addr: u32) -> u32 {
        let mut v = mmio::read32(self, addr);
        if !self.fake_reads.is_empty() { if let Some(&(o, m)) = self.fake_reads.get(&addr) { v = (v & m) | o; } }
        v
    }

    pub fn write32(&mut self, addr: u32, v: u32) {
        let fx = mmio::write32(self, addr, v);
        if fx.contains(WriteEffect::SPI_EXEC) { self.spi_exec = true; }
        if fx.contains(WriteEffect::INTMAP) { self.intmatrix_dirty = true; }
        if fx.contains(WriteEffect::SD_DMA) { self.sd_dma = true; }
    }

    /// Returns the number of words applied.
    pub fn init_regs(&mut self, addr: u32, v: u32) -> bool {
        if !(PERIPH_BASE..PERIPH_END).contains(&addr) { return false; }
        let block = (addr - PERIPH_BASE) >> 12; let off = addr & 0xfff;
        match block {
            0x08 => self.rtc.ram.write(off, v),
            0xc0 => { if (0x30..=0x3c).contains(&off) { return false; } self.system.ram.write(off, v) }
            0xc4 => self.extmem.ram.write(off, v),
            0x09 => self.io_mux.write(off, v),
            0x02 => { if off == 0 || (0x58..=0x94).contains(&off) { return false; } self.spi1.regs.write(off, v) }
            0x03 => { if off == 0 { return false; } self.spi0.regs.write(off, v) }
            0x0e => self.i2c_mst.ram.write(off, v),
            0x26 | 0xc1 => self.misc.generic.entry(block).or_default().write(off, v),
            _ => return false,
        }
        true
    }

    /// Advance device time by `cycles` CPU cycles (every clocked device gets its own clock's
    /// ticks), then route GPIO input edges to the pulse counters.
    pub fn tick(&mut self, cycles: u64) -> bool {
        // Flash boot protection runs TIMG0's MWDT "during flash booting process" (TRM v1.8
        // §13.2.2.4): only a start from the ROM's reset vector boots, and the strap latch says
        // whether from flash, as ETS_IS_FLASH_BOOT() reads it (IDF 4.4.7
        // soc/esp32s3/include/soc/boot_mode.h:57, IS_1XXX || IS_0100). Read here, not at the
        // reset: `--strap` is set after it. Whether silicon gates it on the strap or the ROM stops
        // it in download mode is not documented; the ROM holds no write to TIMG0's WDTCONFIG0 but
        // the unused disable_default_watchdog (0x40043714).
        self.timg[0].set_flash_boot(self.rom_boot && flash_boot(self.gpio.strap));
        let mut irq_changed = Dispatch::tick(self, cycles);
        // A watchdog stage that resets the chip goes through the reset path the RTC watchdog uses.
        for g in &mut self.timg { if let Some(cause) = g.take_reset() { self.rtc.request_reset(cause); } }
        if !self.gpio.input_changes.is_empty() {
            let before = self.pcnt.irq();
            let changes = std::mem::take(&mut self.gpio.input_changes);
            let gpio = &self.gpio;
            let sig = |idx: u32| -> Option<(u8, bool)> {
                let sel = *gpio.func_in_sel.get(idx as usize)?;
                if sel & 0x80 == 0 { return None; }                       // not routed through the matrix
                let pin = (sel & 0x3f) as u8; if pin >= 49 { return None; }
                let lvl = (gpio.input >> pin) & 1 != 0; Some((pin, lvl ^ (sel & 0x40 != 0)))
            };
            for (pin, level) in changes { self.pcnt.gpio_edge(pin, level, &sig); }
            irq_changed |= before != self.pcnt.irq();
        }
        irq_changed
    }

    /// Raw per-source interrupt status (4 × 32 bits).
    pub fn source_status(&self) -> [u32; 4] { Dispatch::source_status(self) }

    /// The I2S controller carrying the board's audio output (whichever has played samples).
    pub fn audio(&self) -> &I2s { if self.i2s1.frames_out > self.i2s0.frames_out { &self.i2s1 } else { &self.i2s0 } }

    /// Cycles until the next systimer or timer-group alarm can fire — the only device events
    /// firmware times precisely. Slightly conservative (one device tick early), never late.
    pub fn cycles_until_timer(&self) -> u32 { Dispatch::cycles_until_deadline(self) }
    pub fn lines_dirty(&mut self) -> bool { let st = self.source_status(); if st != self.last_status { self.last_status = st; true } else { false } }
    /// Interrupt lines for both cores in one pass over the sources that are active.
    pub fn cpu_lines_both(&self) -> (u32, u32) {
        let st = self.last_status;
        let (mut l0, mut l1) = (0u32, 0u32);
        for (w, &word) in st.iter().enumerate() {
            let mut bits = word;
            while bits != 0 {
                let b = bits.trailing_zeros(); bits &= bits - 1;
                let src = w * 32 + b as usize; if src >= NUM_SOURCES { break; }
                let n0 = self.intmatrix.map[0][src]; if n0 < 32 { l0 |= 1 << n0; }
                let n1 = self.intmatrix.map[1][src]; if n1 < 32 { l1 |= 1 << n1; }
            }
        }
        (l0, l1)
    }

    /// CPU interrupt lines for `core` (bit n = Xtensa interrupt n) after the interrupt matrix.
    pub fn cpu_lines(&self, core: usize) -> u32 {
        let st = self.source_status();
        let mut lines = 0u32;
        for src in 0..NUM_SOURCES {
            if st[src / 32] & (1 << (src % 32)) != 0 { let n = self.intmatrix.map[core][src]; if n < 32 { lines |= 1 << n; } }
        }
        lines
    }
    /// SYSTEM_CORE_1_CONTROL_0: (clkgate_en, reseting, runstall)
    pub fn core1_control(&self) -> (bool, bool, bool) { let v = self.system.ram.read(0); (v & 2 != 0, v & 4 != 0, v & 1 != 0) }
}
