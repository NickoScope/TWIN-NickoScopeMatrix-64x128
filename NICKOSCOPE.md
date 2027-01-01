# TWIN-NickoScopeMatrix-64x128: a virtual twin of an LED panel

This fork of [esp32sim](https://github.com/joakimeriksson/esp32sim) by Joakim Eriksson (@joakimeriksson) and
Alice (@aliceisjustplaying) runs the
unmodified firmware of [AnimatedPixelClock](https://github.com/NickoScope/AnimatedPixelClock) for a
Waveshare ESP32-S3-RGB-Matrix board driving a 128x64 HUB75 panel. Mac users see on screen what the
LEDs would show, and can operate the IR remote and the knob. The fork's work is on the branch
`nickoscope/twin`. `main` follows upstream.

## What the branch adds

- **Octal flash and storage**
  - The module's octal (OPI) flash: `--flash-id`, and 4-byte and Macronix octal command bytes.
  - `--flash-persist FILE`: the flash chip as a file, written through.
- **Display**
  - LCD_CAM in i8080 mode, streaming its GDMA ring to the board at the programmed PCLK.
  - Transactions end with TRANS_DONE.
  - The `hub75` crate: a generic HUB75 decoder (shift, latch, OE-gated light per LED per refresh) and a renderer with LED dots and optional GOB glow.
  - `--board hub75-panel`: the panel, its SHTC3 and the ES8311 codec on I2C0 (the codec answers by its name; the sound is `--wav`), and its inputs as pin-level devices: an NEC IR receiver on GPIO0 (wired-AND with the knob's switch and BOOT) and an EC11 knob.
  - `web/panel.html`: the panel as light, a remote, a knob, a camera-shutter view of the 1/32 scan.
- **Peripherals and reset**
  - An SD/MMC host with an empty slot.
  - `--sd FILE`: an SD card in that slot (SDHC), its flash the file; a file that is not there is made FAT32 (2 GB, `--sd-mb`), sparse. The card answers what ESP-IDF's sdmmc driver asks (`esp-periph/src/sdcard.rs`); data goes through the host's internal DMA against the chip's memory.
  - The radio's IQ calibration completing without an AP.
  - A chip reset that keeps the virtual AP and network.
  - The timer groups' main watchdogs (MWDT, the Task and Interrupt WDTs of ESP-IDF 4.4): four stages, feeding, write protection, the TG0/TG1 WDT interrupts, TG0WDT/TG1WDT resets, and TIMG0's flash boot protection.
- **The Sense module**
  - `--sense`: the panel's Sense module on its wire (UART1, IO45/IO46), though none is there. `sense/vsense.cpp` speaks the module's side with the firmware's own headers (`sense/fw/`, copied word for word from `src/link` of the firmware): HELLO, its parts, a BME688 whose air the page sets, the knob (with a module on the wire the firmware does not read the header's) and the LED strip, whose frames `lights.h` works out 50 times a second, the owner's own light programs included. No camera, no microphone, no firmware of its own. The `vsense` crate gives it to the machine as a `WirePeer`; its bytes go to the UART as the FIFO has room.
  - `web/panel.html`: the strip under the panel, a card for the module's air, a held knob.
  - UART: RXFIFO_TOUT after the host's bytes, so a driver gets the tail of a frame under its RXFIFO_FULL threshold.
- **Network and flashing**
  - `--hostfwd tcp|udp:HOST-GUEST`: inbound forwarding on 127.0.0.1.
  - `--net bridge:PATH`: the guest on the real LAN through socket_vmnet (vmnet bridged).
  - A lossless USB-Serial/JTAG channel (`/usj`), DTR/RTS resets per the ESP32-S3 TRM, and RFC 2217 (`--serial-tcp`). The ESP Web Tools web flasher and esptool flash the guest as they would a chip.
- **Timing**
  - `--cpi N.N`, a fractional uniform cycles per instruction, calibrated against the panel.
  - Real-time pacing catches a lag up (at most 1.5× real time) instead of dropping any lag over 0.5 s, so the firmware's clock of day stays with the world between its NTP syncs; only time the engine did not run (a stopped process), a lag beyond 30 s or a host sleep is given up, and logged.

How to run the twin, and the design with its sources: `tools/twin/` in AnimatedPixelClock.

Upstream's license (MIT) applies to everything here.

## Thanks

To Joakim Eriksson and Alice for esp32sim: it boots the real ESP32-S3 ROM and runs Espressif's own Wi-Fi
blob, so an unmodified Arduino firmware image runs here as it does on the board. Everything in this branch
builds on that.

And to the other works the twin uses:
- the firmware, [AnimatedPixelClock](https://github.com/Keralots/AnimatedPixelClock) by Keralots;
- [ESP32-HUB75-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-HUB75-MatrixPanel-DMA) by mrcodetastic, whose output the `hub75` crate decodes;
- Espressif, for the ROM ELFs ([esp-rom-elfs](https://github.com/espressif/esp-rom-elfs)), ESP-IDF, the Technical Reference Manual, esptool and esptool-js;
- [ESP Web Tools](https://github.com/esphome/esp-web-tools) (ESPHome) and Improv Wi-Fi, which the web flasher runs;
- [socket_vmnet](https://github.com/lima-vm/socket_vmnet) (Lima), the bridge to the home network.

The full list, with the firmware's libraries, is in the firmware repository:
https://github.com/NickoScope/AnimatedPixelClock/blob/main/tools/twin/README.md#authors-and-thanks

