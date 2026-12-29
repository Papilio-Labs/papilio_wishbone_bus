# Hardware regression (ESP32 + FPGA)

`main_wb_bridge_test.cpp` is the ESP32 regression sketch for the SPI-to-Wishbone bridge. It writes and reads back the register block in slot 0 (smoke patterns, walking ones, walking zeros).

## FPGA design

`fpga/` is the reference design shared by the hardware tests of `papilio_wishbone_bus`, `papilio_wishbone_register`, `papilio_wishbone_bram` and `papilio_wishbone_rgb_led`:

| Address | Peripheral |
|---------|------------|
| 0x0000 (slot 0) | `wb_register_block` |
| 0x0100 (slot 1) | `wb_simple_rgb_led`, LED on pin P9 |
| 0x2000 (extended tier) | `wb_bram`, `ADDR_WIDTH` 10 (1 KB of byte-addressable storage) |

Build and load it (`pio run -e fpga_oss`, then upload the bitstream, SRAM load is enough).

## ESP32 side

SPI pins: GPIO 1 (CLK), 2 (MOSI), 3 (CS), 4 (MISO). Do not use GPIO 10-13: GPIO12 couples into the reset line on GPIO13.

1. Load the FPGA bitstream above.
2. Build and upload this sketch to the ESP32-S3 (PlatformIO, `src_dir` pointing at this folder, `papilio_wishbone_bus` and `papilio_spi_slave` as libraries).
3. Open the serial monitor at 115200 baud: every pass prints `[PASS]`, failures print `[FAIL]`.

Keep this copy in sync with `main_wb_bridge_test.cpp` if the tests change.

## Papilio OS commands

`os_plugin/` is a second ESP32 app (build flag `-DENABLE_PAPILIO_OS`) that exposes the `wb` commands and the RGB LED plugin, and `os_plugin/wb_os_test.py COM10` checks them through machine mode: 8/16/24/32-bit reads and writes in slot 0 and the BRAM, burst dumps, refusals, and the LED registers after `rgbled setrgb 25 0 25`. Needs `papilio_os` 0.4.0 or later and pyserial. Opening the serial port reboots the board; the script waits for it.
