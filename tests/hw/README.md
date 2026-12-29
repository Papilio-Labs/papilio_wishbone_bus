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
