// Reference design for the hardware tests of papilio_wishbone_bus, _register, _bram and _rgb_led:
//   slot 0 (0x0000)  wb_register_block, slot 1 (0x0100)  wb_simple_rgb_led, extended tier (0x2000)  wb_bram, ADDR_WIDTH 10 (1 KB)
module top (
    input  wire clk_27mhz,
    input  wire spi_sclk,
    input  wire spi_mosi,
    output wire spi_miso,
    input  wire spi_cs_n,
    output wire rgb_led
);
    wire clk = clk_27mhz;
    localparam NUM_SLOTS = 8;
    wire rst;
    `include "pwb_bus_wires.vh"

    pwb_wb_system #(.NUM_SLOTS(NUM_SLOTS)) bus (
        .clk(clk), .rst_o(rst),
        .spi_sclk(spi_sclk), .spi_mosi(spi_mosi), .spi_miso(spi_miso), .spi_cs_n(spi_cs_n),
        `PWB_SLOT_PORTS
        ,`PWB_EXT_PORTS
    );

    `SLOT_CONNECT(0, wb_register_block, slot0_regs));
    `SLOT_CONNECT(1, wb_simple_rgb_led, slot1_rgb),
        .led_out(rgb_led)
    );
    `EXT_CONNECT(wb_bram #(.ADDR_WIDTH(10), .DATA_WIDTH(32)), ext_bram));
endmodule
