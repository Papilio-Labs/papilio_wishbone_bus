// Hardware test app for the Papilio OS commands of papilio_wishbone_bus (wb read/write/dump/ready)
// and for the RGB LED plugin. FPGA: tests/hw/fpga (slot 0 register block, slot 1 RGB LED, 0x2000 1 KB BRAM).
// SPI pins: GPIO 1 (CLK), 2 (MOSI), 3 (CS), 4 (MISO). Never use GPIO 10-13.
// Drive it with tests/hw/os_plugin/wb_os_test.py (machine mode) or type commands after pressing ESC.
#include <Arduino.h>
#include <SPI.h>
#include <WishboneSPI.h>
#include <PapilioOS.h>
#include <PapilioRGBLed.h>
#include <PapilioRGBLedOS.h>

#define SPI_CLK  1
#define SPI_MOSI 2
#define SPI_CS   3
#define SPI_MISO 4

SPIClass fpgaSPI;
PapilioRGBLed led(0x0100);      // slot 1
PapilioRGBLedOS ledOs(&led);

void setup() {
  Serial.begin(115200);
  delay(500);
  PapilioOS.begin();
  fpgaSPI.begin(SPI_CLK, SPI_MISO, SPI_MOSI, SPI_CS);
  wishboneInit(&fpgaSPI, SPI_CS);   // registers the wb commands
  led.begin();
  Serial.println("wb os test ready");
}

void loop() {
  PapilioOS.handle();
}
