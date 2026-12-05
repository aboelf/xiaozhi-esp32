# Espressif ESP32-Korvo-DU1906 (Clean-Room DSP SPI Port)

This board port runs XiaoZhi AI voice assistant firmware on ESP32-DU1906 dual-chip smart speaker hardware (`ESP32-D0WD-V3` + 8 MB Flash + 8 MB PSRAM + Baidu `DU1906` HiFi4 DSP).

## Hardware Architecture

- **Microphones & AEC Front-End**: Handled on the DU1906 DSP. ESP32 loads the 2-stage DSP image from the `dsp_bin` partition (subtype `0x24`, offset `0x4a0000`, 2 MB) over SPI and reads processed 16 kHz mono PCM frames (`256` bytes = `128` samples) from the DSP's shared SRAM ring buffer (`0xA007FF00` descriptor).
- **Speaker Output**: ESP32 I2S0 TX drives the `TAS5805M` DAC/Class-D PA (`I2C0` `SDA=GPIO18, SCL=GPIO23`, 7-bit addr `0x2E`) at 48 kHz stereo (`16-bit` on Korvo, `32-bit` PBTL on Cupid).
- **Variants**:
  - `esp32-korvo-du1906` (default): Korvo-DU1906 SPI (`MOSI=33, MISO=34, SCLK=25, CS=26, RST=27, IRQ=38`), I2S0 (`BCK=4, WS=13, DOUT=16`), `PA_ENABLE=GPIO12`.
  - `esp32-korvo-du1906-cupid`: Cupid v2 (`CONFIG_DU1906_DSP_PINOUT_CUPID=y`) SPI (`MOSI=4, MISO=13, SCLK=14, CS=27, RST=21, IRQ=35`), I2S0 (`BCK=5, WS=25, DOUT=26`), `PA_ENABLE=GPIO2`, `ES7243E` at `0x10`, and `TAS5805M` at `0x2E` (live-verified on hardware).

> **Note (Cupid v2):** Finished Cupid smart-speaker units have no USB-UART DTR/RTS auto-reset circuit. Hold `Play + Mute` while powering on to enter ROM download mode, flash with `--before no-reset --after hard-reset`, and power-cycle after flashing.

## Build & Flash

Requires ESP-IDF `release/v6.1` (`>= 6.0.1`).

```bash
# Build firmware (Korvo-DU1906)
python3 scripts/build.py espressif/esp32-korvo-du1906 --name esp32-korvo-du1906 --language zh-CN

# Or build Cupid v2 DSP pinout variant
python3 scripts/build.py espressif/esp32-korvo-du1906 --name esp32-korvo-du1906-cupid --language zh-CN
```

Flash both the XiaoZhi partitions and the DU1906 DSP image (`dsp_bin` partition at `0x4a0000`) without overlapping `merged-binary.bin`:

```bash
# Korvo-DU1906:
python3 -m esptool --chip esp32 -p /dev/cu.usbserial-0001 -b 460800 write-flash \
  0x1000 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0xd000 build/ota_data_initial.bin \
  0x20000 build/xiaozhi.bin \
  0x4a0000 ../du1906/firmware/DU1906_slave_v1.5.5.D.bin \
  0x6a0000 build/generated_assets.bin

# Cupid v2:
python3 -m esptool --chip esp32 -p /dev/cu.usbserial-0001 -b 460800 write-flash \
  0x1000 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0xd000 build/ota_data_initial.bin \
  0x20000 build/xiaozhi.bin \
  0x4a0000 ../du1906/firmware/cupid_slave_v1.5.5.C.bin \
  0x6a0000 build/generated_assets.bin
```
