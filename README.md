# ESPOD TOUCH

Firmware project for the ESP32-2432S028 CYD board.

## Build

GitHub Actions compiles the Arduino sketch for `esp32:esp32:esp32` using Arduino-ESP32 core 3.3.6.

The build workflow runs on every push to `main` and can also be started manually from the Actions tab. The compiled `.bin` files are published as the `ESPOD-firmware` artifact.

## Source files

- `sketch_dec05a.ino` — ESPOD TOUCH 0.2 sketch
- `minimp3.h` — MP3 decoder
- ZIP archives — Arduino libraries used by the sketch
