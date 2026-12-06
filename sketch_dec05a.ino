// ============================================================
// ESPOD TOUCH 0.2
// ESP32-2432S028 CYD
//
// MP3: microSD -> minimp3 -> PCM -> Bluetooth A2DP
// Photos: JPG/JPEG from microSD
// Touch: XPT2046
//
// Required libraries:
//   ESP32-A2DP
//   Adafruit GFX Library
//   Adafruit ILI9341
//   TJpg_Decoder
//   XPT2046_Touchscreen
//
// Also place minimp3.h in the sketch folder.
// ============================================================

#define MINIMP3_ONLY_MP3
#define MINIMP3_NO_SIMD
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <FS.h>
#include <BluetoothA2DPSource.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <TJpg_Decoder.h>
#include <XPT2046_Touchscreen.h>
#include <string.h>

// ---------------- CYD PINOUT ----------------

// TFT
#define TFT_CS    15
#define TFT_DC     2
#define TFT_RST   -1
#define TFT_BL    21
#define TFT_SCK   14
#define TFT_MOSI  13
#define TFT_MISO  12

// SD card
#define SD_CS      5
#define SD_SCK    18
#define SD_MISO   19
#define SD_MOSI   23

// XPT2046 touch
#define TP_CS     33
#define TP_IRQ    36
#define TP_SCK    25
#define TP_MISO   39
#define TP_MOSI   32

// ---------------- OBJECTS ----------------

SPIClass tftSPI(HSPI);
SPIClass sdSPI(VSPI);

Adafruit_ILI9341 tft(&tftSPI, TFT_DC, TFT_CS, TFT_RST);

BluetoothA2DPSource a2dp;

// ---------------- SETTINGS ----------------

#define MAX_TRACKS  100
#define MAX_PHOTOS  100
#define MAX_BT       12

#define PCM_BUFFER_SIZE 32768
#define MP3_READ_SIZE   8192

// ---------------- FILE LISTS ----------------

String tracks[MAX_TRACKS];
String photos[MAX_PHOTOS];

int trackCount = 0;
int photoCount = 0;

int currentTrack = 0;
int currentPhoto = 0;

File mp3File;
File jpgFile;

// ---------------- BLUETOOTH ----------------

struct BTDevice {
  char name[64];
  esp_bd_addr_t address;
};

BTDevice btDevices[MAX_BT];

int btCount = 0;
int selectedBT = -1;

bool btConnected = false;
bool btScanning = false;

// ---------------- PLAYER STATE ----------------

enum Screen {
  SCREEN_HOME,
  SCREEN_MUSIC,
  SCREEN_PLAYER,
  SCREEN_BLUETOOTH,
  SCREEN_PHOTOS,
  SCREEN_PHOTO
};

Screen currentScreen = SCREEN_HOME;

bool playing = false;
bool paused = false;
bool sdReady = false;

String statusText = "Starting...";

// ---------------- MP3 DECODER ----------------

mp3dec_t mp3Decoder;

uint8_t mp3Input[MP3_READ_SIZE];

int16_t decodedPCM[MINIMP3_MAX_SAMPLES_PER_FRAME];

int decodedSamples = 0;
int decodedPosition = 0;
int decodedChannels = 2;

volatile bool decoderEOF = false;

StreamBufferHandle_t pcmStream = nullptr;

TaskHandle_t decoderTaskHandle = nullptr;

portMUX_TYPE pcmMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- FORWARD DECLARATIONS ----------------

int32_t audioCallback(uint8_t *data, int32_t len);

void startBluetooth();
void scanMusic();
void scanPhotos();
void openTrack(int index);
void stopTrack();
void decoderTask(void *parameter);
void handleTouch();
void drawScreen();
void drawPlayer();
void drawMusic();
void drawPhotos();
void drawBluetooth();
void playNext();
void playPrevious();

// ============================================================
// DISPLAY HELPERS
// ============================================================

void drawHeader(const char *title) {
  tft.fillScreen(ILI9341_BLACK);
  tft.fillRect(0, 0, 320, 38, ILI9341_NAVY);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 10);
  tft.print(title);
}

void drawButton(
  int x,
  int y,
  int w,
  int h,
  const char *label,
  uint16_t color
) {
  tft.fillRoundRect(x, y, w, h, 7, color);
  tft.drawRoundRect(x, y, w, h, 7, ILI9341_WHITE);

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);

  int16_t x1, y1;
  uint16_t tw, th;

  tft.getTextBounds(
    label, 0, 0,
    &x1, &y1, &tw, &th
  );

  tft.setCursor(
    x + (w - tw) / 2,
    y + (h - th) / 2
  );

  tft.print(label);
}

// ============================================================
// HOME SCREEN
// ============================================================

void drawHome() {
  drawHeader("ESPOD TOUCH");

  drawButton(20, 55, 130, 65, "MUSIC", ILI9341_BLUE);
  drawButton(170, 55, 130, 65, "PHOTOS", ILI9341_DARKGREEN);

  drawButton(20, 135, 130, 65, "BLUETOOTH", ILI9341_PURPLE);
  drawButton(170, 135, 130, 65, "PLAYER", ILI9341_MAROON);

  tft.setTextSize(2);
  tft.setTextColor(sdReady ? ILI9341_GREEN : ILI9341_RED);
  tft.setCursor(20, 205);
  tft.print("SD: ");
  tft.print(sdReady ? "READY" : "ERROR");

  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(20, 225);
  tft.print(statusText);
}

// ============================================================
// MUSIC LIBRARY
// ============================================================

void scanMusic() {
  trackCount = 0;

  if (!sdReady) return;

  File root = SD.open("/");
  if (!root) return;

  File entry = root.openNextFile();

  while (entry && trackCount < MAX_TRACKS) {
    if (!entry.isDirectory()) {
      String name = String(entry.name());
      String lower = name;
      lower.toLowerCase();

      if (lower.endsWith(".mp3")) {
        if (!name.startsWith("/")) {
          name = "/" + name;
        }

        tracks[trackCount++] = name;
      }
    }

    entry.close();
    entry = root.openNextFile();
  }

  root.close();
}

void drawMusic() {
  drawHeader("MUSIC LIBRARY");

  tft.setTextSize(1);

  for (int i = 0; i < trackCount && i < 10; i++) {
    int y = 48 + i * 25;

    tft.fillRoundRect(
      5, y, 310, 22, 4,
      i == currentTrack ? ILI9341_DARKGREEN : ILI9341_DARKGREY
    );

    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(12, y + 7);
    tft.print(i + 1);
    tft.print(". ");
    tft.print(tracks[i]);
  }

  drawButton(5, 190, 95, 40, "BACK", ILI9341_RED);
  drawButton(112, 190, 95, 40, "PLAY", ILI9341_GREEN);
  drawButton(220, 190, 95, 40, "MORE", ILI9341_BLUE);
}

// ============================================================
// PLAYER SCREEN
// ============================================================

void drawPlayer() {
  drawHeader("ESPOD PLAYER");

  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);

  tft.setCursor(10, 65);

  if (trackCount > 0 && currentTrack < trackCount) {
    tft.println(tracks[currentTrack]);
  } else {
    tft.println("No MP3 files");
  }

  tft.setCursor(10, 115);
  tft.setTextColor(playing ? ILI9341_GREEN : ILI9341_YELLOW);

  if (paused) {
    tft.println("PAUSED");
  } else if (playing) {
    tft.println("PLAYING");
  } else {
    tft.println("STOPPED");
  }

  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(10, 155);
  tft.print("Bluetooth: ");
  tft.println(btConnected ? "CONNECTED" : "NOT CONNECTED");

  drawButton(5, 180, 70, 50, "<<", ILI9341_BLUE);
  drawButton(85, 180, 70, 50, paused ? "PLAY" : "PAUSE", ILI9341_GREEN);
  drawButton(165, 180, 70, 50, ">>", ILI9341_BLUE);
  drawButton(245, 180, 70, 50, "BACK", ILI9341_RED);
}

// ============================================================
// PHOTO LIBRARY
// ============================================================

void scanPhotos() {
  photoCount = 0;

  if (!sdReady) return;

  File root = SD.open("/");
  if (!root) return;

  File entry = root.openNextFile();

  while (entry && photoCount < MAX_PHOTOS) {
    if (!entry.isDirectory()) {
      String name = String(entry.name());
      String lower = name;
      lower.toLowerCase();

      if (
        lower.endsWith(".jpg") ||
        lower.endsWith(".jpeg")
      ) {
        if (!name.startsWith("/")) {
          name = "/" + name;
        }

        photos[photoCount++] = name;
      }
    }

    entry.close();
    entry = root.openNextFile();
  }

  root.close();
}

void drawPhotos() {
  drawHeader("PHOTO LIBRARY");

  tft.setTextSize(1);

  for (int i = 0; i < photoCount && i < 10; i++) {
    int y = 48 + i * 25;

    tft.fillRoundRect(
      5, y, 310, 22, 4,
      i == currentPhoto ? ILI9341_DARKGREEN : ILI9341_DARKGREY
    );

    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(12, y + 7);
    tft.print(i + 1);
    tft.print(". ");
    tft.print(photos[i]);
  }

  drawButton(5, 190, 95, 40, "BACK", ILI9341_RED);
  drawButton(112, 190, 95, 40, "OPEN", ILI9341_GREEN);
  drawButton(220, 190, 95, 40, "MORE", ILI9341_BLUE);
}

// TJpg_Decoder callback
bool jpegOutput(
  int16_t x,
  int16_t y,
  uint16_t w,
  uint16_t h,
  uint16_t *bitmap
) {
  if (y >= tft.height()) return 0;
  if (x >= tft.width()) return 0;

  tft.drawRGBBitmap(x, y, bitmap, w, h);

  return 1;
}

void openPhoto(int index) {
  if (!sdReady || index < 0 || index >= photoCount) {
    return;
  }

  currentPhoto = index;

  tft.fillScreen(ILI9341_BLACK);

  File photoFile = SD.open(photos[currentPhoto], FILE_READ);
  if (!photoFile) {
    tft.setTextColor(ILI9341_RED);
    tft.setCursor(10, 10);
    tft.print("PHOTO OPEN ERROR");
    return;
  }
  TJpgDec.drawSdJpg(0, 0, photoFile);
  photoFile.close();

  drawButton(5, 190, 95, 40, "BACK", ILI9341_RED);
  drawButton(112, 190, 95, 40, "PREV", ILI9341_BLUE);
  drawButton(220, 190, 95, 40, "NEXT", ILI9341_BLUE);

  currentScreen = SCREEN_PHOTO;
}

// ============================================================
// BLUETOOTH DEVICE LIST
// ============================================================

bool onDeviceFound(
  const char *name,
  uint8_t *address,
  int rssi
) {
  if (!name || !address || btCount >= MAX_BT) return false;

  for (int i = 0; i < btCount; i++) {
    if (memcmp(btDevices[i].address, address, 6) == 0) {
      return false;
    }
  }

  strncpy(
    btDevices[btCount].name,
    name,
    sizeof(btDevices[btCount].name) - 1
  );

  memcpy(btDevices[btCount].address, address, 6);

  btCount++;
  return false; // Keep scanning; connection is selected manually.
}

void onDiscovery(esp_bt_gap_discovery_state_t state) {
  btScanning =
    state == ESP_BT_GAP_DISCOVERY_STARTED;
}

void onConnection(
  esp_a2d_connection_state_t state,
  void *ptr
) {
  btConnected =
    state == ESP_A2D_CONNECTION_STATE_CONNECTED;

  statusText = btConnected
    ? "Bluetooth connected"
    : "Bluetooth disconnected";
}

void startBluetooth() {
  a2dp.set_ssid_callback(onDeviceFound);
  a2dp.set_discovery_mode_callback(onDiscovery);
  a2dp.set_on_connection_state_changed(onConnection);
  a2dp.set_data_callback(audioCallback);

  a2dp.start();
}

void drawBluetooth() {
  drawHeader("BLUETOOTH");

  tft.setTextSize(2);
  tft.setTextColor(ILI9341_WHITE);

  for (int i = 0; i < btCount && i < 8; i++) {
    int y = 48 + i * 30;

    tft.fillRoundRect(
      5, y, 310, 26, 4,
      selectedBT == i ? ILI9341_DARKGREEN : ILI9341_DARKGREY
    );

    tft.setCursor(12, y + 5);
    tft.print(i + 1);
    tft.print(". ");
    tft.print(btDevices[i].name);
  }

  drawButton(5, 190, 95, 40, "BACK", ILI9341_RED);
  drawButton(112, 190, 95, 40, "SCAN", ILI9341_BLUE);
  drawButton(220, 190, 95, 40, "CONNECT", ILI9341_GREEN);
}

// ============================================================
// MP3 PLAYBACK
// ============================================================

void stopTrack() {
  playing = false;
  paused = false;
  decoderEOF = true;

  if (mp3File) {
    mp3File.close();
  }

  if (pcmStream) {
    xStreamBufferReset(pcmStream);
  }
}

void openTrack(int index) {
  if (!sdReady || index < 0 || index >= trackCount) {
    statusText = "Track unavailable";
    return;
  }

  stopTrack();

  currentTrack = index;

  mp3File = SD.open(tracks[currentTrack], FILE_READ);

  if (!mp3File) {
    statusText = "Cannot open MP3";
    return;
  }

  mp3dec_init(&mp3Decoder);

  decoderEOF = false;
  decodedSamples = 0;
  decodedPosition = 0;

  if (pcmStream) {
    xStreamBufferReset(pcmStream);
  }

  playing = true;
  paused = false;

  statusText = "Playing " + tracks[currentTrack];

  if (currentScreen == SCREEN_PLAYER) {
    drawPlayer();
  }
}

void playNext() {
  if (trackCount == 0) return;

  int next = (currentTrack + 1) % trackCount;
  openTrack(next);
}

void playPrevious() {
  if (trackCount == 0) return;

  int previous =
    (currentTrack - 1 + trackCount) % trackCount;

  openTrack(previous);
}

// Decoder task: SD -> minimp3 -> PCM StreamBuffer
void decoderTask(void *parameter) {
  while (true) {
    if (!playing || paused || !mp3File) {
      vTaskDelay(pdMS_TO_TICKS(15));
      continue;
    }

    if (decoderEOF) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    size_t available = mp3File.available();

    if (available < 4) {
      decoderEOF = true;
      mp3File.close();
      playing = false;
      continue;
    }

    size_t amount = min(
      available,
      (size_t)MP3_READ_SIZE
    );

    int bytesRead = mp3File.read(
      mp3Input,
      amount
    );

    if (bytesRead <= 0) {
      decoderEOF = true;
      mp3File.close();
      playing = false;
      continue;
    }

    mp3dec_frame_info_t frameInfo;
    int samples = mp3dec_decode_frame(
      &mp3Decoder,
      mp3Input,
      bytesRead,
      decodedPCM,
      &frameInfo
    );

    // minimp3 reports samples per channel.
    if (samples <= 0) {
      continue;
    }

    // The A2DP stream uses stereo PCM.
    // Mono MP3 frames are duplicated to both channels.
    int channels = frameInfo.channels;

    if (channels != 1 && channels != 2) {
      continue;
    }

    int outputSamples = samples * 2;

    if (channels == 1) {
      for (int i = samples - 1; i >= 0; i--) {
        int16_t value = decodedPCM[i];

        decodedPCM[i * 2] = value;
        decodedPCM[i * 2 + 1] = value;
      }
    }

    size_t bytesToSend =
      outputSamples * sizeof(int16_t);

    size_t sent = 0;

    while (sent < bytesToSend && playing && !paused) {
      size_t written = xStreamBufferSend(
        pcmStream,
        ((uint8_t *)decodedPCM) + sent,
        bytesToSend - sent,
        pdMS_TO_TICKS(100)
      );

      sent += written;

      if (written == 0) {
        vTaskDelay(pdMS_TO_TICKS(5));
      }
    }
  }
}

// Bluetooth A2DP callback
int32_t audioCallback(
  uint8_t *data,
  int32_t len
) {
  if (!data || len <= 0) return 0;

  if (!playing || paused || !pcmStream) {
    memset(data, 0, len);
    return len;
  }

  size_t received = xStreamBufferReceive(
    pcmStream,
    data,
    len,
    0
  );

  if (received < (size_t)len) {
    memset(data + received, 0, len - received);
  }

  return len;
}

// ============================================================
// TOUCH HANDLING
// ============================================================

// XPT2046 is bit-banged: its pins are separate from both TFT HSPI and SD VSPI.
uint16_t readTouch12(uint8_t command) {
  digitalWrite(TP_CS, LOW);
  for (int bit = 7; bit >= 0; --bit) {
    digitalWrite(TP_MOSI, (command >> bit) & 1);
    digitalWrite(TP_SCK, LOW);
    delayMicroseconds(2);
    digitalWrite(TP_SCK, HIGH);
    delayMicroseconds(2);
  }

  uint16_t value = 0;
  for (int bit = 0; bit < 16; ++bit) {
    digitalWrite(TP_SCK, LOW);
    delayMicroseconds(2);
    digitalWrite(TP_SCK, HIGH);
    value = (value << 1) | (digitalRead(TP_MISO) ? 1 : 0);
    delayMicroseconds(2);
  }
  digitalWrite(TP_CS, HIGH);
  return (value >> 3) & 0x0FFF;
}

TS_Point readTouchPoint() {
  uint16_t x = readTouch12(0xD0);
  uint16_t y = readTouch12(0x90);
  uint16_t z1 = readTouch12(0xB0);
  uint16_t z2 = readTouch12(0xC0);
  uint16_t pressure = (z1 > 0 && z2 < 4095) ? (z1 + 4095 - z2) : 0;
  return TS_Point(x, y, pressure);
}

bool touchPressed() {
  return digitalRead(TP_IRQ) == LOW;
}

void handleTouch() {
  if (!touchPressed()) return;

  TS_Point p = readTouchPoint();

  // Typical CYD calibration.
  // May need adjustment for a different board revision.
  // Rotation 3 is the 180-degree counterpart of rotation 1.
  // Invert both touch axes so the controls stay aligned with the image.
  int x = 319 - map(p.x, 200, 3800, 0, 319);
  int y = 239 - map(p.y, 200, 3800, 0, 239);

  x = constrain(x, 0, 319);
  y = constrain(y, 0, 239);

  if (currentScreen == SCREEN_HOME) {
    if (y > 55 && y < 120 && x < 155) {
      scanMusic();
      currentScreen = SCREEN_MUSIC;
      drawMusic();
    }
    else if (y > 55 && y < 120 && x > 165) {
      scanPhotos();
      currentScreen = SCREEN_PHOTOS;
      drawPhotos();
    }
    else if (y > 135 && y < 205 && x < 155) {
      currentScreen = SCREEN_BLUETOOTH;
      drawBluetooth();
    }
    else if (y > 135 && y < 205 && x > 165) {
      currentScreen = SCREEN_PLAYER;
      drawPlayer();
    }
  }

  else if (currentScreen == SCREEN_MUSIC) {
    if (y >= 190) {
      if (x < 105) {
        currentScreen = SCREEN_HOME;
        drawHome();
      }
      else if (x < 215) {
        openTrack(currentTrack);
        currentScreen = SCREEN_PLAYER;
        drawPlayer();
      }
      else {
        currentTrack = (currentTrack + 10) % max(1, trackCount);
        drawMusic();
      }
    }
    else if (y >= 48 && trackCount > 0) {
      int index = (y - 48) / 25;

      if (index >= 0 && index < trackCount && index < 10) {
        currentTrack = index;
        drawMusic();
      }
    }
  }

  else if (currentScreen == SCREEN_PLAYER) {
    if (y >= 180) {
      if (x < 80) {
        playPrevious();
      }
      else if (x < 160) {
        if (playing) {
          paused = !paused;
        } else {
          openTrack(currentTrack);
        }

        drawPlayer();
      }
      else if (x < 240) {
        playNext();
      }
      else {
        currentScreen = SCREEN_HOME;
        drawHome();
      }
    }
  }

  else if (currentScreen == SCREEN_PHOTOS) {
    if (y >= 190) {
      if (x < 105) {
        currentScreen = SCREEN_HOME;
        drawHome();
      }
      else if (x < 215) {
        openPhoto(currentPhoto);
      }
      else {
        currentPhoto = (currentPhoto + 10) % max(1, photoCount);
        drawPhotos();
      }
    }
    else if (y >= 48 && photoCount > 0) {
      int index = (y - 48) / 25;

      if (index >= 0 && index < photoCount && index < 10) {
        currentPhoto = index;
        drawPhotos();
      }
    }
  }

  else if (currentScreen == SCREEN_PHOTO) {
    if (y >= 190) {
      if (x < 105) {
        currentScreen = SCREEN_PHOTOS;
        drawPhotos();
      }
      else if (x < 215) {
        currentPhoto =
          (currentPhoto - 1 + photoCount) % photoCount;

        openPhoto(currentPhoto);
      }
      else {
        currentPhoto =
          (currentPhoto + 1) % photoCount;

        openPhoto(currentPhoto);
      }
    }
  }

  else if (currentScreen == SCREEN_BLUETOOTH) {
    if (y >= 190) {
      if (x < 105) {
        currentScreen = SCREEN_HOME;
        drawHome();
      }
      else if (x < 215) {
        btCount = 0;
        btScanning = true;
        a2dp.start();
        drawBluetooth();
      }
      else if (selectedBT >= 0 && selectedBT < btCount) {
        a2dp.cancel_discovery();
        a2dp.connect_to(btDevices[selectedBT].address);
      }
    }
    else if (y >= 48) {
      int index = (y - 48) / 30;

      if (index >= 0 && index < btCount && index < 8) {
        selectedBT = index;
        drawBluetooth();
      }
    }
  }

  delay(180);
}

// ============================================================
// MAIN SCREEN DRAW
// ============================================================

void drawScreen() {
  switch (currentScreen) {
    case SCREEN_HOME:
      drawHome();
      break;

    case SCREEN_MUSIC:
      drawMusic();
      break;

    case SCREEN_PLAYER:
      drawPlayer();
      break;

    case SCREEN_BLUETOOTH:
      drawBluetooth();
      break;

    case SCREEN_PHOTOS:
      drawPhotos();
      break;

    default:
      break;
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);

  // CYD backlight is active HIGH on GPIO21.
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  Serial.println("ESPOD: starting TFT");

  // TFT SPI
  tftSPI.begin(
    TFT_SCK,
    TFT_MISO,
    TFT_MOSI,
    TFT_CS
  );

  tft.begin();
  tft.setRotation(3);  // 180°: USB-порт CYD снизу
  tft.fillScreen(ILI9341_BLACK);
  Serial.println("ESPOD: TFT initialized");

  // Touch uses dedicated GPIOs and software SPI so it cannot reconfigure
  // the TFT's HSPI controller or collide with the SD card's VSPI bus.
  pinMode(TP_CS, OUTPUT);
  pinMode(TP_SCK, OUTPUT);
  pinMode(TP_MOSI, OUTPUT);
  pinMode(TP_MISO, INPUT);
  pinMode(TP_IRQ, INPUT);
  digitalWrite(TP_CS, HIGH);
  digitalWrite(TP_SCK, HIGH);

  // JPEG decoder
  TJpgDec.setJpgScale(1);
  TJpgDec.setCallback(jpegOutput);

  Serial.println("ESPOD: touch GPIO initialized");

  // SD SPI
  sdSPI.begin(
    SD_SCK,
    SD_MISO,
    SD_MOSI,
    SD_CS
  );

  sdReady = SD.begin(
    SD_CS,
    sdSPI,
    20000000
  );

  if (sdReady) {
    statusText = "SD ready";
    scanMusic();
    scanPhotos();
  } else {
    statusText = "SD initialization failed";
  }

  // PCM buffer
  pcmStream = xStreamBufferCreate(
    PCM_BUFFER_SIZE,
    1
  );

  if (!pcmStream) {
    statusText = "PCM buffer error";
  }

  // MP3 decoder task
  xTaskCreatePinnedToCore(
    decoderTask,
    "MP3 Decoder",
    8192,
    nullptr,
    2,
    &decoderTaskHandle,
    1
  );

  // Bluetooth A2DP
  startBluetooth();

  currentScreen = SCREEN_HOME;
  drawHome();
  Serial.println("ESPOD: home screen drawn");

  Serial.println();
  Serial.println("===== ESPOD TOUCH 0.2 =====");
  Serial.println("MP3 decoder: minimp3");
  Serial.println("Bluetooth: A2DP Source");
  Serial.println("Photos: JPG/JPEG");
  Serial.print("SD: ");
  Serial.println(sdReady ? "READY" : "ERROR");
  Serial.print("MP3 files: ");
  Serial.println(trackCount);
  Serial.print("Photos: ");
  Serial.println(photoCount);
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  handleTouch();

  // Update player display after track changes.
  static int previousTrack = -1;
  static bool previousPlaying = false;
  static bool previousPaused = false;

  if (currentScreen == SCREEN_PLAYER) {
    if (
      previousTrack != currentTrack ||
      previousPlaying != playing ||
      previousPaused != paused
    ) {
      drawPlayer();

      previousTrack = currentTrack;
      previousPlaying = playing;
      previousPaused = paused;
    }
  }

  delay(5);
}
