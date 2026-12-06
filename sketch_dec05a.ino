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
#define LV_CONF_SKIP
#define LV_COLOR_DEPTH 16
#include <lvgl.h>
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
int trackOffset = 0;
int photoOffset = 0;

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
uint16_t readTouch12(uint8_t command);
TS_Point readTouchPoint();
bool touchPressed();
void openPhoto(int index);

// ============================================================
// LVGL 8 UI — all screens, widgets and touch are managed by LVGL
// ============================================================
static lv_disp_draw_buf_t lvDrawBuffer;
static lv_color_t lvDrawPixels[320 * 12];
static lv_disp_drv_t lvDisplay;
static lv_indev_drv_t lvInput;
static lv_obj_t *lvRoot = nullptr;
static lv_obj_t *lvList = nullptr;
static lv_obj_t *lvPhotoCanvas = nullptr;
static lv_color_t lvPhotoPixels[320 * 190];

enum UiAction {
  UI_HOME_MUSIC=1, UI_HOME_PHOTOS, UI_HOME_BT, UI_HOME_PLAYER,
  UI_BACK, UI_PLAY_SELECTED, UI_PHOTO_OPEN, UI_MORE,
  UI_PREVIOUS, UI_PAUSE, UI_NEXT, UI_BT_SCAN, UI_BT_CONNECT,
  UI_TRACK_BASE=1000, UI_PHOTO_BASE=1200, UI_BT_BASE=1400
};

static void lvFlush(lv_disp_drv_t *disp,const lv_area_t *area,lv_color_t *pixels) {
  uint32_t width=(uint32_t)(area->x2-area->x1+1);
  uint32_t height=(uint32_t)(area->y2-area->y1+1);
  tft.startWrite();
  tft.setAddrWindow(area->x1,area->y1,width,height);
  tft.pushColors((uint16_t *)&pixels->full,width*height,true);
  tft.endWrite();
  lv_disp_flush_ready(disp);
}

static void lvTouchRead(lv_indev_drv_t *,lv_indev_data_t *data) {
  if(!touchPressed()){data->state=LV_INDEV_STATE_REL;return;}
  TS_Point p=readTouchPoint();
  data->point.x=constrain(319-map((int)p.x,200,3800,0,319),0,319);
  data->point.y=constrain(239-map((int)p.y,200,3800,0,239),0,239);
  data->state=LV_INDEV_STATE_PR;
}

static void lvAction(lv_event_t *event) {
  if(lv_event_get_code(event)!=LV_EVENT_CLICKED)return;
  int action=(int)(intptr_t)lv_event_get_user_data(event);
  if(action>=UI_TRACK_BASE&&action<UI_PHOTO_BASE){currentTrack=action-UI_TRACK_BASE;drawMusic();return;}
  if(action>=UI_PHOTO_BASE&&action<UI_BT_BASE){currentPhoto=action-UI_PHOTO_BASE;drawPhotos();return;}
  if(action>=UI_BT_BASE){selectedBT=action-UI_BT_BASE;drawBluetooth();return;}
  switch(action){
    case UI_HOME_MUSIC: scanMusic();currentScreen=SCREEN_MUSIC;drawMusic();break;
    case UI_HOME_PHOTOS: scanPhotos();currentScreen=SCREEN_PHOTOS;drawPhotos();break;
    case UI_HOME_BT: currentScreen=SCREEN_BLUETOOTH;drawBluetooth();break;
    case UI_HOME_PLAYER: currentScreen=SCREEN_PLAYER;drawPlayer();break;
    case UI_BACK:
      currentScreen=(currentScreen==SCREEN_PHOTO)?SCREEN_PHOTOS:SCREEN_HOME;
      drawScreen();break;
    case UI_PLAY_SELECTED:
      if(trackCount){openTrack(currentTrack);currentScreen=SCREEN_PLAYER;drawPlayer();}
      break;
    case UI_PHOTO_OPEN: openPhoto(currentPhoto);break;
    case UI_MORE:
      if(currentScreen==SCREEN_MUSIC&&trackCount){trackOffset=(trackOffset+5>=trackCount)?0:trackOffset+5;drawMusic();}
      else if(currentScreen==SCREEN_PHOTOS&&photoCount){photoOffset=(photoOffset+5>=photoCount)?0:photoOffset+5;drawPhotos();}
      break;
    case UI_PREVIOUS:
      if(currentScreen==SCREEN_PLAYER)playPrevious();
      else if(photoCount){currentPhoto=(currentPhoto-1+photoCount)%photoCount;openPhoto(currentPhoto);}
      break;
    case UI_PAUSE:
      if(playing)paused=!paused;else if(trackCount)openTrack(currentTrack);
      drawPlayer();break;
    case UI_NEXT:
      if(currentScreen==SCREEN_PLAYER)playNext();
      else if(photoCount){currentPhoto=(currentPhoto+1)%photoCount;openPhoto(currentPhoto);}
      break;
    case UI_BT_SCAN: btCount=0;btScanning=true;a2dp.start();drawBluetooth();break;
    case UI_BT_CONNECT:
      if(selectedBT>=0&&selectedBT<btCount){a2dp.cancel_discovery();a2dp.connect_to(btDevices[selectedBT].address);}
      break;
  }
}

static lv_obj_t *lvButton(lv_obj_t *parent,const char *caption,int action,int width,int height,uint32_t color) {
  lv_obj_t *button=lv_btn_create(parent);
  lv_obj_set_size(button,width,height);
  lv_obj_set_style_bg_color(button,lv_color_hex(color),LV_PART_MAIN);
  lv_obj_set_style_radius(button,8,LV_PART_MAIN);
  lv_obj_add_event_cb(button,lvAction,LV_EVENT_CLICKED,(void *)(intptr_t)action);
  lv_obj_t *label=lv_label_create(button);
  lv_label_set_text(label,caption);
  lv_label_set_long_mode(label,LV_LABEL_LONG_DOT);
  lv_obj_set_width(label,width-12);
  lv_obj_center(label);
  return button;
}

static void lvStartScreen(const char *caption) {
  lvRoot=lv_scr_act();
  lv_obj_clean(lvRoot);
  lv_obj_set_style_bg_color(lvRoot,lv_color_hex(0x08111F),LV_PART_MAIN);
  lv_obj_set_style_bg_opa(lvRoot,LV_OPA_COVER,LV_PART_MAIN);

  lv_obj_t *header=lv_obj_create(lvRoot);
  lv_obj_remove_style_all(header);
  lv_obj_set_size(header,320,36);
  lv_obj_align(header,LV_ALIGN_TOP_MID,0,0);
  lv_obj_set_style_bg_color(header,lv_color_hex(0x17345F),LV_PART_MAIN);
  lv_obj_set_style_bg_opa(header,LV_OPA_COVER,LV_PART_MAIN);
  lv_obj_t *title=lv_label_create(header);
  lv_label_set_text(title,caption);
  lv_obj_center(title);
  lv_obj_set_style_text_color(title,lv_color_white(),0);

  lvList=lv_obj_create(lvRoot);
  lv_obj_set_size(lvList,312,190);
  lv_obj_align(lvList,LV_ALIGN_TOP_MID,0,38);
  lv_obj_set_style_bg_opa(lvList,LV_OPA_TRANSP,0);
  lv_obj_set_style_border_width(lvList,0,0);
  lv_obj_set_style_pad_all(lvList,3,0);
  lv_obj_set_style_pad_row(lvList,5,0);
  lv_obj_set_flex_flow(lvList,LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(lvList,LV_FLEX_ALIGN_START,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER);
  lv_obj_set_scrollbar_mode(lvList,LV_SCROLLBAR_MODE_AUTO);
}

static lv_obj_t *lvBottomBar(void) {
  lv_obj_t *bar=lv_obj_create(lvRoot);
  lv_obj_remove_style_all(bar);
  lv_obj_set_size(bar,320,44);
  lv_obj_align(bar,LV_ALIGN_BOTTOM_MID,0,0);
  lv_obj_set_flex_flow(bar,LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(bar,LV_FLEX_ALIGN_SPACE_EVENLY,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER);
  return bar;
}

void drawHome() {
  lvStartScreen("ESPOD TOUCH");
  lv_obj_set_flex_flow(lvList,LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_flex_align(lvList,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER);
  lvButton(lvList,"MUSIC",UI_HOME_MUSIC,145,58,0x245AA8);
  lvButton(lvList,"PHOTOS",UI_HOME_PHOTOS,145,58,0x187448);
  lvButton(lvList,"BLUETOOTH",UI_HOME_BT,145,58,0x68449B);
  lvButton(lvList,"PLAYER",UI_HOME_PLAYER,145,58,0x91434B);
  lv_obj_t *status=lv_label_create(lvList);
  lv_label_set_text_fmt(status,"SD: %s  |  %s",sdReady?"READY":"ERROR",statusText.c_str());
  lv_obj_set_style_text_color(status,sdReady?lv_color_hex(0x55E28A):lv_color_hex(0xFF6868),0);
}

void drawMusic() {
  lvStartScreen("MUSIC LIBRARY");
  if(trackCount==0){lv_obj_t *empty=lv_label_create(lvList);lv_label_set_text(empty,sdReady?"No MP3 files found":"SD CARD ERROR");}
  else {lv_obj_t *count=lv_label_create(lvList);lv_label_set_text_fmt(count,"TRACK %d-%d / %d",trackOffset+1,min(trackOffset+5,trackCount),trackCount);}
  for(int i=trackOffset;i<trackCount&&i<trackOffset+5;i++){
    String caption=String(i+1)+". "+tracks[i];
    lvButton(lvList,caption.c_str(),UI_TRACK_BASE+i,294,29,i==currentTrack?0x176B45:0x29384D);
  }
  lv_obj_t *bar=lvBottomBar();
  lvButton(bar,"BACK",UI_BACK,88,36,0xA83D45);
  lvButton(bar,"PLAY",UI_PLAY_SELECTED,88,36,0x21834C);
  lvButton(bar,"MORE",UI_MORE,88,36,0x2456A6);
}

void drawPlayer() {
  lvStartScreen("ESPOD PLAYER");
  lv_obj_t *name=lv_label_create(lvList);
  lv_label_set_text(name,(trackCount&&currentTrack<trackCount)?tracks[currentTrack].c_str():"No MP3 files");
  lv_obj_set_width(name,292);
  lv_label_set_long_mode(name,LV_LABEL_LONG_WRAP);
  lv_obj_t *state=lv_label_create(lvList);
  lv_label_set_text_fmt(state,"%s  |  Bluetooth: %s",paused?"PAUSED":(playing?"PLAYING":"STOPPED"),btConnected?"CONNECTED":"NOT CONNECTED");
  lv_obj_set_style_text_color(state,playing?lv_color_hex(0x55E28A):lv_color_hex(0xE8D070),0);
  lv_obj_t *bar=lvBottomBar();
  lvButton(bar,"PREV",UI_PREVIOUS,72,36,0x2456A6);
  lvButton(bar,paused?"PLAY":"PAUSE",UI_PAUSE,82,36,0x21834C);
  lvButton(bar,"NEXT",UI_NEXT,72,36,0x2456A6);
  lvButton(bar,"BACK",UI_BACK,72,36,0xA83D45);
}

void drawPhotos() {
  lvStartScreen("PHOTO LIBRARY");
  if(photoCount==0){lv_obj_t *empty=lv_label_create(lvList);lv_label_set_text(empty,sdReady?"No JPG/JPEG files found":"SD CARD ERROR");}
  else {lv_obj_t *count=lv_label_create(lvList);lv_label_set_text_fmt(count,"PHOTO %d-%d / %d",photoOffset+1,min(photoOffset+5,photoCount),photoCount);}
  for(int i=photoOffset;i<photoCount&&i<photoOffset+5;i++){
    String caption=String(i+1)+". "+photos[i];
    lvButton(lvList,caption.c_str(),UI_PHOTO_BASE+i,294,29,i==currentPhoto?0x176B45:0x29384D);
  }
  lv_obj_t *bar=lvBottomBar();
  lvButton(bar,"BACK",UI_BACK,88,36,0xA83D45);
  lvButton(bar,"OPEN",UI_PHOTO_OPEN,88,36,0x21834C);
  lvButton(bar,"MORE",UI_MORE,88,36,0x2456A6);
}

bool jpegOutput(int16_t x,int16_t y,uint16_t w,uint16_t h,uint16_t *bitmap) {
  if(!lvPhotoCanvas)return false;
  for(uint16_t row=0;row<h;row++){
    int py=(int)y+(int)row-38;
    if(py<0||py>=190)continue;
    for(uint16_t col=0;col<w;col++){
      int px=(int)x+(int)col;
      if(px<0||px>=320)continue;
      lvPhotoPixels[py*320+px].full=bitmap[row*w+col];
    }
  }
  return true;
}

void openPhoto(int index) {
  if(!sdReady||index<0||index>=photoCount)return;
  currentPhoto=index;
  lvStartScreen("PHOTO VIEWER");
  memset(lvPhotoPixels,0,sizeof(lvPhotoPixels));
  lvPhotoCanvas=lv_canvas_create(lvRoot);
  lv_canvas_set_buffer(lvPhotoCanvas,lvPhotoPixels,320,190,LV_IMG_CF_TRUE_COLOR);
  lv_obj_set_size(lvPhotoCanvas,320,190);
  lv_obj_align(lvPhotoCanvas,LV_ALIGN_TOP_MID,0,38);
  File photoFile=SD.open(photos[index],FILE_READ);
  if(!photoFile){lv_obj_t *err=lv_label_create(lvList);lv_label_set_text(err,"PHOTO OPEN ERROR");return;}
  TJpgDec.drawSdJpg(0,38,photoFile);
  photoFile.close();
  lv_obj_invalidate(lvPhotoCanvas);
  lv_obj_t *bar=lvBottomBar();
  lvButton(bar,"BACK",UI_BACK,88,36,0xA83D45);
  lvButton(bar,"PREV",UI_PREVIOUS,88,36,0x2456A6);
  lvButton(bar,"NEXT",UI_NEXT,88,36,0x2456A6);
  currentScreen=SCREEN_PHOTO;
}

void drawBluetooth() {
  lvStartScreen("BLUETOOTH");
  lv_obj_t *state=lv_label_create(lvList);
  lv_label_set_text_fmt(state,"%s  |  %d DEVICES",btScanning?"SCANNING":(btConnected?"CONNECTED":"READY"),btCount);
  for(int i=0;i<btCount;i++){
    String caption=String(i+1)+". "+btDevices[i].name;
    lvButton(lvList,caption.c_str(),UI_BT_BASE+i,294,29,selectedBT==i?0x176B45:0x29384D);
  }
  lv_obj_t *bar=lvBottomBar();
  lvButton(bar,"BACK",UI_BACK,88,36,0xA83D45);
  lvButton(bar,"SCAN",UI_BT_SCAN,88,36,0x2456A6);
  lvButton(bar,"CONNECT",UI_BT_CONNECT,88,36,0x21834C);
}

void handleTouch() {
  // LVGL's input driver polls the XPT2046 controller.
}

void drawScreen() {
  switch(currentScreen){
    case SCREEN_HOME:drawHome();break;
    case SCREEN_MUSIC:drawMusic();break;
    case SCREEN_PLAYER:drawPlayer();break;
    case SCREEN_BLUETOOTH:drawBluetooth();break;
    case SCREEN_PHOTOS:drawPhotos();break;
    case SCREEN_PHOTO:openPhoto(currentPhoto);break;
  }
}

// ============================================================
// SD library scans and Bluetooth discovery callbacks
// ============================================================
void scanMusic() {
  trackCount=0;trackOffset=0;
  if(!sdReady)return;
  File root=SD.open("/");
  if(!root)return;
  File entry=root.openNextFile();
  while(entry&&trackCount<MAX_TRACKS){
    if(!entry.isDirectory()){
      String name=String(entry.name());String lower=name;lower.toLowerCase();
      if(lower.endsWith(".mp3")){
        if(!name.startsWith("/"))name="/"+name;
        tracks[trackCount++]=name;
      }
    }
    entry.close();entry=root.openNextFile();
  }
  root.close();
}

void scanPhotos() {
  photoCount=0;photoOffset=0;
  if(!sdReady)return;
  File root=SD.open("/");
  if(!root)return;
  File entry=root.openNextFile();
  while(entry&&photoCount<MAX_PHOTOS){
    if(!entry.isDirectory()){
      String name=String(entry.name());String lower=name;lower.toLowerCase();
      if(lower.endsWith(".jpg")||lower.endsWith(".jpeg")){
        if(!name.startsWith("/"))name="/"+name;
        photos[photoCount++]=name;
      }
    }
    entry.close();entry=root.openNextFile();
  }
  root.close();
}

bool onDeviceFound(const char *name,uint8_t *address,int rssi) {
  if(!name||!address||btCount>=MAX_BT)return false;
  for(int i=0;i<btCount;i++)if(memcmp(btDevices[i].address,address,6)==0)return false;
  strncpy(btDevices[btCount].name,name,sizeof(btDevices[btCount].name)-1);
  btDevices[btCount].name[sizeof(btDevices[btCount].name)-1]='\0';
  memcpy(btDevices[btCount].address,address,6);
  btCount++;
  return false;
}

void onDiscovery(esp_bt_gap_discovery_state_t state) {
  btScanning=(state==ESP_BT_GAP_DISCOVERY_STARTED);
}

void onConnection(esp_a2d_connection_state_t state,void *) {
  btConnected=(state==ESP_A2D_CONNECTION_STATE_CONNECTED);
  statusText=btConnected?"Bluetooth connected":"Bluetooth disconnected";
}

void startBluetooth() {
  a2dp.set_ssid_callback(onDeviceFound);
  a2dp.set_discovery_mode_callback(onDiscovery);
  a2dp.set_on_connection_state_changed(onConnection);
  a2dp.set_data_callback(audioCallback);
  a2dp.start();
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

  // LVGL display + touch drivers (LVGL 8.3)
  lv_init();
  lv_disp_draw_buf_init(&lvDrawBuffer,lvDrawPixels,nullptr,320*12);
  lv_disp_drv_init(&lvDisplay);
  lvDisplay.hor_res=320;lvDisplay.ver_res=240;
  lvDisplay.flush_cb=lvFlush;lvDisplay.draw_buf=&lvDrawBuffer;
  lv_disp_drv_register(&lvDisplay);
  lv_indev_drv_init(&lvInput);
  lvInput.type=LV_INDEV_TYPE_POINTER;lvInput.read_cb=lvTouchRead;
  lv_indev_drv_register(&lvInput);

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
  Serial.println("===== ESPOD TOUCH 0.3 LVGL =====");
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
  static uint32_t lvLastTick=millis();
  uint32_t lvNow=millis();
  lv_tick_inc(lvNow-lvLastTick);
  lvLastTick=lvNow;
  lv_timer_handler();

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
