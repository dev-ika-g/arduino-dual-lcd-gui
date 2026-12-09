/*
 huga_lcd.ino  -  HUGA 3.5" 16-bit parallel TFT + Arduino Mega 2560
 Firmware protocol v2 (same command set as spi_lcd.ino).

 Wiring (unchanged from huga_parallel_mnist_updated.ino):
   DB0..DB7  = 36,37,34,35,32,33,30,31
   DB8..DB15 = 23,22,25,24,27,26,29,28
   WR=38, RS/DC=39, RST=40, CS=41
 No external display library. Uses the ILI9486-style init that already worked.

 ------------------------- Serial protocol v2 -------------------------
 115200 baud. Multi-byte numbers are big-endian.

 Binary packets:
   'M''N' id:u16 x:u16 y:u16 scale:u8 px[784]
        28x28 grayscale image; zero pixels are NOT drawn (original v1 packet).
   'I''M' id:u16 x:u16 y:u16 scale:u8 flags:u8 bg:u8 px[784]
        28x28 grayscale image. flags bit0 = OPAQUE (also draw zero pixels).
        bg = gray level used to erase the previous image's footprint.
   'F''L' id:u16 gray:u8
        Fill the whole screen with one gray level (0 = black, 255 = white).

 Text lines (ASCII, terminated by \n):
   PING        -> PONG,HUGA,2
   NEXT,<id>   -> NEXT_OK,<id>   (kept so the v1 pinhole script still works)

 Replies: ARDUINO_READY at startup, DISPLAYED,<id> after drawing,
          ERROR,<reason>[,<id>] on failure.
 A new packet is accepted as soon as DISPLAYED is printed (no NEXT needed).
 If a packet stops arriving for 300 ms it is abandoned (ERROR,TIMEOUT).
*/
#include <string.h>
#include <stdlib.h>

#define BOARD_NAME        "HUGA"
#define PROTOCOL_VERSION  2

// 1 = fast direct-port bus writes (about 10x faster).
// 0 = original digitalWrite() bus, if FAST_BUS ever misbehaves.
#define FAST_BUS 1

const uint8_t dataPins[16] = {
  36, 37, 34, 35, 32, 33, 30, 31,
  23, 22, 25, 24, 27, 26, 29, 28
};
#define TFT_WR   38
#define TFT_RS   39
#define TFT_RST  40
#define TFT_CS   41

const uint16_t TFT_WIDTH = 320, TFT_HEIGHT = 480;
const uint8_t  IMAGE_W = 28, IMAGE_H = 28;
const uint16_t IMAGE_SIZE = 784;
const uint8_t  FLAG_OPAQUE = 0x01;
const unsigned long RX_TIMEOUT_MS = 300;

// Types must be declared before the first function: the Arduino IDE inserts
// auto-generated function prototypes there, and they reference these types.
enum RxState : uint8_t { RX_HEADER1, RX_HEADER2, RX_META, RX_IMAGE, RX_TEXT };
enum PacketType : uint8_t { PKT_MN, PKT_IM, PKT_FL };

// ============================ LCD bus ================================
#if FAST_BUS
// Lookup tables map a data byte onto the (shuffled) port bits it occupies.
volatile uint8_t *loPort, *hiPort, *wrPort;
uint8_t loMask = 0, hiMask = 0, wrMask = 0;
uint8_t loLut[256], hiLut[256];
bool fastBus = false;

bool setupFastBus() {
  loPort = portOutputRegister(digitalPinToPort(dataPins[0]));
  hiPort = portOutputRegister(digitalPinToPort(dataPins[8]));
  if (loPort == hiPort) return false;
  for (uint8_t i = 0; i < 8; ++i) {
    // Every low-byte pin must share one port, every high-byte pin another.
    if (portOutputRegister(digitalPinToPort(dataPins[i])) != loPort) return false;
    if (portOutputRegister(digitalPinToPort(dataPins[i + 8])) != hiPort) return false;
    loMask |= digitalPinToBitMask(dataPins[i]);
    hiMask |= digitalPinToBitMask(dataPins[i + 8]);
  }
  for (uint16_t v = 0; v < 256; ++v) {
    uint8_t lo = 0, hi = 0;
    for (uint8_t b = 0; b < 8; ++b) {
      if (v & (1 << b)) {
        lo |= digitalPinToBitMask(dataPins[b]);
        hi |= digitalPinToBitMask(dataPins[b + 8]);
      }
    }
    loLut[v] = lo;
    hiLut[v] = hi;
  }
  wrPort = portOutputRegister(digitalPinToPort(TFT_WR));
  wrMask = digitalPinToBitMask(TFT_WR);
  return true;
}
#endif

inline void busWrite(uint16_t value) {
#if FAST_BUS
  if (fastBus) {
    *loPort = (*loPort & ~loMask) | loLut[value & 0xFF];
    *hiPort = (*hiPort & ~hiMask) | hiLut[value >> 8];
    return;
  }
#endif
  for (uint8_t i = 0; i < 16; ++i)
    digitalWrite(dataPins[i], (value >> i) & 1);
}

inline void wrStrobe() {
#if FAST_BUS
  if (fastBus) {
    *wrPort &= ~wrMask;
    __asm__ __volatile__("nop\n\tnop\n\t");
    *wrPort |= wrMask;
    return;
  }
#endif
  digitalWrite(TFT_WR, LOW);
  delayMicroseconds(1);
  digitalWrite(TFT_WR, HIGH);
}

void writeCommand(uint8_t cmd) {
  digitalWrite(TFT_CS, LOW);
  digitalWrite(TFT_RS, LOW);
  busWrite(cmd);
  wrStrobe();
  digitalWrite(TFT_CS, HIGH);
}

void writeData(uint8_t value) {
  digitalWrite(TFT_CS, LOW);
  digitalWrite(TFT_RS, HIGH);
  busWrite(value);
  wrStrobe();
  digitalWrite(TFT_CS, HIGH);
}

void setAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  writeCommand(0x2A);
  writeData(x0 >> 8); writeData(x0 & 0xFF);
  writeData(x1 >> 8); writeData(x1 & 0xFF);
  writeCommand(0x2B);
  writeData(y0 >> 8); writeData(y0 & 0xFF);
  writeData(y1 >> 8); writeData(y1 & 0xFF);
  writeCommand(0x2C);
}

// Pixel streaming after setAddressWindow().
inline void beginPixels() {
  digitalWrite(TFT_CS, LOW);
  digitalWrite(TFT_RS, HIGH);
}
inline void endPixels() {
  digitalWrite(TFT_CS, HIGH);
}
inline void pushRepeat(uint16_t color, uint32_t count) {
  busWrite(color);
  while (count--) wrStrobe();
}

void fillRectangle(int x, int y, int w, int h, uint16_t color) {
  if (w <= 0 || h <= 0) return;
  int x0 = max(0, x), y0 = max(0, y);
  int x1 = min((int)TFT_WIDTH - 1, x + w - 1);
  int y1 = min((int)TFT_HEIGHT - 1, y + h - 1);
  if (x0 > x1 || y0 > y1) return;
  setAddressWindow(x0, y0, x1, y1);
  beginPixels();
  pushRepeat(color, (uint32_t)(x1 - x0 + 1) * (y1 - y0 + 1));
  endPixels();
}

uint16_t gray565(uint8_t gray) {
  return ((uint16_t)(gray >> 3) << 11)
       | ((uint16_t)(gray >> 2) << 5)
       | (gray >> 3);
}

void initializeLCD() {
  digitalWrite(TFT_RST, HIGH); delay(50);
  digitalWrite(TFT_RST, LOW);  delay(100);
  digitalWrite(TFT_RST, HIGH); delay(150);
  writeCommand(0x01); delay(150);       // software reset
  writeCommand(0x11); delay(150);       // sleep out
  writeCommand(0x3A); writeData(0x55);  // RGB565
  writeCommand(0x36); writeData(0x48);  // portrait; same as working color test
  writeCommand(0x13);                   // normal mode
  writeCommand(0x29);                   // display on
  delay(100);
}

// ============================ Drawing ================================
uint8_t imageBuffer[IMAGE_SIZE];
uint16_t frameId = 0;               // last frame drawn (for NEXT)
uint16_t oldX = 0, oldY = 0;
uint8_t oldScale = 0;               // 0 = no previous image to erase
uint8_t bgGray = 0;                 // current background gray level

void fillScreen(uint8_t gray) {
  fillRectangle(0, 0, TFT_WIDTH, TFT_HEIGHT, gray565(gray));
  bgGray = gray;
  oldScale = 0;
}

void drawImage(uint16_t x0, uint16_t y0, uint8_t s, bool opaque) {
  bool sameRect = (oldScale == s && oldX == x0 && oldY == y0);
  // An opaque image in the same place overwrites everything; no erase needed.
  if (oldScale != 0 && !(opaque && sameRect))
    fillRectangle(oldX, oldY, 28 * oldScale, 28 * oldScale, gray565(bgGray));

  if (opaque) {
    // One address window for the whole image, streamed row by row.
    uint16_t side = 28 * s;
    setAddressWindow(x0, y0, x0 + side - 1, y0 + side - 1);
    beginPixels();
    for (uint8_t row = 0; row < IMAGE_H; ++row) {
      const uint8_t *src = imageBuffer + (uint16_t)row * IMAGE_W;
      for (uint8_t rep = 0; rep < s; ++rep)
        for (uint8_t col = 0; col < IMAGE_W; ++col)
          pushRepeat(gray565(src[col]), s);
    }
    endPixels();
  } else {
    // Transparent zeros: draw runs of identical non-zero pixels.
    for (uint8_t row = 0; row < IMAGE_H; ++row) {
      const uint8_t *src = imageBuffer + (uint16_t)row * IMAGE_W;
      uint8_t col = 0;
      while (col < IMAGE_W) {
        uint8_t g = src[col], run = 1;
        while (col + run < IMAGE_W && src[col + run] == g) ++run;
        if (g != 0)
          fillRectangle(x0 + col * s, y0 + row * s, run * s, s, gray565(g));
        col += run;
      }
    }
  }
  oldX = x0; oldY = y0; oldScale = s;
}

bool geometryOk(uint16_t x, uint16_t y, uint8_t s) {
  return s >= 1 && s <= 8 &&
         x + 28UL * s <= TFT_WIDTH &&
         y + 28UL * s <= TFT_HEIGHT;
}

// ========================= Serial parser =============================
RxState rxState = RX_HEADER1;
PacketType packetType = PKT_MN;
char header1 = 0;
uint8_t meta[9];
uint8_t metaLen = 0, metaCount = 0;
uint16_t bytesReceived = 0;
bool discardImage = false;
uint16_t rxId = 0, rxX = 0, rxY = 0;
uint8_t rxScale = 1, rxFlags = 0, rxBg = 0;
char textLine[32];
uint8_t textLen = 0;
unsigned long lastByteMs = 0;

void reply(const char *what, uint16_t id) {
  Serial.print(what); Serial.print(','); Serial.println(id);
}

void startHeader(uint8_t b) {
  if (b == 'M' || b == 'I' || b == 'F') {
    header1 = (char)b;
    rxState = RX_HEADER2;
  } else if (b == 'N' || b == 'P') {
    textLen = 0;
    textLine[textLen++] = (char)b;
    rxState = RX_TEXT;
  } else {
    rxState = RX_HEADER1;
  }
}

void beginMeta(PacketType t, uint8_t len) {
  packetType = t;
  metaLen = len;
  metaCount = 0;
  rxState = RX_META;
}

void finishMeta() {
  rxId = ((uint16_t)meta[0] << 8) | meta[1];
  if (packetType == PKT_FL) {
    fillScreen(meta[2]);
    frameId = rxId;
    reply("DISPLAYED", rxId);
    rxState = RX_HEADER1;
    return;
  }
  rxX = ((uint16_t)meta[2] << 8) | meta[3];
  rxY = ((uint16_t)meta[4] << 8) | meta[5];
  rxScale = meta[6];
  rxFlags = (packetType == PKT_IM) ? meta[7] : 0;
  rxBg    = (packetType == PKT_IM) ? meta[8] : bgGray;
  // Bad geometry: still swallow the 784 pixels so they aren't parsed as headers.
  discardImage = !geometryOk(rxX, rxY, rxScale);
  bytesReceived = 0;
  rxState = RX_IMAGE;
}

void finishImage() {
  rxState = RX_HEADER1;
  if (discardImage) {
    reply("ERROR,BAD_GEOMETRY", rxId);
    return;
  }
  bgGray = rxBg;
  drawImage(rxX, rxY, rxScale, rxFlags & FLAG_OPAQUE);
  frameId = rxId;
  reply("DISPLAYED", rxId);
}

void handleText() {
  textLine[textLen] = '\0';
  if (strcmp(textLine, "PING") == 0) {
    Serial.print("PONG,"); Serial.print(BOARD_NAME);
    Serial.print(','); Serial.println(PROTOCOL_VERSION);
  } else if (strncmp(textLine, "NEXT,", 5) == 0) {
    uint16_t requested = (uint16_t)strtoul(textLine + 5, NULL, 10);
    if (requested == frameId) reply("NEXT_OK", frameId);
    else Serial.println("ERROR,BAD_NEXT_ID");
  } else {
    Serial.println("ERROR,BAD_COMMAND");
  }
}

void handleByte(uint8_t b) {
  switch (rxState) {
    case RX_HEADER1:
      startHeader(b);
      break;
    case RX_HEADER2:
      if (header1 == 'M' && b == 'N')      beginMeta(PKT_MN, 7);
      else if (header1 == 'I' && b == 'M') beginMeta(PKT_IM, 9);
      else if (header1 == 'F' && b == 'L') beginMeta(PKT_FL, 3);
      else startHeader(b);
      break;
    case RX_META:
      meta[metaCount++] = b;
      if (metaCount == metaLen) finishMeta();
      break;
    case RX_IMAGE:
      imageBuffer[bytesReceived++] = b;
      if (bytesReceived == IMAGE_SIZE) finishImage();
      break;
    case RX_TEXT:
      if (b == '\n') {
        handleText();
        rxState = RX_HEADER1;
      } else if (b == '\r') {
        // ignore
      } else if (textLen < sizeof(textLine) - 1) {
        textLine[textLen++] = (char)b;
      } else {
        rxState = RX_HEADER1;   // overlong line: drop it
      }
      break;
  }
}

// ============================ Arduino ================================
void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 16; ++i) {
    pinMode(dataPins[i], OUTPUT);
    digitalWrite(dataPins[i], LOW);
  }
  pinMode(TFT_WR, OUTPUT);  pinMode(TFT_RS, OUTPUT);
  pinMode(TFT_RST, OUTPUT); pinMode(TFT_CS, OUTPUT);
  digitalWrite(TFT_WR, HIGH);  digitalWrite(TFT_RS, HIGH);
  digitalWrite(TFT_RST, HIGH); digitalWrite(TFT_CS, HIGH);
#if FAST_BUS
  fastBus = setupFastBus();
#endif
  initializeLCD();
  fillScreen(0);
  Serial.println("ARDUINO_READY");
}

void loop() {
  while (Serial.available() > 0) {
    lastByteMs = millis();
    handleByte((uint8_t)Serial.read());
  }
  if (rxState != RX_HEADER1 && millis() - lastByteMs > RX_TIMEOUT_MS) {
    if (rxState == RX_META || rxState == RX_IMAGE) Serial.println("ERROR,TIMEOUT");
    rxState = RX_HEADER1;
  }
}
