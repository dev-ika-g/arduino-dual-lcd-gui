/*
 spi_lcd2_fourier.ino  -  LCD2: SPI LCD 3.5" 480x320 v1.0 + Arduino Mega 2560
 Firmware protocol v3 (v2 command set plus the IS packet for any image size).
 Requires Arduino_GFX_Library (Arduino Library Manager).

 "3.5 TFT SPI 480x320 V1.0" is a PCB marking, NOT a verified controller.
 Set CONTROLLER_ST7796 below: 1 = ST7796 (default), 0 = ILI9488.

 Wiring (unchanged from spi_lcd_kernel_updated.ino):
   Hardware SPI: MOSI 51, SCK 52, MISO 50 (optional)
   CS=53, RS/DC=48, RST=49
 Verify the module accepts 5V supply and 5V logic before wiring.

 ------------------------- Serial protocol v3 -------------------------
 115200 baud. Multi-byte numbers are big-endian.

 Binary packets:
   'M''N' id:u16 x:u16 y:u16 scale:u8 px[784]
        28x28 grayscale image; zero pixels are NOT drawn (original v1 packet).
   'I''M' id:u16 x:u16 y:u16 scale:u8 flags:u8 bg:u8 px[784]
        28x28 grayscale image. flags bit0 = OPAQUE (also draw zero pixels).
        bg = gray level used to erase the previous image's footprint.
   'I''S' id:u16 x:u16 y:u16 side:u16 flags:u8 bg:u8 px[784]
        Same as IM, but drawn side x side LCD pixels (any size, e.g. 98 for a
        3.5x scale). Each source pixel becomes a 3- or 4-px block, spread evenly.
   'F''L' id:u16 gray:u8
        Fill the whole screen with one gray level (0 = black, 255 = white).

 Text lines (ASCII, terminated by \n):
   PING        -> PONG,SPI2,3
   NEXT,<id>   -> NEXT_OK,<id>   (kept so the v1 pinhole script still works)

 Replies: ARDUINO_READY at startup, DISPLAYED,<id> after drawing,
          ERROR,<reason>[,<id>] on failure.
 A new packet is accepted as soon as DISPLAYED is printed (no NEXT needed).
 If a packet stops arriving for 300 ms it is abandoned (ERROR,TIMEOUT).
*/
#include <Arduino_GFX_Library.h>
#include <string.h>
#include <stdlib.h>

#define BOARD_NAME        "SPI2"   // GUI maps SPI1 -> LCD1, SPI2 -> LCD2
#define PROTOCOL_VERSION  3

#define TFT_CS   53  // LCD_CS  -> Mega 53
#define TFT_DC   48  // LCD_RS  -> Mega 48
#define TFT_RST  49  // LCD_RST -> Mega 49

#define CONTROLLER_ST7796 1  // 1 = ST7796, 0 = ILI9488
#define TFT_ROTATION 0       // portrait: logical 320x480
#define INVERT_GRAY 0        // 1 = swap black/white on this LCD (gray -> 255 - gray)
#define FLIP_Y 1             // 1 = mirror top-to-bottom so the LCD matches the GUI preview
#define FLIP_X 1             // 1 = mirror left-to-right (needed: panels are mounted upside down)

Arduino_DataBus *bus = new Arduino_HWSPI(TFT_DC, TFT_CS);
#if CONTROLLER_ST7796
Arduino_GFX *gfx = new Arduino_ST7796(bus, TFT_RST, TFT_ROTATION);
#else
Arduino_GFX *gfx = new Arduino_ILI9488(bus, TFT_RST, TFT_ROTATION, false);
#endif

const uint8_t  IMAGE_W = 28, IMAGE_H = 28;
const uint16_t IMAGE_SIZE = 784;
const uint8_t  FLAG_OPAQUE = 0x01;
const unsigned long RX_TIMEOUT_MS = 300;

// Types must be declared before the first function: the Arduino IDE inserts
// auto-generated function prototypes there, and they reference these types.
enum RxState : uint8_t { RX_HEADER1, RX_HEADER2, RX_META, RX_IMAGE, RX_TEXT };
enum PacketType : uint8_t { PKT_MN, PKT_IM, PKT_IS, PKT_FL };

// ============================ Drawing ================================
uint8_t imageBuffer[IMAGE_SIZE];
uint16_t frameId = 0;               // last frame drawn (for NEXT)
uint16_t oldX = 0, oldY = 0;
uint16_t oldSide = 0;               // 0 = no previous image to erase
uint8_t bgGray = 0;                 // current background gray level

uint16_t gray565(uint8_t gray) {
#if INVERT_GRAY
  gray = 255 - gray;
#endif
  return ((uint16_t)(gray >> 3) << 11)
       | ((uint16_t)(gray >> 2) << 5)
       | (gray >> 3);
}

void fillScreen(uint8_t gray) {
  gfx->fillScreen(gray565(gray));
  bgGray = gray;
  oldSide = 0;
}

// Source pixel for screen column c of a row (honours FLIP_X).
inline uint8_t srcPixel(const uint8_t *row, uint8_t c) {
  return row[FLIP_X ? (IMAGE_W - 1 - c) : c];
}

// Screen offset of source pixel edge i (0..28) inside an image `side` px wide.
inline uint16_t edge(uint8_t i, uint16_t side) {
  return (uint32_t)i * side / IMAGE_W;
}

void drawImage(uint16_t x0, uint16_t y0, uint16_t side, bool opaque) {
  // Mirror the position (geometry was already validated, so this stays on screen).
#if FLIP_Y
  y0 = gfx->height() - y0 - side;
#endif
#if FLIP_X
  x0 = gfx->width() - x0 - side;
#endif
  bool sameRect = (oldSide == side && oldX == x0 && oldY == y0);
  // An opaque image in the same place overwrites everything; no erase needed.
  if (oldSide != 0 && !(opaque && sameRect))
    gfx->fillRect(oldX, oldY, oldSide, oldSide, gray565(bgGray));

  // Draw horizontal runs of identical pixels as single rectangles.
  for (uint8_t row = 0; row < IMAGE_H; ++row) {
    uint16_t top = edge(row, side), h = edge(row + 1, side) - top;
    if (h == 0) continue;                       // only when side < 28
    uint8_t srcRow = FLIP_Y ? (IMAGE_H - 1 - row) : row;
    const uint8_t *src = imageBuffer + (uint16_t)srcRow * IMAGE_W;
    uint8_t col = 0;
    while (col < IMAGE_W) {
      uint8_t g = srcPixel(src, col), run = 1;
      while (col + run < IMAGE_W && srcPixel(src, col + run) == g) ++run;
      uint16_t left = edge(col, side), w = edge(col + run, side) - left;
      if (w != 0 && (opaque || g != 0))
        gfx->fillRect(x0 + left, y0 + top, w, h, gray565(g));
      col += run;
    }
  }
  oldX = x0; oldY = y0; oldSide = side;
}

bool geometryOk(uint16_t x, uint16_t y, uint16_t side) {
  return side >= 1 &&
         (uint32_t)x + side <= (uint16_t)gfx->width() &&
         (uint32_t)y + side <= (uint16_t)gfx->height();
}

// ========================= Serial parser =============================
RxState rxState = RX_HEADER1;
PacketType packetType = PKT_MN;
char header1 = 0;
uint8_t meta[10];
uint8_t metaLen = 0, metaCount = 0;
uint16_t bytesReceived = 0;
bool discardImage = false;
uint16_t rxId = 0, rxX = 0, rxY = 0, rxSide = 28;
uint8_t rxFlags = 0, rxBg = 0;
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
  if (packetType == PKT_IS) {
    rxSide  = ((uint16_t)meta[6] << 8) | meta[7];
    rxFlags = meta[8];
    rxBg    = meta[9];
  } else {                                      // MN / IM: whole-number scale
    rxSide  = 28 * (uint16_t)meta[6];
    rxFlags = (packetType == PKT_IM) ? meta[7] : 0;
    rxBg    = (packetType == PKT_IM) ? meta[8] : bgGray;
  }
  // Bad geometry: still swallow the 784 pixels so they aren't parsed as headers.
  discardImage = !geometryOk(rxX, rxY, rxSide);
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
  drawImage(rxX, rxY, rxSide, rxFlags & FLAG_OPAQUE);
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
      else if (header1 == 'I' && b == 'S') beginMeta(PKT_IS, 10);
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
  if (!gfx->begin()) {
    Serial.println("ERROR,LCD_INIT_FAILED");
    while (true) delay(1000);
  }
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
