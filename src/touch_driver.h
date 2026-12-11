// touch_driver.h - FT6336 touch driver for LCKFB-SZPI-ESP32-S3 board (I2C 0x38)
// Ported from reference project szpi_touch.c:
//  - 13-byte touch report decode, landscape coordinate transform
//  - 3x3 virtual d-pad with diagonal support and neutral zone
//  - On-screen virtual pad drawn into LCD row cache before DMA push
// Note: FT6336 has no interrupt pin; poll via I2C only.
#ifndef TOUCH_DRIVER_H
#define TOUCH_DRIVER_H

#include <Arduino.h>
#include <Wire.h>

#define FT6336_I2C_ADDR   0x38
#define TOUCH_REPORT_LEN  13

// Touch key masks (merged into ButtonState in updateButtons())
#define TOUCH_KEY_UP      (1u << 0)
#define TOUCH_KEY_LEFT    (1u << 1)
#define TOUCH_KEY_RIGHT   (1u << 2)
#define TOUCH_KEY_DOWN    (1u << 3)
#define TOUCH_KEY_A       (1u << 4)
#define TOUCH_KEY_B       (1u << 5)
#define TOUCH_KEY_START   (1u << 6)
#define TOUCH_KEY_SELECT  (1u << 7)
#define TOUCH_KEY_MENU    (1u << 8)
#define TOUCH_KEY_OPTION  (1u << 9)

// Button rectangles in landscape full-screen coords (320x240).
// All buttons lie within the visible crop region x in [36,284).
typedef struct { int x, y, w, h; uint32_t key; const char *label; } touch_button_t;

static const touch_button_t touchButtons[] = {
    { 72,144, 32,32, TOUCH_KEY_UP,     "U" },
    { 40,176, 32,32, TOUCH_KEY_LEFT,   "L" },
    {104,176, 32,32, TOUCH_KEY_RIGHT,  "R" },
    { 72,208, 32,32, TOUCH_KEY_DOWN,   "D" },
    {212,168, 44,40, TOUCH_KEY_B,      "B" },
    {240,116, 40,44, TOUCH_KEY_A,      "A" },
    {136,216, 36,24, TOUCH_KEY_SELECT, "SEL" },
    {172,216, 40,24, TOUCH_KEY_START,  "START" },
    { 40,  4, 32,24, TOUCH_KEY_MENU,   "M" },
    {240,  4, 36,24, TOUCH_KEY_OPTION, "O" },
};

// Overall virtual-pad visibility (drawing + hit test). When hidden, the whole
// overlay (d-pad + A/B/START/SELECT/MENU/OPTION) is transparent and inert.
static bool touchShowOverlay = false;  // 默认隐藏, 超长按 IO0 可切换显示
static void setTouchOverlayVisible(bool visible) { touchShowOverlay = visible; }
static void toggleTouchOverlayVisible() { touchShowOverlay = !touchShowOverlay; }

// Hit test: 3x3 d-pad block first (diagonals + neutral zone), then rectangles.
static uint32_t touchKeysAt(int x, int y)
{
    if (x < 0 || x >= 320 || y < 0 || y >= 240) return 0;
    if (!touchShowOverlay) return 0;
    if (x >= 40 && x < 136 && y >= 144) {
        uint32_t key = 0;
        if (x < 72) key |= TOUCH_KEY_LEFT;
        else if (x >= 104) key |= TOUCH_KEY_RIGHT;
        if (y < 176) key |= TOUCH_KEY_UP;
        else if (y >= 208) key |= TOUCH_KEY_DOWN;
        return key;
    }
    for (size_t i = 4; i < sizeof(touchButtons) / sizeof(touchButtons[0]); ++i) {
        const touch_button_t *b = &touchButtons[i];
        if (x >= b->x && x < b->x + b->w && y >= b->y && y < b->y + b->h)
            return b->key;
    }
    return 0;
}
// 13-byte report decode. Returns key masks; returns 0 if comm failed (no sticky keys).
static uint32_t touchDecode(const uint8_t *packet, size_t length)
{
    if (!packet || length < 13 || (packet[0] & 0x0f) > 2) return 0;
    uint32_t keys = 0;
    for (unsigned i = 0; i < (packet[0] & 0x0f); ++i) {
        const uint8_t *p = packet + 1 + 6 * i;
        unsigned event = p[0] >> 6;
        if (event == 1 || event == 3 || (p[2] >> 4) == 0x0f) continue;
        int raw_x = ((p[0] & 0x0f) << 8) | p[1];
        int raw_y = ((p[2] & 0x0f) << 8) | p[3];
        if (raw_x > 240 || raw_y >= 320) continue;
        int y = 240 - raw_x;   // landscape: mirror X, swap axes
        if (y == 240) y = 239;
        keys |= touchKeysAt(raw_y, y);
    }
    if ((keys & (TOUCH_KEY_LEFT | TOUCH_KEY_RIGHT)) == (TOUCH_KEY_LEFT | TOUCH_KEY_RIGHT))
        keys &= ~(TOUCH_KEY_LEFT | TOUCH_KEY_RIGHT);
    if ((keys & (TOUCH_KEY_UP | TOUCH_KEY_DOWN)) == (TOUCH_KEY_UP | TOUCH_KEY_DOWN))
        keys &= ~(TOUCH_KEY_UP | TOUCH_KEY_DOWN);
    return keys;
}

// Poll current touch key masks over I2C (~0.3ms each at 400 kHz).
static uint32_t readTouchKeys()
{
    uint8_t reg = 0x02, packet[TOUCH_REPORT_LEN];
    Wire.beginTransmission(FT6336_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0;
    uint8_t got = Wire.requestFrom((uint8_t)FT6336_I2C_ADDR, (uint8_t)TOUCH_REPORT_LEN);
    if (got < TOUCH_REPORT_LEN) return 0;
    for (uint8_t i = 0; i < TOUCH_REPORT_LEN; i++) packet[i] = Wire.read();
    return touchDecode(packet, TOUCH_REPORT_LEN);
}

static bool touchReady = false;

static void initTouch()
{
    touchReady = false;
    uint8_t reg = 0xA8, id = 0;
    Wire.beginTransmission(FT6336_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return;
    if (Wire.requestFrom((uint8_t)FT6336_I2C_ADDR, (uint8_t)1) >= 1)
        id = Wire.read();
    touchReady = true;
    Serial.printf("FT6336 touch OK (chip ID 0x%02X)\n", id);
}
// 3x5 glyph bitmap, scaled up to 6x10 when drawn.
static unsigned touchGlyph(char c)
{
    switch (c) {
    case 'A': return 0x2BED; case 'B': return 0x6BAE;
    case 'D': return 0x6B6E; case 'E': return 0x79A7;
    case 'L': return 0x4927; case 'M': return 0x7FED;
    case 'O': return 0x7B6F; case 'R': return 0x7BAD;
    case 'S': return 0x79CF; case 'T': return 0x7492;
    case 'U': return 0x5B6F; default: return 0;
    }
}

// Overlay virtual pad into the LCD row cache (does NOT modify emulator framebuffer).
// pixels_be covers screen [left, left+width) for one row; index with x-left.
static void touchOverlayRow(uint16_t *pixels_be, int left, int y, int width)
{
    if (!touchShowOverlay) return;   // overlay fully hidden: skip all buttons
    for (size_t n = 0; n < sizeof(touchButtons) / sizeof(touchButtons[0]); ++n) {
        const touch_button_t *b = &touchButtons[n];
        if (y < b->y || y >= b->y + b->h) continue;
        int first = b->x > left ? b->x : left;
        int last = b->x + b->w < left + width ? b->x + b->w : left + width;
        int len = 0;
        while (b->label[len]) ++len;
        int text_x = b->x + (b->w - (len * 8 - 2)) / 2;
        int text_y = b->y + (b->h - 10) / 2;
        for (int x = first; x < last; ++x) {
            uint16_t le = (pixels_be[x - left] >> 8) | (pixels_be[x - left] << 8);
            uint16_t color = (le & 0xF7DE) >> 1;   // dim original content
            if (x == b->x || x == b->x + b->w - 1 || y == b->y || y == b->y + b->h - 1)
                color = 0xBDF7;                     // border
            int tx = x - text_x, ty = y - text_y;
            if (tx >= 0 && tx < len * 8 && ty >= 0 && ty < 10 && tx % 8 < 6) {
                unsigned bits = touchGlyph(b->label[tx / 8]);
                if ((bits >> (14 - (ty / 2) * 3 - (tx % 8) / 2)) & 1) color = 0xFFFF;
            }
            pixels_be[x - left] = (color >> 8) | (color << 8);
        }
    }
}

#endif // TOUCH_DRIVER_H