#include <Arduino.h>
#include <SD_MMC.h>
#include <Wire.h>
#include <vector>
#include <algorithm>
#include <cstring>
#include <String.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "nes.h"
#include "lgfx_conf.h"
#include "touch_driver.h"
#include "logo_bitmap.h"
#include "driver/i2s.h"
#include "esp_err.h"
#include "esp_timer.h"
// BLE 游戏手柄开关（设为 false 可彻底关闭 BLE 用于调试）
#ifndef ENABLE_BLE_GAMEPAD
#define ENABLE_BLE_GAMEPAD true
#endif

#if ENABLE_BLE_GAMEPAD
#include "gamepad.h"
#endif

// GPIO 物理按键开关（默认关闭）
// 立创实战派: 板载按键引脚与 SDMMC/DVP 等外设冲突 (IO47/48 被 SDMMC 占用),
// 当前版本操控已切换到 BLE 游戏手柄, 因此屏蔽 GPIO 按键, 优先保障其他外设引脚。
#ifndef ENABLE_GPIO_PAD
#define ENABLE_GPIO_PAD false
#endif

// 串口调试开关
#ifndef ENABLE_DEBUG_SERIAL
#define ENABLE_DEBUG_SERIAL false
#endif

// ================ 菜单颜色配置 (高级灰色调) ================
#define MENU_BG_COLOR       0x2104  // 深灰背景 (RGB: 32, 32, 32)
#define MENU_HEADER_COLOR   0x4A69  // 中灰标题背景 (RGB: 72, 77, 72)
#define MENU_TEXT_COLOR     0xC618  // 浅灰文字 (RGB: 192, 192, 192)
#define MENU_HIGHLIGHT_BG   0xFDE0  // 选中项背景 (RGB: 255, 255, 0)
#define MENU_ARROW_COLOR    0xAD75  // 箭头颜色 (RGB: 168, 174, 168)
#define MENU_HINT_COLOR     0x7BCF  // 提示文字颜色 (RGB: 120, 120, 120)
#define MENU_TITLE_COLOR    0xE71C  // 标题文字 (RGB: 224, 224, 224)
#define MENU_BORDER_COLOR   0x52AA  // 边框颜色 (RGB: 80, 85, 80)
#define PAUSE_OVERLAY_COLOR 0x18C3  // 暂停遮罩 (深色半透明效果)

// ================ 菜单状态 ================
enum AppState {
    STATE_MENU,     // 主菜单
    STATE_PLAYING,  // 游戏中
    STATE_PAUSED    // 暂停菜单
};

static AppState currentState = STATE_MENU;
static std::vector<String> romList;       // ROM 文件列表
static int selectedIndex = 0;             // 当前选中的游戏索引
static int scrollOffset = 0;              // 滚动偏移
static const int ITEMS_PER_PAGE = 8;      // 每页显示的游戏数量
static int pauseMenuIndex = 0;            // 暂停菜单选项索引
static constexpr int PAUSE_OPTION_COUNT = 5;
static constexpr int PAUSE_VOLUME_INDEX = 1;

// ROM 文件名可能包含 UTF-8 中文；默认 Font0 不含中文字形。
static const lgfx::IFont* MENU_ROM_FONT = &fonts::efontCN_16;
static const int MENU_ROM_NAME_MAX_WIDTH = 238;

// 按键防抖
static unsigned long lastButtonTime = 0;
static const unsigned long BUTTON_DEBOUNCE = 200;  // 200ms防抖

#if ENABLE_DEBUG_SERIAL
#define FPS_PRINT(...) Serial.printf(__VA_ARGS__)
#else
#define FPS_PRINT(...) ((void)0)
#endif

// ================ PIN定义 ================
// TF 卡: 立创实战派 SDMMC 1bit 模式 (禁止 4bit/SPI 模式)
#define SD_CLK_PIN    47
#define SD_CMD_PIN    48
#define SD_D0_PIN     21

// 系统 I2C 总线 (全局共用: SDA=IO1 SCL=IO2)
#define I2C_SDA_PIN   1
#define I2C_SCL_PIN   2

// PCA9557 IO 扩展芯片 (I2C 0x19): P0=LCD_CS P1=PA_EN P2=DVP_PWDN
#define PCA9557_ADDR          0x19
#define PCA9557_REG_INPUT     0x00
#define PCA9557_REG_OUTPUT    0x01
#define PCA9557_REG_POLARITY  0x02
#define PCA9557_REG_CONFIG    0x03

// GPIO 按键引脚定义（ENABLE_GPIO_PAD 时启用；当前默认关闭，
// 立创实战派上这些引脚被 SDMMC(47/48)/DVP 等外设占用）
#if ENABLE_GPIO_PAD
#define A_BUTTON      48
#define B_BUTTON      47
#define LEFT_BUTTON   8
#define RIGHT_BUTTON  18
#define UP_BUTTON     17
#define DOWN_BUTTON   3
#define START_BUTTON  15
#define SELECT_BUTTON 16
#endif

// I2S 音频引脚 (立创实战派: ES8311 DAC 播放 + ES7210 ADC 采集, 全双工共用时钟)
// MCLK=IO38, BCLK=IO14, WS/LRCK=IO13, I2S_DO=IO45(接ES8311), I2S_DI=IO12(接ES7210)
#define I2S_MCLK_PIN    38
#define I2S_BCLK_PIN    14
#define I2S_LRCLK_PIN   13
#define I2S_DATA_PIN    45
#define I2S_DATA_IN_PIN 12

// ES8311 音频 DAC (I2C 0x18)
#define ES8311_I2C_ADDR 0x18

// 音频参数
constexpr int AUDIO_SAMPLE_RATE = 44100;
constexpr int I2S_NUM = 0;

// ================ 全局变量 ================
NES nes;
LGFX tft;

// 屏幕参数
constexpr int SCREEN_WIDTH  = 256;
constexpr int SCREEN_HEIGHT = 240;
constexpr int TFT_OFFSET_X  = (320 - SCREEN_WIDTH) / 2; // 横向居中
constexpr int OVERSCAN_CROP_X = 4;  // 隐藏 LCD 上可见的横向卷轴边缘接缝
constexpr int DISPLAY_WIDTH = SCREEN_WIDTH - OVERSCAN_CROP_X * 2;
// 每个块的行数（用 DMA 一次推多行以减少 setAddrWindow/wait 开销）
// 8 行 = 30 次 DMA/帧，60 行 = 4 次 DMA/帧，120 行 = 2 次 DMA/帧
constexpr int BLOCK_LINES = 60;  // 增大到 60 行，240/60=4 次 DMA 每帧
constexpr int DISPLAY_BLOCK_LINES = (OVERSCAN_CROP_X > 0) ? 16 : BLOCK_LINES;

// FPS 统计变量
static uint32_t last_emulation_us = 0;  // 最近一次仿真帧耗时（微秒）
static uint32_t fps_count = 0;          // 已完成的仿真帧计数
static uint32_t fps_last_ms = 0;        // 上次打印 FPS 的时间戳
static uint32_t last_dma_us = 0;        // DMA 传输耗时
static uint32_t game_start_ms = 0;      // 当前游戏启动时间，用于启动失败保护
static uint32_t last_rendered_ms = 0;   // 最近一次成功入队渲染帧的时间

// TF 卡使用板载 SDMMC 控制器 (1bit)，不再占用 SPI 总线。
// 屏幕 SPI 总线独享 SPI2_HOST。

// 双缓冲：用于无撕裂推屏
static uint16_t* frame_buf[2] = {nullptr, nullptr};
static uint16_t* display_crop_buf = nullptr;
static volatile uint8_t render_buf_idx = 0;
// 记录最后一次被显示的缓冲索引（用于在跳帧时复用上一帧以避免闪烁）
static volatile uint8_t last_displayed_idx = 0;

static QueueHandle_t frame_queue = nullptr;

static void initializeAudio();
static void apu_task(void* arg);
static void muteAudio();

static bool gameJustEntered = false;
// 游戏暂停状态 - APU 任务使用
static volatile bool gameRunning = false;
static bool sdCardAvailable = false;  // SD 卡是否可用
#if ENABLE_BLE_GAMEPAD
static bool bleScanStarted = false;    // BLE 手柄扫描是否已启动
#endif

// 帧同步
const uint32_t FRAME_TIME_US = 16667;  // ~60 FPS (1000000 / 60)
const int CPU_CYCLES_PER_FRAME = 29780; // NES: 1.79MHz / 60fps ≈ 29780 cycles

// 抽帧开关: true=启用抽帧(性能优先), false=每帧都渲染(画面优先)
// SMB1 等游戏会用隔帧闪烁表现受伤/无敌，使用奇数周期跳帧避免锁相。
static bool ENABLE_FRAMESKIP = true;
static uint64_t next_frame_us = 0;
static uint8_t force_render_frames = 0;
static uint8_t consecutive_skipped_frames = 0;
static uint8_t frameskip_phase = 0;

// ================ IO0 调试按键 → 游戏按键注入 ================
// 按位掩码注入目标按键: 注入期间强制按下对应按键, 到 KEY_INJECT_HOLD_MS 后自动松开
#define KEY_INJECT_DOWN     0x01   // IO0 短按 → 下方向键
#define KEY_INJECT_START    0x02   // IO0 双击 → START
#define KEY_INJECT_SELECT   0x04   // IO0 长按 → SELECT
#define KEY_INJECT_HOLD_MS  80     // 注入“按下”的持续时间 (自动松开)

// 注入状态: mask 非 0 表示正在注入; start 为本次注入的起始时刻
static uint32_t debugInjectMask  = 0;
static uint32_t debugInjectStart = 0;

// 立即注入一个或多个按键 (可叠加: 未到期再注入会刷新松手时刻)
static void injectDebugKey(uint32_t mask) {
    debugInjectMask |= mask;
    debugInjectStart = millis();
}

struct ButtonState {
    uint8_t A = 0;
    uint8_t B = 0;
    uint8_t LEFT = 0;
    uint8_t RIGHT = 0;
    uint8_t UP = 0;
    uint8_t DOWN = 0;
    uint8_t START = 0;
    uint8_t SELECT = 0;
} buttons;

// 连发 (Turbo) 计数器: 每帧递增, 0-3 循环, 0-1 时激活连发按键 (50% 占空比, ~15Hz)
static uint8_t turboCounter = 0;

// ================ 函数前向声明 ================
void updateButtons();
void runFrame();
void scanROMFiles();
void playBootAnimation();
void drawBootLogo(int y, uint16_t color);
void drawMainMenu();
void drawMenuList();
void drawPauseMenu();
void drawVolumeBlocks(int x, int y, uint8_t level, bool selected);
void handleMenuInput();
void handlePauseInput();
bool loadSelectedROM();
void returnToMainMenu();
void clearScreenForGame();
bool tryInitSD();  // 尝试初始化 SD 卡

static void resetFrameScheduler(uint8_t forceRenderFrames = 2) {
    next_frame_us = 0;
    force_render_frames = forceRenderFrames;
    consecutive_skipped_frames = 0;
    frameskip_phase = 0;
    nes.requestFrameSkip(false);
}

// 从 ROM 路径生成 Save State 路径 (将 .nes 替换为 .sav)
static void getSaveStatePath(char* savePath, size_t maxLen) {
    const char* romPath = nes.getCurrentRomPath();
    strncpy(savePath, romPath, maxLen - 1);
    savePath[maxLen - 1] = '\0';
    
    // 查找最后一个 '.' 并替换扩展名
    char* dot = strrchr(savePath, '.');
    if (dot && (dot - savePath + 5) < (int)maxLen) {
        strcpy(dot, ".sav");
    } else {
        // 没有扩展名，直接追加
        strncat(savePath, ".sav", maxLen - strlen(savePath) - 1);
    }
}

// ================ 初始化函数 ================
void initializeSerial() {
#if ENABLE_DEBUG_SERIAL
    Serial.begin(115200);
    delay(500);
    
#else
    (void)0;
#endif
}

// 写入 PCA9557 寄存器 (I2C 0x19)
static void pca9557Write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(PCA9557_ADDR);
    Wire.write(reg);
    Wire.write(val);
    if (Wire.endTransmission() != 0) {
        Serial.println("PCA9557 write failed");
    }
}

// 立创实战派初始化依赖链: I2C -> PCA9557 -> LCD
// P0=LCD_CS(低选中) P1=PA_EN(高开功放) P2=DVP_PWDN(低启动摄像头)
static void initPCA9557() {
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000);
    delay(10);

    // 1. P0/P1/P2 设为输出，P3~P7 保持默认输入
    pca9557Write(PCA9557_REG_CONFIG, 0xF8);
    delay(5);
    // 2. 安全初始值: P0=1(LCD_CS禁用) P1=0(功放静音) P2=1(摄像头休眠)
    pca9557Write(PCA9557_REG_OUTPUT, 0x05);
    delay(5);
    // 3. 拉低 P0 选中屏幕 (LCD_CS 低有效), 全局保持选中
    pca9557Write(PCA9557_REG_OUTPUT, 0x04);
    delay(5);
}

// 写入 ES8311 寄存器 (I2C 0x18)
static void es8311WriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(ES8311_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    if (Wire.endTransmission() != 0) {
        Serial.println("ES8311 write failed");
    }
}

// Read ES8311 register, used for chip-ID check
static uint8_t es8311ReadReg(uint8_t reg) {
    Wire.beginTransmission(ES8311_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return 0x00;
    }
    Wire.requestFrom((uint8_t)ES8311_I2C_ADDR, (uint8_t)1);
    if (Wire.available()) {
        return Wire.read();
    }
    return 0x00;
}

// ES8311 init: 44.1kHz / 16bit / I2S std / MCLK=256*fs
// Register sequence taken from esp_codec_dev official ES8311 driver
// (slave mode / use_mclk=true / DAC only). Critical fixes vs old table:
//  - after soft-reset, write 0x00=0x80 to power the chip ON (old: only 0x1f)
//  - 0x44=0x58 enables internal reference ADCL+DACR (old 0x02 -> NO sound, KEY)
//  - 0x09/0x0a=0x0c  I2S std + 16bit (old 0x01 was left-justified format)
//  - 0x32 volume ~ -7.5dB (old 0x02 was ~ -92dB, nearly muted)
//  - 44.1kHz clock chain added (adc/dac_osr=16, bclk_div=4, lrck=0x00ff)
//  - es8311_start() power-up sequence added (0x12=0x00 enables DAC)
static void initES8311() {
    static const uint8_t es8311_regs[][2] = {
        // ---- es8311_open(): base config ----
        {0x44, 0x08},   // I2C noise shield (x2)
        {0x44, 0x08},
        {0x01, 0x30},
        {0x02, 0x00},
        {0x03, 0x10},
        {0x16, 0x24},   // MIC gain (unused)
        {0x04, 0x10},
        {0x05, 0x00},
        {0x0b, 0x00},
        {0x0c, 0x00},
        {0x10, 0x1f},   // system power
        {0x11, 0x7f},
        {0x00, 0x80},   // reset-exit, chip enable (slave, clears master bit)
        {0x00, 0x80},
        {0x01, 0x3f},   // MCLK from MCLK pin, no invert
        {0x06, 0x03},   // SCLK no invert, BCLK div=4
        {0x13, 0x10},
        {0x1b, 0x0a},   // ADC hpf (unused)
        {0x1c, 0x6a},   // ADC (unused)
        {0x44, 0x58},   // internal ref ADCL+DACR ON (KEY!)
        // ---- 16bit I2S std ----
        {0x09, 0x0c},   // DAC SDP: 16bit + I2S
        {0x0a, 0x0c},   // ADC SDP: 16bit + I2S
        // ---- 44.1kHz / MCLK 11.2896MHz clock chain ----
        {0x02, 0x00},   // pre_div=1 pre_multi=1
        {0x05, 0x00},   // adc_div=1 dac_div=1
        {0x03, 0x10},   // ss mode, adc_osr=16
        {0x04, 0x10},   // dac_osr=16
        {0x07, 0x00},   // lrck_h
        {0x08, 0xff},   // lrck_l
        {0x06, 0x03},   // bclk_div=4
        // ---- es8311_start(): power-up ----
        {0x00, 0x80},
        {0x01, 0x3f},
        {0x09, 0x0c},
        {0x0a, 0x4c},
        {0x17, 0xbf},   // ADC volume
        {0x0e, 0x02},   // system power
        {0x12, 0x00},   // enable DAC
        {0x14, 0x1a},   // system config (analog mic path)
        {0x0d, 0x01},   // power up
        {0x15, 0x40},   // ADC ramp rate
        {0x37, 0x08},   // DAC ramprate
        {0x45, 0x00},   // GP control
        {0x31, 0x00},   // unmute
        {0x32, 0xb0}    // DAC vol ~ -7.5dB (0xBF ~ 0dB)
    };
    for (int round = 0; round < 2; round++) {
        for (size_t i = 0; i < sizeof(es8311_regs) / sizeof(es8311_regs[0]); i++) {
            es8311WriteReg(es8311_regs[i][0], es8311_regs[i][1]);
        }
        delay(50);
    }
    uint8_t id1 = es8311ReadReg(0xfd);
    uint8_t id2 = es8311ReadReg(0xfe);
    Serial.printf("ES8311 initialized, ChipID=0x%02X 0x%02X\n", id1, id2);
}

void initializeScreen() {
    // 立创实战派: LCD_CS 由 PCA9557 扩展IO控制，必须先初始化 I2C 与 PCA9557
    initPCA9557();

    tft.init();
    tft.setRotation(1);  // 横屏模式
    tft.setBrightness(255);  // IO42 背光反向, 255 = 最亮
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(0, 0);
    
    // 分配双缓冲（PSRAM，释放内部 SRAM 给 BLE）
    for (int i = 0; i < 2; i++) {
        frame_buf[i] = (uint16_t*)heap_caps_malloc(
            SCREEN_WIDTH * SCREEN_HEIGHT * sizeof(uint16_t),
            MALLOC_CAP_SPIRAM  // 仅 PSRAM，不加 MALLOC_CAP_DMA 避免强制内部 SRAM
        );
        if (frame_buf[i]) {
            memset(frame_buf[i], 0, SCREEN_WIDTH * SCREEN_HEIGHT * sizeof(uint16_t));
        }
    }

    display_crop_buf = (uint16_t*)heap_caps_malloc(
        DISPLAY_WIDTH * DISPLAY_BLOCK_LINES * sizeof(uint16_t),
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL  // DMA 缓存必须用内部 SRAM（仅 8KB）
    );
}

void drawBootLogo(int y, uint16_t color) {
    const int logoX = (320 - DIJI_LOGO_W) / 2;
    tft.drawBitmap(logoX, y, DIJI_LOGO_BITS, DIJI_LOGO_W, DIJI_LOGO_H, color);

    tft.setTextColor(color, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(128, y + DIJI_LOGO_H + 12);
    tft.print("ESP32-S3 NES");
}

static bool bootLogoPixelOn(int x, int y) {
    if (x < 0 || x >= DIJI_LOGO_W || y < 0 || y >= DIJI_LOGO_H) return false;
    int byteIndex = y * ((DIJI_LOGO_W + 7) / 8) + (x >> 3);
    uint8_t mask = 0x80 >> (x & 7);
    return (pgm_read_byte(DIJI_LOGO_BITS + byteIndex) & mask) != 0;
}

static bool bootLogoBlockOn(int x, int y, int blockSize) {
    for (int yy = 0; yy < blockSize; yy++) {
        for (int xx = 0; xx < blockSize; xx++) {
            if (bootLogoPixelOn(x + xx, y + yy)) return true;
        }
    }
    return false;
}

static uint32_t bootHash(uint32_t value) {
    value ^= value >> 16;
    value *= 0x7feb352d;
    value ^= value >> 15;
    value *= 0x846ca68b;
    value ^= value >> 16;
    return value;
}

void playBootAnimation() {
    tft.fillScreen(TFT_BLACK);

    const int logoY = 74;
    const int logoX = (320 - DIJI_LOGO_W) / 2;
    const int blockSize = 3;
    const int frames = 30;

    // Logo 小方块从随机散点聚集成形。每个粒子有自己的延迟和速度，
    // 避免看起来像一个矩形整体向内收缩。
    for (int frame = 0; frame <= frames; frame++) {
        tft.fillScreen(TFT_BLACK);

        for (int by = 0; by < DIJI_LOGO_H; by += blockSize) {
            for (int bx = 0; bx < DIJI_LOGO_W; bx += blockSize) {
                if (!bootLogoBlockOn(bx, by, blockSize)) continue;

                int targetX = logoX + bx;
                int targetY = logoY + by;
                uint32_t h = bootHash((uint32_t)bx * 131u + (uint32_t)by * 17u);
                int delayFrames = h % 9;
                int travelFrames = 14 + ((h >> 8) % 12);
                int localFrame = frame - delayFrames;

                if (localFrame < 0) {
                    if ((h & 0x03) != 0) continue;
                    localFrame = 0;
                }
                if (localFrame > travelFrames) localFrame = travelFrames;

                int startX = (int)((h >> 16) % 380) - 30;
                int startY = (int)((h >> 1) % 300) - 30;
                int jitterX = (int)((h >> 24) & 0x0F) - 8;
                int jitterY = (int)((h >> 20) & 0x0F) - 8;

                int eased = localFrame * localFrame * (3 * travelFrames - 2 * localFrame);
                int denom = travelFrames * travelFrames * travelFrames;
                int x = startX + ((targetX - startX) * eased) / denom;
                int y = startY + ((targetY - startY) * eased) / denom;

                int remaining = travelFrames - localFrame;
                if (remaining > 4) {
                    x += (jitterX * remaining) / travelFrames;
                    y += (jitterY * remaining) / travelFrames;
                }

                int particleSize = 2 + ((h >> 28) & 0x03);
                if (localFrame == travelFrames) particleSize = blockSize;
                tft.fillRect(x, y, particleSize, particleSize, TFT_WHITE);
            }
        }

        delay(24);
    }

    tft.fillScreen(TFT_BLACK);
    drawBootLogo(logoY, TFT_WHITE);
    delay(2000);
}

// 在 loop() 中调用：检查帧完成并入队
static bool tryEnqueueFrame() {
    PPU& ppu = nes.getPPU();
    if (!ppu.frameReady) return false;

    // 如果本帧没有渲染（跳帧），不入队，直接清除标志
    if (!ppu.renderedThisFrame) {
        ppu.frameReady = false;
        return false;
    }

    uint8_t send_idx = render_buf_idx;
    // 如果本帧有实际渲染，发送当前渲染缓冲并切换到另一个用于下一帧渲染
    if (xQueueSend(frame_queue, &send_idx, 0) == pdTRUE) {
        // 切换到另一缓冲用于下一帧渲染
        render_buf_idx = 1 - render_buf_idx;
        ppu.frameBuffer = frame_buf[render_buf_idx];
        ppu.frameReady = false;
        last_rendered_ms = millis();
        return true;
    }
    return false;
}

// display_task：只负责 DMA 推送已渲染的帧缓冲
static void display_task(void* arg) {
    uint8_t buf_idx;
    for (;;) {
        // 等待已渲染的缓冲索引
        if (xQueueReceive(frame_queue, &buf_idx, portMAX_DELAY) != pdTRUE)
            continue;
        
        uint32_t t0 = micros();
        uint16_t* buf = frame_buf[buf_idx];
        
        tft.startWrite();
        // 分块 DMA 推送（不渲染，直接推送已渲染的缓冲）
        for (int baseY = 0; baseY < SCREEN_HEIGHT; baseY += DISPLAY_BLOCK_LINES) {
            int h = SCREEN_HEIGHT - baseY;
            if (h > DISPLAY_BLOCK_LINES) h = DISPLAY_BLOCK_LINES;
            if (display_crop_buf) {
                for (int row = 0; row < h; row++) {
                    memcpy(display_crop_buf + row * DISPLAY_WIDTH,
                           buf + (baseY + row) * SCREEN_WIDTH + OVERSCAN_CROP_X,
                           DISPLAY_WIDTH * sizeof(uint16_t));
                    // Virtual pad overlay: write directly into LCD TX cache (big-endian), keep source framebuffer untouched
                    touchOverlayRow(display_crop_buf + row * DISPLAY_WIDTH,
                                    TFT_OFFSET_X + OVERSCAN_CROP_X,
                                    baseY + row, DISPLAY_WIDTH);
                }
                tft.setAddrWindow(TFT_OFFSET_X + OVERSCAN_CROP_X, baseY, DISPLAY_WIDTH, h);
                tft.pushPixelsDMA(display_crop_buf, DISPLAY_WIDTH * h);
                tft.waitDMA();
            } else {
                for (int row = 0; row < h; row++) {
                    tft.setAddrWindow(TFT_OFFSET_X + OVERSCAN_CROP_X, baseY + row, DISPLAY_WIDTH, 1);
                    tft.pushPixelsDMA(buf + (baseY + row) * SCREEN_WIDTH + OVERSCAN_CROP_X, DISPLAY_WIDTH);
                    tft.waitDMA();
                }
            }
        }
        tft.endWrite();
        // 记录最后一次显示的缓冲索引
        last_displayed_idx = buf_idx;
        last_dma_us = micros() - t0;

        // DMA 推屏会在 CPU0 上连续占用较久；明确让出一小段时间，
        // 避免稳定 60FPS 场景下 IDLE0 长时间得不到运行而触发 task WDT。
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// 行级帧调度（方法1使用）
void runFrame() {
    const int SCANLINES_PER_FRAME = 262;
    for (int i = 0; i < SCANLINES_PER_FRAME; ++i) {
        nes.stepScanline();
    }
}

void initializeButtons() {
    // 立创实战派: GPIO 物理按键已屏蔽 (默认 ENABLE_GPIO_PAD=false),
    // 操作输入全部由 BLE 游戏手柄提供。
#if ENABLE_GPIO_PAD
    // 需要根据实际硬件布局调整这些引脚
    pinMode(A_BUTTON, INPUT_PULLUP);
    pinMode(B_BUTTON, INPUT_PULLUP);
    pinMode(LEFT_BUTTON, INPUT_PULLUP);
    pinMode(RIGHT_BUTTON, INPUT_PULLUP);
    pinMode(UP_BUTTON, INPUT_PULLUP);
    pinMode(DOWN_BUTTON, INPUT_PULLUP);
    pinMode(START_BUTTON, INPUT_PULLUP);
    pinMode(SELECT_BUTTON, INPUT_PULLUP);
#else
    (void)0;
#endif
}

// 等待 BLE 游戏手柄指定按键全部松开 (GPIO 按键已屏蔽时的释放检测)
static void waitGamepadRelease(uint32_t mask) {
#if ENABLE_BLE_GAMEPAD
    while ((g_btnCode & mask) != 0) {
        delay(10);
    }
#endif
}

#if ENABLE_GPIO_PAD
// 从 GPIO 方向键计算 HAT 值，参考 BLE 手柄的复合键映射
static uint8_t getGpioHat() {
    bool up    = !digitalRead(UP_BUTTON);
    bool down  = !digitalRead(DOWN_BUTTON);
    bool left  = !digitalRead(LEFT_BUTTON);
    bool right = !digitalRead(RIGHT_BUTTON);

    if (up && right)        return HAT_UP_RT;
    if (down && right)      return HAT_DN_RT;
    if (down && left)       return HAT_DN_LT;
    if (up && left)         return HAT_UP_LT;
    if (up)                 return HAT_UP;
    if (down)               return HAT_DOWN;
    if (left)               return HAT_LEFT;
    if (right)              return HAT_RIGHT;
    return HAT_NONE;
}
#endif

void updateButtons() {
#if ENABLE_GPIO_PAD
    // 直接读取按键状态 (INPUT_PULLUP: 按下=0, 松开=1)
    buttons.A      = !digitalRead(A_BUTTON);
    buttons.B      = !digitalRead(B_BUTTON);
    buttons.START  = !digitalRead(START_BUTTON);
    buttons.SELECT = !digitalRead(SELECT_BUTTON);

    // 方向键：通过 GPIO HAT 值映射，支持 8 方向（含 4 个斜方向）
    uint8_t gpioHat = getGpioHat();
    buttons.UP    = (gpioHat == HAT_UP    || gpioHat == HAT_UP_RT  || gpioHat == HAT_UP_LT)  ? 1 : 0;
    buttons.DOWN  = (gpioHat == HAT_DOWN  || gpioHat == HAT_DN_RT  || gpioHat == HAT_DN_LT)  ? 1 : 0;
    buttons.LEFT  = (gpioHat == HAT_LEFT  || gpioHat == HAT_UP_LT  || gpioHat == HAT_DN_LT)  ? 1 : 0;
    buttons.RIGHT = (gpioHat == HAT_RIGHT || gpioHat == HAT_UP_RT  || gpioHat == HAT_DN_RT)  ? 1 : 0;
#else
    // GPIO 按键屏蔽: 每帧先清零，仅由 BLE 手柄写入
    memset(&buttons, 0, sizeof(buttons));
#endif

#if ENABLE_BLE_GAMEPAD
    // 合并 BLE 游戏手柄输入（手柄 + GPIO 按键同时生效）
    static constexpr int16_t ANALOG_THRESHOLD = 64;  // 摇杆死区阈值

    // D-Pad 或左摇杆 → 方向键（与 GPIO HAT 值合并，任一来源按下即生效）
    if (g_hat == HAT_UP     || g_hat == HAT_UP_RT  || g_hat == HAT_UP_LT  ||
        g_axisLY < -ANALOG_THRESHOLD) {
        buttons.UP = 1;
    }
    if (g_hat == HAT_DOWN   || g_hat == HAT_DN_RT  || g_hat == HAT_DN_LT  ||
        g_axisLY > ANALOG_THRESHOLD) {
        buttons.DOWN = 1;
    }
    if (g_hat == HAT_LEFT   || g_hat == HAT_UP_LT  || g_hat == HAT_DN_LT  ||
        g_axisLX < -ANALOG_THRESHOLD) {
        buttons.LEFT = 1;
    }
    if (g_hat == HAT_RIGHT  || g_hat == HAT_UP_RT  || g_hat == HAT_DN_RT  ||
        g_axisLX > ANALOG_THRESHOLD) {
        buttons.RIGHT = 1;
    }

    // 按钮映射
    if (g_btnCode & BTN_A)      buttons.A = 1;
    if (g_btnCode & BTN_B)      buttons.B = 1;
    if (g_btnCode & BTN_START)  buttons.START = 1;
    if (g_btnCode & BTN_SELECT) buttons.SELECT = 1;

    // 连发 (Turbo) 按键映射: X → A 连发, Y → B 连发
    // turboCounter 每帧递增, 0-1 时激活 (~15Hz), 其余帧释放
    if (g_btnCode & BTN_X) {
        if (turboCounter < 2) buttons.A = 1;
    }
    if (g_btnCode & BTN_Y) {
        if (turboCounter < 2) buttons.B = 1;
    }
#endif

    // IO0 调试按键注入: 注入期间强制按下对应按键, 超时自动松开
    if (debugInjectMask != 0) {
        if ((uint32_t)(millis() - debugInjectStart) < KEY_INJECT_HOLD_MS) {
            if (debugInjectMask & KEY_INJECT_DOWN)    buttons.DOWN = 1;
            if (debugInjectMask & KEY_INJECT_START)   buttons.START = 1;
            if (debugInjectMask & KEY_INJECT_SELECT)  buttons.SELECT = 1;
        } else {
            debugInjectMask = 0;
        }
    }
    // Merge FT6336 touch keys (polled; coexists with BLE pad and IO0 debug key)
    if (touchReady) {
        uint32_t tk = readTouchKeys();
        if (tk & TOUCH_KEY_UP)      buttons.UP = 1;
        if (tk & TOUCH_KEY_DOWN)    buttons.DOWN = 1;
        if (tk & TOUCH_KEY_LEFT)    buttons.LEFT = 1;
        if (tk & TOUCH_KEY_RIGHT)   buttons.RIGHT = 1;
        if (tk & TOUCH_KEY_A)       buttons.A = 1;
        if (tk & TOUCH_KEY_B)       buttons.B = 1;
        if (tk & TOUCH_KEY_START)   buttons.START = 1;
        if (tk & TOUCH_KEY_SELECT)  buttons.SELECT = 1;
        if (tk & TOUCH_KEY_OPTION)  buttons.SELECT = 1;   // OPTION -> SELECT
        if (tk & TOUCH_KEY_MENU)  { buttons.START = 1; buttons.SELECT = 1; }  // MENU -> pause combo
    }
}

// ================ 清除屏幕边缘，进入游戏前调用 ================
void clearScreenForGame() {
    // 屏幕 320x240, 游戏区域居中显示，左右 overscan 裁边保持黑色
    
    // 先停止 DMA，确保不会覆盖我们的清屏操作
    tft.waitDMA();
    
    // 直接清除左右边缘区域（这些区域 DMA 不会触碰）
    tft.startWrite();
    tft.fillRect(0, 0, TFT_OFFSET_X + OVERSCAN_CROP_X, 240, TFT_BLACK);
    tft.fillRect(TFT_OFFSET_X + OVERSCAN_CROP_X, 0, DISPLAY_WIDTH, 240, TFT_BLACK);
    tft.fillRect(TFT_OFFSET_X + SCREEN_WIDTH - OVERSCAN_CROP_X, 0,
                 TFT_OFFSET_X + OVERSCAN_CROP_X, 240, TFT_BLACK);
    tft.endWrite();
    
    // 同时清空帧缓冲区，防止 DMA 任务推送旧数据
    if (frame_buf[0]) {
        memset(frame_buf[0], 0, SCREEN_WIDTH * SCREEN_HEIGHT * sizeof(uint16_t));
    }
    if (frame_buf[1]) {
        memset(frame_buf[1], 0, SCREEN_WIDTH * SCREEN_HEIGHT * sizeof(uint16_t));
    }
    
    // 清空帧队列中的待处理帧
    uint8_t dummy;
    while (xQueueReceive(frame_queue, &dummy, 0) == pdTRUE) {
        // 清空队列
    }
}

bool tryInitSD() {
    // 立创实战派: TF 卡仅支持 SDMMC 1bit (CLK=IO47 CMD=IO48 DAT0=IO21)
    SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);

    // 第二个参数 true = 强制 1bit 模式, 禁止 4bit / SPI
    if (!SD_MMC.begin("/sdcard", true)) {
        Serial.println("SD card init failed or not inserted");
        sdCardAvailable = false;
        return false;
    }
    
    Serial.println("SD card initialized");
    sdCardAvailable = true;
    return true;
}

void initializeSD() {
    tryInitSD();
}

// ================ ROM 文件扫描 ================
void scanROMFiles() {
    romList.clear();
    
    File root = SD_MMC.open("/");
    if (!root) {
        Serial.println("Failed to open root directory");
        return;
    }
    
    while (true) {
        File entry = root.openNextFile();
        if (!entry) break;
        
        if (!entry.isDirectory()) {
            String filename = entry.name();
            
            // 跳过 macOS 元数据文件 (以 ._ 开头)
            String basename = filename;
            int lastSlash = filename.lastIndexOf('/');
            if (lastSlash >= 0) {
                basename = filename.substring(lastSlash + 1);
            }
            if (basename.startsWith("._")) {
                entry.close();
                continue;
            }
            
            // 检查是否为 .nes 文件
            if (filename.endsWith(".nes") || filename.endsWith(".NES") || 
                filename.endsWith(".Nes")) {
                // 确保路径以 / 开头
                if (!filename.startsWith("/")) {
                    filename = "/" + filename;
                }
                romList.push_back(filename);
                Serial.printf("Found ROM: %s\n", filename.c_str());
            }
        }
        entry.close();
    }
    root.close();
    
    Serial.printf("Total ROMs found: %d\n", romList.size());
    
    // 排序 ROM 列表
    std::sort(romList.begin(), romList.end());
}

static int nextUtf8CharIndex(const String& text, int index) {
    const int length = text.length();
    if (index >= length) return length;

    uint8_t lead = (uint8_t)text[index];
    int charBytes = 1;
    if ((lead & 0xE0) == 0xC0) {
        charBytes = 2;
    } else if ((lead & 0xF0) == 0xE0) {
        charBytes = 3;
    } else if ((lead & 0xF8) == 0xF0) {
        charBytes = 4;
    }

    if (index + charBytes > length) return length;
    for (int i = 1; i < charBytes; i++) {
        if (((uint8_t)text[index + i] & 0xC0) != 0x80) return index + 1;
    }
    return index + charBytes;
}

static String trimTextToPixelWidth(const String& text, int maxWidth, const lgfx::IFont* font) {
    if (tft.textWidth(text, font) <= maxWidth) return text;

    const String ellipsis = "...";
    int ellipsisWidth = tft.textWidth(ellipsis, font);
    if (ellipsisWidth >= maxWidth) return "";

    String result;
    for (int i = 0; i < text.length();) {
        int next = nextUtf8CharIndex(text, i);
        String candidate = result + text.substring(i, next) + ellipsis;
        if (tft.textWidth(candidate, font) > maxWidth) break;

        result += text.substring(i, next);
        i = next;
    }

    return result + ellipsis;
}

static String getROMDisplayName(const String& romPath) {
    String displayName = romPath;
    int lastSlash = displayName.lastIndexOf('/');
    if (lastSlash >= 0) {
        displayName = displayName.substring(lastSlash + 1);
    }

    int dotPos = displayName.lastIndexOf('.');
    if (dotPos > 0) {
        displayName = displayName.substring(0, dotPos);
    }

    return trimTextToPixelWidth(displayName, MENU_ROM_NAME_MAX_WIDTH, MENU_ROM_FONT);
}

static void drawROMDisplayName(const String& romPath, int x, int y, uint16_t color) {
    tft.setTextSize(1);
    tft.setTextColor(color);
    tft.drawString(getROMDisplayName(romPath), x, y, MENU_ROM_FONT);
}

// ================ 主菜单绘制 ================
void drawMainMenu() {
    tft.fillScreen(MENU_BG_COLOR);
    
    // ===== 头部标题 =====
    tft.fillRect(0, 0, 320, 36, MENU_HEADER_COLOR);
    tft.drawRect(0, 0, 320, 36, MENU_BORDER_COLOR);
    
    // 绘制 DiJi-NES 标题
    tft.setTextColor(MENU_TITLE_COLOR);
    tft.setTextSize(2);
    tft.setCursor(105, 10);
    tft.print("DIJI-NES");
    
    // 装饰线
    tft.drawFastHLine(20, 34, 280, MENU_BORDER_COLOR);
    
    // ===== 游戏列表区域 =====
    int listStartY = 44;
    int itemHeight = 20;
    int listWidth = 280;
    int listX = 20;
    
    // 绘制列表边框
    tft.drawRect(listX - 2, listStartY - 2, listWidth + 4, ITEMS_PER_PAGE * itemHeight + 4, MENU_BORDER_COLOR);
    
    if (romList.empty()) {
        tft.setTextColor(MENU_HINT_COLOR);
        tft.setTextSize(1);
        if (!sdCardAvailable) {
            // SD 卡未插入
            tft.setCursor(60, listStartY + 40);
            tft.print("No SD card detected");
            tft.setCursor(40, listStartY + 60);
            tft.print("Please insert SD card with");
            tft.setCursor(40, listStartY + 75);
            tft.print(".nes ROM files");
            tft.setCursor(50, listStartY + 100);
            tft.setTextColor(MENU_ARROW_COLOR);
            tft.print("Press A to retry");
        } else {
            // SD 卡已插入但没有 ROM
            tft.setCursor(80, listStartY + 60);
            tft.print("No ROM files found on SD card");
            tft.setCursor(90, listStartY + 80);
            tft.print("Please add .nes files");
        }
    } else {
        // 计算分页信息
        int totalPages = (romList.size() + ITEMS_PER_PAGE - 1) / ITEMS_PER_PAGE;
        int currentPage = scrollOffset / ITEMS_PER_PAGE + 1;
        
        tft.setTextSize(1);
        
        for (int i = 0; i < ITEMS_PER_PAGE; i++) {
            int romIndex = scrollOffset + i;
            if (romIndex >= (int)romList.size()) break;
            
            int itemY = listStartY + i * itemHeight;
            
            // 高亮选中项
            if (romIndex == selectedIndex) {
                tft.fillRect(listX, itemY, listWidth, itemHeight - 1, MENU_HIGHLIGHT_BG);
                
                // 右侧箭头指示器
                tft.setTextColor(MENU_ARROW_COLOR);
                tft.setCursor(listX + listWidth - 20, itemY + 6);
                tft.print("<");
                
                // 左侧也加箭头
                tft.setCursor(listX + 4, itemY + 6);
                tft.print(">");
                
                tft.setTextColor(MENU_TITLE_COLOR);
            } else {
                tft.setTextColor(MENU_TEXT_COLOR);
            }
            
            drawROMDisplayName(romList[romIndex], listX + 18, itemY + 2,
                               romIndex == selectedIndex ? MENU_TITLE_COLOR : MENU_TEXT_COLOR);
        }
        
        // 分页信息
        tft.setTextColor(MENU_HINT_COLOR);
        tft.setCursor(270, listStartY + ITEMS_PER_PAGE * itemHeight + 6);
        char pageInfo[16];
        snprintf(pageInfo, sizeof(pageInfo), "%d/%d", currentPage, totalPages);
        tft.print(pageInfo);
    }
    
    // ===== 底部操作提示 =====
    int hintY = 210;
    tft.fillRect(0, hintY, 320, 30, MENU_HEADER_COLOR);
    tft.drawFastHLine(0, hintY, 320, MENU_BORDER_COLOR);
    
    tft.setTextColor(MENU_HINT_COLOR);
    tft.setTextSize(1);
    tft.setCursor(60, hintY + 10);
    tft.print("UP/DOWN: Select    START: Play Game");
}

// ================ 暂停菜单绘制 ================
void drawPauseMenu() {
    // 在游戏画面上绘制半透明遮罩
    // 由于硬件限制，我们用条纹效果模拟半透明
    for (int y = 0; y < 240; y += 2) {
        tft.drawFastHLine(TFT_OFFSET_X, y, SCREEN_WIDTH, PAUSE_OVERLAY_COLOR);
    }
    
    // 暂停菜单框
    int menuWidth = 160;
    int menuHeight = 154;  // 增加高度以容纳更多选项
    int menuX = (320 - menuWidth) / 2;
    int menuY = (240 - menuHeight) / 2;
    
    // 背景
    tft.fillRect(menuX, menuY, menuWidth, menuHeight, MENU_BG_COLOR);
    tft.drawRect(menuX, menuY, menuWidth, menuHeight, MENU_BORDER_COLOR);
    tft.drawRect(menuX + 1, menuY + 1, menuWidth - 2, menuHeight - 2, MENU_BORDER_COLOR);
    
    // 标题
    tft.setTextColor(MENU_TITLE_COLOR);
    tft.setTextSize(2);
    tft.setCursor(menuX + 40, menuY + 10);
    tft.print("PAUSED");
    
    // 分隔线
    tft.drawFastHLine(menuX + 10, menuY + 32, menuWidth - 20, MENU_BORDER_COLOR);
    
    // 菜单选项 - 添加 Volume 和 Save/Load State
    const char* options[] = {"Continue", "Volume", "Save State", "Load State", "Exit to Menu"};
    tft.setTextSize(1);
    
    for (int i = 0; i < PAUSE_OPTION_COUNT; i++) {
        int optY = menuY + 40 + i * 20;
        
        if (i == pauseMenuIndex) {
            tft.fillRect(menuX + 10, optY - 2, menuWidth - 20, 18, MENU_HIGHLIGHT_BG);
            tft.setTextColor(MENU_ARROW_COLOR);
            tft.setCursor(menuX + 20, optY + 3);
            tft.print("> ");
            tft.setTextColor(MENU_TITLE_COLOR);
        } else {
            tft.setTextColor(MENU_TEXT_COLOR);
            tft.setCursor(menuX + 20, optY + 3);
            tft.print("  ");
        }
        
        tft.print(options[i]);
        if (i == PAUSE_VOLUME_INDEX) {
            drawVolumeBlocks(menuX + 82, optY + 3, nes.apu.getVolumeLevel(), i == pauseMenuIndex);
        }
    }
    
    // 操作提示
    tft.setTextColor(MENU_HINT_COLOR);
    tft.setCursor(menuX + 15, menuY + menuHeight - 12);
    tft.print("UP/DOWN: Select  L/R: Vol");
}

void drawVolumeBlocks(int x, int y, uint8_t level, bool selected) {
    const int blockW = 10;
    const int blockH = 8;
    const int gap = 3;
    uint16_t filled = selected ? MENU_TITLE_COLOR : MENU_TEXT_COLOR;
    uint16_t empty = selected ? MENU_ARROW_COLOR : MENU_BORDER_COLOR;

    for (int i = 0; i < 5; i++) {
        int bx = x + i * (blockW + gap);
        tft.drawRect(bx, y, blockW, blockH, empty);
        if (i < level) {
            tft.fillRect(bx + 2, y + 2, blockW - 4, blockH - 4, filled);
        } else {
            tft.fillRect(bx + 2, y + 2, blockW - 4, blockH - 4,
                         selected ? MENU_HIGHLIGHT_BG : MENU_BG_COLOR);
        }
    }
}

// ================ 菜单输入处理 ================
void handleMenuInput() {
    unsigned long now = millis();
    if (now - lastButtonTime < BUTTON_DEBOUNCE) return;
    
    updateButtons();
    
    if (romList.empty()) {
        // 无 ROM 或无 SD 卡时，A 键重试 SD 初始化
        if (buttons.A) {
            lastButtonTime = now;
            SD_MMC.end();
            delay(100);
            if (tryInitSD()) {
                scanROMFiles();
            }
            drawMainMenu();
        }
        return;
    }
    
    bool buttonPressed = false;
    
    // 上移选择
    if (buttons.UP) {
        if (selectedIndex > 0) {
            selectedIndex--;
            // 调整滚动
            if (selectedIndex < scrollOffset) {
                scrollOffset = selectedIndex;
            }
            buttonPressed = true;
        }
    }
    
    // 下移选择
    if (buttons.DOWN) {
        if (selectedIndex < (int)romList.size() - 1) {
            selectedIndex++;
            // 调整滚动
            if (selectedIndex >= scrollOffset + ITEMS_PER_PAGE) {
                scrollOffset = selectedIndex - ITEMS_PER_PAGE + 1;
            }
            buttonPressed = true;
        }
    }
    
    // 确认选择
    if (buttons.START || buttons.A) {
        if (loadSelectedROM()) {
            currentState = STATE_PLAYING;
        }
        buttonPressed = true;
    }
    
    if (buttonPressed) {
        lastButtonTime = now;
        // 使用局部刷新减少闪烁
        drawMenuList();
    }
}

// ================ 绘制菜单列表区域（局部刷新） ================
void drawMenuList() {
    int listStartY = 44;
    int itemHeight = 20;
    int listWidth = 280;
    int listX = 20;
    
    // 清除列表区域
    tft.fillRect(listX, listStartY, listWidth, ITEMS_PER_PAGE * itemHeight, MENU_BG_COLOR);
    
    if (romList.empty()) return;
    
    tft.setTextSize(1);
    
    for (int i = 0; i < ITEMS_PER_PAGE; i++) {
        int romIndex = scrollOffset + i;
        if (romIndex >= (int)romList.size()) break;
        
        int itemY = listStartY + i * itemHeight;
        
        // 高亮选中项
        if (romIndex == selectedIndex) {
            tft.fillRect(listX, itemY, listWidth, itemHeight - 1, MENU_HIGHLIGHT_BG);
            
            // 右侧箭头指示器
            tft.setTextColor(MENU_ARROW_COLOR);
            tft.setCursor(listX + listWidth - 20, itemY + 6);
            tft.print("<");
            
            // 左侧也加箭头
            tft.setCursor(listX + 4, itemY + 6);
            tft.print(">");
            
            tft.setTextColor(MENU_TITLE_COLOR);
        } else {
            tft.setTextColor(MENU_TEXT_COLOR);
        }
        
        drawROMDisplayName(romList[romIndex], listX + 18, itemY + 2,
                           romIndex == selectedIndex ? MENU_TITLE_COLOR : MENU_TEXT_COLOR);
    }
    
    // 更新分页信息
    int totalPages = (romList.size() + ITEMS_PER_PAGE - 1) / ITEMS_PER_PAGE;
    int currentPage = scrollOffset / ITEMS_PER_PAGE + 1;
    tft.setTextColor(MENU_HINT_COLOR);
    tft.fillRect(260, listStartY + ITEMS_PER_PAGE * itemHeight + 2, 50, 14, MENU_BG_COLOR);
    tft.setCursor(270, listStartY + ITEMS_PER_PAGE * itemHeight + 6);
    char pageInfo[16];
    snprintf(pageInfo, sizeof(pageInfo), "%d/%d", currentPage, totalPages);
    tft.print(pageInfo);
}

// ================ 暂停输入处理 ================
void handlePauseInput() {
    unsigned long now = millis();
    if (now - lastButtonTime < BUTTON_DEBOUNCE) return;
    
    updateButtons();
    
    bool buttonPressed = false;
    
    if (buttons.UP) {
        if (pauseMenuIndex > 0) {
            pauseMenuIndex--;
            buttonPressed = true;
        }
    }
    
    if (buttons.DOWN) {
        if (pauseMenuIndex < PAUSE_OPTION_COUNT - 1) {
            pauseMenuIndex++;
            buttonPressed = true;
        }
    }

    if (pauseMenuIndex == PAUSE_VOLUME_INDEX && (buttons.LEFT || buttons.RIGHT)) {
        uint8_t level = nes.apu.getVolumeLevel();
        if (buttons.LEFT && level > 0) {
            nes.apu.setVolumeLevel(level - 1);
            buttonPressed = true;
        } else if (buttons.RIGHT && level < 5) {
            nes.apu.setVolumeLevel(level + 1);
            buttonPressed = true;
        }
    }
    
    if (buttons.A || buttons.START) {
        // 等待按键释放
        delay(100);
        waitGamepadRelease(BTN_A | BTN_START);
        delay(50);
        
        if (pauseMenuIndex == 0) {
            // Continue - 清屏后继续游戏
            clearScreenForGame();
            resetFrameScheduler(3);
            gameRunning = true;  // 恢复音频
            currentState = STATE_PLAYING;
        } else if (pauseMenuIndex == PAUSE_VOLUME_INDEX) {
            uint8_t level = nes.apu.getVolumeLevel();
            nes.apu.setVolumeLevel(level < 5 ? level + 1 : 0);
            drawPauseMenu();
        } else if (pauseMenuIndex == 2) {
            // Save State
            tft.fillScreen(TFT_BLACK);
            tft.setTextColor(MENU_TITLE_COLOR);
            tft.setTextSize(2);
            tft.setCursor(80, 110);
            tft.print("Saving...");
            
            char savePath[128];
            getSaveStatePath(savePath, sizeof(savePath));
            if (nes.saveState(savePath)) {
                tft.fillScreen(TFT_BLACK);
                tft.setTextColor(0x07E0);  // 绿色成功提示
                tft.setTextSize(2);
                tft.setCursor(60, 110);
                tft.print("State Saved!");
                delay(1000);
            } else {
                tft.fillScreen(TFT_BLACK);
                tft.setTextColor(0xF800);  // 红色错误提示
                tft.setTextSize(2);
                tft.setCursor(60, 110);
                tft.print("Save Failed!");
                delay(1500);
            }
            
            // 返回游戏
            clearScreenForGame();
            resetFrameScheduler(3);
            gameRunning = true;
            currentState = STATE_PLAYING;
        } else if (pauseMenuIndex == 3) {
            // Load State
            tft.fillScreen(TFT_BLACK);
            tft.setTextColor(MENU_TITLE_COLOR);
            tft.setTextSize(2);
            tft.setCursor(80, 110);
            tft.print("Loading...");
            
            char savePath[128];
            getSaveStatePath(savePath, sizeof(savePath));
            if (nes.loadState(savePath)) {
                tft.fillScreen(TFT_BLACK);
                tft.setTextColor(0x07E0);  // 绿色成功提示
                tft.setTextSize(2);
                tft.setCursor(60, 110);
                tft.print("State Loaded!");
                delay(1000);
            } else {
                tft.fillScreen(TFT_BLACK);
                tft.setTextColor(0xF800);  // 红色错误提示
                tft.setTextSize(2);
                tft.setCursor(60, 110);
                tft.print("Load Failed!");
                tft.setTextColor(MENU_HINT_COLOR);
                tft.setTextSize(1);
                tft.setCursor(50, 140);
                tft.print("No save state found");
                delay(1500);
            }
            
            // 返回游戏
            clearScreenForGame();
            resetFrameScheduler(3);
            gameRunning = true;
            currentState = STATE_PLAYING;
        } else {
            // Exit to Menu
            returnToMainMenu();
        }
        return;  // 直接返回，不需要后续处理
    }
    
    // B 按钮也返回游戏
    if (buttons.B) {
        delay(100);
        waitGamepadRelease(BTN_B);
        delay(50);
        clearScreenForGame();
        resetFrameScheduler(3);
        gameRunning = true;  // 恢复音频
        currentState = STATE_PLAYING;
        return;
    }
    
    if (buttonPressed) {
        lastButtonTime = now;
        if (currentState == STATE_PAUSED) {
            drawPauseMenu();
        }
    }
}

// ================ 加载选中的ROM ================
bool loadSelectedROM() {
    if (selectedIndex < 0 || selectedIndex >= (int)romList.size()) {
        return false;
    }
    
    const char* romPath = romList[selectedIndex].c_str();
    Serial.printf("Loading ROM: %s\n", romPath);
    
    // 显示加载中
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(MENU_TITLE_COLOR);
    tft.setTextSize(2);
    tft.setCursor(100, 110);
    tft.print("Loading...");
    
    if (!nes.loadROM(romPath)) {
        Serial.printf("Failed to load ROM: %s\n", romPath);
        tft.fillScreen(TFT_BLACK);
        tft.setTextColor(0xF800);  // 红色错误提示
        tft.setTextSize(2);
        tft.setCursor(60, 100);
        tft.print("Load Failed!");
        tft.setTextColor(MENU_HINT_COLOR);
        tft.setTextSize(1);
        tft.setCursor(40, 130);
        tft.print("Unsupported mapper or bad ROM");
        tft.setCursor(50, 150);
        tft.print("Supported: Mapper 0-4");
        tft.setCursor(60, 170);
        tft.print("Returning to menu...");
        delay(3000);
        tft.fillScreen(MENU_BG_COLOR);
        drawMainMenu();
        return false;
    }
    
    nes.reset();
    
    // 应用抽帧开关设置
    nes.setFrameskipEnabled(ENABLE_FRAMESKIP);
    
    // 设置 PPU 的帧缓冲
    nes.getPPU().frameBuffer = frame_buf[render_buf_idx];
    
    // 彻底清屏为黑色 (清除菜单残留)
    clearScreenForGame();
    
    // 开始运行游戏并启用音频
    resetFrameScheduler(3);
    game_start_ms = millis();
    last_rendered_ms = 0;
    gameRunning = true;
    Serial.println("ROM loaded successfully");

    gameJustEntered = true;
    return true;
}

// ================ 返回主菜单 ================
void returnToMainMenu() {
    // 停止游戏并静音
    gameRunning = false;
    muteAudio();
    
    currentState = STATE_MENU;
    selectedIndex = 0;
    scrollOffset = 0;
    pauseMenuIndex = 0;
    
    // 清屏并重绘菜单
    tft.fillScreen(MENU_BG_COLOR);
    drawMainMenu();
}

void loadROM() {
    // 现在使用菜单选择，这里只是扫描ROM列表
    if (sdCardAvailable) {
        scanROMFiles();
    }
}

// ---------------- Audio (I2S) ----------------
static void initializeAudio() {
    // I2S 主模式: ESP32 生成 MCLK/BCLK/WS 共享时钟, ES8311/ES7210 作为从设备
    // MCLK = 256*fs = 11.2896MHz (44.1kHz), APLL 保证 44.1kHz 时钟族精确
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
        .sample_rate = AUDIO_SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = (i2s_comm_format_t)I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = 0,
        .dma_buf_count = 8,
        .dma_buf_len = 256,
        .use_apll = true,
        .tx_desc_auto_clear = true,
        .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        .bits_per_chan = I2S_BITS_PER_CHAN_16BIT
    };

    esp_err_t res = i2s_driver_install((i2s_port_t)I2S_NUM, &i2s_config, 0, NULL);
    if (res != ESP_OK) {
        Serial.printf("I2S driver install failed: %d\n", res);
        return;
    }
    Serial.println("I2S driver installed");

    i2s_pin_config_t pin_config = {
        .mck_io_num = I2S_MCLK_PIN,          // IO38 -> 音频主时钟
        .bck_io_num = I2S_BCLK_PIN,          // IO14
        .ws_io_num = I2S_LRCLK_PIN,          // IO13
        .data_out_num = I2S_DATA_PIN,        // IO45 -> ES8311 DAC
        .data_in_num = I2S_PIN_NO_CHANGE     // 本阶段仅播放, 暂不采集 MIC (I2S_DI=IO12)
    };
    i2s_set_pin((i2s_port_t)I2S_NUM, &pin_config);
    i2s_zero_dma_buffer((i2s_port_t)I2S_NUM);

    // 初始化 ES8311 DAC (I2C 0x18), 必须先于功放使能
    initES8311();
    delay(20);

    // 打开 NS4150B D类功放: PCA9557 P1 (PA_EN) 拉高
    // 保持 P0=0(LCD_CS) P2=1(摄像头休眠) 不动
    pca9557Write(PCA9557_REG_OUTPUT, 0x06);

    // Let APU know sample rate (if needed)
    nes.apu.setSampleRate(AUDIO_SAMPLE_RATE);

    // APU 独占 Core 0，仿真+渲染+推屏全在 Core 1 (loop)
    // APU::clock() 内部会在缓冲区满时阻塞写入 I2S
    // I2S DMA 的消费速度 (44100 Hz) 自然控制 APU 时钟速度
    xTaskCreatePinnedToCore(apu_task, "APU", 2048, &nes.apu, 1, NULL, 0);
}

// APU task: 像 Anemoia 一样无限循环调用 clock()
// 每 2 次循环调用一次 clock()，匹配 NES APU 时序（APU 时钟 = CPU 时钟 / 2）
// I2S 写入阻塞会自然控制速度
static void apu_task(void* arg) {
    APU* apu = (APU*)arg;
    while (1) {
        if (gameRunning) {
            apu->clock();
        } else {
            // 游戏未运行时，输出静音并稍作等待
            vTaskDelay(1);
        }
    }
}

// 静音音频输出
static void muteAudio() {
    // 清空 I2S DMA 缓冲区
    i2s_zero_dma_buffer((i2s_port_t)I2S_NUM);
    // 增加延迟确保缓冲区完全清空
    delay(50);
    i2s_zero_dma_buffer((i2s_port_t)I2S_NUM);
}

// ---------------- IO0 调试按键 (短按 / 长按 / 双击) ----------------
// 立创实战派板载 BOOT 按键: IO0, 内部 10k 上拉, 按下为低电平。
// 注意: IO0 是 strapping 引脚, 仅在系统初始化完成后启用, 上电瞬间不可按键。
#define DEBUG_KEY_PIN         0
#define KEY_DEBOUNCE_MS       30      // 消抖时间 (硬件手册要求 >=20ms)
#define KEY_LONG_PRESS_MS     800     // 长按阈值: 持续按下超过该时长判定为长按
#define KEY_VERY_LONG_PRESS_MS 2000     // 超长按阈值: 长按继续按住超过该时长 -> 切换 D-pad 虚拟按键显示
#define KEY_DOUBLE_CLICK_MS   300     // 双击窗口: 第一次释放后等待第二次按下的时长

enum DebugKeyState {
    KEY_IDLE,          // 空闲, 等待按下
    KEY_DEBOUNCE_DOWN, // 按下消抖中
    KEY_PRESSED,       // 稳定按下, 检测长按
    KEY_DEBOUNCE_UP,   // 释放消抖中
    KEY_WAIT_2ND       // 等第二次按下 (双击窗口)
};

static DebugKeyState debugKeyState = KEY_IDLE;
static uint32_t debugDebounceStart = 0;  // 消抖起始时刻
static uint32_t debugPressedAt = 0;      // 稳定按下时刻 (长按计时基准)
static uint32_t debugFirstReleaseAt = 0; // 第一次释放时刻 (双击窗口计时基准)
static uint32_t debugClickCount = 0;     // 连续点击计数 (1=短按候选, 2=双击)
static bool     debugLongFired = false;  // 本次按下是否已触发过延迟长按
static bool     debugVeryLongFired = false; // 本次按下是否已触发过超长按 (切换 D-pad 显示)

// ---- 三种触发模式回调: 全部映射为游戏按键注入 (注入持续 KEY_INJECT_HOLD_MS 后自动松开) ----
static void onDebugKeyShortPress() {
    // IO0 短按 → 模拟“下”方向键
    injectDebugKey(KEY_INJECT_DOWN);
}

static void onDebugKeyLongPress() {
    // IO0 长按 → 模拟 SELECT 键
    injectDebugKey(KEY_INJECT_SELECT);
}

static void onDebugKeyVeryLongPress() {
    // IO0 超长按 → 切换全部虚拟按键显示/隐藏 (游戏内长按 2s 触发)
    toggleTouchOverlayVisible();
    Serial.printf("IO0 very-long-press: overlay %s\n", touchShowOverlay ? "SHOWN" : "HIDDEN");
}

static void onDebugKeyDoubleClick() {
    // IO0 双击 → 模拟 START 键
    injectDebugKey(KEY_INJECT_START);
}

// IO0 调试按键轮询 (放在 loop 首部, 每次循环调用)
// 状态机时序策略, 避免短按/双击误判:
//   1. 消抖 30ms 后进入稳定按下; 持续按下达到长按阈值 -> 立即触发长按,
//      且该次释放不再产生短按/双击 (长按优先, 互不冲突)。
//   2. 若为非长按释放: 不立即判定短按, 先进入 KEY_WAIT_2ND 双击窗口;
//      窗口内再按下 -> 计数到第 2 次 -> 触发双击;
//      窗口超时仍无第二次按下 -> 才触发短按 (短按被延迟到双击窗口结束,
//      因此与双击不会同时触发)。
static void handleDebugKey() {
    uint32_t now = millis();
    bool down = (digitalRead(DEBUG_KEY_PIN) == LOW);  // 按下为低

    switch (debugKeyState) {
        case KEY_IDLE:
            if (down) {
                debugDebounceStart = now;
                debugKeyState = KEY_DEBOUNCE_DOWN;
            }
            break;

        case KEY_DEBOUNCE_DOWN:
            if (down) {
                if (now - debugDebounceStart >= KEY_DEBOUNCE_MS) {
                    debugPressedAt = now;
                    debugLongFired = false;
                    debugVeryLongFired = false;
                    debugKeyState = KEY_PRESSED;
                }
            } else {
                debugKeyState = KEY_IDLE;  // 消抖期内抖动弹回, 取消本次按下
            }
            break;

        case KEY_PRESSED:
            if (down) {
                if (!debugLongFired && (now - debugPressedAt >= KEY_LONG_PRESS_MS)) {
                    debugLongFired = true;
                    onDebugKeyLongPress();
                }
                if (debugLongFired && !debugVeryLongFired &&
                    (now - debugPressedAt >= KEY_VERY_LONG_PRESS_MS)) {
                    debugVeryLongFired = true;
                    onDebugKeyVeryLongPress();
                }
            } else {
                debugDebounceStart = now;
                debugKeyState = KEY_DEBOUNCE_UP;
            }
            break;

        case KEY_DEBOUNCE_UP:
            if (!down) {
                if (now - debugDebounceStart >= KEY_DEBOUNCE_MS) {
                    if (debugLongFired) {
                        debugClickCount = 0;      // 已触发长按, 本次释放不再算点击
                        debugKeyState = KEY_IDLE;
                    } else {
                        debugClickCount++;
                        if (debugClickCount >= 2) {
                            debugClickCount = 0;
                            onDebugKeyDoubleClick();
                            debugKeyState = KEY_IDLE;
                        } else {
                            debugFirstReleaseAt = now;  // 第 1 次释放, 进入双击窗口
                            debugKeyState = KEY_WAIT_2ND;
                        }
                    }
                }
            } else {
                debugPressedAt = now;              // 弹回重按: 回到稳定按下, 重新计长按
                debugKeyState = KEY_PRESSED;
            }
            break;

        case KEY_WAIT_2ND:
            if (down) {
                debugDebounceStart = now;          // 第二次按下, 重新走消抖
                debugKeyState = KEY_DEBOUNCE_DOWN;
            } else if (now - debugFirstReleaseAt >= KEY_DOUBLE_CLICK_MS) {
                debugClickCount = 0;               // 窗口超时无第二次 -> 短按
                onDebugKeyShortPress();
                debugKeyState = KEY_IDLE;
            }
            break;
    }
}

// 系统初始化完成后启用 IO0 调试按键
static void initDebugKey() {
    pinMode(DEBUG_KEY_PIN, INPUT_PULLUP);
}

// ================ 主程序 ================
void setup() {
    initializeSerial();
    
    // 优先初始化 BLE（占用内部 SRAM），后续帧缓冲走 PSRAM
#if ENABLE_BLE_GAMEPAD
    NimBLEDevice::setSecurityAuth(true, false, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    NimBLEDevice::init("");
    NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    
    // 降低 NimBLE 主机任务优先级，避免抢占 NES
    TaskHandle_t nimbleTask = xTaskGetHandle("nimble_host");
    if (nimbleTask) {
        vTaskPrioritySet(nimbleTask, 1);
    }
#endif
    
    initializeScreen();
    initTouch();  // FT6336 touch init (must run after I2C/PCA9557)
    initializeButtons();
    initializeSD();
    loadROM();  // 扫描 ROM 文件列表
    
    // 初始化音频 (I2S) 并在另一个 CPU core 上运行音频任务
    initializeAudio();
    
    // 创建显示任务在 Core 0
    frame_queue = xQueueCreate(1, sizeof(uint8_t));
    if (frame_queue) {
        xTaskCreatePinnedToCore(display_task, "Display", 4096, nullptr, 1, nullptr, 0);
    }
    
    // 显示主菜单
    currentState = STATE_MENU;
    playBootAnimation();
    drawMainMenu();

    // 系统初始完成后启用 IO0 调试按键 (短按 / 长按 / 双击)
    initDebugKey();
}

void loop() {
    // IO0 调试按键轮询 (短按 / 长按 / 双击, 状态机内部消抖)
    handleDebugKey();

    // 根据当前状态处理不同逻辑
    switch (currentState) {
        case STATE_MENU:
            // 菜单显示时启动 BLE 手柄扫描（仅首次）
#if ENABLE_BLE_GAMEPAD
            if (!bleScanStarted) {
                bleScanStarted = true;
                xTaskCreatePinnedToCore([](void* arg) {
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    g_bleManager = new MyBLEManager();
                    g_bleManager->scanAndConnect();
                    vTaskDelete(NULL);
                }, "BLE_Scan", 8192, NULL, 1, NULL, 0);
            }
#endif
            handleMenuInput();
            delay(50);  // 菜单模式降低刷新率，节省资源
            return;
            
        case STATE_PAUSED:
            handlePauseInput();
            delay(50);
            return;
            
        case STATE_PLAYING:
            // 正常游戏逻辑
            if (gameJustEntered) {
                clearScreenForGame();   // 强制清左右黑边
                gameJustEntered = false;
            }
            break;
    }

    // ===== Anemoia 风格游戏运行逻辑 =====
    // 帧级别调度：目标 60Hz 仿真 (16639µs/帧)
    #define FRAME_TIME_US 16639
    static bool pauseKeyReleased = true;  // 暂停组合键是否已释放

    // 更新按键输入
    updateButtons();
    
    // 连发计数器递增 (每帧递增, 0-3 循环)
    turboCounter = (turboCounter + 1) & 0x03;
    
    // 检测 START + SELECT 组合键进入暂停菜单
    if (buttons.START && buttons.SELECT) {
        if (pauseKeyReleased) {
            pauseKeyReleased = false;
            currentState = STATE_PAUSED;
            pauseMenuIndex = 0;
            // 暂停游戏并静音
            gameRunning = false;
            muteAudio();
            // 等待按键释放，防止立即退出暂停
            delay(100);
            waitGamepadRelease(BTN_START | BTN_SELECT);
            delay(100);
            drawPauseMenu();
            return;
        }
    } else {
        pauseKeyReleased = true;
    }
    
    uint8_t controllerState = 0;
    if (buttons.A)      controllerState |= 0x01;
    if (buttons.B)      controllerState |= 0x02;
    if (buttons.SELECT) controllerState |= 0x04;
    if (buttons.START)  controllerState |= 0x08;
    if (buttons.UP)     controllerState |= 0x10;
    if (buttons.DOWN)   controllerState |= 0x20;
    if (buttons.LEFT)   controllerState |= 0x40;
    if (buttons.RIGHT)  controllerState |= 0x80;
    nes.setController(0, controllerState);

    // 初始化帧计时
    if (next_frame_us == 0) next_frame_us = esp_timer_get_time();

    // 自适应抽帧：只有在主循环已经落后于目标帧节奏时才跳过本帧渲染。
    int64_t frameLagUs = (int64_t)esp_timer_get_time() - (int64_t)next_frame_us;
    bool frameskipPhaseAllowsSkip = (frameskip_phase == 0 ||
                                     frameskip_phase == 2 ||
                                     frameskip_phase == 4 ||
                                     frameskip_phase == 6 ||
                                     frameskip_phase == 8);
    bool shouldSkipFrame = ENABLE_FRAMESKIP &&
                           (force_render_frames == 0) &&
                           (consecutive_skipped_frames == 0) &&
                           frameskipPhaseAllowsSkip &&
                           (frameLagUs > (FRAME_TIME_US / 2));
    nes.requestFrameSkip(shouldSkipFrame);

    // 执行一帧
    uint32_t emu0 = micros();
    //runFrame(); // 方法1: 行级调度
    nes.clock(); // 方法2: 帧级调度
    last_emulation_us = micros() - emu0;
    
    // 入队帧缓冲用于 DMA 显示
    tryEnqueueFrame();

    if (last_rendered_ms == 0 && millis() - game_start_ms > 3500) {
        gameRunning = false;
        muteAudio();
        tft.fillScreen(TFT_BLACK);
        tft.setTextColor(0xF800);
        tft.setTextSize(2);
        tft.setCursor(58, 95);
        tft.print("Game Start Failed");
        tft.setTextColor(MENU_HINT_COLOR);
        tft.setTextSize(1);
        tft.setCursor(42, 130);
        tft.print("Unsupported or unstable ROM");
        tft.setCursor(65, 150);
        tft.print("Returning to menu...");
        delay(3000);
        tft.fillScreen(MENU_BG_COLOR);
        drawMainMenu();
        currentState = STATE_MENU;
        return;
    }

    if (shouldSkipFrame) {
        consecutive_skipped_frames++;
    } else {
        consecutive_skipped_frames = 0;
        if (force_render_frames > 0) force_render_frames--;
    }
    frameskip_phase++;
    if (frameskip_phase >= 9) frameskip_phase = 0;

    // FPS 统计
    fps_count++;
    uint32_t curMs = millis();
    if (fps_last_ms == 0) fps_last_ms = curMs;
    if (curMs - fps_last_ms >= 1000) {
        FPS_PRINT("FPS:%u  EMU:%uus  DMA:%uus\n",
            fps_count, last_emulation_us, last_dma_us);
        fps_count = 0;
        fps_last_ms = curMs;
    }

    // 帧限制
    uint64_t now = esp_timer_get_time();
    if (now < next_frame_us) {
        ets_delay_us(next_frame_us - now);
    }
    next_frame_us += FRAME_TIME_US;
    #undef FRAME_TIME_US
}
