#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "TFT";

// ======================== 引脚定义 ========================
#define PIN_SCLK    GPIO_NUM_13     // 屏幕 SCL
#define PIN_MOSI    GPIO_NUM_14     // 屏幕 SDA
#define PIN_DC      GPIO_NUM_12     // 屏幕 DC
#define PIN_CS      GPIO_NUM_10     // 屏幕 CS
#define PIN_RST     GPIO_NUM_11     // 屏幕 RST
// 屏幕 BL 接 3.3V 常亮，不需要 GPIO 控制

#define PIN_I2C_SDA GPIO_NUM_9      // AHT20 SDA
#define PIN_I2C_SCL GPIO_NUM_8      // AHT20 SCL

// ======================== 屏幕参数 ========================
#define LCD_HOST        SPI2_HOST
#define LCD_H_RES       320         // 横屏水平分辨率（原 240 旋转后变 320）
#define LCD_V_RES       240         // 横屏垂直分辨率（原 320 旋转后变 240）
#define LCD_PCLK_HZ     (10 * 1000 * 1000)

// RGB565 颜色（SPI 要求高字节在前，用 lcd_color() 做字节序转换）
#define COLOR_BG        0xFFFF      // 白色背景（浅色主题）
#define COLOR_FG        0x0000      // 黑色文字

// ======================== 传感器参数 ========================
#define AHT20_ADDR      0x38
#define AHT20_I2C_HZ    100000
#define UPDATE_MS       2000        // 刷新周期

// MQ135 AO 接 GPIO1（ADC1_CH0），3.3V 直接供电无分压
#define MQ135_ADC_CHAN  ADC_CHANNEL_0
#define MQ135_LEVEL1_MV 320         // 优 / 良 阈值（ADC 近似 mV）
#define MQ135_LEVEL2_MV 550         // 良 / 中 阈值
#define MQ135_LEVEL3_MV 900         // 中 / 差 阈值
#define MQ135_SAMPLES   16          // 每次采样平均次数

// 继电器/风扇控制（继电器 IN 接 GPIO4）
#define FAN_RELAY_GPIO       GPIO_NUM_4
#define FAN_RELAY_ON_LEVEL   0      // 低电平触发继电器；若为高电平触发改为 1
#define FAN_ON_MV            900    // MQ135 达到该值开风扇
#define FAN_OFF_MV           500    // MQ135 降到该值关风扇（回差防频繁开关）

// ======================== 字体参数 ========================
#define FONT_W          5           // ASCII 字模宽
#define FONT_H          7           // ASCII 字模高
#define ASCII_SCALE     4           // ASCII 放大倍数
#define ASCII_ADV       (FONT_W * ASCII_SCALE + 4)
#define ASCII_Y_OFF     2           // ASCII 在 32px 行高内垂直居中

#define CN_FONT         16          // 汉字点阵大小
#define CN_SCALE        2           // 汉字放大倍数
#define CN_SIZE         (CN_FONT * CN_SCALE)    // 32px
#define CN_ADV          (CN_SIZE + 4)

#define LINE_COUNT      4
#define LINE_GAP        12
#define TEXT_TOTAL_H    (CN_SIZE * LINE_COUNT + LINE_GAP * (LINE_COUNT - 1))
#define LINE_Y(n)       (((LCD_V_RES - TEXT_TOTAL_H) / 2) + (n) * (CN_SIZE + LINE_GAP))

// ASCII 字模：每行低 5 位有效，bit4 为最左侧像素
typedef struct {
    char ch;
    uint8_t rows[FONT_H];
} glyph_t;

static const glyph_t s_glyphs[] = {
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {'-', {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}},
    {'.', {0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x06}},
    {':', {0x00, 0x06, 0x06, 0x00, 0x06, 0x06, 0x00}},
    {'0', {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}},
    {'1', {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'2', {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}},
    {'3', {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E}},
    {'4', {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}},
    {'5', {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E}},
    {'6', {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}},
    {'7', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}},
    {'8', {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}},
    {'9', {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C}},
    {'m', {0x00, 0x00, 0x1A, 0x15, 0x15, 0x15, 0x15}},
    {'h', {0x10, 0x10, 0x10, 0x16, 0x19, 0x11, 0x11}},
    {'P', {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}},
    {'a', {0x00, 0x00, 0x0E, 0x01, 0x0F, 0x11, 0x0F}},
};

// 汉字 16x16 点阵：每行 16 个字符，'1' 表示亮点
typedef struct {
    uint32_t cp;                // Unicode 码点
    const char *rows[CN_FONT];
} cn_glyph_t;

static const cn_glyph_t s_cn_glyphs[] = {
    {0x6E29, {  // 温（宋体 16x16）
        "0000000000000000",
        "0010001111111000",
        "0001001000001000",
        "0001001000001000",
        "1000001111111000",
        "0100001000001000",
        "0100001000001000",
        "0001001111111000",
        "0001000000000000",
        "0010011111111100",
        "1110010010100100",
        "0010010010100100",
        "0010010010100100",
        "0010010010100100",
        "0010111111111110",
        "0000000000000000",
    }},
    {0x5EA6, {  // 度（宋体 16x16）
        "0000000100000000",
        "0000000010000000",
        "0011111111111110",
        "0010001000100000",
        "0010001000100000",
        "0011111111111100",
        "0010001000100000",
        "0010001000100000",
        "0010001111100000",
        "0010000000000000",
        "0010111111110000",
        "0010010000010000",
        "0100001000100000",
        "0100000111000000",
        "1000011000110000",
        "0011100000001110",
    }},
    {0x6E7F, {  // 湿（宋体 16x16）
        "0000000000000000",
        "0010011111111000",
        "0001010000001000",
        "0001010000001000",
        "1000011111111000",
        "0100010000001000",
        "0100010000001000",
        "0001011111111000",
        "0001000100100000",
        "0010000100100000",
        "1110100100100100",
        "0010010100101000",
        "0010001100110000",
        "0010000100100000",
        "0010111111111110",
        "0000000000000000",
    }},
    {0x6D77, {  // 海（宋体 16x16）
        "0000000100000000",
        "0010000100000000",
        "0001000111111100",
        "0001001000000000",
        "1000010111111000",
        "0100000100001000",
        "0100100101001000",
        "0000100100101000",
        "0001011111111110",
        "0001000100001000",
        "1110001001001000",
        "0010001000101000",
        "0010001111111100",
        "0010000000001000",
        "0010000001010000",
        "0000000000100000",
    }},
    {0x62D4, {  // 拔（宋体 16x16）
        "0001000001010000",
        "0001000001001000",
        "0001000001001000",
        "0001000001000000",
        "1111101111111110",
        "0001000010000000",
        "0001010010000000",
        "0001100011111100",
        "0011000101000100",
        "1101000101000100",
        "0001000100101000",
        "0001000100101000",
        "0001001000010000",
        "0001001000101000",
        "0101010001000100",
        "0010000110000010",
    }},
    {0x6C14, {  // 气（宋体 16x16）
        "0001000000000000",
        "0001000000000000",
        "0011111111111100",
        "0010000000000000",
        "0100111111110000",
        "1000000000000000",
        "0011111111110000",
        "0000000000010000",
        "0000000000010000",
        "0000000000010000",
        "0000000000010000",
        "0000000000010000",
        "0000000000001010",
        "0000000000001010",
        "0000000000000110",
        "0000000000000010",
    }},
    {0x538B, {  // 压（宋体 16x16）
        "0000000000000000",
        "0011111111111110",
        "0010000000000000",
        "0010000010000000",
        "0010000010000000",
        "0010000010000000",
        "0010000010000000",
        "0010111111111100",
        "0010000010000000",
        "0010000010000000",
        "0010000010010000",
        "0010000010001000",
        "0010000010001000",
        "0100000010000000",
        "0101111111111110",
        "1000000000000000",
    }},
    {0x7A7A, {  // 空（宋体 16x16）
        "0000001000000000",
        "0000000100000000",
        "0111111111111110",
        "0100000000000010",
        "1000100000100100",
        "0001000000010000",
        "0010000000001000",
        "0000000000000000",
        "0001111111110000",
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
        "0111111111111100",
        "0000000000000000",
    }},
    {0x8D28, {  // 质（宋体 16x16）
        "0000000001111100",
        "0011111111000000",
        "0010000001000000",
        "0010000001000000",
        "0011111111111110",
        "0010000001000000",
        "0010000001000000",
        "0010011111111100",
        "0010010000000100",
        "0010010001000100",
        "0010010001000100",
        "0010010001000100",
        "0010010010110100",
        "0100000100001000",
        "0100011000000100",
        "1001100000000010",
    }},
    {0x91CF, {  // 量（宋体 16x16）
        "0000000000000000",
        "0001111111110000",
        "0001000000010000",
        "0001111111110000",
        "0001000000010000",
        "1111111111111110",
        "0000000000000000",
        "0001111111110000",
        "0001000100010000",
        "0001111111110000",
        "0001000100010000",
        "0001111111110000",
        "0000000100000000",
        "0001111111110000",
        "0000000100000000",
        "0111111111111100",
    }},
    {0x4F18, {  // 优（宋体 16x16）
        "0000100010010000",
        "0000100010001000",
        "0000100010001000",
        "0001000010000000",
        "0001011111111110",
        "0011000010100000",
        "0011000010100000",
        "0101000010100000",
        "1001000010100000",
        "0001000010100000",
        "0001000100100000",
        "0001000100100010",
        "0001000100100010",
        "0001001000100010",
        "0001001000011110",
        "0001010000000000",
    }},
    {0x826F, {  // 良（宋体 16x16）
        "0000001000000000",
        "0000000100000000",
        "0011111111110000",
        "0010000000010000",
        "0010000000010000",
        "0011111111110000",
        "0010000000010000",
        "0010000000010000",
        "0011111111110000",
        "0010001000001000",
        "0010000100010000",
        "0010000010100000",
        "0010000001000000",
        "0010010000100000",
        "0010100000011000",
        "0011000000000110",
    }},
    {0x4E2D, {  // 中（宋体 16x16）
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
        "0011111111111000",
        "0010000100001000",
        "0010000100001000",
        "0010000100001000",
        "0010000100001000",
        "0010000100001000",
        "0011111111111000",
        "0010000100001000",
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
        "0000000100000000",
    }},
    {0x5DEE, {  // 差（宋体 16x16）
        "0000100000100000",
        "0000010001000000",
        "0111111111111100",
        "0000000100000000",
        "0000000100000000",
        "0011111111111000",
        "0000001000000000",
        "0000001000000000",
        "1111111111111110",
        "0000010000000000",
        "0000100000000000",
        "0001011111111000",
        "0010000010000000",
        "0100000010000000",
        "1000000010000000",
        "0001111111111100",
    }},
    {0xFF1A, {  // 全角冒号 ：
        "0000000000000000",
        "0000000000000000",
        "0000000000000000",
        "0000000000000000",
        "0000000110000000",
        "0000000110000000",
        "0000000000000000",
        "0000000000000000",
        "0000000000000000",
        "0000000000000000",
        "0000000110000000",
        "0000000110000000",
        "0000000000000000",
        "0000000000000000",
        "0000000000000000",
        "0000000000000000",
    }},
};

// 填充屏幕用的色块缓冲区（静态内存，DMA 可访问）
#define FILL_BAND_H     16
static uint16_t s_fill_buf[LCD_H_RES * FILL_BAND_H];

// 单行文字缓冲区
static uint16_t s_line_buf[LCD_H_RES * CN_SIZE];

// 颜色数据发送完成信号量
static SemaphoreHandle_t s_color_done_sem;

static inline uint16_t lcd_color(uint16_t rgb565)
{
    // ESP32 为小端，交换字节后发送可保证高字节在前
    return (uint16_t)((rgb565 >> 8) | (rgb565 << 8));
}

static bool lcd_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                 esp_lcd_panel_io_event_data_t *edata,
                                 void *user_ctx)
{
    BaseType_t higher_woken = pdFALSE;
    xSemaphoreGiveFromISR(s_color_done_sem, &higher_woken);
    return higher_woken == pdTRUE;
}

static void lcd_wait_color_done(void)
{
    xSemaphoreTake(s_color_done_sem, portMAX_DELAY);
}

static const uint8_t *ascii_find(char ch)
{
    for (size_t i = 0; i < sizeof(s_glyphs) / sizeof(s_glyphs[0]); i++) {
        if (s_glyphs[i].ch == ch) {
            return s_glyphs[i].rows;
        }
    }
    return s_glyphs[0].rows;    // 未定义字符显示为空格
}

static const cn_glyph_t *cn_find(uint32_t cp)
{
    for (size_t i = 0; i < sizeof(s_cn_glyphs) / sizeof(s_cn_glyphs[0]); i++) {
        if (s_cn_glyphs[i].cp == cp) {
            return &s_cn_glyphs[i];
        }
    }
    return NULL;
}

static uint32_t utf8_next(const char **p)
{
    const unsigned char *s = (const unsigned char *)*p;
    uint32_t cp;
    if (s[0] < 0x80) {
        cp = s[0];
        *p += 1;
    } else if ((s[0] & 0xE0) == 0xC0) {
        cp = ((uint32_t)(s[0] & 0x1F) << 6) | (s[1] & 0x3F);
        *p += 2;
    } else if ((s[0] & 0xF0) == 0xE0) {
        cp = ((uint32_t)(s[0] & 0x0F) << 12) | ((uint32_t)(s[1] & 0x3F) << 6) | (s[2] & 0x3F);
        *p += 3;
    } else {
        cp = s[0];
        *p += 1;
    }
    return cp;
}

static int line_width(const char *text)
{
    int w = 0;
    const char *p = text;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        w += cn_find(cp) ? CN_ADV : ASCII_ADV;
    }
    return (w > 0) ? (w - 4) : 0;
}

static void draw_cn_glyph(const cn_glyph_t *g, int x, uint16_t fg)
{
    for (int r = 0; r < CN_FONT; r++) {
        for (int c = 0; c < CN_FONT; c++) {
            if (g->rows[r][c] != '1') {
                continue;
            }
            for (int dy = 0; dy < CN_SCALE; dy++) {
                for (int dx = 0; dx < CN_SCALE; dx++) {
                    int px = x + c * CN_SCALE + dx;
                    int py = r * CN_SCALE + dy;
                    if (px >= 0 && px < LCD_H_RES && py >= 0 && py < CN_SIZE) {
                        s_line_buf[py * LCD_H_RES + px] = fg;
                    }
                }
            }
        }
    }
}

static void draw_ascii_glyph(const uint8_t *rows, int x, int y, uint16_t fg)
{
    for (int r = 0; r < FONT_H; r++) {
        for (int c = 0; c < FONT_W; c++) {
            if ((rows[r] & (1 << (FONT_W - 1 - c))) == 0) {
                continue;
            }
            for (int dy = 0; dy < ASCII_SCALE; dy++) {
                for (int dx = 0; dx < ASCII_SCALE; dx++) {
                    int px = x + c * ASCII_SCALE + dx;
                    int py = y + r * ASCII_SCALE + dy;
                    if (px >= 0 && px < LCD_H_RES && py >= 0 && py < CN_SIZE) {
                        s_line_buf[py * LCD_H_RES + px] = fg;
                    }
                }
            }
        }
    }
}

static void lcd_fill_screen(esp_lcd_panel_handle_t panel, uint16_t color)
{
    uint16_t pixel = lcd_color(color);
    for (int i = 0; i < LCD_H_RES * FILL_BAND_H; i++) {
        s_fill_buf[i] = pixel;
    }

    for (int y = 0; y < LCD_V_RES; y += FILL_BAND_H) {
        int band_h = (LCD_V_RES - y) < FILL_BAND_H ? (LCD_V_RES - y) : FILL_BAND_H;
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_H_RES, y + band_h, s_fill_buf));
        lcd_wait_color_done();
    }
}

static void lcd_draw_text_line(esp_lcd_panel_handle_t panel, int y, const char *text)
{
    uint16_t bg = lcd_color(COLOR_BG);
    uint16_t fg = lcd_color(COLOR_FG);
    int w = line_width(text);
    int x = (LCD_H_RES - w) / 2;
    if (x < 0) {
        x = 0;
    }

    for (int i = 0; i < LCD_H_RES * CN_SIZE; i++) {
        s_line_buf[i] = bg;
    }

    const char *p = text;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        const cn_glyph_t *g = cn_find(cp);
        if (g != NULL) {
            draw_cn_glyph(g, x, fg);
            x += CN_ADV;
        } else {
            draw_ascii_glyph(ascii_find((char)cp), x, ASCII_Y_OFF, fg);
            x += ASCII_ADV;
        }
    }

    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_H_RES, y + CN_SIZE, s_line_buf));
    lcd_wait_color_done();
}

// ======================== I2C 总线 ========================
static i2c_master_bus_handle_t s_i2c_bus;

static esp_err_t i2c_bus_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    return i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
}

// ======================== AHT20 驱动 ========================
static i2c_master_dev_handle_t s_aht20_dev;

static esp_err_t aht20_init(void)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AHT20_ADDR,
        .scl_speed_hz = AHT20_I2C_HZ,
    };
    esp_err_t err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_aht20_dev);
    if (err != ESP_OK) {
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t status = 0;
    err = i2c_master_receive(s_aht20_dev, &status, 1, 100);
    if (err != ESP_OK) {
        return err;
    }

    // bit3 为校准标志，为 0 时发送初始化命令
    if ((status & 0x08) == 0) {
        const uint8_t cmd[3] = {0xBE, 0x08, 0x00};
        err = i2c_master_transmit(s_aht20_dev, cmd, sizeof(cmd), 100);
        if (err != ESP_OK) {
            return err;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_OK;
}

static esp_err_t aht20_read(float *temp_c, float *humi)
{
    uint8_t status = 0;
    esp_err_t err = i2c_master_receive(s_aht20_dev, &status, 1, 100);
    if (err != ESP_OK) {
        return err;
    }

    // 等待上一次测量完成（bit7 忙标志）
    for (int i = 0; (status & 0x80) && i < 10; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        err = i2c_master_receive(s_aht20_dev, &status, 1, 100);
        if (err != ESP_OK) {
            return err;
        }
    }
    if (status & 0x80) {
        return ESP_ERR_TIMEOUT;
    }

    // 触发测量
    const uint8_t cmd[3] = {0xAC, 0x33, 0x00};
    err = i2c_master_transmit(s_aht20_dev, cmd, sizeof(cmd), 100);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(80));

    // 读取 6 字节：状态 + 湿度 20bit + 温度 20bit
    uint8_t data[6];
    err = i2c_master_receive(s_aht20_dev, data, sizeof(data), 100);
    if (err != ESP_OK) {
        return err;
    }
    if (data[0] & 0x80) {
        return ESP_ERR_TIMEOUT;
    }

    uint32_t raw_h = ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];
    raw_h >>= 4;
    uint32_t raw_t = ((uint32_t)(data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | data[5];

    *humi = (float)raw_h * 100.0f / 1048576.0f;
    *temp_c = (float)raw_t * 200.0f / 1048576.0f - 50.0f;
    return ESP_OK;
}

// ======================== BMP280 驱动（气压） ========================
static i2c_master_dev_handle_t s_bmp280_dev;

static uint16_t dig_T1;
static int16_t dig_T2;
static int16_t dig_T3;
static uint16_t dig_P1;
static int16_t dig_P2;
static int16_t dig_P3;
static int16_t dig_P4;
static int16_t dig_P5;
static int16_t dig_P6;
static int16_t dig_P7;
static int16_t dig_P8;
static int16_t dig_P9;
static int32_t s_t_fine;

static esp_err_t bmp280_read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_bmp280_dev, &reg, 1, data, len, 100);
}

static esp_err_t bmp280_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_bmp280_dev, buf, sizeof(buf), 100);
}

static uint16_t u16_le(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static int16_t s16_le(const uint8_t *p)
{
    return (int16_t)u16_le(p);
}

static esp_err_t bmp280_init(void)
{
    // 模块 SDO 引脚决定地址：0x76 或 0x77
    const uint8_t addrs[2] = {0x76, 0x77};
    esp_err_t err = ESP_ERR_NOT_FOUND;

    for (int i = 0; i < 2; i++) {
        if (i2c_master_probe(s_i2c_bus, addrs[i], 100) != ESP_OK) {
            continue;
        }
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = AHT20_I2C_HZ,
        };
        if (i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_bmp280_dev) != ESP_OK) {
            continue;
        }
        uint8_t id = 0;
        if (bmp280_read_regs(0xD0, &id, 1) == ESP_OK && (id == 0x58 || id == 0x60)) {
            err = ESP_OK;
            break;
        }
        i2c_master_bus_rm_device(s_bmp280_dev);
        s_bmp280_dev = NULL;
    }
    if (err != ESP_OK) {
        return err;
    }

    // 读取出厂校准参数 0x88~0x9F
    uint8_t calib[24];
    err = bmp280_read_regs(0x88, calib, sizeof(calib));
    if (err != ESP_OK) {
        return err;
    }
    dig_T1 = u16_le(&calib[0]);
    dig_T2 = s16_le(&calib[2]);
    dig_T3 = s16_le(&calib[4]);
    dig_P1 = u16_le(&calib[6]);
    dig_P2 = s16_le(&calib[8]);
    dig_P3 = s16_le(&calib[10]);
    dig_P4 = s16_le(&calib[12]);
    dig_P5 = s16_le(&calib[14]);
    dig_P6 = s16_le(&calib[16]);
    dig_P7 = s16_le(&calib[18]);
    dig_P8 = s16_le(&calib[20]);
    dig_P9 = s16_le(&calib[22]);

    // config: 待机 1000ms、无滤波；ctrl_meas: 正常模式，气压/温度 x1 过采样
    err = bmp280_write_reg(0xF5, 0xA0);
    if (err != ESP_OK) {
        return err;
    }
    return bmp280_write_reg(0xF4, 0x27);
}

static double bmp280_compensate_t(int32_t adc_t)
{
    double var1 = (double)adc_t / 16384.0 - (double)dig_T1 / 1024.0;
    var1 = var1 * (double)dig_T2;
    double var2 = (double)adc_t / 131072.0 - (double)dig_T1 / 8192.0;
    var2 = var2 * var2 * (double)dig_T3;
    s_t_fine = (int32_t)(var1 + var2);
    return (var1 + var2) / 5120.0;
}

static double bmp280_compensate_p(int32_t adc_p)
{
    double var1 = (double)s_t_fine / 2.0 - 64000.0;
    double var2 = var1 * var1 * (double)dig_P6 / 32768.0;
    var2 = var2 + var1 * (double)dig_P5 * 2.0;
    var2 = (var2 / 4.0) + ((double)dig_P4 * 65536.0);
    var1 = ((double)dig_P3 * var1 * var1 / 524288.0 + (double)dig_P2 * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * (double)dig_P1;
    if (var1 == 0.0) {
        return 0.0;
    }
    double p = 1048576.0 - (double)adc_p;
    p = (p - (var2 / 4096.0)) * 6250.0 / var1;
    var1 = (double)dig_P9 * p * p / 2147483648.0;
    var2 = p * (double)dig_P8 / 32768.0;
    p = p + (var1 + var2 + (double)dig_P7) / 16.0;
    return p;
}

static esp_err_t bmp280_read(float *pressure_pa)
{
    // 0xF7~0xFC：气压 20bit + 温度 20bit
    uint8_t data[6];
    esp_err_t err = bmp280_read_regs(0xF7, data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    int32_t adc_p = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | (data[2] >> 4);
    int32_t adc_t = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | (data[5] >> 4);

    bmp280_compensate_t(adc_t);
    double p = bmp280_compensate_p(adc_p);
    if (p <= 0.0) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *pressure_pa = (float)p;
    return ESP_OK;
}

static void lcd_init(esp_lcd_panel_handle_t *ret_panel)
{
    ESP_LOGI(TAG, "Init ST7789 %dx%d TFT (landscape)", LCD_H_RES, LCD_V_RES);

    s_color_done_sem = xSemaphoreCreateBinary();
    if (s_color_done_sem == NULL) {
        ESP_LOGE(TAG, "Create semaphore failed");
        abort();
    }

    // 1. 初始化 SPI 总线
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * CN_SIZE * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    // 2. 创建 LCD 面板 IO
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_CS,
        .dc_gpio_num = PIN_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_PCLK_HZ,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_cfg, &io_handle));

    esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = lcd_color_trans_done,
    };
    ESP_ERROR_CHECK(esp_lcd_panel_io_register_event_callbacks(io_handle, &cbs, NULL));

    // 3. 创建 ST7789 面板
    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_cfg, &panel));

    // 4. 复位并初始化面板
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, false));
    // 横屏：交换 XY 并镜像 X 轴
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel, true, false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

    // 亮度调到最大（ST7789 命令 0x51，参数 0xFF）
    uint8_t brightness = 0xFF;
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(io_handle, 0x51, &brightness, 1));

    *ret_panel = panel;
}

// ======================== MQ135 空气质量（AO → GPIO1） ========================
static adc_oneshot_unit_handle_t s_adc_handle;

static esp_err_t mq135_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_cfg, &s_adc_handle);
    if (err != ESP_OK) {
        return err;
    }
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    return adc_oneshot_config_channel(s_adc_handle, MQ135_ADC_CHAN, &chan_cfg);
}

static const char *mq135_level_name(int mv)
{
    if (mv < MQ135_LEVEL1_MV) {
        return "优";
    }
    if (mv < MQ135_LEVEL2_MV) {
        return "良";
    }
    if (mv < MQ135_LEVEL3_MV) {
        return "中";
    }
    return "差";
}

static esp_err_t mq135_read(int *mv, const char **level)
{
    static int s_air_avg_mv = -1;
    int sum = 0;

    for (int i = 0; i < MQ135_SAMPLES; i++) {
        int raw = 0;
        esp_err_t err = adc_oneshot_read(s_adc_handle, MQ135_ADC_CHAN, &raw);
        if (err != ESP_OK) {
            return err;
        }
        sum += raw;
        if (i < MQ135_SAMPLES - 1) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }

    // 12dB 衰减按满量程 3300mV 粗略换算，取平均后再做一次平滑
    int v = (sum / MQ135_SAMPLES) * 3300 / 4095;
    if (s_air_avg_mv < 0) {
        s_air_avg_mv = v;
    } else {
        s_air_avg_mv = (s_air_avg_mv * 3 + v) / 4;
    }

    *mv = s_air_avg_mv;
    *level = mq135_level_name(s_air_avg_mv);
    return ESP_OK;
}

// ======================== 继电器/风扇控制 ========================
static bool s_fan_on;

static void fan_init(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = 1ULL << FAN_RELAY_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_set_level(FAN_RELAY_GPIO, FAN_RELAY_ON_LEVEL ? 0 : 1);    // 默认关闭
    gpio_config(&io_cfg);
    s_fan_on = false;
}

static void fan_set(bool on)
{
    if (on == s_fan_on) {
        return;
    }
    s_fan_on = on;
    gpio_set_level(FAN_RELAY_GPIO, on ? FAN_RELAY_ON_LEVEL : (FAN_RELAY_ON_LEVEL ? 0 : 1));
    ESP_LOGI(TAG, "风扇%s", on ? "开" : "关");
}

static void fan_update(int air_mv)
{
    if (!s_fan_on && air_mv >= FAN_ON_MV) {
        fan_set(true);
    } else if (s_fan_on && air_mv <= FAN_OFF_MV) {
        fan_set(false);
    }
}

void app_main(void)
{
    esp_lcd_panel_handle_t panel = NULL;
    lcd_init(&panel);
    lcd_fill_screen(panel, COLOR_BG);

    fan_init();

    bool mq135_ready = (mq135_init() == ESP_OK);
    if (mq135_ready) {
        ESP_LOGI(TAG, "MQ135 ready (AO=GPIO1)");
    } else {
        ESP_LOGE(TAG, "MQ135 ADC init failed, check AO divider on GPIO1");
    }

    bool i2c_ok = (i2c_bus_init() == ESP_OK);
    bool aht20_ready = i2c_ok && (aht20_init() == ESP_OK);
    bool bmp280_ready = i2c_ok && (bmp280_init() == ESP_OK);

    if (!i2c_ok) {
        ESP_LOGE(TAG, "I2C bus init failed");
    }
    if (aht20_ready) {
        ESP_LOGI(TAG, "AHT20 ready");
    } else {
        ESP_LOGE(TAG, "AHT20 init failed, check SDA=GPIO%d SCL=GPIO%d", PIN_I2C_SDA, PIN_I2C_SCL);
    }
    if (bmp280_ready) {
        ESP_LOGI(TAG, "BMP280 ready");
    } else {
        ESP_LOGE(TAG, "BMP280 init failed, check SDA=GPIO%d SCL=GPIO%d", PIN_I2C_SDA, PIN_I2C_SCL);
    }

    char lines[LINE_COUNT][32] = {""};

    while (1) {
        char new_lines[LINE_COUNT][32];
        float temp = 0.0f;
        float humi = 0.0f;
        float press = 0.0f;

        if (aht20_ready && aht20_read(&temp, &humi) == ESP_OK) {
            snprintf(new_lines[0], sizeof(new_lines[0]), "温度：%.1f", temp);
            snprintf(new_lines[1], sizeof(new_lines[1]), "湿度：%.1f", humi);
        } else {
            snprintf(new_lines[0], sizeof(new_lines[0]), "温度：--");
            snprintf(new_lines[1], sizeof(new_lines[1]), "湿度：--");
        }

        if (bmp280_ready && bmp280_read(&press) == ESP_OK) {
            snprintf(new_lines[2], sizeof(new_lines[2]), "气压：%.1fhPa", press / 100.0f);
        } else {
            snprintf(new_lines[2], sizeof(new_lines[2]), "气压：--");
        }

        int air_mv = 0;
        const char *air_level = "--";
        if (mq135_ready && mq135_read(&air_mv, &air_level) == ESP_OK) {
            snprintf(new_lines[3], sizeof(new_lines[3]), "空气质量：%s", air_level);
            fan_update(air_mv);
        } else {
            snprintf(new_lines[3], sizeof(new_lines[3]), "空气质量：--");
            fan_set(false);
        }

        ESP_LOGI(TAG, "%s  %s  %s  %s  (MQ135 ADC约 %d mV)", new_lines[0], new_lines[1],
                 new_lines[2], new_lines[3], air_mv);

        for (int i = 0; i < LINE_COUNT; i++) {
            if (strcmp(new_lines[i], lines[i]) != 0) {
                strcpy(lines[i], new_lines[i]);
                lcd_draw_text_line(panel, LINE_Y(i), lines[i]);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(UPDATE_MS));
    }
}
