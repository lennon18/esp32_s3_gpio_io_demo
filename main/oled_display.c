#include "oled_display.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * 0.96 寸 SSD1306 OLED 显示屏：
 * VCC -> 3V3
 * GND -> GND
 * SDA -> GPIO12
 * SCL -> GPIO13
 *
 * 当前只内置项目状态需要的中文字模，避免完整中文字库占用太多 Flash。
 *
 * 文件分层：
 * 1. I2C 写命令/写数据；
 * 2. 显存 s_buffer 绘制；
 * 3. UTF-8 中文字符串解析；
 * 4. 门控状态显示接口。
 */

/* I2C 使用第 0 组控制器，SDA/SCL 对应需求表里的 GPIO12/GPIO13。 */
#define OLED_I2C_PORT I2C_NUM_0
#define OLED_SDA_GPIO GPIO_NUM_12
#define OLED_SCL_GPIO GPIO_NUM_13

/* SSD1306 常用 I2C 地址是 0x3C，屏幕分辨率是 128x64。 */
#define OLED_I2C_FREQ_HZ 100000
#define OLED_I2C_ADDR 0x3C
#define OLED_WIDTH 128
#define OLED_HEIGHT 64

/* SSD1306 按 page 刷新：64 像素高分成 8 页，每页 8 像素。 */
#define OLED_PAGES 8
#define OLED_BUFFER_SIZE (OLED_WIDTH * OLED_PAGES)

/* I2C 第一字节用于区分“命令”和“显示数据”。 */
#define OLED_CMD_CONTROL 0x00
#define OLED_DATA_CONTROL 0x40
#define OLED_TIMEOUT_MS 100

/* 当前中文字模大小固定为 16x16 点阵。 */
#define OLED_CN_SIZE 16

/* 一个汉字字模：Unicode 码点 + 16 行点阵数据。 */
typedef struct {
    uint32_t codepoint;
    uint16_t rows[OLED_CN_SIZE];
} chinese_glyph_t;

static const char *TAG = "oled";

/* OLED 显存缓存。所有绘制先写入这个数组，再一次性刷新到屏幕。 */
static uint8_t s_buffer[OLED_BUFFER_SIZE];

/* OLED 初始化成功后为 true；如果 I2C 写失败，则置 false 避免继续刷屏。 */
static bool s_ready;

/*
 * 项目用到的中文 16x16 点阵字库。
 *
 * 注意：
 * - 这里只放会在屏幕上显示的字，例如“开门成功”“限位故障”。
 * - 如果后续新增中文提示，必须在这里补对应汉字字模。
 * - 每个 uint16_t 代表一行，bit15 是最左侧像素，bit0 是最右侧像素。
 * - 字形取自 GNU Unifont 17.0.05 原生 16x16 单色点阵，避免矢量缩放丢笔画。
 * - 字体许可：SIL Open Font License 1.1 / GPLv2+ with Font Exception。
 */
static const chinese_glyph_t s_chinese_font[] = {
    {0x95E8, {0x2000, 0x13FC, 0x1004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4004, 0x4014, 0x4008}}, /* 门 */
    {0x63A7, {0x1040, 0x1020, 0x1020, 0x13FE, 0xFA02, 0x1494, 0x1108, 0x1A04, 0x3000, 0xD1FC, 0x1020, 0x1020, 0x1020, 0x1020, 0x57FE, 0x2000}}, /* 控 */
    {0x7CFB, {0x00F8, 0x3F00, 0x0400, 0x0820, 0x1040, 0x3F80, 0x0100, 0x0610, 0x1808, 0x7FFC, 0x0104, 0x0920, 0x1110, 0x2108, 0x4504, 0x0200}}, /* 系 */
    {0x7EDF, {0x1040, 0x1020, 0x2020, 0x23FE, 0x4840, 0xF888, 0x1104, 0x23FE, 0x4092, 0xF890, 0x4090, 0x0090, 0x1912, 0xE112, 0x420E, 0x0400}}, /* 统 */
    {0x51C6, {0x0140, 0x4120, 0x2120, 0x23FE, 0x0220, 0x1620, 0x1BFC, 0x1220, 0x2220, 0x23FC, 0xE220, 0x2220, 0x2220, 0x23FE, 0x2200, 0x0200}}, /* 准 */
    {0x5907, {0x0400, 0x0400, 0x0FF0, 0x1820, 0x6440, 0x0380, 0x1C70, 0xE00E, 0x1FF0, 0x1110, 0x1110, 0x1FF0, 0x1110, 0x1110, 0x1FF0, 0x1010}}, /* 备 */
    {0x5C31, {0x2040, 0x1050, 0xFE48, 0x0048, 0x0040, 0x7DFE, 0x4450, 0x4450, 0x4450, 0x7C50, 0x1090, 0x5490, 0x9292, 0x1112, 0x510E, 0x2200}}, /* 就 */
    {0x7EEA, {0x1040, 0x1044, 0x23F4, 0x2048, 0x4850, 0xF7FE, 0x1040, 0x2080, 0x41F8, 0xFB08, 0x4508, 0x01F8, 0x1908, 0xE108, 0x41F8, 0x0108}}, /* 绪 */
    {0x7B49, {0x2040, 0x3F7E, 0x4890, 0x8508, 0x0100, 0x3FF8, 0x0100, 0x0100, 0xFFFE, 0x0000, 0x0020, 0x7FFC, 0x0820, 0x0420, 0x04A0, 0x0040}}, /* 等 */
    {0x5F85, {0x0840, 0x0840, 0x1040, 0x23FC, 0x4840, 0x0840, 0x17FE, 0x3010, 0x5010, 0x97FE, 0x1010, 0x1210, 0x1110, 0x1110, 0x1050, 0x1020}}, /* 待 */
    {0x547D, {0x0100, 0x0100, 0x0280, 0x0440, 0x0820, 0x37D8, 0xC006, 0x0000, 0x3EF8, 0x2288, 0x2288, 0x2288, 0x3EA8, 0x2290, 0x0080, 0x0080}}, /* 命 */
    {0x4EE4, {0x0100, 0x0100, 0x0280, 0x0440, 0x0A20, 0x1110, 0x2108, 0xC006, 0x1FF0, 0x0010, 0x0020, 0x0440, 0x0280, 0x0100, 0x0080, 0x0080}}, /* 令 */
    {0x53CC, {0x0000, 0x0000, 0xFDFC, 0x0484, 0x4484, 0x4484, 0x2888, 0x2888, 0x1050, 0x1050, 0x2820, 0x2820, 0x4450, 0x4488, 0x8104, 0x0202}}, /* 双 */
    {0x5DE6, {0x0200, 0x0200, 0x0200, 0xFFFE, 0x0400, 0x0400, 0x0400, 0x0800, 0x0FF8, 0x1080, 0x1080, 0x2080, 0x4080, 0x8080, 0x3FFE, 0x0000}}, /* 左 */
    {0x53F3, {0x0200, 0x0200, 0x0200, 0xFFFE, 0x0400, 0x0400, 0x0800, 0x0800, 0x1FF8, 0x2808, 0x4808, 0x8808, 0x0808, 0x0808, 0x0FF8, 0x0808}}, /* 右 */
    {0x5F00, {0x0000, 0x7FFC, 0x0820, 0x0820, 0x0820, 0x0820, 0x0820, 0xFFFE, 0x0820, 0x0820, 0x0820, 0x0820, 0x1020, 0x1020, 0x2020, 0x4020}}, /* 开 */
    {0x5173, {0x1010, 0x0810, 0x0820, 0x0000, 0x3FF8, 0x0100, 0x0100, 0x0100, 0xFFFE, 0x0100, 0x0280, 0x0280, 0x0440, 0x0820, 0x3018, 0xC006}}, /* 关 */
    {0x4E2D, {0x0100, 0x0100, 0x0100, 0x0100, 0x3FF8, 0x2108, 0x2108, 0x2108, 0x2108, 0x2108, 0x3FF8, 0x2108, 0x0100, 0x0100, 0x0100, 0x0100}}, /* 中 */
    {0x6210, {0x0050, 0x0048, 0x0040, 0x3FFE, 0x2040, 0x2040, 0x2044, 0x3E44, 0x2244, 0x2228, 0x2228, 0x2212, 0x2A32, 0x444A, 0x4086, 0x8102}}, /* 成 */
    {0x529F, {0x0040, 0x0040, 0x0040, 0xFE40, 0x11FC, 0x1044, 0x1044, 0x1044, 0x1044, 0x1084, 0x1084, 0x1E84, 0xF104, 0x4104, 0x0228, 0x0410}}, /* 功 */
    {0x5931, {0x0100, 0x1100, 0x1100, 0x1100, 0x1FF8, 0x2100, 0x4100, 0x0100, 0xFFFE, 0x0100, 0x0280, 0x0280, 0x0440, 0x0820, 0x1010, 0x600C}}, /* 失 */
    {0x8D25, {0x0040, 0x7C40, 0x4440, 0x5480, 0x54FE, 0x5508, 0x5688, 0x5488, 0x5488, 0x5450, 0x5450, 0x1020, 0x2850, 0x2488, 0x4504, 0x8202}}, /* 败 */
    {0x6545, {0x1040, 0x1040, 0x1040, 0x1080, 0xFEFE, 0x1108, 0x1288, 0x1088, 0x7C88, 0x4450, 0x4450, 0x4420, 0x4450, 0x7C88, 0x4504, 0x0202}}, /* 故 */
    {0x969C, {0x0020, 0x7DFC, 0x4488, 0x4850, 0x4BFE, 0x5000, 0x49FC, 0x4904, 0x45FC, 0x4504, 0x45FC, 0x6820, 0x53FE, 0x4020, 0x4020, 0x4020}}, /* 障 */
    {0x9650, {0x0000, 0x7BF8, 0x4A08, 0x5208, 0x53F8, 0x6208, 0x5208, 0x4BF8, 0x4A44, 0x4A48, 0x6A30, 0x5220, 0x4210, 0x4288, 0x4306, 0x4200}}, /* 限 */
    {0x4F4D, {0x0880, 0x0840, 0x0840, 0x1000, 0x17FC, 0x3000, 0x3008, 0x5208, 0x9208, 0x1110, 0x1110, 0x1110, 0x1120, 0x1020, 0x1FFE, 0x1000}}, /* 位 */
    {0x505C, {0x1080, 0x1040, 0x17FC, 0x2000, 0x23F8, 0x6208, 0x63F8, 0xA000, 0x2FFE, 0x2802, 0x23F8, 0x2040, 0x2040, 0x2040, 0x2140, 0x2080}}, /* 停 */
    {0x6B62, {0x0100, 0x0100, 0x0100, 0x0100, 0x1100, 0x1100, 0x11F8, 0x1100, 0x1100, 0x1100, 0x1100, 0x1100, 0x1100, 0x1100, 0xFFFE, 0x0000}}, /* 止 */
    {0x7535, {0x0100, 0x0100, 0x0100, 0x3FF8, 0x2108, 0x2108, 0x2108, 0x3FF8, 0x2108, 0x2108, 0x2108, 0x3FF8, 0x210A, 0x0102, 0x0102, 0x00FE}}, /* 电 */
    {0x673A, {0x1000, 0x11F0, 0x1110, 0x1110, 0xFD10, 0x1110, 0x3110, 0x3910, 0x5510, 0x5510, 0x9110, 0x1112, 0x1112, 0x1212, 0x120E, 0x1400}}, /* 机 */
    {0x6B63, {0x0000, 0x7FFC, 0x0100, 0x0100, 0x0100, 0x0100, 0x1100, 0x11F8, 0x1100, 0x1100, 0x1100, 0x1100, 0x1100, 0x1100, 0xFFFE, 0x0000}}, /* 正 */
    {0x5E38, {0x0100, 0x1110, 0x0920, 0x7FFE, 0x4002, 0x8FE4, 0x0820, 0x0820, 0x0FE0, 0x0100, 0x1FF0, 0x1110, 0x1110, 0x1150, 0x1120, 0x0100}}, /* 常 */
};

/* 向 OLED 写一段 I2C 数据。写失败时关闭显示模块，防止后续反复报错。 */
static esp_err_t oled_write_bytes(const uint8_t *data, size_t len)
{
    esp_err_t err = i2c_master_write_to_device(OLED_I2C_PORT,
                                               OLED_I2C_ADDR,
                                               data,
                                               len,
                                               pdMS_TO_TICKS(OLED_TIMEOUT_MS));
    if (err != ESP_OK) {
        s_ready = false;
        ESP_LOGW(TAG, "OLED I2C write failed: %s", esp_err_to_name(err));
    }

    return err;
}

/* 发送单个 SSD1306 控制命令，例如开屏、设置页地址、设置列地址。 */
static esp_err_t oled_send_cmd(uint8_t cmd)
{
    uint8_t data[2] = {OLED_CMD_CONTROL, cmd};
    return oled_write_bytes(data, sizeof(data));
}

/* 清空本地显存缓存，屏幕不会立刻变化，需要 oled_flush() 才会刷新。 */
static void oled_clear_buffer(void)
{
    memset(s_buffer, 0, sizeof(s_buffer));
}

/*
 * 把本地显存缓存刷新到 OLED。
 *
 * SSD1306 每次按 page 写入：
 * - 先选择 page；
 * - 再设置列地址；
 * - 最后写入 128 字节显示数据。
 */
static void oled_flush(void)
{
    if (!s_ready) {
        return;
    }

    for (uint8_t page = 0; page < OLED_PAGES; ++page) {
        uint8_t data[OLED_WIDTH + 1];

        if (oled_send_cmd((uint8_t)(0xB0 + page)) != ESP_OK ||
            oled_send_cmd(0x00) != ESP_OK ||
            oled_send_cmd(0x10) != ESP_OK) {
            return;
        }

        data[0] = OLED_DATA_CONTROL;
        memcpy(&data[1], &s_buffer[page * OLED_WIDTH], OLED_WIDTH);
        if (oled_write_bytes(data, sizeof(data)) != ESP_OK) {
            return;
        }
    }
}

/* 设置本地显存里的一个像素点。坐标越界时直接忽略。 */
static void oled_set_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }

    const int page = y / 8;
    const int bit = y % 8;
    uint8_t *byte = &s_buffer[page * OLED_WIDTH + x];

    if (on) {
        *byte |= (uint8_t)(1U << bit);
    } else {
        *byte &= (uint8_t)~(1U << bit);
    }
}

/* 根据 Unicode 码点查找中文点阵。找不到时返回 NULL。 */
static const chinese_glyph_t *find_chinese_glyph(uint32_t codepoint)
{
    for (size_t i = 0; i < sizeof(s_chinese_font) / sizeof(s_chinese_font[0]); ++i) {
        if (s_chinese_font[i].codepoint == codepoint) {
            return &s_chinese_font[i];
        }
    }

    return NULL;
}

/*
 * 从 UTF-8 字符串里解析下一个 Unicode 码点。
 *
 * ESP-IDF 源码里的中文字符串是 UTF-8 编码。
 * OLED 不能直接显示 UTF-8 字节，所以这里先解析成 Unicode 码点，
 * 再去 s_chinese_font 里找对应点阵。
 */
static const char *utf8_next_codepoint(const char *text, uint32_t *codepoint)
{
    const uint8_t *p = (const uint8_t *)text;

    if (p[0] == 0) {
        *codepoint = 0;
        return text;
    }

    if (p[0] < 0x80) {
        *codepoint = p[0];
        return text + 1;
    }

    if ((p[0] & 0xE0) == 0xC0 && p[1] != 0) {
        *codepoint = ((uint32_t)(p[0] & 0x1F) << 6) |
                     (uint32_t)(p[1] & 0x3F);
        return text + 2;
    }

    if ((p[0] & 0xF0) == 0xE0 && p[1] != 0 && p[2] != 0) {
        *codepoint = ((uint32_t)(p[0] & 0x0F) << 12) |
                     ((uint32_t)(p[1] & 0x3F) << 6) |
                     (uint32_t)(p[2] & 0x3F);
        return text + 3;
    }

    *codepoint = '?';
    return text + 1;
}

/* 计算一行文字的像素宽度，用来做水平居中。 */
static int text_width_pixels(const char *text)
{
    int width = 0;

    while (text != NULL && *text != '\0') {
        uint32_t codepoint;
        text = utf8_next_codepoint(text, &codepoint);

        if (codepoint == ' ') {
            width += 8;
        } else if (codepoint < 0x80) {
            width += 8;
        } else {
            width += OLED_CN_SIZE;
        }
    }

    return width;
}

/* 没有字模的字符用一个方框显示，方便发现漏加字模的问题。 */
static void oled_draw_unknown_box(int x, int y)
{
    for (int col = 0; col < OLED_CN_SIZE; ++col) {
        oled_set_pixel(x + col, y, true);
        oled_set_pixel(x + col, y + OLED_CN_SIZE - 1, true);
    }
    for (int row = 0; row < OLED_CN_SIZE; ++row) {
        oled_set_pixel(x, y + row, true);
        oled_set_pixel(x + OLED_CN_SIZE - 1, y + row, true);
    }
}

/* 按 16x16 点阵把一个中文字符绘制到本地显存。 */
static void oled_draw_chinese(int x, int y, const chinese_glyph_t *glyph)
{
    for (int row = 0; row < OLED_CN_SIZE; ++row) {
        uint16_t mask = glyph->rows[row];

        for (int col = 0; col < OLED_CN_SIZE; ++col) {
            if ((mask & (uint16_t)(1U << (15 - col))) != 0) {
                oled_set_pixel(x + col, y + row, true);
            }
        }
    }
}

/*
 * 居中绘制一行 UTF-8 文本。
 *
 * 目前主要显示中文，ASCII 字符没有完整字库；
 * 如果传入 ASCII，会显示方框用于提示。
 */
static void oled_draw_text_centered(int y, const char *text)
{
    if (text == NULL) {
        text = "";
    }

    int x = (OLED_WIDTH - text_width_pixels(text)) / 2;
    if (x < 0) {
        x = 0;
    }

    while (*text != '\0') {
        uint32_t codepoint;
        text = utf8_next_codepoint(text, &codepoint);

        if (codepoint == ' ') {
            x += 8;
            continue;
        }

        if (codepoint < 0x80) {
            oled_draw_unknown_box(x, y);
            x += 8;
            continue;
        }

        const chinese_glyph_t *glyph = find_chinese_glyph(codepoint);
        if (glyph != NULL) {
            oled_draw_chinese(x, y, glyph);
        } else {
            oled_draw_unknown_box(x, y);
        }
        x += OLED_CN_SIZE;
    }
}

/*
 * 初始化 OLED 屏幕。
 *
 * 步骤：
 * 1. 配置 GPIO12/GPIO13 为 I2C；
 * 2. 安装 I2C 驱动；
 * 3. 按 SSD1306 初始化序列配置屏幕；
 * 4. 显示待机首页。
 */
void oled_display_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = OLED_SDA_GPIO,
        .scl_io_num = OLED_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = OLED_I2C_FREQ_HZ,
    };

    esp_err_t err = i2c_param_config(OLED_I2C_PORT, &conf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OLED I2C param config failed: %s", esp_err_to_name(err));
        return;
    }

    err = i2c_driver_install(OLED_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "OLED I2C driver install failed: %s", esp_err_to_name(err));
        return;
    }

    s_ready = true;
    vTaskDelay(pdMS_TO_TICKS(100));

    const uint8_t init_cmds[] = {
        /* 0x20, 0x02 选择页寻址模式，与 oled_flush() 的逐页写入方式一致。 */
        0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB,
        0x40, 0x8D, 0x14, 0xAF,
    };

    for (size_t i = 0; i < sizeof(init_cmds); ++i) {
        if (oled_send_cmd(init_cmds[i]) != ESP_OK) {
            ESP_LOGW(TAG, "OLED not detected on GPIO12/GPIO13, display disabled");
            return;
        }
    }

    oled_display_show_message("门控系统", "准备就绪", "等待命令");
}

/* 显示三行中文文本，每行自动居中。 */
void oled_display_show_message(const char *line1, const char *line2, const char *line3)
{
    if (!s_ready) {
        return;
    }

    oled_clear_buffer();
    oled_draw_text_centered(0, line1);
    oled_draw_text_centered(24, line2);
    oled_draw_text_centered(48, line3);
    oled_flush();
}

/*
 * OLED 自检：
 * 1. 全屏点亮，用于检查固定区域是否存在坏点、坏列或接触不良；
 * 2. 一屏显示当前全部 32 个中文字模，用于检查字模完整性；
 * 3. 测试结束后自动恢复待机首页。
 */
void oled_display_run_self_test(void)
{
    if (!s_ready) {
        return;
    }

    memset(s_buffer, 0xFF, sizeof(s_buffer));
    oled_flush();
    vTaskDelay(pdMS_TO_TICKS(2500));

    oled_clear_buffer();
    for (size_t i = 0; i < sizeof(s_chinese_font) / sizeof(s_chinese_font[0]); ++i) {
        int x = (int)(i % 8U) * OLED_CN_SIZE;
        int y = (int)(i / 8U) * OLED_CN_SIZE;
        oled_draw_chinese(x, y, &s_chinese_font[i]);
    }
    oled_flush();
    vTaskDelay(pdMS_TO_TICKS(6000));

    oled_display_show_message("门控系统", "准备就绪", "等待命令");
}

/* 显示动作进行中，例如：单门 / 开门中。 */
void oled_display_show_door_running(const char *door, const char *action)
{
    char line[32];

    snprintf(line, sizeof(line), "%s中", action);
    oled_display_show_message(door, line, "");
}

/* 显示动作成功，例如：单门 / 开门成功 / 限位正常。 */
void oled_display_show_door_ok(const char *door, const char *action)
{
    char line[32];

    snprintf(line, sizeof(line), "%s成功", action);
    oled_display_show_message(door, line, "限位正常");
}

/* 显示动作失败，例如：单门 / 关门失败 / 限位故障。 */
void oled_display_show_door_fault(const char *door, const char *action)
{
    char line[32];

    snprintf(line, sizeof(line), "%s失败", action);
    oled_display_show_message(door, line, "限位故障");
}

/* 显示 stop 后的停止状态。 */
void oled_display_show_stopped(void)
{
    oled_display_show_message("电机停止", "准备就绪", "");
}
