#include "stm32f10x.h"
#include "board.h"
#include "Delay.h"
#include "i2c2.h"
#include "ssd1306.h"

/**
  ******************************************************************************
  * @file    ssd1306.c
  * @brief   SSD1306 128x64 OLED 驱动, 走 PB10/PB11 的硬件 I2C2 (见 i2c2.c)
  *
  * I2C2 是预留的选配屏幕总线: 上电探测不到屏幕时 Ssd1306_Init() 返回 0，
  * 主循环不再调用任何显示接口。
  ******************************************************************************
  */

#define SSD_I2C_ADDRESS 0x3C /* 7 位地址 */
#define SSD_PAGE_COUNT 8
#define SSD_COLUMN_COUNT 128

/* OLED 模块上电后需要等内部复位和电荷泵稳定, 且第一次 I2C 探测可能不应答;
   这里统一做上电延时 + 多次探测重试, 避免没插屏/上电慢时一次失败就永久黑屏。 */
#define SSD_POWER_ON_DELAY_MS 150u
#define SSD_INIT_RETRY_COUNT 5u
#define SSD_INIT_RETRY_DELAY_MS 20u

/* --------------------------- SSD1306 命令/数据 --------------------------- */

static uint8_t Ssd_WriteCommand(uint8_t command)
{
    uint8_t frame[2];

    frame[0] = 0x00; /* 0x00 = 后面是命令 */
    frame[1] = command;
    return I2c2_Write(SSD_I2C_ADDRESS, frame, 2u);
}

static void Ssd_SetPage(uint8_t page)
{
    (void)Ssd_WriteCommand((uint8_t)(0xB0 + page));
    (void)Ssd_WriteCommand(0x00); /* 列地址低 4 位 */
    (void)Ssd_WriteCommand(0x10); /* 列地址高 4 位 */
}

/* ------------------------------ 字模 ------------------------------ */

static const uint8_t *Ssd_Glyph(char character)
{
    static const uint8_t space[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t colon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
    static const uint8_t dash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
    static const uint8_t slash[5] = {0x20, 0x10, 0x08, 0x04, 0x02};
    static const uint8_t dot[5] = {0x00, 0x60, 0x60, 0x00, 0x00};
    static const uint8_t question[5] = {0x02, 0x01, 0x51, 0x09, 0x06};
    static const uint8_t digits[10][5] = {
        {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
        {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31},
        {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
        {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
        {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E}};
    static const uint8_t letters[26][5] = {
        {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36},
        {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
        {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
        {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F},
        {0x00, 0x41, 0x7F, 0x41, 0x00}, {0x20, 0x40, 0x41, 0x3F, 0x01},
        {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
        {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F},
        {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 0x09, 0x09, 0x09, 0x06},
        {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
        {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01},
        {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F},
        {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
        {0x03, 0x04, 0x78, 0x04, 0x03}, {0x61, 0x51, 0x49, 0x45, 0x43}};

    /* 小写统一按大写显示 (字库只有大写) */
    if ((character >= 'a') && (character <= 'z'))
    {
        character = (char)(character - 'a' + 'A');
    }

    if ((character >= '0') && (character <= '9'))
    {
        return digits[character - '0'];
    }
    if ((character >= 'A') && (character <= 'Z'))
    {
        return letters[character - 'A'];
    }
    if (character == ':')
    {
        return colon;
    }
    if (character == '-')
    {
        return dash;
    }
    if (character == '/')
    {
        return slash;
    }
    if (character == '.')
    {
        return dot;
    }
    if (character == ' ')
    {
        return space;
    }

    return question;
}

/* --------------------------- 16x16 汉字字模 --------------------------- */

/* 每个汉字 16x16, 按 SSD1306 的 2 页 x 16 列存放:
   data[0..15] 对应上半页(行 0~7), data[16..31] 对应下半页(行 8~15).
   只收录屏幕界面用到的字, 节省 Flash. */
typedef struct
{
    uint32_t code;
    uint8_t data[32];
} Ssd_CnGlyph;

static const Ssd_CnGlyph s_cn_glyphs[] = {
    {0x6A21u, {0x00, 0x30, 0xB0, 0xFE, 0xB0, 0x30, 0x04, 0xE4,
               0xAE, 0xAE, 0xA4, 0xBE, 0xBE, 0xE4, 0x04, 0x00,
               0x00, 0x06, 0x03, 0xFF, 0x01, 0x03, 0xC8, 0x4B,
               0x2A, 0x3A, 0x0E, 0x1A, 0x2A, 0x6B, 0xC8, 0x00}}, /* 模 */
    {0x5F0Fu, {0x00, 0x30, 0xB0, 0xB0, 0xB0, 0xB0, 0xB0, 0xB0,
               0x7E, 0xFE, 0x30, 0x36, 0x3C, 0x30, 0x10, 0x00,
               0x00, 0x60, 0x61, 0x21, 0x3F, 0x3F, 0x11, 0x11,
               0x10, 0x07, 0x1E, 0x30, 0x60, 0x60, 0x70, 0x00}}, /* 式 */
    {0xFF1Au, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
               0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
               0x00, 0x00, 0x00, 0x33, 0x33, 0x00, 0x00, 0x00,
               0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}}, /* ： */
    {0x4E3Bu, {0x00, 0x00, 0x30, 0x30, 0x30, 0x30, 0x36, 0xFE,
               0xF8, 0x30, 0x30, 0x30, 0x30, 0x30, 0x00, 0x00,
               0x00, 0x60, 0x62, 0x63, 0x63, 0x63, 0x63, 0x7F,
               0x7F, 0x63, 0x63, 0x63, 0x63, 0x60, 0x60, 0x00}}, /* 主 */
    {0x673Au, {0x00, 0x30, 0xB0, 0xFE, 0xFE, 0xB0, 0x10, 0x00,
               0xFC, 0x04, 0x04, 0xFC, 0xFC, 0x00, 0x00, 0x00,
               0x00, 0x0E, 0x07, 0x7F, 0x7F, 0x03, 0x62, 0x3C,
               0x0F, 0x00, 0x00, 0x3F, 0x7F, 0x40, 0x60, 0x00}}, /* 机 */
    {0x63A8u, {0x00, 0x30, 0x30, 0xFE, 0x30, 0x70, 0x60, 0xFC,
               0xDE, 0x90, 0xD0, 0xF6, 0x90, 0x90, 0x90, 0x00,
               0x00, 0x46, 0x42, 0x7F, 0x01, 0x01, 0x00, 0xFF,
               0x64, 0x24, 0x24, 0x3F, 0x24, 0x24, 0x24, 0x20}}, /* 推 */
    {0x884Cu, {0x00, 0x30, 0x98, 0xCE, 0x62, 0x00, 0x40, 0xC4,
               0xC4, 0xC4, 0xC4, 0xC4, 0xC4, 0xC4, 0xC4, 0x00,
               0x00, 0x06, 0x03, 0xFF, 0x00, 0x00, 0x00, 0x00,
               0x00, 0x40, 0xC0, 0xFF, 0x7F, 0x00, 0x00, 0x00}}, /* 行 */
    {0x9065u, {0x00, 0x84, 0x8C, 0x98, 0x00, 0x04, 0xFC, 0xC4,
               0x84, 0x94, 0x84, 0x84, 0xB6, 0xDA, 0x00, 0x00,
               0x00, 0x40, 0x7F, 0x3F, 0x60, 0x42, 0x5A, 0x5A,
               0x52, 0x5F, 0xDF, 0xD2, 0xD2, 0xFA, 0xC2, 0x00}}, /* 遥 */
    {0x63A7u, {0x00, 0x30, 0x30, 0xFE, 0x30, 0x00, 0xB8, 0xC8,
               0x68, 0x2E, 0x0E, 0x28, 0x68, 0xC8, 0xB8, 0x00,
               0x00, 0x46, 0xC3, 0x7F, 0x01, 0x00, 0x42, 0x43,
               0x42, 0x42, 0x7E, 0x42, 0x42, 0x42, 0x40, 0x00}} /* 控 */
};

static const uint8_t *Ssd_CnGlyphData(uint32_t code)
{
    uint8_t index;
    uint8_t count = (uint8_t)(sizeof(s_cn_glyphs) / sizeof(s_cn_glyphs[0]));

    for (index = 0u; index < count; index++)
    {
        if (s_cn_glyphs[index].code == code)
        {
            return s_cn_glyphs[index].data;
        }
    }
    return 0;
}

static uint32_t Ssd_Utf8Next(const char **text)
{
    const uint8_t *s = (const uint8_t *)(*text);
    uint32_t code;

    if (s[0] < 0x80u)
    {
        *text += 1;
        return (uint32_t)s[0];
    }
    if ((s[1] != 0u) && ((s[0] & 0xE0u) == 0xC0u) &&
        ((s[1] & 0xC0u) == 0x80u))
    {
        code = ((uint32_t)(s[0] & 0x1Fu) << 6) | (uint32_t)(s[1] & 0x3Fu);
        *text += 2;
        return code;
    }
    if ((s[1] != 0u) && (s[2] != 0u) && ((s[0] & 0xF0u) == 0xE0u) &&
        ((s[1] & 0xC0u) == 0x80u) && ((s[2] & 0xC0u) == 0x80u))
    {
        code = ((uint32_t)(s[0] & 0x0Fu) << 12) |
               ((uint32_t)(s[1] & 0x3Fu) << 6) |
               (uint32_t)(s[2] & 0x3Fu);
        *text += 3;
        return code;
    }
    *text += 1;
    return (uint32_t)'?';
}

/* ------------------------------ 对外接口 ------------------------------ */

uint8_t Ssd1306_Probe(void)
{
    return (I2c2_Probe(SSD_I2C_ADDRESS) == 0u) ? 1u : 0u;
}

uint8_t Ssd1306_Init(void)
{
    static const uint8_t commands[] = {
        0xAE, 0x20, 0x10, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB,
        0x20, 0x8D, 0x14, 0xAF};
    uint8_t attempt;
    uint8_t index;
    uint8_t ok;

    /* 等 OLED 上电稳定后再初始化总线 */
    Delay_ms(SSD_POWER_ON_DELAY_MS);
    I2c2_Init();

    for (attempt = 0u; attempt < SSD_INIT_RETRY_COUNT; attempt++)
    {
        /* 总线可能被从机卡住, 每次探测前先复位一下 */
        I2c2_Init();

        if (Ssd1306_Probe() != 0)
        {
            ok = 1u;
            for (index = 0; index < (uint8_t)sizeof(commands); index++)
            {
                if (Ssd_WriteCommand(commands[index]) != 0)
                {
                    ok = 0u;
                    break;
                }
            }

            if (ok != 0u)
            {
                Ssd1306_Clear();
                return 1;
            }
        }

        if ((uint8_t)(attempt + 1u) < SSD_INIT_RETRY_COUNT)
        {
            Delay_ms(SSD_INIT_RETRY_DELAY_MS);
        }
    }

    return 0; /* 多次重试仍无应答: 可能没插屏/地址错/上拉缺失 */
}

void Ssd1306_Clear(void)
{
    uint8_t frame[SSD_COLUMN_COUNT + 1u];
    uint8_t page;
    uint8_t column;

    frame[0] = 0x40; /* 0x40 = 后面是显存数据 */
    for (column = 0u; column < SSD_COLUMN_COUNT; column++)
    {
        frame[column + 1u] = 0x00;
    }

    for (page = 0; page < SSD_PAGE_COUNT; page++)
    {
        Ssd_SetPage(page);
        (void)I2c2_Write(SSD_I2C_ADDRESS, frame, (uint8_t)sizeof(frame));
    }
}

void Ssd1306_ShowLine(uint8_t page, const char *text)
{
    uint8_t frame[SSD_COLUMN_COUNT + 1u];
    uint8_t column;
    uint8_t glyph_column;
    uint8_t character_index;
    uint8_t value;

    if (page >= SSD_PAGE_COUNT)
    {
        return;
    }

    Ssd_SetPage(page);
    frame[0] = 0x40;

    for (column = 0; column < SSD_COLUMN_COUNT; column++)
    {
        glyph_column = (uint8_t)(column % 6);
        character_index = (uint8_t)(column / 6);
        value = 0;

        if ((text[character_index] != '\0') && (glyph_column < 5))
        {
            value = Ssd_Glyph(text[character_index])[glyph_column];
        }
        frame[column + 1u] = value;
    }
    (void)I2c2_Write(SSD_I2C_ADDRESS, frame, (uint8_t)sizeof(frame));
}

void Ssd1306_ShowLine16(uint8_t page, const char *text)
{
    uint8_t frame[SSD_COLUMN_COUNT + 1u];
    uint8_t sub_page;
    uint8_t column;
    uint16_t x;
    const char *cursor;
    const uint8_t *glyph;
    uint32_t code;

    if (page > (SSD_PAGE_COUNT - 2u))
    {
        return;
    }

    for (sub_page = 0u; sub_page < 2u; sub_page++)
    {
        frame[0] = 0x40;
        for (column = 0u; column < SSD_COLUMN_COUNT; column++)
        {
            frame[column + 1u] = 0x00;
        }

        cursor = text;
        x = 0u;
        while ((*cursor != '\0') && (x < SSD_COLUMN_COUNT))
        {
            code = Ssd_Utf8Next(&cursor);

            if (code >= 0x80u)
            {
                glyph = Ssd_CnGlyphData(code);
                if (glyph != 0)
                {
                    for (column = 0u;
                         (column < 16u) && (x < SSD_COLUMN_COUNT);
                         column++, x++)
                    {
                        frame[(uint8_t)x + 1u] =
                            glyph[(sub_page * 16u) + column];
                    }
                    continue;
                }
                code = (uint32_t)'?';
            }

            glyph = Ssd_Glyph((char)code);
            for (column = 0u;
                 (column < 5u) && (x < SSD_COLUMN_COUNT);
                 column++, x++)
            {
                if (sub_page == 0u)
                {
                    frame[(uint8_t)x + 1u] =
                        (uint8_t)((glyph[column] & 0x07u) << 5);
                }
                else
                {
                    frame[(uint8_t)x + 1u] =
                        (uint8_t)((glyph[column] >> 3) & 0x0Fu);
                }
            }
            if (x < SSD_COLUMN_COUNT)
            {
                x++;
            }
        }

        Ssd_SetPage((uint8_t)(page + sub_page));
        (void)I2c2_Write(SSD_I2C_ADDRESS, frame, (uint8_t)sizeof(frame));
    }
}

void Ssd1306_ShowLineU32(uint8_t page, const char *prefix, uint32_t value)
{
    char line[22];
    uint8_t pos = 0;
    char digits[11];
    uint8_t count = 0;

    while ((prefix[pos] != '\0') && (pos < 21))
    {
        line[pos] = prefix[pos];
        pos++;
    }

    if (value == 0)
    {
        digits[count] = '0';
        count++;
    }
    while ((value > 0) && (count < 10))
    {
        digits[count] = (char)('0' + (value % 10));
        value = value / 10;
        count++;
    }

    while ((count > 0) && (pos < 21))
    {
        count--;
        line[pos] = digits[count];
        pos++;
    }

    line[pos] = '\0';
    Ssd1306_ShowLine(page, line);
}
