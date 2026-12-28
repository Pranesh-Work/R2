#include "display.h"
#include "i2c_bus.h"

#include <stddef.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <math.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define OLED_I2C_FREQUENCY_HZ      100000
#define OLED_I2C_ADDRESS           0x3C
#define OLED_WIDTH                 128
#define OLED_HEIGHT                64
#define OLED_PAGE_COUNT            (OLED_HEIGHT / 8)
#define OLED_FRAMEBUFFER_SIZE      (OLED_WIDTH * OLED_PAGE_COUNT)
#define OLED_COLUMN_OFFSET         2
#define OLED_TRANSFER_TIMEOUT_MS   100
#define EMOTION_FRAME_INTERVAL_MS       100
#define BLINK_FRAME_INTERVAL_MS          40
#define BLINK_EYE_WIDTH                  34
#define BLINK_EYE_MAX_HEIGHT             34
#define BLINK_EYE_LEFT_X                 24
#define BLINK_EYE_RIGHT_X                70
#define BLINK_EYE_CENTER_Y               32
#define BLINK_EYE_CORNER_RADIUS          3
#define DIZZY_SHRINK_FRAME_MS            35U
#define DIZZY_SHRINK_FRAMES              12U
#define DIZZY_FRAME_INTERVAL_MS          20U

static const char *TAG = "r2_display";
static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_oled;
static uint8_t s_framebuffer[OLED_FRAMEBUFFER_SIZE];
static display_emotion_t s_emotion;
static TickType_t s_emotion_started_tick;
static TickType_t s_last_frame_tick;
static bool s_display_powered;
static bool s_frame_pending;
static bool s_dizzy_active;
static TickType_t s_dizzy_started_tick;
static atomic_bool s_updates_enabled = ATOMIC_VAR_INIT(true);
static atomic_bool s_force_refresh;

typedef enum {
    BLINK_STATE_WAITING,
    BLINK_STATE_CLOSING,
    BLINK_STATE_CLOSED_HOLD,
    BLINK_STATE_OPENING,
    BLINK_STATE_REPEAT_PAUSE,
} blink_state_t;

static bool s_standard_blink_active;
static display_blink_mode_t s_blink_mode = DISPLAY_BLINK_NORMAL;
static blink_state_t s_blink_state = BLINK_STATE_WAITING;
static int s_blink_eye_height = BLINK_EYE_MAX_HEIGHT;
static TickType_t s_blink_last_frame_tick;
static TickType_t s_blink_next_action_tick;
static bool s_blink_repeat_after_current;

static esp_err_t oled_transmit_unlocked(const uint8_t *buffer, size_t size)
{
    return i2c_master_transmit(s_oled,
                               buffer,
                               size,
                               OLED_TRANSFER_TIMEOUT_MS);
}

static esp_err_t oled_transmit(const uint8_t *buffer, size_t size)
{
    esp_err_t err = i2c_bus_lock(OLED_TRANSFER_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    err = oled_transmit_unlocked(buffer, size);
    esp_err_t unlock_err = i2c_bus_unlock();
    return (err != ESP_OK) ? err : unlock_err;
}

static esp_err_t send_command_unlocked(uint8_t command)
{
    const uint8_t packet[] = {0x00, command};
    return oled_transmit_unlocked(packet, sizeof(packet));
}

static esp_err_t send_command(uint8_t command)
{
    const uint8_t packet[] = {0x00, command};
    return oled_transmit(packet, sizeof(packet));
}

static esp_err_t send_command_with_parameter(uint8_t command, uint8_t parameter)
{
    const uint8_t packet[] = {0x00, command, parameter};
    return oled_transmit(packet, sizeof(packet));
}

static esp_err_t initialize_controller(void)
{
    static const struct {
        uint8_t command;
        uint8_t parameter;
        bool has_parameter;
    } commands[] = {
        {0xAE, 0x00, false}, /* Display off */
        {0xD5, 0x80, true},  /* Display clock */
        {0xA8, 0x3F, true},  /* Multiplex ratio: 1/64 */
        {0xD3, 0x00, true},  /* Display offset */
        {0x40, 0x00, false}, /* Display start line */
        {0xAD, 0x8B, true},  /* SH1106 DC-DC converter */
        {0xA1, 0x00, false}, /* Segment remap */
        {0xC8, 0x00, false}, /* COM scan direction */
        {0xDA, 0x12, true},  /* COM pin configuration */
        {0x81, 0x7F, true},  /* Contrast */
        {0xD9, 0x22, true},  /* Pre-charge period */
        {0xDB, 0x35, true},  /* VCOM deselect level */
        {0xA4, 0x00, false}, /* Follow display RAM */
        {0xA6, 0x00, false}, /* Normal display */
        {0xAE, 0x00, false}, /* Display off */
    };

    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
        esp_err_t err;
        if (commands[i].has_parameter) {
            err = send_command_with_parameter(commands[i].command, commands[i].parameter);
        } else {
            err = send_command(commands[i].command);
        }

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed sending SH1106 initialization command 0x%02X: %s",
                     commands[i].command, esp_err_to_name(err));
            return err;
        }

        if (i == 0U) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    return ESP_OK;
}

static esp_err_t set_page_and_column(uint8_t page)
{
    const uint8_t column = OLED_COLUMN_OFFSET;
    esp_err_t err = send_command_unlocked((uint8_t)(0xB0 | page));
    if (err != ESP_OK) {
        return err;
    }

    err = send_command_unlocked((uint8_t)(0x00 | (column & 0x0F)));
    if (err != ESP_OK) {
        return err;
    }

    return send_command_unlocked((uint8_t)(0x10 | ((column >> 4) & 0x0F)));
}

static esp_err_t flush_framebuffer(const uint8_t *framebuffer)
{
    uint8_t page_data[OLED_WIDTH + 1];
    page_data[0] = 0x40;

    for (uint8_t page = 0; page < OLED_PAGE_COUNT; page++) {
        for (uint8_t column = 0; column < OLED_WIDTH; column++) {
            page_data[column + 1] = framebuffer[(page * OLED_WIDTH) + column];
        }

        esp_err_t err = i2c_bus_lock(OLED_TRANSFER_TIMEOUT_MS);
        if (err != ESP_OK) {
            return err;
        }

        if (!atomic_load_explicit(&s_updates_enabled, memory_order_acquire)) {
            return i2c_bus_unlock();
        }

        err = set_page_and_column(page);
        if (err == ESP_OK) {
            err = oled_transmit_unlocked(page_data, sizeof(page_data));
        }
        esp_err_t unlock_err = i2c_bus_unlock();
        if (err != ESP_OK) {
            return err;
        }
        if (unlock_err != ESP_OK) {
            return unlock_err;
        }
    }

    return ESP_OK;
}

static void set_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }

    size_t index = ((size_t)y / 8U) * OLED_WIDTH + (size_t)x;
    uint8_t mask = (uint8_t)(1U << ((unsigned int)y % 8U));
    if (on) {
        s_framebuffer[index] |= mask;
    } else {
        s_framebuffer[index] &= (uint8_t)~mask;
    }
}

static void fill_rectangle(int x, int y, int width, int height, bool on)
{
    for (int row = y; row < y + height; row++) {
        for (int column = x; column < x + width; column++) {
            set_pixel(column, row, on);
        }
    }
}

static void draw_line(int x0, int y0, int x1, int y1, int thickness)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = (y1 > y0) ? (y0 - y1) : (y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int error = dx + dy;

    for (;;) {
        fill_rectangle(x0 - (thickness / 2), y0 - (thickness / 2),
                       thickness, thickness, true);
        if (x0 == x1 && y0 == y1) {
            break;
        }

        int doubled_error = 2 * error;
        if (doubled_error >= dy) {
            error += dy;
            x0 += sx;
        }
        if (doubled_error <= dx) {
            error += dx;
            y0 += sy;
        }
    }
}

static void fill_circle(int center_x, int center_y, int radius, bool on)
{
    if (radius < 0) {
        return;
    }

    for (int y = -radius; y <= radius; y++) {
        int x = radius;
        while ((x * x) + (y * y) > (radius * radius)) {
            x--;
        }
        fill_rectangle(center_x - x, center_y + y, (2 * x) + 1, 1, on);
    }
}

static void fill_round_rectangle(int x, int y, int width, int height, int radius, bool on)
{
    if (width <= 0 || height <= 0) {
        return;
    }
    if (radius < 0) {
        radius = 0;
    }
    if (radius > width / 2) {
        radius = width / 2;
    }
    if (radius > height / 2) {
        radius = height / 2;
    }
    if (radius == 0) {
        fill_rectangle(x, y, width, height, on);
        return;
    }

    fill_rectangle(x + radius, y, width - (2 * radius), height, on);
    fill_rectangle(x, y + radius, radius, height - (2 * radius), on);
    fill_rectangle(x + width - radius, y + radius, radius, height - (2 * radius), on);
    fill_circle(x + radius, y + radius, radius, on);
    fill_circle(x + width - radius - 1, y + radius, radius, on);
    fill_circle(x + radius, y + height - radius - 1, radius, on);
    fill_circle(x + width - radius - 1, y + height - radius - 1, radius, on);
}

static int edge_intersection(int x0, int y0, int x1, int y1, int y)
{
    if (y0 == y1) {
        return x0;
    }
    return x0 + (int)(((int64_t)(y - y0) * (x1 - x0)) / (y1 - y0));
}

static void fill_triangle(int x0, int y0, int x1, int y1, int x2, int y2, bool on)
{
    int min_y = y0;
    int max_y = y0;
    if (y1 < min_y) min_y = y1;
    if (y2 < min_y) min_y = y2;
    if (y1 > max_y) max_y = y1;
    if (y2 > max_y) max_y = y2;

    for (int y = min_y; y <= max_y; y++) {
        int intersections[3];
        int count = 0;
        if ((y0 <= y && y < y1) || (y1 <= y && y < y0)) {
            intersections[count++] = edge_intersection(x0, y0, x1, y1, y);
        }
        if ((y1 <= y && y < y2) || (y2 <= y && y < y1)) {
            intersections[count++] = edge_intersection(x1, y1, x2, y2, y);
        }
        if ((y2 <= y && y < y0) || (y0 <= y && y < y2)) {
            intersections[count++] = edge_intersection(x2, y2, x0, y0, y);
        }

        if (count == 2) {
            int left = intersections[0] < intersections[1] ? intersections[0] : intersections[1];
            int right = intersections[0] > intersections[1] ? intersections[0] : intersections[1];
            fill_rectangle(left, y, right - left + 1, 1, on);
        }
    }
}

static void draw_character_z(int x, int y, bool lowercase)
{
    static const uint8_t uppercase_glyph[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};
    static const uint8_t lowercase_glyph[7] = {0x00, 0x00, 0x0E, 0x01, 0x0E, 0x10, 0x0F};
    const uint8_t *glyph = lowercase ? lowercase_glyph : uppercase_glyph;

    for (int row = 0; row < 7; row++) {
        for (int column = 0; column < 5; column++) {
            if ((glyph[row] & (1U << (4 - column))) != 0U) {
                set_pixel(x + column, y + row, true);
            }
        }
    }
}

static void draw_heart(int center_x, int center_y, int size, bool on)
{
    int radius = size / 4;
    fill_circle(center_x - radius, center_y - radius / 2, radius, on);
    fill_circle(center_x + radius, center_y - radius / 2, radius, on);
    fill_triangle(center_x - size / 2, center_y,
                  center_x + size / 2, center_y,
                  center_x, center_y + size / 2, on);
}

static void draw_eye_pair(int top_y, int size, int radius)
{
    fill_round_rectangle(20, top_y, 36, size, radius, true);
    fill_round_rectangle(72, top_y, 36, size, radius, true);
}

static void render_happy(uint32_t elapsed_ms)
{
    uint32_t beat_phase = (elapsed_ms / 350U) % 2U;
    int heart_size = (beat_phase == 0U) ? 14 : 11;

    draw_eye_pair(14, 38, 7);
    draw_heart(38, 32, heart_size, false);
    draw_heart(90, 32, heart_size, false);
}

static void render_sad(uint32_t elapsed_ms)
{
    int eye_y = 15 + ((elapsed_ms > 800U && elapsed_ms < 2400U) ? 3 : 0);
    draw_eye_pair(eye_y, 36, 6);
    fill_triangle(18, eye_y - 2, 58, eye_y - 2, 18, eye_y + 16, false);
    fill_triangle(70, eye_y - 2, 110, eye_y - 2, 110, eye_y + 16, false);

    int tear_y = eye_y + 36 + (int)((elapsed_ms % 1500U) / 100U);
    if (tear_y < OLED_HEIGHT - 2) {
        fill_circle(28, tear_y, 2, true);
        fill_triangle(26, tear_y, 30, tear_y, 28, tear_y - 4, true);
    }
}

static void render_angry(uint32_t elapsed_ms)
{
    int brow_drop = ((elapsed_ms / 400U) % 2U == 0U) ? 2 : 0;
    int steam_y = 20 - (int)((elapsed_ms % 1000U) / 60U);

    draw_eye_pair(16, 34, 5);
    fill_triangle(20, 14, 58, 14, 58, 34 + brow_drop, false);
    fill_triangle(70, 14, 108, 14, 70, 34 + brow_drop, false);
    if (steam_y > 4) {
        fill_circle(8, steam_y, 3, true);
        fill_circle(12, steam_y - 4, 2, true);
        fill_circle(120, steam_y, 3, true);
        fill_circle(116, steam_y - 4, 2, true);
    }
}

static void render_sleepy(uint32_t elapsed_ms)
{
    int lid_offset = (int)(((elapsed_ms / 400U) % 3U)) - 1;
    int z_float = (int)((elapsed_ms / 250U) % 6U);

    draw_eye_pair(18, 36, 6);
    fill_rectangle(18, 16, 40, 24 + lid_offset, false);
    fill_rectangle(70, 16, 40, 24 + lid_offset, false);
    draw_character_z(111, 10 - z_float, false);
    draw_character_z(119, 6 - z_float, true);
}

static void render_surprised(uint32_t elapsed_ms)
{
    int shake_y = ((elapsed_ms / 100U) % 2U == 0U) ? 1 : -1;

    draw_eye_pair(10 + shake_y, 44, 8);
    fill_round_rectangle(35, 29 + shake_y, 6, 6, 1, false);
    fill_round_rectangle(87, 29 + shake_y, 6, 6, 1, false);
}

static void render_blush(uint32_t elapsed_ms)
{
    int flutter = ((elapsed_ms / 120U) % 2U == 0U) ? 0 : 2;
    int heart_y = 24 - (int)((elapsed_ms % 1500U) / 90U);

    draw_eye_pair(12 + flutter, 34 - flutter, 6);
    fill_circle(39, 52, 21, false);
    fill_circle(89, 52, 21, false);

    for (int i = 0; i < 3; i++) {
        int offset = i * 6;
        draw_line(26 + offset, 54, 30 + offset, 48, 1);
        draw_line(84 + offset, 54, 88 + offset, 48, 1);
    }

    if (heart_y > 4) {
        draw_heart(64, heart_y + 2, 9, true);
    }
}

static void draw_dizzy_rect_eye(int center_x, int center_y,
                                int width, int height, int radius)
{
    fill_round_rectangle(center_x - (width / 2),
                         center_y - (height / 2),
                         width, height, radius, true);
}

static void draw_outline_circle(int center_x, int center_y, int radius)
{
    for (int degree = 0; degree < 360; degree += 4) {
        float angle = (float)degree * 0.01745329252f;
        int x = center_x + (int)lroundf(cosf(angle) * (float)radius);
        int y = center_y + (int)lroundf(sinf(angle) * (float)radius);
        set_pixel(x, y, true);
    }
}

static void draw_dizzy_cyclone(int center_x, int center_y,
                               float max_radius, float angle_offset)
{
    draw_outline_circle(center_x, center_y, (int)max_radius + 2);

    for (int arm = 0; arm < 2; arm++) {
        float arm_phase = angle_offset + ((float)arm * 3.14159265f);
        int previous_x = center_x;
        int previous_y = center_y;

        for (float t = 0.15f; t <= 1.001f; t += 0.06f) {
            float radius = t * max_radius;
            float theta = (t * 2.8f * 3.14159265f) + arm_phase;
            int x = center_x + (int)lroundf(cosf(theta) * radius);
            int y = center_y + (int)lroundf(sinf(theta) * radius);
            draw_line(previous_x, previous_y, x, y, 1);
            previous_x = x;
            previous_y = y;
        }
    }
}

static void render_dizzy(uint32_t elapsed_ms)
{
    const int left_x = 38;
    const int right_x = 90;
    const int eye_y = 32;

    if (elapsed_ms < (DIZZY_SHRINK_FRAME_MS * DIZZY_SHRINK_FRAMES)) {
        unsigned int frame = elapsed_ms / DIZZY_SHRINK_FRAME_MS;
        if (frame >= DIZZY_SHRINK_FRAMES) {
            frame = DIZZY_SHRINK_FRAMES - 1U;
        }

        int shake_x = ((frame % 2U) == 0U) ? -3 : 3;
        int shake_y = ((frame % 3U) == 0U) ? -2 : 2;
        int width = 28 - (int)frame;
        int height = 34 - (int)frame;
        int radius = 6 + ((int)frame / 2);

        draw_dizzy_rect_eye(left_x + shake_x, eye_y + shake_y,
                            width, height, radius);
        draw_dizzy_rect_eye(right_x - shake_x, eye_y - shake_y,
                            width, height, radius);
        return;
    }

    uint32_t spin_elapsed = elapsed_ms -
        (DIZZY_SHRINK_FRAME_MS * DIZZY_SHRINK_FRAMES);
    float spin = (float)spin_elapsed * 0.0225f;
    int wobble_x = (int)lroundf(cosf(spin * 0.5f) * 2.0f);
    int wobble_y = (int)lroundf(sinf(spin * 0.5f) * 2.0f);

    draw_dizzy_cyclone(left_x + wobble_x, eye_y + wobble_y,
                       14.0f, spin);
    draw_dizzy_cyclone(right_x - wobble_x, eye_y - wobble_y,
                       14.0f, spin);
}

static uint32_t random_between(uint32_t minimum, uint32_t maximum)
{
    if (maximum <= minimum) {
        return minimum;
    }

    return minimum + (esp_random() % (maximum - minimum + 1U));
}

static uint32_t blink_next_interval_ms(void)
{
    if (s_blink_mode == DISPLAY_BLINK_SPEED) {
        return random_between(120U, 1100U);
    }

    return random_between(800U, 6500U);
}

static uint32_t blink_closed_hold_ms(void)
{
    if (s_blink_mode == DISPLAY_BLINK_SPEED) {
        return random_between(5U, 12U);
    }

    return random_between(35U, 90U);
}

static int blink_step_size(void)
{
    return (s_blink_mode == DISPLAY_BLINK_SPEED) ? 64 : 16;
}

static bool tick_deadline_reached(TickType_t now, TickType_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static void blink_start_cycle(TickType_t now)
{
    s_blink_eye_height = BLINK_EYE_MAX_HEIGHT;
    s_blink_state = BLINK_STATE_CLOSING;
    s_blink_last_frame_tick = now;

    if (s_blink_mode == DISPLAY_BLINK_SPEED) {
        s_blink_repeat_after_current = (random_between(0U, 99U) < 35U);
    } else {
        s_blink_repeat_after_current = (random_between(0U, 99U) < 20U);
    }
}

static bool advance_blink_animation(TickType_t now)
{
    const TickType_t frame_ticks = pdMS_TO_TICKS(BLINK_FRAME_INTERVAL_MS);
    const TickType_t elapsed_frame_ticks = now - s_blink_last_frame_tick;

    switch (s_blink_state) {
    case BLINK_STATE_WAITING:
        if (tick_deadline_reached(now, s_blink_next_action_tick)) {
            blink_start_cycle(now);
            return true;
        }
        return false;

    case BLINK_STATE_CLOSING:
        if (elapsed_frame_ticks < frame_ticks) {
            return false;
        }

        s_blink_last_frame_tick = now;
        s_blink_eye_height -= blink_step_size();

        if (s_blink_eye_height <= 2) {
            s_blink_eye_height = 2;
            s_blink_state = BLINK_STATE_CLOSED_HOLD;
            s_blink_next_action_tick =
                now + pdMS_TO_TICKS(blink_closed_hold_ms());
        }
        return true;

    case BLINK_STATE_CLOSED_HOLD:
        if (!tick_deadline_reached(now, s_blink_next_action_tick)) {
            return false;
        }

        s_blink_state = BLINK_STATE_OPENING;
        s_blink_last_frame_tick = now;
        return true;

    case BLINK_STATE_OPENING:
        if (elapsed_frame_ticks < frame_ticks) {
            return false;
        }

        s_blink_last_frame_tick = now;
        s_blink_eye_height += blink_step_size();

        if (s_blink_eye_height >= BLINK_EYE_MAX_HEIGHT) {
            s_blink_eye_height = BLINK_EYE_MAX_HEIGHT;

            if (s_blink_repeat_after_current) {
                s_blink_repeat_after_current = false;
                if (s_blink_mode == DISPLAY_BLINK_SPEED) {
                    s_blink_next_action_tick =
                        now + pdMS_TO_TICKS(random_between(15U, 40U));
                } else {
                    s_blink_next_action_tick =
                        now + pdMS_TO_TICKS(random_between(100U, 200U));
                }
                s_blink_state = BLINK_STATE_REPEAT_PAUSE;
            } else {
                s_blink_state = BLINK_STATE_WAITING;
                s_blink_next_action_tick =
                    now + pdMS_TO_TICKS(blink_next_interval_ms());
            }
        }
        return true;

    case BLINK_STATE_REPEAT_PAUSE:
        if (!tick_deadline_reached(now, s_blink_next_action_tick)) {
            return false;
        }

        s_blink_eye_height = BLINK_EYE_MAX_HEIGHT;
        s_blink_state = BLINK_STATE_CLOSING;
        s_blink_last_frame_tick = now;
        return true;

    default:
        return false;
    }
}

static void render_standard_blink(void)
{
    for (size_t i = 0; i < sizeof(s_framebuffer); i++) {
        s_framebuffer[i] = 0;
    }

    if (s_blink_eye_height <= 2) {
        fill_rectangle(BLINK_EYE_LEFT_X,
                       BLINK_EYE_CENTER_Y - 1,
                       BLINK_EYE_WIDTH, 2, true);
        fill_rectangle(BLINK_EYE_RIGHT_X,
                       BLINK_EYE_CENTER_Y - 1,
                       BLINK_EYE_WIDTH, 2, true);
        return;
    }

    const int top_y = BLINK_EYE_CENTER_Y - (s_blink_eye_height / 2);
    int radius = BLINK_EYE_CORNER_RADIUS;

    if (radius > s_blink_eye_height / 2) {
        radius = s_blink_eye_height / 2;
    }

    fill_round_rectangle(BLINK_EYE_LEFT_X, top_y,
                         BLINK_EYE_WIDTH, s_blink_eye_height,
                         radius, true);
    fill_round_rectangle(BLINK_EYE_RIGHT_X, top_y,
                         BLINK_EYE_WIDTH, s_blink_eye_height,
                         radius, true);
}

static void render_emotion(uint32_t elapsed_ms)
{
    for (size_t i = 0; i < sizeof(s_framebuffer); i++) {
        s_framebuffer[i] = 0;
    }

    switch (s_emotion) {
    case DISPLAY_EMOTION_HAPPY:
        render_happy(elapsed_ms);
        break;
    case DISPLAY_EMOTION_SAD:
        render_sad(elapsed_ms);
        break;
    case DISPLAY_EMOTION_ANGRY:
        render_angry(elapsed_ms);
        break;
    case DISPLAY_EMOTION_SLEEPY:
        render_sleepy(elapsed_ms);
        break;
    case DISPLAY_EMOTION_SURPRISED:
        render_surprised(elapsed_ms);
        break;
    case DISPLAY_EMOTION_BLUSH:
        render_blush(elapsed_ms);
        break;
    case DISPLAY_EMOTION_COUNT:
    default:
        break;
    }
}

esp_err_t display_init(void)
{
    if (s_oled != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Retrieve the already initialized shared I2C bus. */
    esp_err_t err = i2c_bus_get_handle(&s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get shared I2C bus: %s",
                 esp_err_to_name(err));
        return err;
    }

    /* Configure the OLED as a device on the shared bus. */
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_I2C_ADDRESS,
        .scl_speed_hz = OLED_I2C_FREQUENCY_HZ,
    };

    err = i2c_master_bus_add_device(
        s_i2c_bus,
        &device_config,
        &s_oled
    );
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add SH1106 at address 0x%02X: %s",
                 OLED_I2C_ADDRESS, esp_err_to_name(err));
        return err;
    }

    /* Verify that the OLED responds on the shared bus. */
    err = i2c_bus_lock(OLED_TRANSFER_TIMEOUT_MS);
    if (err == ESP_OK) {
        err = i2c_master_probe(
            s_i2c_bus,
            OLED_I2C_ADDRESS,
            OLED_TRANSFER_TIMEOUT_MS
        );
        esp_err_t unlock_err = i2c_bus_unlock();
        if (err == ESP_OK) {
            err = unlock_err;
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No I2C ACK from OLED at 0x%02X: %s",
                 OLED_I2C_ADDRESS, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG,
             "Found OLED at address 0x%02X on shared I2C bus",
             OLED_I2C_ADDRESS);

    err = initialize_controller();
    if (err != ESP_OK) {
        return err;
    }

    s_emotion = DISPLAY_EMOTION_HAPPY;
    s_emotion_started_tick = xTaskGetTickCount();
    s_display_powered = false;
    s_standard_blink_active = false;
    s_dizzy_active = false;
    s_frame_pending = true;
    atomic_store_explicit(&s_updates_enabled, true, memory_order_release);
    atomic_store_explicit(&s_force_refresh, false, memory_order_release);

    return ESP_OK;
}

esp_err_t display_set_power(bool enabled)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_display_powered == enabled) {
        return ESP_OK;
    }

    esp_err_t err = send_command(enabled ? 0xAF : 0xAE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to turn OLED %s: %s",
                 enabled ? "on" : "off",
                 esp_err_to_name(err));
        return err;
    }

    s_display_powered = enabled;
    if (enabled) {
        s_frame_pending = true;
        s_last_frame_tick = 0;
    }

    return ESP_OK;
}

esp_err_t display_set_updates_enabled(bool enabled)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = i2c_bus_lock(OLED_TRANSFER_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    atomic_store_explicit(&s_updates_enabled, enabled, memory_order_release);
    if (enabled) {
        atomic_store_explicit(&s_force_refresh, true, memory_order_release);
    }

    return i2c_bus_unlock();
}

esp_err_t display_show_test_pattern(void)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_display_powered) {
        return ESP_ERR_INVALID_STATE;
    }

    for (uint8_t page = 0; page < OLED_PAGE_COUNT; page++) {
        for (uint8_t column = 0; column < OLED_WIDTH; column++) {
            s_framebuffer[(page * OLED_WIDTH) + column] =
                ((column + page) & 1U) != 0U ? 0xAA : 0x55;
        }
    }

    return flush_framebuffer(s_framebuffer);
}

esp_err_t display_set_emotion(display_emotion_t emotion)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (emotion < DISPLAY_EMOTION_HAPPY || emotion >= DISPLAY_EMOTION_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    s_emotion = emotion;
    s_emotion_started_tick = xTaskGetTickCount();
    s_dizzy_active = false;
    s_standard_blink_active = false;
    s_frame_pending = true;
    return ESP_OK;
}

esp_err_t display_get_emotion(display_emotion_t *emotion)
{
    if (emotion == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    *emotion = s_emotion;
    return ESP_OK;
}

esp_err_t display_start_dizzy_animation(void)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_dizzy_active = true;
    s_dizzy_started_tick = xTaskGetTickCount();
    s_standard_blink_active = false;
    s_frame_pending = true;
    s_last_frame_tick = 0;

    return ESP_OK;
}

esp_err_t display_set_standard_blink_mode(display_blink_mode_t mode)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (mode != DISPLAY_BLINK_NORMAL && mode != DISPLAY_BLINK_SPEED) {
        return ESP_ERR_INVALID_ARG;
    }

    s_blink_mode = mode;
    s_dizzy_active = false;
    s_standard_blink_active = true;
    s_blink_state = BLINK_STATE_WAITING;
    s_blink_eye_height = BLINK_EYE_MAX_HEIGHT;
    s_blink_last_frame_tick = xTaskGetTickCount();
    s_blink_next_action_tick =
        s_blink_last_frame_tick + pdMS_TO_TICKS(blink_next_interval_ms());
    s_blink_repeat_after_current = false;
    s_frame_pending = true;

    return ESP_OK;
}

esp_err_t display_update(void)
{
    if (s_oled == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_display_powered ||
        !atomic_load_explicit(&s_updates_enabled, memory_order_acquire)) {
        return ESP_OK;
    }
    if (atomic_exchange_explicit(&s_force_refresh,
                                 false,
                                 memory_order_acq_rel)) {
        s_frame_pending = true;
        s_last_frame_tick = 0;
    }

    TickType_t now = xTaskGetTickCount();

    if (s_dizzy_active) {
        TickType_t frame_interval = pdMS_TO_TICKS(DIZZY_FRAME_INTERVAL_MS);
        if (!s_frame_pending &&
            (now - s_last_frame_tick) < frame_interval) {
            return ESP_OK;
        }

        uint32_t elapsed_ms =
            (uint32_t)pdTICKS_TO_MS(now - s_dizzy_started_tick);
        for (size_t i = 0; i < sizeof(s_framebuffer); i++) {
            s_framebuffer[i] = 0;
        }
        render_dizzy(elapsed_ms);
    } else if (s_standard_blink_active) {
        if (advance_blink_animation(now)) {
            s_frame_pending = true;
        }

        if (!s_frame_pending) {
            return ESP_OK;
        }

        render_standard_blink();
    } else {
        TickType_t frame_interval =
            pdMS_TO_TICKS(EMOTION_FRAME_INTERVAL_MS);

        if (!s_frame_pending && (now - s_last_frame_tick) < frame_interval) {
            return ESP_OK;
        }

        uint32_t elapsed_ms =
            (uint32_t)pdTICKS_TO_MS(now - s_emotion_started_tick);
        render_emotion(elapsed_ms);
    }

    esp_err_t err = flush_framebuffer(s_framebuffer);
    if (err != ESP_OK) {
        return err;
    }

    s_last_frame_tick = now;
    s_frame_pending = false;
    return ESP_OK;
}
