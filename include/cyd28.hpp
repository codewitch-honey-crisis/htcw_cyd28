#pragma once
#include <stddef.h>
#include <stdint.h>

#include "gfx.hpp"
#include "uix.hpp"
/// @brief The display
extern uix::display cyd28_display;
#define CYD28_LCD_WIDTH 320
#define CYD28_LCD_HEIGHT 240
#define CYD28_LCD_DIM {CYD28_LCD_WIDTH, CYD28_LCD_HEIGHT}
#define CYD28_PIXEL gfx::rgb_pixel<16>
#define CYD28_PALETTE gfx::palette_none<CYD28_PIXEL>
/// @brief The screen type
using cyd28_screen_t = uix::screen_ex<gfx::bitmap<CYD28_PIXEL, CYD28_PALETTE>>;
/// @brief The screen's surface type
using cyd28_surface_t = typename cyd28_screen_t::control_surface_type;
/// @brief The screen native color enum
using cyd28_color_t = gfx::color<typename cyd28_screen_t::pixel_type>;
/// @brief The default screen
extern cyd28_screen_t cyd28_default_screen;
typedef struct {
    uint16_t width;
    uint16_t height;
    uint8_t rotation;
} cyd28_lcd_metrics_t;
/// @brief Initializes the CYD28
/// @param options The initialization options
void cyd28_init();
/// @brief Call within the main application loop
void cyd28_update(void);
/// @brief Called when the screen pressed or depressed
/// @param gpio The button GPIO number
/// @param pressed True if pressed, otherwise false
void cyd28_touch_read(size_t* in_out_count, uint16_t* out_x, uint16_t* out_y, uint16_t* out_strength);
/// @brief Called when the LCD is enabled or disabled
/// @param enabled True if enabled, otherwise false
void cyd28_on_lcd_enabled_changed(bool enabled);
/// @brief Sets the backlight brightness as an integer percentage
/// @param percent The percent to set
void cyd28_backlight(uint8_t percent);
/// @brief Indicates whether the LCD is enabled or not
/// @return True if enabled, otherwise false
bool cyd28_lcd_enabled(void);
/// @brief Sets the rotation in 90 degree increments
/// @param value The rotation value 0-3
void cyd28_lcd_rotation(uint8_t value);
/// @brief Gets the display metrics
/// @param out_metrics The metrics including the dimensions and rotation
void cyd28_lcd_metrics(cyd28_lcd_metrics_t* out_metrics);
/// @brief Indicates the size of the transfer buffers
/// @return The buffer size in bytes
size_t cyd28_lcd_transfer_buffer_size();
/// @brief Indicates the primary transfer buffer
/// @return A pointer to the transfer buffer
uint8_t* cyd28_lcd_transfer_buffer();
/// @brief Indicates the secondary transfer buffer
/// @return A pointer to the transfer buffer
uint8_t* cyd28_lcd_transfer_buffer2();
/// @brief Flushes a bitmap to the display
/// @param x1 The start x coordinate
/// @param y1 The start y coordinate
/// @param x2 The end x coordinate (inclusive)
/// @param y2 The end y coordinate (inclusive)
/// @param bitmap A pointer to the bitmap data
void cyd28_lcd_flush_bitmap(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2, const void* bitmap);
/// @brief Indicates that a previous call to cyd28_lcd_flush_bitmap() has completed (to be implemented by user)
void cyd28_on_lcd_flush_complete();
/// @brief Enables or disables the LCD
/// @param value True to wake the display, false to sleep it
void cyd28_lcd_enable(bool value);
/// @brief Fades the display backlight gradually before sleeping the display
void cyd28_lcd_fade_to_sleep(void);
/// @brief Mounts the SD card
/// @param mount_point the location to mount the SD. ex: /sdcard
/// @param format_on_fail True to format if the mount fails, otherwise false
/// @param max_files The max number of open files, or 0 for the default
/// @param alloc_unit_size The allocation unit size, or 0 for the default
/// @return True if successfully mounted, otherwise false
bool cyd28_sd_mount(const char* mount_point = nullptr, bool format_on_fail = false, size_t max_files = 5, size_t alloc_unit_size = 0);
/// @brief Unmounts a previously mounted SD card
void cyd28_sd_unmount();
/// @brief Indicates the current handle to the mounted SD card, if any
/// @return The handle, or NULL if not mounted
void* cyd28_sd_handlle();
/// @brief Sets the backside LED to a particular color
/// @param red The red component
/// @param green The green component
/// @param blue The blue component
void cyd28_led(uint8_t red, uint8_t green, uint8_t blue);
/// @brief Sets the LED white-balance + gamma calibration (in-RAM)
/// @param red_gain   Red gain 0-255   (255 = full, lower = dimmer)
/// @param green_gain Green gain 0-255
/// @param blue_gain  Blue gain 0-255
/// @param gamma      Gamma exponent for smooth dimming, typically 2.2-3.0
void cyd28_led_calibrate(uint8_t red_gain, uint8_t green_gain, uint8_t blue_gain, float gamma = 2.8f);
/// @brief Takes a color in any htcw_gfx pixel format and sends it to the LED
/// @tparam PixelType The type for the htcw_gfx pixel - typically implied
/// @param color The instance of the htcw_gfx pixel for example cyd28_color_t::purple
template <typename PixelType>
inline void cyd28_led(PixelType color) {
    gfx::rgb_pixel<24> rgb(0, true);  // black pixel
    gfx::convert(color, &rgb, &rgb);  // convert to RGB888, alpha-blending with black if an alpha channel is indicated
    // set from each channel for the LED
    cyd28_led(
        rgb.channel<gfx::channel_name::R>(),
        rgb.channel<gfx::channel_name::G>(),
        rgb.channel<gfx::channel_name::B>());
}
/// @brief Returns the raw ADC value from the light sensor
/// @return an int indicating the ADC value
int cyd28_ldr();
/// @brief Sends a tone to an attached speaker
/// @param frequency The frequency to send, or zero to stop
/// @param duration_ms The duration in milliseconds, or zero for no timeout
void cyd28_tone(uint16_t frequency = 0, uint32_t duration_ms = 0);