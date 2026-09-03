#include <memory.h>
#include <stddef.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_timer.h>
#include <driver/ledc.h>
#include <driver/i2s_std.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_check.h>
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_vfs_fat.h>
#include <sdmmc_cmd.h>
#include <driver/sdmmc_host.h>
#include "esp_lcd_ili9341.h"
#include "esp_lcd_panel_io_swspi.h"
#include "esp_lcd_touch_xpt2046.h"
#include "cyd28.hpp"
#define LCD_TRANSFER_SIZE ((CYD28_LCD_WIDTH*(CYD28_LCD_HEIGHT/10)*16+7)/8)
#define LCD_HRES 240
#define LCD_VRES 320
#define LCD_SPI_HOST SPI2_HOST
#define LCD_PIN_NUM_BCKL 21
#define LCD_PIN_NUM_MOSI 13
#define LCD_PIN_NUM_CLK 14
#define LCD_PIN_NUM_CS 15
#define LCD_PIN_NUM_DC 2
#define LCD_MIRROR_Y 0
#define LCD_SWAP_XY 1
#define LCD_BCKL_PWM_CHANNEL 0
#define LCD_GAP_X 0
#define LCD_GAP_Y 0

// no 3rd SPI bus hardware support, driven through sw-spi
#define TOUCH_PIN_NUM_INT 36
#define TOUCH_PIN_NUM_MOSI 32
#define TOUCH_PIN_NUM_MISO 39
#define TOUCH_PIN_NUM_CLK 25
#define TOUCH_PIN_NUM_CS 33
#define TOUCH_INT_ON_LEVEL 1
#define TOUCH_MIRROR_Y 0
#define TOUCH_MIRROR_X 0
//#define TOUCH_UPDATE_LIMIT_MS 20

#define SD_SPI_HOST SPI3_HOST
#define SD_PIN_NUM_CLK	18
#define SD_PIN_NUM_CS	5
#define SD_PIN_NUM_MOSI	23
#define SD_PIN_NUM_MISO	19
#define SD_PIN_NUM_CS 5

#define LED_R_PIN_NUM 4
#define LED_G_PIN_NUM  16
#define LED_B_PIN_NUM 17

#define SPK_GPIO     GPIO_NUM_26
#define SPK_TIMER    LEDC_TIMER_1
#define SPK_CHANNEL  LEDC_CHANNEL_4
#define SPK_MODE     LEDC_LOW_SPEED_MODE
#define SPK_RES      LEDC_TIMER_10_BIT
#define SPK_DUTY     512   // ~50% at 10-bit = loudest square

cyd28_screen_t cyd28_default_screen;

static esp_lcd_panel_handle_t lcd_handle = NULL;
static esp_lcd_panel_io_handle_t lcd_io_handle = NULL;
static uint8_t lcd_xfer_buffer[LCD_TRANSFER_SIZE];
static uint8_t lcd_xfer_buffer2[LCD_TRANSFER_SIZE];

static uint8_t lcd_backlight_percent = 100;
static uint8_t lcd_fade_level = 0;
static bool lcd_enabled = false;
static uint8_t lcd_rotation = 0;
static TickType_t lcd_fade_ts = 0;

static esp_lcd_touch_handle_t touch_handle = NULL;
static esp_lcd_panel_io_handle_t touch_io_handle = NULL;
// GPIO34 = ADC1, channel 6 on the classic ESP32
static adc_oneshot_unit_handle_t ldr_handle = NULL;
static int ldr_result = 0;

static bool    spk_ready    = false;  // lazy hardware init
static bool    spk_on       = false;  // is a tone sounding
static int64_t spk_deadline = 0;      // esp_timer us; 0 = sustain

// --- LED calibration state (in-RAM only) ---
// Default white balance for the CYD's back RGB LED.
// Direction: attenuate green most, red some, leave blue near full.
// STARTING POINT — expect to tune by eye with cyd28_led_calibrate().
static uint8_t led_gain[3]      = { 200, 130, 255 };   // R, G, B
static uint8_t led_gamma_lut[256];
static bool    led_ready        = false;


uix::display cyd28_display;

static void uix_flush(const gfx::rect16& bounds, const void* bmp, void* state) {
    esp_lcd_panel_draw_bitmap(lcd_handle,bounds.x1, bounds.y1, bounds.x2+1, bounds.y2+1, bmp);
}
static void uix_touch(gfx::point16* out_locations, size_t* in_out_locations_size, void* state) {
    if(*in_out_locations_size>5) {
        *in_out_locations_size = 5;
    }
    uint16_t x[5],y[5],s[5];
    cyd28_touch_read(in_out_locations_size,x,y,s);
    for(size_t i = 0;i<*in_out_locations_size;++i) {
        out_locations[i] = {x[i], y[i]};
    }
}
__attribute__((weak)) void cyd28_on_lcd_enabled_changed(bool enabled) {
}

__attribute__((weak)) void cyd28_on_lcd_flush_complete() {
}

static IRAM_ATTR bool on_flush_complete(esp_lcd_panel_io_handle_t lcd_io, esp_lcd_panel_io_event_data_t* edata, void* user_ctx) {
    cyd28_display.flush_complete();
    cyd28_on_lcd_flush_complete();
    return true;
}
void cyd28_init() {
    ledc_timer_config_t ledc_timer;
    memset(&ledc_timer,0,sizeof(ledc_timer)); 
    ledc_timer.speed_mode       = LEDC_LOW_SPEED_MODE;
    ledc_timer.duty_resolution  = LEDC_TIMER_8_BIT;
    ledc_timer.timer_num        = LEDC_TIMER_0;
    ledc_timer.freq_hz          = 5000;
    ledc_timer.clk_cfg          = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));
    
    // backlight
    ledc_channel_config_t ledc_cfg;
    memset(&ledc_cfg,0,sizeof(ledc_cfg));
    ledc_cfg.channel = (ledc_channel_t)LCD_BCKL_PWM_CHANNEL;
    ledc_cfg.duty = 0;
    ledc_cfg.hpoint = 0;
    ledc_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ledc_cfg.gpio_num = LCD_PIN_NUM_BCKL;
    ledc_cfg.timer_sel = LEDC_TIMER_0;
    ledc_cfg.flags.output_invert= 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_cfg));
    
    // Red LED
    memset(&ledc_cfg,0,sizeof(ledc_cfg));
    ledc_cfg.channel = (ledc_channel_t)1;
    ledc_cfg.duty = 0;
    ledc_cfg.hpoint = 0;
    ledc_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ledc_cfg.gpio_num = LED_R_PIN_NUM;
    ledc_cfg.timer_sel = LEDC_TIMER_0;
    ledc_cfg.flags.output_invert= 1;
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_cfg));

    // Green LED
    memset(&ledc_cfg,0,sizeof(ledc_cfg));
    ledc_cfg.channel = (ledc_channel_t)2;
    ledc_cfg.duty = 0;
    ledc_cfg.hpoint = 0;
    ledc_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ledc_cfg.gpio_num = LED_G_PIN_NUM;
    ledc_cfg.timer_sel = LEDC_TIMER_0;
    ledc_cfg.flags.output_invert= 1;
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_cfg));

    // Blue LED
    memset(&ledc_cfg,0,sizeof(ledc_cfg));
    ledc_cfg.channel = (ledc_channel_t)3;
    ledc_cfg.duty = 0;
    ledc_cfg.hpoint = 0;
    ledc_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ledc_cfg.gpio_num = LED_B_PIN_NUM;
    ledc_cfg.timer_sel = LEDC_TIMER_0;
    ledc_cfg.flags.output_invert= 1;
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_cfg));

    spi_bus_config_t spi_cfg;
    memset(&spi_cfg,0,sizeof(spi_cfg));
    spi_cfg.data0_io_num = LCD_PIN_NUM_MOSI;
    spi_cfg.data1_io_num = -1;
    spi_cfg.data2_io_num = -1;
    spi_cfg.data3_io_num = -1;
    spi_cfg.data4_io_num = -1;
    spi_cfg.data5_io_num = -1;
    spi_cfg.data6_io_num = -1;
    spi_cfg.data7_io_num = -1;
    spi_cfg.sclk_io_num = LCD_PIN_NUM_CLK;
    spi_cfg.max_transfer_sz = LCD_TRANSFER_SIZE+8;
    spi_bus_initialize((spi_host_device_t)LCD_SPI_HOST,&spi_cfg,SPI_DMA_CH_AUTO);
    
    esp_lcd_panel_io_spi_config_t lcd_spi_cfg;
    memset(&lcd_spi_cfg,0,sizeof(lcd_spi_cfg));
    lcd_spi_cfg.cs_gpio_num = (gpio_num_t)LCD_PIN_NUM_CS;
    lcd_spi_cfg.dc_gpio_num = (gpio_num_t)LCD_PIN_NUM_DC;
    lcd_spi_cfg.lcd_cmd_bits = 8;
    lcd_spi_cfg.lcd_param_bits = 8;        
    lcd_spi_cfg.pclk_hz = 40 * 1000 * 1000;
    lcd_spi_cfg.trans_queue_depth = 10;
    lcd_spi_cfg.on_color_trans_done = on_flush_complete;
    lcd_spi_cfg.spi_mode = 0;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &lcd_spi_cfg, &lcd_io_handle));

    esp_lcd_panel_dev_config_t panel_config;
    memset(&panel_config,0,sizeof(panel_config));
    panel_config.reset_gpio_num = (gpio_num_t)-1;
    panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR;
    panel_config.data_endian = LCD_RGB_DATA_ENDIAN_BIG;
    panel_config.bits_per_pixel = 16;
    panel_config.vendor_config = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(lcd_io_handle, &panel_config, &lcd_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(lcd_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(lcd_handle));
    int gap_x = 0, gap_y = 0;
#ifdef LCD_GAP_X
    gap_x = LCD_GAP_X;
#endif
#ifdef LCD_GAP_Y
    gap_y = LCD_GAP_Y;
#endif
    esp_lcd_panel_set_gap(lcd_handle,gap_x,gap_y);
    
#ifdef LCD_SWAP_XY
#if LCD_SWAP_XY
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(lcd_handle,true));
#endif
#endif
    bool mirror_x = false, mirror_y = false;
#ifdef LCD_MIRROR_X
#if LCD_MIRROR_X
    mirror_x = LCD_MIRROR_X;
#endif
#endif
#ifdef LCD_MIRROR_Y
#if LCD_MIRROR_Y
    mirror_y = LCD_MIRROR_Y;
#endif
#endif
    esp_lcd_panel_mirror(lcd_handle,mirror_x,mirror_y);
    
#ifdef LCD_INVERT_COLOR
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(lcd_handle,LCD_INVERT_COLOR));
#endif
    esp_lcd_panel_disp_on_off(lcd_handle, true);
    
    esp_lcd_panel_io_swspi_config_t touch_spi_cfg;;
    memset(&touch_spi_cfg,0,sizeof(touch_spi_cfg));
    touch_spi_cfg.line_config.cs_gpio_num = TOUCH_PIN_NUM_CS;
    touch_spi_cfg.line_config.mosi_gpio_num = TOUCH_PIN_NUM_MOSI;
    touch_spi_cfg.line_config.miso_gpio_num = TOUCH_PIN_NUM_MISO;
    touch_spi_cfg.line_config.scl_gpio_num = TOUCH_PIN_NUM_CLK;
    touch_spi_cfg.lcd_cmd_bytes = 1;
    touch_spi_cfg.lcd_param_bytes = 1;        
    touch_spi_cfg.expect_clk_speed = 2*1000*1000;
    touch_spi_cfg.spi_mode = 0;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_swspi(&touch_spi_cfg, &touch_io_handle));

    esp_lcd_touch_config_t touch_cfg;
    memset(&touch_cfg,0,sizeof(touch_cfg));
    touch_cfg.int_gpio_num = (gpio_num_t)TOUCH_PIN_NUM_INT;
    touch_cfg.levels.reset = 1;
    touch_cfg.rst_gpio_num = (gpio_num_t)-1;
    touch_cfg.x_max = 320;
    touch_cfg.y_max = 240;
    touch_cfg.flags.swap_xy = 0;
    ESP_ERROR_CHECK(esp_lcd_touch_new_xpt2046(touch_io_handle,&touch_cfg,&touch_handle));

    memset(&spi_cfg,0,sizeof(spi_cfg));
    spi_cfg.data0_io_num = SD_PIN_NUM_MOSI;
    spi_cfg.data1_io_num = SD_PIN_NUM_MISO;
    spi_cfg.data2_io_num = -1;
    spi_cfg.data3_io_num = -1;
    spi_cfg.data4_io_num = -1;
    spi_cfg.data5_io_num = -1;
    spi_cfg.data6_io_num = -1;
    spi_cfg.data7_io_num = -1;
    spi_cfg.sclk_io_num = SD_PIN_NUM_CLK;
    spi_cfg.max_transfer_sz = 32768+8;
    spi_bus_initialize((spi_host_device_t)SD_SPI_HOST,&spi_cfg,SPI_DMA_CH_AUTO);

    adc_oneshot_unit_init_cfg_t unit_cfg;
    memset(&unit_cfg,0,sizeof(unit_cfg));
    unit_cfg.unit_id = ADC_UNIT_1;
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &ldr_handle));

    adc_oneshot_chan_cfg_t chan_cfg;
    memset(&chan_cfg,0,sizeof(chan_cfg));
    chan_cfg.bitwidth = ADC_BITWIDTH_12;
    chan_cfg.atten    = ADC_ATTEN_DB_12;       // full ~0..3.3V input range
    ESP_ERROR_CHECK(adc_oneshot_config_channel(ldr_handle, ADC_CHANNEL_6, &chan_cfg));

    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL,255);
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL);
    lcd_rotation=0;
    cyd28_display.buffer_size(LCD_TRANSFER_SIZE);
    cyd28_display.buffer1(lcd_xfer_buffer);
    cyd28_display.buffer2(lcd_xfer_buffer2);
    cyd28_display.on_flush_callback(uix_flush);
    cyd28_display.on_touch_callback(uix_touch);
    cyd28_default_screen.dimensions(CYD28_LCD_DIM);
    cyd28_display.active_screen(cyd28_default_screen);
}
void cyd28_touch_read(size_t* in_out_count,uint16_t* out_x,uint16_t* out_y,uint16_t* out_strength) {
    uint8_t count=*in_out_count;
    if(count>10) count = 10;
    esp_lcd_touch_point_data_t touch_point_data[10];
    
    uint8_t touch_cnt = 0;
    ESP_ERROR_CHECK(esp_lcd_touch_get_data(touch_handle, touch_point_data, &touch_cnt, count));
    if(touch_cnt==0) {
        *in_out_count = 0;
        return;
    }
    *in_out_count = touch_cnt;
    for(size_t i = 0;i<touch_cnt;++i) {
        out_x[i]=touch_point_data[i].x;
        out_y[i]=touch_point_data[i].y;
        out_strength[i]=touch_point_data[i].strength;
    }
}
static void touch_update(void) {
#if defined(TOUCH_UPDATE_LIMIT_MS) && TOUCH_UPDATE_LIMIT_MS > 0
    static TickType_t limit_ts = 0;
    TickType_t ticks = xTaskGetTickCount();
    if(ticks>limit_ts+pdMS_TO_TICKS(TOUCH_UPDATE_LIMIT_MS)) {
        limit_ts = ticks;
#endif
    esp_lcd_touch_read_data(touch_handle);
#if defined(TOUCH_UPDATE_LIMIT_MS) && TOUCH_UPDATE_LIMIT_MS > 0
    }
#endif
}

bool cyd28_lcd_enabled(void) {
    return lcd_enabled;
}
static void apply_touch_rotation() {

    bool base_swap_xy = false, base_mirror_x = false, base_mirror_y = false;
#if defined(TOUCH_SWAP_XY) && TOUCH_SWAP_XY
    base_swap_xy = true;
#endif
#if defined(TOUCH_MIRROR_X) && TOUCH_MIRROR_X
    base_mirror_x = true;
#endif
#if defined(TOUCH_MIRROR_Y) && TOUCH_MIRROR_Y
    base_mirror_y = true;
#endif

    bool swap_xy = base_swap_xy, mirror_x = base_mirror_x, mirror_y = base_mirror_y;

    switch (lcd_rotation) {
        case 0: // 0 deg -> base, unchanged
            break;
        case 1: // 90 deg
            swap_xy  = !base_swap_xy;
            mirror_x =  base_mirror_y;
            mirror_y = !base_mirror_x;
            break;
        case 2: // 180 deg
            swap_xy  =  base_swap_xy;
            mirror_x = !base_mirror_x;
            mirror_y = !base_mirror_y;
            break;
        case 3: // 270 deg
            swap_xy  = !base_swap_xy;
            mirror_x = !base_mirror_y;
            mirror_y =  base_mirror_x;
            break;
    }

    // esp_lcd_touch applies mirror BEFORE swap; the panel (MADCTL) applies
    // swap BEFORE mirror. The frames only diverge when swap is active, where
    // they differ by exchanging the mirror axes. Undo that here.
    if (swap_xy) {
        bool t = mirror_x; mirror_x = mirror_y; mirror_y = t;
    }

    esp_lcd_touch_set_swap_xy(touch_handle, swap_xy);
    esp_lcd_touch_set_mirror_x(touch_handle, mirror_x);
    esp_lcd_touch_set_mirror_y(touch_handle, mirror_y);
}
void cyd28_lcd_rotation(uint8_t value) {
    lcd_rotation = value & 3;

    // Rotation-0 (base) orientation from the panel's compile-time config.
    int gap_x = 0, gap_y = 0;
#ifdef LCD_GAP_X
    gap_x = LCD_GAP_X;
#endif
#ifdef LCD_GAP_Y
    gap_y = LCD_GAP_Y;
#endif
    bool base_swap_xy = false, base_mirror_x = false, base_mirror_y = false;
#if defined(LCD_SWAP_XY) && LCD_SWAP_XY
    base_swap_xy = true;
#endif
#if defined(LCD_MIRROR_X) && LCD_MIRROR_X
    base_mirror_x = true;
#endif
#if defined(LCD_MIRROR_Y) && LCD_MIRROR_Y
    base_mirror_y = true;
#endif

    bool swap_xy = base_swap_xy, mirror_x = base_mirror_x, mirror_y = base_mirror_y;

    switch (lcd_rotation) {
        case 0: // 0 deg -> base, unchanged
            break;
        case 1: // 90 deg
            swap_xy  = !base_swap_xy;
            mirror_x =  base_mirror_y;
            mirror_y = !base_mirror_x;
            break;
        case 2: // 180 deg
            swap_xy  =  base_swap_xy;
            mirror_x = !base_mirror_x;
            mirror_y = !base_mirror_y;
            break;
        case 3: // 270 deg
            swap_xy  = !base_swap_xy;
            mirror_x = !base_mirror_y;
            mirror_y =  base_mirror_x;
            break;
    }

    // Odd rotations exchange the logical X/Y axes, so the per-axis gaps swap too.
    if (lcd_rotation & 1) {
        int t = gap_x; gap_x = gap_y; gap_y = t;
    }

    esp_lcd_panel_swap_xy(lcd_handle, swap_xy);
    esp_lcd_panel_mirror(lcd_handle, mirror_x, mirror_y);
    esp_lcd_panel_set_gap(lcd_handle, gap_x, gap_y);
    if(lcd_rotation&1) {
        cyd28_default_screen.dimensions({CYD28_LCD_HEIGHT,CYD28_LCD_WIDTH});
    } else {
        cyd28_default_screen.dimensions({CYD28_LCD_WIDTH,CYD28_LCD_HEIGHT});
    }
    apply_touch_rotation();
    cyd28_default_screen.validate_all();
    cyd28_default_screen.invalidate();

}
void cyd28_lcd_metrics(cyd28_lcd_metrics_t* out_metrics) {
    out_metrics->rotation = lcd_rotation;
    if(lcd_rotation&1) {
        out_metrics->width = CYD28_LCD_HEIGHT;
        out_metrics->height = CYD28_LCD_WIDTH;
        return;
    }
    out_metrics->width = CYD28_LCD_WIDTH;
    out_metrics->height = CYD28_LCD_HEIGHT;
}

void cyd28_lcd_enable(bool value) {
    if (value != lcd_enabled) {
        uint8_t cmd = 0x10 | value;
        esp_lcd_panel_io_handle_t h = lcd_io_handle;
        if (h != nullptr) {
            esp_lcd_panel_io_tx_param(h, cmd, nullptr, 0);
        }
        lcd_enabled = value;
        cyd28_on_lcd_enabled_changed(value);
    }
    lcd_fade_level = 0;
    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL,value * (lcd_backlight_percent * 255 / 100));
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL);
}

size_t cyd28_lcd_transfer_buffer_size() {
    return LCD_TRANSFER_SIZE;
}
uint8_t* cyd28_lcd_transfer_buffer() {
    return lcd_xfer_buffer;
}
uint8_t* cyd28_lcd_transfer_buffer2() {
    return lcd_xfer_buffer2;
}
void cyd28_lcd_flush_bitmap(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2, const void* bitmap) {
    esp_lcd_panel_draw_bitmap(lcd_handle,x1,y1,x2+1,y2+1,bitmap);
}

void cyd28_backlight(uint8_t percent) {
    if (percent > 100) percent = 100;
    lcd_backlight_percent = percent;
    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL,percent * 255 / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL);
}
void cyd28_lcd_fade_to_sleep(void) {
    lcd_fade_level = lcd_backlight_percent * 255 / 100;
}

static void cyd28_tone_stop(void) {
    if (spk_ready && spk_on) {
        ledc_stop(SPK_MODE, SPK_CHANNEL, 0); // idle low = silence
        spk_on = false;
    }
    spk_deadline = 0;
}

void cyd28_update(void) {
    if (lcd_fade_level > 0) {
        if (xTaskGetTickCount() >= lcd_fade_ts + pdMS_TO_TICKS(5)) {
            lcd_fade_ts = xTaskGetTickCount();
            --lcd_fade_level;
            ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL, lcd_fade_level);
            ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)LCD_BCKL_PWM_CHANNEL);
            if (lcd_fade_level == 0) {
                cyd28_lcd_enable(false);
                lcd_fade_ts = 0;
            }
        }
    }
    if (spk_deadline && esp_timer_get_time() >= spk_deadline) {
        cyd28_tone_stop();
    }
    touch_update();
    cyd28_display.update();
}
static sdmmc_card_t* sd_card_handle = NULL;
static char sd_mount_point[128];
void* cyd28_sd_handlle() {
    return sd_card_handle;
}
void cyd28_sd_unmount() {
    if(sd_card_handle!=NULL) {
        ESP_ERROR_CHECK(esp_vfs_fat_sdcard_unmount(sd_mount_point,sd_card_handle));
        sd_card_handle = NULL;
    }
}
bool cyd28_sd_mount(const char* mount_point, bool format_on_fail, size_t max_files, size_t alloc_unit_size) {
    if(sd_card_handle!=NULL) {
        cyd28_sd_unmount();
    }
    if(max_files==0) {
        max_files = 5;
    }
    if(mount_point==NULL) {
        strcpy(sd_mount_point,"/sdcard");
    } else {
        strcpy(sd_mount_point,mount_point);
    }
    esp_vfs_fat_sdmmc_mount_config_t mount_config;
    memset(&mount_config,0,sizeof(mount_config));
    mount_config.format_if_mount_failed = format_on_fail;
    mount_config.max_files = (int)max_files;
    mount_config.allocation_unit_size = alloc_unit_size;
    
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SD_SPI_HOST;
    sdspi_device_config_t slot_config;
    memset(&slot_config, 0, sizeof(slot_config));
    slot_config.host_id = (spi_host_device_t)SD_SPI_HOST;
    slot_config.gpio_cs = (gpio_num_t)SD_PIN_NUM_CS;
    slot_config.gpio_wp = GPIO_NUM_NC;
    slot_config.gpio_cd = GPIO_NUM_NC;
    slot_config.gpio_int = GPIO_NUM_NC;
    if (ESP_OK != esp_vfs_fat_sdspi_mount(sd_mount_point, &host, &slot_config,
                                          &mount_config, &sd_card_handle)) {
        return false;
    }
    return true;
}
void cyd28_led(uint8_t red, uint8_t green, uint8_t blue) {
     if (!led_ready) {
        cyd28_led_calibrate(led_gain[0], led_gain[1], led_gain[2]);  // build LUT w/ default gamma
     }
    // gamma (perceptual) first, then white-balance gain (linear light):
    red   = (uint8_t)((led_gamma_lut[red]   * led_gain[0]) / 255);
    green = (uint8_t)((led_gamma_lut[green] * led_gain[1]) / 255);
    blue  = (uint8_t)((led_gamma_lut[blue]  * led_gain[2]) / 255);
    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)1,red);
    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)2,green);
    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)3,blue);
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)2);
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)3);
}

void cyd28_led_calibrate(uint8_t red_gain, uint8_t green_gain, uint8_t blue_gain, float gamma) {
    led_gain[0] = red_gain;
    led_gain[1] = green_gain;
    led_gain[2] = blue_gain;
    if (gamma <= 0.0f) gamma = 2.8f;
    for (int i = 0; i < 256; ++i)
        led_gamma_lut[i] = (uint8_t)lroundf(255.0f * powf(i / 255.0f, gamma));
    led_ready = true;
}
int cyd28_ldr() {
    static TickType_t ldr_wait_ts = 0;
    if(xTaskGetTickCount()>=ldr_wait_ts+pdMS_TO_TICKS(10)) {
        ldr_wait_ts = xTaskGetTickCount();
        ESP_ERROR_CHECK(adc_oneshot_read(ldr_handle, ADC_CHANNEL_6, &ldr_result));
    }
    return ldr_result;
}

void cyd28_tone(uint16_t frequency, uint32_t duration_ms) {
    if (frequency == 0) {          // frequency 0 == stop
        cyd28_tone_stop();
        return;
    }
    if (!spk_ready) {
        ledc_timer_config_t tcfg = {};
        tcfg.speed_mode      = SPK_MODE;
        tcfg.duty_resolution = SPK_RES;
        tcfg.timer_num       = SPK_TIMER;
        tcfg.freq_hz         = frequency;
        tcfg.clk_cfg         = LEDC_AUTO_CLK;
        ledc_timer_config(&tcfg);

        ledc_channel_config_t ccfg = {};
        ccfg.gpio_num   = SPK_GPIO;
        ccfg.speed_mode = SPK_MODE;
        ccfg.channel    = SPK_CHANNEL;
        ccfg.timer_sel  = SPK_TIMER;
        ccfg.duty       = 0;       // start silent
        ccfg.hpoint     = 0;
        ledc_channel_config(&ccfg);
        spk_ready = true;
    }

    ledc_set_freq(SPK_MODE, SPK_TIMER, frequency);
    ledc_set_duty(SPK_MODE, SPK_CHANNEL, SPK_DUTY);
    ledc_update_duty(SPK_MODE, SPK_CHANNEL);
    spk_on = true;

    spk_deadline = duration_ms
        ? esp_timer_get_time() + (int64_t)duration_ms * 1000
        : 0;
}