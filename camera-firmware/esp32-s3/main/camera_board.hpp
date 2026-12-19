#pragma once
#include "esp_camera.h"
#include <cstddef>

static_assert(sizeof(int)==4 && offsetof(camera_config_t,pin_pwdn)==0 &&
              offsetof(camera_config_t,pin_reset)==4 && offsetof(camera_config_t,pin_xclk)==8 &&
              offsetof(camera_config_t,pin_d7)==20 && offsetof(camera_config_t,pin_pclk)==60 &&
              offsetof(camera_config_t,xclk_freq_hz)==64,"Original camera config layout differs");
static_assert(offsetof(sensor_t,set_reg)==172,"Original GC2145 callback layout differs");

// Recovered from the verified original 2024-12 firmware, function0x4200ea4c.
// All16 GPIO fields and15MHz XCLK match the2026-03 vendor drawing.
// See ../board-evidence.json. No generic board preset or guessed GPIO.
inline camera_config_t original_camera_config()
{
    camera_config_t config={};
    config.pin_pwdn=48;config.pin_reset=47;
    config.pin_xclk=15;config.pin_sccb_sda=4;config.pin_sccb_scl=5;
    config.pin_d7=16;config.pin_d6=17;config.pin_d5=18;config.pin_d4=9;
    config.pin_d3=11;config.pin_d2=8;config.pin_d1=12;config.pin_d0=10;
    config.pin_vsync=6;config.pin_href=7;config.pin_pclk=13;
    config.xclk_freq_hz=15000000;
    config.ledc_timer=LEDC_TIMER_0;config.ledc_channel=LEDC_CHANNEL_0;
    config.pixel_format=PIXFORMAT_YUV422;config.frame_size=FRAMESIZE_QVGA;
    config.fb_count=1;config.fb_location=CAMERA_FB_IN_PSRAM;
    config.grab_mode=CAMERA_GRAB_WHEN_EMPTY;
    config.sccb_i2c_port=0;
    return config;
}
