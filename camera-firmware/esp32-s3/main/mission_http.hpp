#pragma once
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/inet.h"
static dl::Model* mission_model=nullptr;
static uint8_t* mission_bgr=nullptr;
static SemaphoreHandle_t mission_mutex=nullptr;
static unsigned mission_frames=0;
static httpd_handle_t mission_server=nullptr;
static void mission_wifi_event(void*,esp_event_base_t base,int32_t id,void* data) {
    if(base==WIFI_EVENT && (id==WIFI_EVENT_STA_START || id==WIFI_EVENT_STA_DISCONNECTED))esp_wifi_connect();
    if(base==IP_EVENT && id==IP_EVENT_STA_GOT_IP) {
        const auto* event=static_cast<ip_event_got_ip_t*>(data);
        printf("CAPTURE_TEST {\"event\":\"network_ready\",\"ip\":\"" IPSTR "\",\"model_sha256\":\"%s\"}\n",IP2STR(&event->ip_info.ip),kModelSha);
        fflush(stdout);memory("wifi_ready");
    }
}
struct MissionLock { MissionLock(){xSemaphoreTake(mission_mutex,portMAX_DELAY);} ~MissionLock(){xSemaphoreGive(mission_mutex);} };
static esp_err_t mission_status(httpd_req_t* req) {
    MissionLock lock;auto* sensor=esp_camera_sensor_get();
    char json[1024];
    snprintf(json,sizeof(json),"{\"firmware\":\"camera_pico_mission\",\"imaging_profile\":\"factory2024_qvga_yuv\",\"mac\":\"80:45:6b:cf:d1:90\",\"model_sha256\":\"%s\",\"width\":320,\"height\":240,\"sensor_pid\":8517,\"psram_free\":%u,\"internal_free\":%u,\"frames\":%u,\"sensor_registers\":{\"reg82\":%d,\"reg84\":%d,\"regfd\":%d,\"reg99\":%d}}",kModelSha,
        unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)),mission_frames,
        sensor->get_reg(sensor,0x82,0xff),sensor->get_reg(sensor,0x84,0xff),sensor->get_reg(sensor,0xfd,0xff),sensor->get_reg(sensor,0x99,0xff));
    httpd_resp_set_type(req,"application/json");return httpd_resp_sendstr(req,json);
}
static esp_err_t mission_frame(httpd_req_t* req) {
    MissionLock lock;const unsigned frame=mission_frames++;
    if(!capture_once(*mission_model,mission_bgr,frame,false))return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Capture failed");
    uint8_t* jpeg=nullptr;size_t jpeg_length=0;const int64_t encode_start=esp_timer_get_time();
    // Pinned official RGB888 JPEG converter reads BGR byte order.
    if(!fmt2jpg(mission_bgr,230400,320,240,PIXFORMAT_RGB888,80,&jpeg,&jpeg_length))return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"JPEG encoding failed");
    const int64_t jpeg_us=esp_timer_get_time()-encode_start;
    unsigned char digest[32];char hex[65];mbedtls_sha256(jpeg,jpeg_length,digest,0);
    for(int i=0;i<32;i++)snprintf(hex+i*2,3,"%02x",digest[i]);
    char tail[640];snprintf(tail,sizeof(tail),",\"mac\":\"80:45:6b:cf:d1:90\",\"model_sha256\":\"%s\",\"jpeg_bytes\":%u,\"jpeg_sha256\":\"%s\",\"jpeg_us\":%" PRId64 ",\"psram_free\":%u,\"internal_free\":%u}",kModelSha,unsigned(jpeg_length),hex,jpeg_us,
        unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)));
    std::string metadata=last_result.substr(0,last_result.size()-1)+tail;esp_err_t status=ESP_OK;
    if(strcmp(req->uri,"/capture")==0) {
        char stamp[32];snprintf(stamp,sizeof(stamp),"%u",frame);httpd_resp_set_type(req,"image/jpeg");httpd_resp_set_hdr(req,"X-Timestamp",stamp);
        status=httpd_resp_send(req,reinterpret_cast<const char*>(jpeg),jpeg_length);
    } else {
        httpd_resp_set_type(req,"application/vnd.eecs149.camera-frame");uint32_t length=htonl(uint32_t(metadata.size()));
        status=httpd_resp_send_chunk(req,reinterpret_cast<const char*>(&length),sizeof(length));
        if(status==ESP_OK)status=httpd_resp_send_chunk(req,metadata.data(),metadata.size());
        if(status==ESP_OK)status=httpd_resp_send_chunk(req,reinterpret_cast<const char*>(jpeg),jpeg_length);
        if(status==ESP_OK)status=httpd_resp_send_chunk(req,nullptr,0);
    }
    free(jpeg);memory("after_http_frame");return status;
}
static bool mission_credential(nvs_handle_t handle,const char* key,char* dest,size_t capacity) {
    char value[128]={0};size_t length=sizeof(value);esp_err_t status=nvs_get_blob(handle,key,value,&length);
    if(status==ESP_ERR_NVS_TYPE_MISMATCH){length=sizeof(value);status=nvs_get_str(handle,key,value,&length);}
    if(status!=ESP_OK || length>sizeof(value))return false;
    const size_t text_length=strnlen(value,sizeof(value));
    if(text_length>=capacity)return false;
    memcpy(dest,value,text_length);dest[text_length]=0;return true;
}
static bool mission_start() {
    // No NVS erase fallback or credential writes. Read existing vendor settings.
    if(nvs_flash_init()!=ESP_OK)return false;
    nvs_handle_t handle;
    if(nvs_open("YAHBOOM",NVS_READONLY,&handle)!=ESP_OK)return false;
    char ssid[33]={0},password[65]={0};const bool credentials=mission_credential(handle,"WIFI_SSID",ssid,sizeof(ssid)) && mission_credential(handle,"WIFI_PASSWD",password,sizeof(password));nvs_close(handle);
    if(!credentials || !ssid[0])return false;
    if(esp_netif_init()!=ESP_OK || esp_event_loop_create_default()!=ESP_OK)return false;
    if(!esp_netif_create_default_wifi_sta())return false;
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();init.nvs_enable=0;if(esp_wifi_init(&init)!=ESP_OK)return false;
    if(esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,mission_wifi_event,nullptr)!=ESP_OK || esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,mission_wifi_event,nullptr)!=ESP_OK)return false;
    wifi_config_t wifi={};memcpy(wifi.sta.ssid,ssid,strlen(ssid));memcpy(wifi.sta.password,password,strlen(password));wifi.sta.pmf_cfg.capable=true;wifi.sta.pmf_cfg.required=false;
    if(esp_wifi_set_storage(WIFI_STORAGE_RAM)!=ESP_OK || esp_wifi_set_mode(WIFI_MODE_STA)!=ESP_OK || esp_wifi_set_config(WIFI_IF_STA,&wifi)!=ESP_OK || esp_wifi_start()!=ESP_OK)return false;
    esp_wifi_set_ps(WIFI_PS_NONE);
    httpd_config_t config=HTTPD_DEFAULT_CONFIG();config.stack_size=24576;config.max_open_sockets=3;config.lru_purge_enable=true;
    if(httpd_start(&mission_server,&config)!=ESP_OK)return false;
    httpd_uri_t status={};status.uri="/status";status.method=HTTP_GET;status.handler=mission_status;
    httpd_uri_t frame={};frame.uri="/mission/frame";frame.method=HTTP_GET;frame.handler=mission_frame;
    httpd_uri_t capture={};capture.uri="/capture";capture.method=HTTP_GET;capture.handler=mission_frame;
    return httpd_register_uri_handler(mission_server,&status)==ESP_OK && httpd_register_uri_handler(mission_server,&frame)==ESP_OK && httpd_register_uri_handler(mission_server,&capture)==ESP_OK;
}
