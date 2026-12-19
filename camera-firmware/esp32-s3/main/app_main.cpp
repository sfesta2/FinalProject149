#include "dl_model_base.hpp"
#include "model_contract.hpp"
#include "camera_board.hpp"
#include "capture_preprocess.hpp"
#include "img_converters.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "mbedtls/sha256.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <inttypes.h>
#include <vector>
#include <string>
#include "freertos/semphr.h"

#if defined(CONFIG_SECURE_BOOT) || defined(CONFIG_SECURE_FLASH_ENC_ENABLED) || \
    defined(CONFIG_BOOTLOADER_APP_ANTI_ROLLBACK) || defined(CONFIG_SECURE_DISABLE_ROM_DL_MODE) || \
    defined(CONFIG_SECURE_ENABLE_SECURE_ROM_DL_MODE)
#error "Irreversible security provisioning is forbidden in the camera test firmware"
#endif

extern const uint8_t model_start[] asm("_binary_model_espdl_start");
static const char* kLabels[] = {"tree", "stocking", "candy", "flower", "circle"};

static void memory(const char* stage)
{
    printf("CAPTURE_TEST {\"event\":\"memory\",\"stage\":\"%s\","
           "\"psram_free\":%u,\"psram_min_free\":%u,\"psram_largest_block\":%u,"
           "\"internal_free\":%u,\"internal_min_free\":%u}\n", stage,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    fflush(stdout);
}

static bool require(bool condition, const char* message)
{
    if (!condition) {
        printf("CAPTURE_TEST {\"event\":\"failure\",\"message\":\"%s\"}\n",message);
        fflush(stdout);
    }
    return condition;
}

struct Detection {
    int category,anchor;
    float score;
    std::array<float,4> box;
};

static float iou(const std::array<float,4>& a, const std::array<float,4>& b)
{
    const float iw=std::max(0.f,std::min(a[2],b[2])-std::max(a[0],b[0]));
    const float ih=std::max(0.f,std::min(a[3],b[3])-std::max(a[1],b[1]));
    const float intersection=iw*ih;
    const float area_a=(a[2]-a[0])*(a[3]-a[1]);
    const float area_b=(b[2]-b[0])*(b[3]-b[1]);
    return intersection/std::max(1e-9f,area_a+area_b-intersection);
}

static std::vector<Detection> decode(dl::Model& model,const FrameInfo& fixture)
{
    std::vector<Detection> candidates,selected;
    const float scale=std::min(320.f/fixture.width,320.f/fixture.height);
    const int tw=std::lround(fixture.width*scale),th=std::lround(fixture.height*scale);
    const int xp=(320-tw)/2,yp=(320-th)/2;
    int offset=0;
    for(int level=0;level<3;level++) {
        const auto& box_spec=kOutputs[2*level];
        auto* box=model.get_outputs().at(box_spec.name);
        auto* score=model.get_outputs().at(kOutputs[2*level+1].name);
        const auto* boxes=box->get_element_ptr<int8_t>();
        const auto* scores=score->get_element_ptr<int8_t>();
        const float box_scale=std::ldexp(1.f,(int)box->exponent);
        const float score_scale=std::ldexp(1.f,(int)score->exponent);
        const int stride=8<<level;
        for(int y=0;y<box_spec.height;y++) for(int x=0;x<box_spec.width;x++) {
            const int index=y*box_spec.width+x;
            int category=0;
            for(int c=1;c<5;c++) if(scores[index*5+c]>scores[index*5+category])category=c;
            const float probability=1.f/(1.f+std::exp(-scores[index*5+category]*score_scale));
            if(category==0 || probability<.4f)continue;
            const float ax=x+.5f,ay=y+.5f;
            std::array<float,4> xyxy={
                ((ax-boxes[index*4]*box_scale)*stride-xp)*fixture.width/tw,
                ((ay-boxes[index*4+1]*box_scale)*stride-yp)*fixture.height/th,
                ((ax+boxes[index*4+2]*box_scale)*stride-xp)*fixture.width/tw,
                ((ay+boxes[index*4+3]*box_scale)*stride-yp)*fixture.height/th};
            for(int j=0;j<4;j++)xyxy[j]=std::clamp(xyxy[j],0.f,float(j%2?fixture.height:fixture.width));
            if(xyxy[2]>xyxy[0] && xyxy[3]>xyxy[1])candidates.push_back({category,offset+index,probability,xyxy});
        }
        offset+=box_spec.height*box_spec.width;
    }
    std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){
        return a.score!=b.score?a.score>b.score:a.anchor<b.anchor;
    });
    for(const auto& candidate:candidates) {
        bool suppressed=false;
        for(const auto& prior:selected)if(prior.category==candidate.category && iou(prior.box,candidate.box)>.45f){suppressed=true;break;}
        if(!suppressed)selected.push_back(candidate);
    }
    return selected;
}

static void blob(unsigned frame,const char* name,const void* data,size_t length)
{
    unsigned char digest[32];char hex[65];
    if(!require(mbedtls_sha256(static_cast<const unsigned char*>(data),length,digest,0)==0,"sha256"))return;
    for(int i=0;i<32;i++)std::snprintf(hex+i*2,3,"%02x",digest[i]);
    // Keep JSON logs out of the binary record; the host consumes exactly length bytes.
    flockfile(stdout);
    printf("CAPTURE_TEST {\"event\":\"blob\",\"frame\":%u,\"name\":\"%s\",\"bytes\":%u,\"sha256\":\"%s\"}\n",
           frame,name,(unsigned)length,hex);
    fflush(stdout);
    // Bypass the stdio UART VFS: its text newline mode can alter binary0x0a.
    const int sent=uart_write_bytes(UART_NUM_0,data,length);
    fputc('\n',stdout);fflush(stdout);
    funlockfile(stdout);
    require(sent==int(length),"serial_blob_write");
}

static bool output_contract(dl::Model& model)
{
    for(const auto& spec:kOutputs) {
        auto* output=model.get_outputs().at(spec.name);
        if(!require(output->dtype==dl::DATA_TYPE_INT8 && output->get_size()==spec.bytes &&
                    (int)output->exponent==spec.exponent &&
                    output->shape==std::vector<int>({1,spec.height,spec.width,spec.channels}),"output_contract"))return false;
    }
    return true;
}

struct FrameLease {
    camera_fb_t* frame=nullptr;
    ~FrameLease(){if(frame)esp_camera_fb_return(frame);}
};

static std::string last_result;
static bool capture_once(dl::Model& model,uint8_t* bgr,unsigned frame_id,bool diagnostic)
{
    const int64_t started=esp_timer_get_time();
    FrameLease lease;
    unsigned discarded=0;
    for(;discarded<4;discarded++) {
        lease.frame=esp_camera_fb_get();
        if(!require(lease.frame,"camera_frame_unavailable"))return false;
        const int64_t timestamp=int64_t(lease.frame->timestamp.tv_sec)*1000000+lease.frame->timestamp.tv_usec;
        if(timestamp>=started)break;
        esp_camera_fb_return(lease.frame);lease.frame=nullptr;
    }
    if(!require(lease.frame,"camera_frame_stale"))return false;
    auto* fb=lease.frame;
    if(!require(fb->format==PIXFORMAT_YUV422 && fb->width==320 && fb->height==240 && fb->len==153600,
                "camera_frame_contract"))return false;
    uint8_t luma_min=255,luma_max=0;
    for(size_t i=0;i<fb->len;i+=2){luma_min=std::min(luma_min,fb->buf[i]);luma_max=std::max(luma_max,fb->buf[i]);}
    if(!require(luma_min<luma_max,"flat_frame_use_a_textured_scene"))return false;
    const int64_t timestamp_us=int64_t(fb->timestamp.tv_sec)*1000000+fb->timestamp.tv_usec;
    const int64_t capture_us=esp_timer_get_time()-started;
    const int64_t preprocessing_start=esp_timer_get_time();
    // Official v2.2.0 YUV422 conversion writes B,G,R. fill_qvga_input converts once to RGB.
    if(!require(fmt2rgb888_bounded(fb->buf,fb->len,fb->format,bgr,230400),"yuv_conversion"))return false;
    auto* input=model.get_inputs().at("images");
    if(!require(fill_qvga_input(bgr,230400,320,240,input->get_element_ptr<int8_t>(),kInputBytes),"preprocess"))return false;
    const int64_t preprocess_us=esp_timer_get_time()-preprocessing_start;
    if(diagnostic) {
        blob(frame_id,"raw_yuv422",fb->buf,fb->len);
        blob(frame_id,"bgr888",bgr,230400);
        // Input storage is overwritten by the model; export it BEFORE run().
        blob(frame_id,"input_int8",input->get_element_ptr<int8_t>(),kInputBytes);
    }
    const int64_t inference_start=esp_timer_get_time();
    model.run(dl::RUNTIME_MODE_MULTI_CORE);
    const int64_t infer_us=esp_timer_get_time()-inference_start;
    if(!output_contract(model))return false;
    const int64_t decode_start=esp_timer_get_time();
    auto detections=decode(model,FrameInfo{320,240});
    const int64_t decode_us=esp_timer_get_time()-decode_start;
    char row[1024];
    std::string result;
    int written=std::snprintf(row,sizeof(row),"{\"event\":\"result\",\"frame\":%u,\"width\":320,\"height\":240,"
           "\"raw_bytes\":153600,\"diagnostic\":%s,\"discarded_stale_frames\":%u,"
           "\"timestamp_us\":%" PRId64 ",\"luma_min\":%u,\"luma_max\":%u,"
           "\"capture_us\":%" PRId64 ",\"preprocess_us\":%" PRId64 ",\"infer_us\":%" PRId64 ","
           "\"decode_us\":%" PRId64 ",\"chain_without_diagnostic_io_us\":%" PRId64 ",\"detections\":[",
           frame_id,diagnostic?"true":"false",discarded,timestamp_us,luma_min,luma_max,capture_us,preprocess_us,infer_us,decode_us,
           capture_us+preprocess_us+infer_us+decode_us);
    if(!require(written>0 && written<int(sizeof(row)),"result_header_capacity"))return false;
    result.append(row,written);
    for(size_t j=0;j<detections.size();j++) {
        const auto& d=detections[j];
        const float cx=(d.box[0]+d.box[2])/2,cy=(d.box[1]+d.box[3])/2;
        written=std::snprintf(row,sizeof(row),"%s{\"category\":%d,\"label\":\"%s\",\"confidence\":%.6f,\"anchor\":%d,"
               "\"xyxy\":[%.4f,%.4f,%.4f,%.4f],\"center_px\":[%.4f,%.4f],\"offset_px\":[%.4f,%.4f]}",
               j?",":"",d.category,kLabels[d.category],d.score,d.anchor,d.box[0],d.box[1],d.box[2],d.box[3],cx,cy,cx-160,cy-120);
        if(!require(written>0 && written<int(sizeof(row)),"result_box_capacity"))return false;
        result.append(row,written);
    }
    result+="]}";last_result=result;
    printf("CAPTURE_TEST %s\n",result.c_str());fflush(stdout);
    if(diagnostic)for(const auto& spec:kOutputs)
        blob(frame_id,spec.name,model.get_outputs().at(spec.name)->get_element_ptr<int8_t>(),spec.bytes);
    printf("CAPTURE_TEST {\"event\":\"frame_done\",\"frame\":%u,\"wall_with_diagnostic_io_us\":%" PRId64 "}\n",
           frame_id,esp_timer_get_time()-started);fflush(stdout);
    // FrameLease returns the buffer even when a contract check fails.
    return true;
}


#include "mission_http.hpp"

extern "C" void app_main(void)
{
    uint8_t mac[6];uint32_t flash_size=0;esp_chip_info_t chip;
    esp_chip_info(&chip);esp_read_mac(mac,ESP_MAC_WIFI_STA);
    esp_flash_get_size(esp_flash_default_chip,&flash_size);
    const uint8_t expected_mac[]={0x80,0x45,0x6b,0xcf,0xd1,0x90};
    printf("CAPTURE_TEST {\"event\":\"boot\",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\","
           "\"model_sha256\":\"%s\",\"flash_bytes\":%u,\"psram_bytes\":%u,\"revision\":%u,"
           "\"scope\":\"single_frame_capture_candidate\"}\n",
           mac[0],mac[1],mac[2],mac[3],mac[4],mac[5],kModelSha,(unsigned)flash_size,
           (unsigned)esp_psram_get_size(),(unsigned)chip.revision);fflush(stdout);
    // Identity check is BEFORE camera init or any camera GPIO operation.
    if(!require(!std::memcmp(mac,expected_mac,6) && flash_size==4194304 && esp_psram_get_size()==2097152,
                "hardware_identity"))return;
    if(!require((reinterpret_cast<uintptr_t>(model_start)%16)==0,"model_alignment"))return;
    memory("before_camera");
    const auto config=original_camera_config();
    const esp_err_t initialized=esp_camera_init(&config);
    if(!require(initialized==ESP_OK,"camera_init"))return;
    auto* sensor=esp_camera_sensor_get();
    if(!require(sensor && sensor->id.PID==0x2145,"camera_not_gc2145")){esp_camera_deinit();return;}
    printf("CAPTURE_TEST {\"event\":\"camera_ready\",\"pid\":%u,\"format\":\"Y0_U_Y1_V\","
           "\"width\":320,\"height\":240,\"fb_count\":1,\"xclk_hz\":15000000}\n",sensor->id.PID);fflush(stdout);
    // Vendor2024 GC2145 branch selected page0 and wrote42/FF/FD. Reuse that recorded setting.
    if(!require(sensor->set_reg(sensor,0xfe,0xff,0x00)==0 && sensor->set_reg(sensor,0x42,0xff,0xfd)==0,
                "vendor_gc2145_setting")){esp_camera_deinit();return;}
    // Let frame-boundary sensor settings take effect before register evidence.
    auto* warmup=esp_camera_fb_get();
    if(!require(warmup && warmup->len==153600,"sensor_warmup_frame")) {
        if(warmup)esp_camera_fb_return(warmup);
        esp_camera_deinit();return;
    }
    esp_camera_fb_return(warmup);
    printf("CAPTURE_TEST {\"event\":\"imaging_profile\",\"profile\":\"factory2024_qvga_yuv\",\"sensor_pid\":%u,\"awb_enable_reg82\":%d,\"format_reg84\":%d,\"scalar_regfd\":%d,\"subsample_reg99\":%d}\n",
           sensor->id.PID,sensor->get_reg(sensor,0x82,0xff),sensor->get_reg(sensor,0x84,0xff),sensor->get_reg(sensor,0xfd,0xff),sensor->get_reg(sensor,0x99,0xff));fflush(stdout);
    auto* bgr=static_cast<uint8_t*>(heap_caps_malloc(230400,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    if(!require(bgr,"bgr_buffer_allocation")){esp_camera_deinit();return;}
    memory("camera_ready");
    unsigned& frames=mission_frames;unsigned failed=0;
    {
        // Keep the tensor arena in PSRAM; Wi-Fi reduces contiguous internal RAM.
        dl::Model model(reinterpret_cast<const char*>(model_start),fbs::MODEL_LOCATION_IN_FLASH_RODATA,
                        0,dl::MEMORY_MANAGER_GREEDY,nullptr,false);
        if(!require(model.is_built(),"model_not_built")){heap_caps_free(bgr);esp_camera_deinit();return;}
        model.minimize();memory("model_ready");
        auto* input=model.get_inputs().at("images");
        if(!require(input->dtype==dl::DATA_TYPE_INT8 && input->get_size()==kInputBytes &&
                    (int)input->exponent==-7 && input->shape==std::vector<int>({1,320,320,3}),"input_contract") ||
           !output_contract(model)){heap_caps_free(bgr);esp_camera_deinit();return;}
        if(!require(uart_driver_install(UART_NUM_0,2048,0,0,nullptr,0)==ESP_OK,"uart_driver")) {
            heap_caps_free(bgr);esp_camera_deinit();return;
        }
        mission_model=&model;mission_bgr=bgr;mission_mutex=xSemaphoreCreateMutex();
        if(!require(mission_mutex && mission_start(),"mission_network_start"))return;
        printf("CAPTURE_TEST {\"event\":\"ready\",\"commands\":\"c=capture,d=capture_with_blobs,q=finish\"}\n");fflush(stdout);
        while(true) {
            uint8_t command=0;
            if(uart_read_bytes(UART_NUM_0,&command,1,pdMS_TO_TICKS(100))!=1)continue;
            if(command=='q')continue; // Keep mission server/model alive; no automatic restore.
            if(command!='c' && command!='d')continue;
            xSemaphoreTake(mission_mutex,portMAX_DELAY);
            if(!capture_once(model,bgr,frames,command=='d'))failed++;
            frames++;xSemaphoreGive(mission_mutex);
            memory("after_frame_returned");
            printf("CAPTURE_TEST {\"event\":\"ready_for_command\",\"frames\":%u}\n",frames);fflush(stdout);
        }
    }
    uart_driver_delete(UART_NUM_0);
    heap_caps_free(bgr);esp_camera_deinit();
    memory("released");
    printf("CAPTURE_TEST {\"event\":\"complete\",\"frames\":%u,\"failed_frames\":%u,\"wifi_started\":false}\n",frames,failed);
    fflush(stdout);
}
