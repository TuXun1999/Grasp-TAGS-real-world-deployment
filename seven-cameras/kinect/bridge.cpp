// Thin ABI-stable bridge to the official Azure Kinect Sensor SDK. No USB protocol reimplementation.
#include <k4a/k4a.h>
#include <array>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>
#include <iomanip>
#include <cmath>

struct Frame {
    void* data[3]; uint64_t bytes[3], device_us[3], system_ns[3];
    int32_t width[3], height[3], stride[3], format[3];
    float temperature_c; uint64_t exposure_us; uint32_t white_balance, iso;
};
struct Device {
    k4a_device_t device=nullptr; k4a_capture_t capture=nullptr;
    k4a_image_t images[3]{}; k4a_calibration_t cal{}; k4a_transformation_t transform=nullptr;
    bool running=false, imu=false, have_cal=false;
    std::array<bool,10> saved{}, changed{};
    std::array<int32_t,10> values{}; std::array<k4a_color_control_mode_t,10> modes{};
    std::string text, serial;
};
static std::string error;
static const char* names[]={"exposure_time_us","auto_exposure_priority","brightness","contrast","saturation","sharpness","white_balance","backlight_compensation","gain","powerline_frequency"};
static void release(Device*d){for(auto &im:d->images){if(im)k4a_image_release(im);im=nullptr;}if(d->capture)k4a_capture_release(d->capture);d->capture=nullptr;}
static void stop(Device*d){release(d);if(d->imu){k4a_device_stop_imu(d->device);d->imu=false;}if(d->running){k4a_device_stop_cameras(d->device);d->running=false;}if(d->transform){k4a_transformation_destroy(d->transform);d->transform=nullptr;}}
static std::string version(k4a_version_t v){return std::to_string(v.major)+"."+std::to_string(v.minor)+"."+std::to_string(v.iteration);}
static void camera_json(std::ostream&o,const k4a_calibration_camera_t&c){
    const auto&p=c.intrinsics.parameters.param;
    o<<"{\"image_size\":["<<c.resolution_width<<","<<c.resolution_height<<"],\"model_enum\":"<<c.intrinsics.type<<",\"parameter_count\":"<<c.intrinsics.parameter_count<<",\"parameters\":[";
    for(int i=0;i<15;i++){if(i)o<<",";o<<c.intrinsics.parameters.v[i];}
    o<<"],\"parameter_names\":[\"cx\",\"cy\",\"fx\",\"fy\",\"k1\",\"k2\",\"k3\",\"k4\",\"k5\",\"k6\",\"codx\",\"cody\",\"p2\",\"p1\",\"metric_radius\"],\"K\":[["<<p.fx<<",0,"<<p.cx<<"],[0,"<<p.fy<<","<<p.cy<<"],[0,0,1]],\"metric_radius\":"<<c.metric_radius<<"}";
}
extern "C" {
size_t fk_frame_size(){return sizeof(Frame);}
const char* fk_error(){return error.c_str();}
uint32_t fk_count(){return k4a_device_get_installed_count();}
void* fk_open_index(uint32_t index,const char* expected){
    auto*d=new Device;
    if(k4a_device_open(index,&d->device)!=K4A_RESULT_SUCCEEDED){error="SDK could not open Kinect (ownership or USB permissions)";delete d;return nullptr;}
    size_t n=0;k4a_device_get_serialnum(d->device,nullptr,&n);std::vector<char> s(n);
    if(!n||k4a_device_get_serialnum(d->device,s.data(),&n)!=K4A_BUFFER_RESULT_SUCCEEDED){error="Could not read serial";k4a_device_close(d->device);delete d;return nullptr;}
    d->serial=s.data();if(d->serial!=expected){error="Unexpected Kinect serial";k4a_device_close(d->device);delete d;return nullptr;}
    for(int i=0;i<10;i++)d->saved[i]=k4a_device_get_color_control(d->device,(k4a_color_control_command_t)i,&d->modes[i],&d->values[i])==K4A_RESULT_SUCCEEDED;
    return d;
}
void* fk_open(const char* expected){return fk_open_index(K4A_DEVICE_DEFAULT,expected);}
const char* fk_info(void*ptr){auto*d=(Device*)ptr;k4a_hardware_version_t v{};bool in=false,out=false;
    if(k4a_device_get_version(d->device,&v)!=K4A_RESULT_SUCCEEDED||k4a_device_get_sync_jack(d->device,&in,&out)!=K4A_RESULT_SUCCEEDED){error="Device identity query failed";return nullptr;}
    std::ostringstream o;o<<"{\"serial\":\""<<d->serial<<"\",\"firmware\":{\"rgb\":\""<<version(v.rgb)<<"\",\"depth\":\""<<version(v.depth)<<"\",\"audio\":\""<<version(v.audio)<<"\",\"depth_sensor\":\""<<version(v.depth_sensor)<<"\",\"build_enum\":"<<v.firmware_build<<",\"signature_enum\":"<<v.firmware_signature<<"},\"sync_in_connected\":"<<(in?"true":"false")<<",\"sync_out_connected\":"<<(out?"true":"false")<<"}";d->text=o.str();return d->text.c_str();
}
const char* fk_controls(void*ptr){auto*d=(Device*)ptr;std::ostringstream o;o<<"[";
    for(int i=0;i<10;i++){if(i)o<<",";bool a=false;int32_t lo=0,hi=0,step=0,def=0,value=0;k4a_color_control_mode_t mode{},dm{};
        bool cap=k4a_device_get_color_control_capabilities(d->device,(k4a_color_control_command_t)i,&a,&lo,&hi,&step,&def,&dm)==K4A_RESULT_SUCCEEDED;
        bool get=k4a_device_get_color_control(d->device,(k4a_color_control_command_t)i,&mode,&value)==K4A_RESULT_SUCCEEDED;
        o<<"{\"id\":"<<i<<",\"name\":\""<<names[i]<<"\",\"supported\":"<<(cap&&get?"true":"false")<<",\"supports_auto\":"<<(a?"true":"false")<<",\"min\":"<<lo<<",\"max\":"<<hi<<",\"step\":"<<step<<",\"default\":"<<def<<",\"default_mode\":"<<dm<<",\"mode\":"<<mode<<",\"value\":"<<value<<"}";
    }o<<"]";d->text=o.str();return d->text.c_str();
}
int fk_control(void*ptr,int cmd,int mode,int value){auto*d=(Device*)ptr;
    if(cmd<0||cmd>=10||(mode!=0&&mode!=1)||!d->saved[cmd]){error="Invalid or unsupported color control";return -1;}
    if(k4a_device_set_color_control(d->device,(k4a_color_control_command_t)cmd,(k4a_color_control_mode_t)mode,value)!=K4A_RESULT_SUCCEEDED){error="SDK rejected color control";return -1;}
    d->changed[cmd]=true;return 0;
}
int fk_start_format(void*ptr,int color,int depth,int fps,int imu,int format){auto*d=(Device*)ptr;
    if(format<0||format>2||(format!=0&&color!=1)){error="Native NV12/YUY2 require 720p color";return -1;}
    if(color<1||color>6||depth<0||depth>5||(fps!=5&&fps!=15&&fps!=30)||((color==6||depth==4)&&fps>15)){error="Unsupported stream configuration";return -1;}
    stop(d);k4a_device_configuration_t c=K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    c.color_format=(k4a_image_format_t)format;c.color_resolution=(k4a_color_resolution_t)color;c.depth_mode=(k4a_depth_mode_t)depth;
    c.camera_fps=fps==30?K4A_FRAMES_PER_SECOND_30:fps==15?K4A_FRAMES_PER_SECOND_15:K4A_FRAMES_PER_SECOND_5;
    c.synchronized_images_only=(depth!=0);c.wired_sync_mode=K4A_WIRED_SYNC_MODE_STANDALONE;c.disable_streaming_indicator=false;
    if(k4a_device_get_calibration(d->device,c.depth_mode,c.color_resolution,&d->cal)!=K4A_RESULT_SUCCEEDED){error="Calibration query failed";return -1;}d->have_cal=true;
    if(k4a_device_start_cameras(d->device,&c)!=K4A_RESULT_SUCCEEDED){error="SDK failed to start RGB/depth (inspect SDK log)";return -1;}d->running=true;
    if(imu){if(k4a_device_start_imu(d->device)!=K4A_RESULT_SUCCEEDED){error="IMU start failed";stop(d);return -1;}d->imu=true;}return 0;
}
int fk_start(void*ptr,int color,int depth,int fps,int imu){return fk_start_format(ptr,color,depth,fps,imu,K4A_IMAGE_FORMAT_COLOR_MJPG);}
const char* fk_calibration(void*ptr){auto*d=(Device*)ptr;if(!d->have_cal){error="No mode calibration";return nullptr;}std::ostringstream o;o<<std::setprecision(10)<<"{\"translation_units\":\"mm\",\"axes\":\"x right, y down, z forward\",\"depth_mode\":"<<d->cal.depth_mode<<",\"color_resolution\":"<<d->cal.color_resolution<<",\"depth\":";camera_json(o,d->cal.depth_camera_calibration);o<<",\"color\":";camera_json(o,d->cal.color_camera_calibration);
    o<<",\"extrinsics_source_to_target\":[";for(int i=0;i<K4A_CALIBRATION_TYPE_NUM;i++){if(i)o<<",";o<<"[";for(int j=0;j<K4A_CALIBRATION_TYPE_NUM;j++){if(j)o<<",";auto&e=d->cal.extrinsics[i][j];o<<"{\"rotation_row_major\":[";for(int k=0;k<9;k++){if(k)o<<",";o<<e.rotation[k];}o<<"],\"translation_mm\":[";for(int k=0;k<3;k++){if(k)o<<",";o<<e.translation[k];}o<<"]}";}o<<"]";}o<<"],\"frame_order\":[\"depth\",\"color\",\"gyroscope\",\"accelerometer\"]}";d->text=o.str();return d->text.c_str();
}
const char* fk_raw_calibration(void*ptr){auto*d=(Device*)ptr;size_t n=0;k4a_device_get_raw_calibration(d->device,nullptr,&n);std::vector<uint8_t>b(n);
    if(!n||k4a_device_get_raw_calibration(d->device,b.data(),&n)!=K4A_BUFFER_RESULT_SUCCEEDED){error="Raw calibration query failed";return nullptr;}
    d->text.assign((char*)b.data(),n);return d->text.c_str();
}
int fk_capture(void*ptr,Frame*f,int timeout_ms){auto*d=(Device*)ptr;release(d);std::memset(f,0,sizeof(*f));
    auto r=k4a_device_get_capture(d->device,&d->capture,timeout_ms);if(r!=K4A_WAIT_RESULT_SUCCEEDED)return (int)r;
    d->images[0]=k4a_capture_get_color_image(d->capture);d->images[1]=k4a_capture_get_depth_image(d->capture);d->images[2]=k4a_capture_get_ir_image(d->capture);
    for(int i=0;i<3;i++){auto im=d->images[i];if(!im)continue;f->data[i]=k4a_image_get_buffer(im);f->bytes[i]=k4a_image_get_size(im);f->device_us[i]=k4a_image_get_device_timestamp_usec(im);f->system_ns[i]=k4a_image_get_system_timestamp_nsec(im);f->width[i]=k4a_image_get_width_pixels(im);f->height[i]=k4a_image_get_height_pixels(im);f->stride[i]=k4a_image_get_stride_bytes(im);f->format[i]=k4a_image_get_format(im);}
    f->temperature_c=k4a_capture_get_temperature_c(d->capture);
    if(d->images[0]){f->exposure_us=k4a_image_get_exposure_usec(d->images[0]);f->white_balance=k4a_image_get_white_balance(d->images[0]);f->iso=k4a_image_get_iso_speed(d->images[0]);}return 0;
}
void fk_release(void*ptr){release((Device*)ptr);}
const char* fk_imu(void*ptr){auto*d=(Device*)ptr;k4a_imu_sample_t s{},last{};int count=0;
    if(d->imu)for(int i=0;i<256;i++){auto r=k4a_device_get_imu_sample(d->device,&s,0);if(r!=K4A_WAIT_RESULT_SUCCEEDED)break;last=s;count++;}
    std::ostringstream o;o<<"{\"samples_drained\":"<<count;if(count){o<<",\"temperature_c\":"<<last.temperature<<",\"accelerometer_timestamp_us\":"<<last.acc_timestamp_usec<<",\"gyroscope_timestamp_us\":"<<last.gyro_timestamp_usec<<",\"acceleration_m_s2\":["<<last.acc_sample.v[0]<<","<<last.acc_sample.v[1]<<","<<last.acc_sample.v[2]<<"],\"angular_velocity_rad_s\":["<<last.gyro_sample.v[0]<<","<<last.gyro_sample.v[1]<<","<<last.gyro_sample.v[2]<<"]";}o<<"}";d->text=o.str();return d->text.c_str();
}
int fk_pointcloud(void*ptr,int16_t*buffer,size_t bytes){auto*d=(Device*)ptr;auto depth=d->images[1];if(!depth){error="No depth image";return -1;}int w=k4a_image_get_width_pixels(depth),h=k4a_image_get_height_pixels(depth);if(bytes<size_t(w)*h*6){error="Point buffer too small";return -1;}
    if(!d->transform)d->transform=k4a_transformation_create(&d->cal);if(!d->transform){error="Transform creation failed";return -1;}
    k4a_image_t result=nullptr;if(k4a_image_create(K4A_IMAGE_FORMAT_CUSTOM,w,h,w*6,&result)!=K4A_RESULT_SUCCEEDED){error="Point image allocation failed";return -1;}
    auto r=k4a_transformation_depth_image_to_point_cloud(d->transform,depth,K4A_CALIBRATION_TYPE_DEPTH,result);if(r==K4A_RESULT_SUCCEEDED)std::memcpy(buffer,k4a_image_get_buffer(result),size_t(w)*h*6);k4a_image_release(result);if(r!=K4A_RESULT_SUCCEEDED){error="Point cloud conversion failed";return -1;}return 0;
}
int fk_depth_to_color(void*ptr,uint16_t*buffer,size_t bytes){auto*d=(Device*)ptr;if(!d->images[1]){error="No depth image";return -1;}int w=d->cal.color_camera_calibration.resolution_width,h=d->cal.color_camera_calibration.resolution_height;
    if(bytes<size_t(w)*h*2)return -1;if(!d->transform)d->transform=k4a_transformation_create(&d->cal);if(!d->transform)return -1;k4a_image_t result=nullptr;
    if(k4a_image_create(K4A_IMAGE_FORMAT_DEPTH16,w,h,w*2,&result)!=K4A_RESULT_SUCCEEDED)return -1;
    auto r=k4a_transformation_depth_image_to_color_camera(d->transform,d->images[1],result);if(r==K4A_RESULT_SUCCEEDED)std::memcpy(buffer,k4a_image_get_buffer(result),size_t(w)*h*2);k4a_image_release(result);return r==K4A_RESULT_SUCCEEDED?0:-1;
}
int fk_unproject(void*ptr,float x,float y,float z,float*out){auto*d=(Device*)ptr;k4a_float2_t pixel{};pixel.xy.x=x;pixel.xy.y=y;k4a_float3_t point{};int valid=0;
    if(k4a_calibration_2d_to_3d(&d->cal,&pixel,z,K4A_CALIBRATION_TYPE_DEPTH,K4A_CALIBRATION_TYPE_DEPTH,&point,&valid)!=K4A_RESULT_SUCCEEDED||!valid)return -1;
    std::memcpy(out,point.v,3*sizeof(float));return 0;
}
int fk_close(void*ptr){auto*d=(Device*)ptr;if(!d)return 0;stop(d);int failed=0;
    for(int i=0;i<10;i++)if(d->changed[i]&&d->saved[i]){auto cmd=(k4a_color_control_command_t)i;
        if(k4a_device_set_color_control(d->device,cmd,d->modes[i],d->values[i])!=K4A_RESULT_SUCCEEDED){failed++;continue;}
        k4a_color_control_mode_t mode;int32_t value;
        if(k4a_device_get_color_control(d->device,cmd,&mode,&value)!=K4A_RESULT_SUCCEEDED||mode!=d->modes[i]||(mode==K4A_COLOR_CONTROL_MODE_MANUAL&&value!=d->values[i]))failed++;}
    k4a_device_close(d->device);delete d;if(failed)error="Could not restore "+std::to_string(failed)+" changed color controls";return failed?-1:0;
}
}
