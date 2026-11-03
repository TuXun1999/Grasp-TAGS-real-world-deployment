#include "Spinnaker.h"
#include "SpinGenApi/SpinnakerGenApi.h"
#include "verified_frame_history.hpp"
#include "frame_identity.hpp"
#include "checked_boolean.hpp"
#include "scheduled_sequence.hpp"
#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <csignal>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>
using namespace Spinnaker;
using namespace Spinnaker::GenApi;
using Clock=std::chrono::steady_clock;
static volatile sig_atomic_t signal_seen=0;
static void on_signal(int s){signal_seen=s;}
static uint64_t mono(){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
static std::string js(const std::string&s){std::ostringstream o;for(unsigned char c:s){if(c=='"'||c=='\\')o<<'\\'<<char(c);else if(c<32){o<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<int(c)<<std::dec;}else o<<char(c);}return o.str();}
static std::string read(INodeMap&n,const char*k){CValuePtr p=n.GetNode(k);return IsReadable(p)?p->ToString().c_str():"UNREADABLE";}
static void set(INodeMap&n,const char*k,const std::string&v){CValuePtr p=n.GetNode(k);if(IsReadable(p)&&std::string(p->ToString().c_str())==v)return;if(!IsWritable(p))throw std::runtime_error(std::string("Not writable: ")+k);p->FromString(v.c_str());}
static void boolean(INodeMap&n,const char*k,bool wanted,const std::string&context){
 CBooleanPtr p=n.GetNode(k);const auto label=context+" "+k;
 checked_boolean([&](){if(!IsReadable(p))throw std::runtime_error(label+": boolean unreadable");return p->GetValue();},
                 [&](bool value){if(!IsWritable(p))throw std::runtime_error(label+": boolean not writable");p->SetValue(value);},wanted,label);
}
static void integer(INodeMap&n,const char*k,int64_t v){CIntegerPtr p=n.GetNode(k);if(!IsWritable(p))throw std::runtime_error(std::string("Not writable: ")+k);p->SetValue(v);}
static void command(INodeMap&n,const char*k){CCommandPtr p=n.GetNode(k);if(!IsWritable(p))throw std::runtime_error(std::string("Command unavailable: ")+k);p->Execute();}
static const char* counters[]={"StreamReceivedFrameCount","StreamDeliveredFrameCount","StreamIncompleteFrameCount","StreamLostFrameCount","StreamDroppedFrameCount","StreamReceivedPacketCount","StreamMissedPacketCount","StreamPacketResendRequestCount","StreamPacketResendRequestedPacketCount","StreamPacketResendReceivedPacketCount","StreamPacketsTimeoutCount","StreamFrameReceptionTimeLast","StreamFrameReceptionTimeMin","StreamFrameReceptionTimeMax","StreamFrameProcessingTimeLast","StreamFrameProcessingTimeMax","StreamBufferCountResult","StreamInputBufferCount","StreamOutputBufferCount"};
static std::mutex log_mu,pipe_mu,file_mu;
static std::ofstream evidence;
static void event(const std::string&s){std::lock_guard<std::mutex>g(log_mu);std::cerr<<s<<std::endl;if(evidence){evidence<<s<<"\n";evidence.flush();}}
struct Device {
 CameraPtr c;std::string sn;bool initialized=false,acquiring=false,patterns_saved=false,settings_touched=false;std::vector<std::pair<std::string,std::string>> saved,stream_saved;std::string selector,sensor,pipeline,derived_before;
 uint64_t frames=0,exact_duplicates=0,header_corrections=0,missing_frames=0,incomplete_discarded=0;uint16_t stream_port=0;double exposure=0,gain=0;std::map<std::string,std::string> before,after,config_actual;
 std::string chunk_mode,chunk_selector;std::vector<std::pair<std::string,std::string>> chunk_saved;
 INodeMap& n(){return c->GetNodeMap();} INodeMap& stream(){return c->GetTLStreamNodeMap();}
 void snapshot(){
  for(auto k:{"TriggerMode","TriggerSelector","TriggerSource","TriggerDelay","AcquisitionMode","ExposureAuto","ExposureTime","GainAuto","Gain","PixelFormat","IspEnable","ImageCompressionMode","GevIEEE1588","GevIEEE1588Mode","AcquisitionFrameRateEnable","ActionGroupKey","ActionGroupMask","Width","Height","OffsetX","OffsetY","GevSCPSPacketSize","GevSCPD"}){auto v=read(n(),k);if(v=="UNREADABLE")throw std::runtime_error(std::string("Cannot snapshot ")+k);saved.emplace_back(k,v);event("SAVED\t"+sn+"\t"+k+"\t"+v);}
  selector=read(n(),"TestPatternGeneratorSelector");if(selector=="UNREADABLE")throw std::runtime_error("Cannot snapshot pattern selector");
  // Save each selector independently. Restoration is attempted even after a partial failure.
  try {
   set(n(),"TestPatternGeneratorSelector","Sensor");sensor=read(n(),"TestPattern");
   set(n(),"TestPatternGeneratorSelector","PipelineStart");pipeline=read(n(),"TestPattern");
   patterns_saved=sensor!="UNREADABLE"&&pipeline!="UNREADABLE";
  } catch (...) { try { set(n(),"TestPatternGeneratorSelector",selector); } catch (...) {} throw; }
  set(n(),"TestPatternGeneratorSelector",selector);
  if(!patterns_saved)throw std::runtime_error("Cannot snapshot test patterns");
  event("PATTERNS_SAVED\t"+sn+"\t"+selector+"\t"+sensor+"\t"+pipeline);
  for(auto k:{"StreamBufferCountMode","StreamBufferCountManual","StreamBufferHandlingMode","StreamPacketResendEnable"}){auto v=read(stream(),k);if(v=="UNREADABLE")throw std::runtime_error(std::string("Cannot snapshot ")+k);stream_saved.emplace_back(k,v);event("STREAM_SAVED\t"+sn+"\t"+k+"\t"+v);}
  derived_before=read(n(),"DeviceLinkThroughputLimit");event("DERIVED_SAVED\t"+sn+"\tDeviceLinkThroughputLimit\t"+derived_before);
  chunk_mode=read(n(),"ChunkModeActive");chunk_selector=read(n(),"ChunkSelector");
  if(chunk_mode=="UNREADABLE"||chunk_selector=="UNREADABLE")throw std::runtime_error("Cannot snapshot sensor chunks");
  try {
   for(auto key:{"FrameID","Timestamp","CRC"}){set(n(),"ChunkSelector",key);auto value=read(n(),"ChunkEnable");if(value=="UNREADABLE")throw std::runtime_error("Cannot snapshot chunk enable");chunk_saved.emplace_back(key,value);event("CHUNK_SAVED\t"+sn+"\t"+key+"\t"+value);}
  }catch(...){try{set(n(),"ChunkSelector",chunk_selector);}catch(...){}throw;}
  set(n(),"ChunkSelector",chunk_selector);
 }
 double temp(){auto v=read(n(),"DeviceTemperature");event("TEMP\t"+sn+"\t"+v);double c=std::stod(v);if(c>=80)throw std::runtime_error(sn+" temperature >=80C");return c;}
 void begin(){c->BeginAcquisition();acquiring=true;}
 void end(){if(acquiring){c->EndAcquisition();acquiring=false;}}
 void stats(bool is_before){auto& dst=is_before?before:after;for(auto k:counters){auto v=read(stream(),k);dst[k]=v;event(std::string("COUNTER\t")+(is_before?"before":"after")+"\t"+sn+"\t"+k+"\t"+v);}}
 bool restore(){bool ok=true;auto attempt=[&](auto fn){try{fn();}catch(const std::exception&e){ok=false;event("RESTORE_ERROR\t"+sn+"\t"+e.what());}};
  attempt([&]{end();});if(!initialized||saved.empty()||!settings_touched)return ok;
  attempt([&]{set(n(),"TriggerMode","Off");});attempt([&]{command(n(),"ActionQueueEmpty");});
  if(patterns_saved)attempt([&]{set(n(),"TestPatternGeneratorSelector","Sensor");set(n(),"TestPattern",sensor);set(n(),"TestPatternGeneratorSelector","PipelineStart");set(n(),"TestPattern",pipeline);set(n(),"TestPatternGeneratorSelector",selector);});
  attempt([&]{integer(n(),"OffsetX",0);integer(n(),"OffsetY",0);});
  for(auto key:{"Width","Height","OffsetX","OffsetY","GevSCPSPacketSize","GevSCPD"})for(auto&p:saved)if(p.first==key)attempt([&]{set(n(),key,p.second);});
  for(auto it=saved.rbegin();it!=saved.rend();++it)if(it->first!="TriggerMode"&&it->first!="Width"&&it->first!="Height"&&it->first!="OffsetX"&&it->first!="OffsetY"&&it->first!="GevSCPSPacketSize"&&it->first!="GevSCPD")attempt([&]{set(n(),it->first.c_str(),it->second);});
  for(auto it=stream_saved.rbegin();it!=stream_saved.rend();++it)attempt([&]{set(stream(),it->first.c_str(),it->second);});
  if(!chunk_saved.empty()){
   attempt([&]{boolean(n(),"ChunkModeActive",true,sn+" restore");});
   for(auto&p:chunk_saved)attempt([&]{set(n(),"ChunkSelector",p.first);set(n(),"ChunkEnable",p.second);if(read(n(),"ChunkEnable")!=p.second)throw std::runtime_error("Chunk restoration mismatch "+p.first);event("CHUNK_RESTORED\t"+sn+"\t"+p.first+"\t"+p.second);});
   attempt([&]{set(n(),"ChunkSelector",chunk_selector);set(n(),"ChunkModeActive",chunk_mode);if(read(n(),"ChunkSelector")!=chunk_selector||read(n(),"ChunkModeActive")!=chunk_mode)throw std::runtime_error("Chunk selector/mode restoration mismatch");});
  }
  for(auto&p:saved)if(p.first=="TriggerMode")attempt([&]{set(n(),p.first.c_str(),p.second);});
  for(auto&p:saved)attempt([&]{auto v=read(n(),p.first.c_str());bool same=v==p.second;ok&=same;event("RESTORED\t"+sn+"\t"+p.first+"\t"+v+"\t"+std::to_string(same));});
  for(auto&p:stream_saved)attempt([&]{auto v=read(stream(),p.first.c_str());bool same=v==p.second;ok&=same;event("STREAM_RESTORED\t"+sn+"\t"+p.first+"\t"+v+"\t"+std::to_string(same));});
  if(patterns_saved)attempt([&]{set(n(),"TestPatternGeneratorSelector","Sensor");bool a=read(n(),"TestPattern")==sensor;set(n(),"TestPatternGeneratorSelector","PipelineStart");bool b=read(n(),"TestPattern")==pipeline;set(n(),"TestPatternGeneratorSelector",selector);bool c=read(n(),"TestPatternGeneratorSelector")==selector;ok&=a&&b&&c;event("PATTERNS_RESTORED\t"+sn+"\t"+std::to_string(a&&b&&c));});
  if(!derived_before.empty())attempt([&]{auto v=read(n(),"DeviceLinkThroughputLimit");bool same=v==derived_before;ok&=same;event("DERIVED_RESTORED\t"+sn+"\tDeviceLinkThroughputLimit\t"+v+"\t"+std::to_string(same));});
  return ok;
 }
};
static void put32(char*p,uint32_t x){for(int i=0;i<4;i++)p[i]=char(x>>(8*i));}
static void put64(char*p,uint64_t x){for(int i=0;i<8;i++)p[i]=char(x>>(8*i));}
static void put_double(char*p,double x){static_assert(sizeof(double)==8,"IEEE754 double required");uint64_t bits;std::memcpy(&bits,&x,8);put64(p,bits);}
static void write_all(const char*p,size_t n,std::atomic<bool>&stop){auto deadline=Clock::now()+std::chrono::seconds(5);while(n){if(signal_seen)throw std::runtime_error("Stopped by signal");if(stop)throw std::runtime_error("Output stopped");ssize_t w=::write(STDOUT_FILENO,p,n);if(w>0){p+=w;n-=size_t(w);continue;}if(w<0&&errno==EINTR)continue;if(w<0&&errno==EPIPE)throw std::runtime_error("Output consumer closed");if(w<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK)throw std::runtime_error(std::string("Output write: ")+strerror(errno));auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(deadline-Clock::now()).count();if(ms<=0)throw std::runtime_error("Output backpressure exceeded 5s");pollfd fd{STDOUT_FILENO,POLLOUT,0};int r=poll(&fd,1,int(std::min<int64_t>(ms,100)));if(r<0&&errno!=EINTR)throw std::runtime_error("Output poll failed");if(fd.revents&(POLLHUP|POLLERR|POLLNVAL))throw std::runtime_error("Output consumer disconnected");}}
static std::string map_json(const std::map<std::string,std::string>&m){std::ostringstream o;o<<"{";bool first=true;for(auto&p:m){if(!first)o<<",";first=false;o<<"\""<<js(p.first)<<"\":\""<<js(p.second)<<"\"";}o<<"}";return o.str();}
static int parse_int(const std::string&s,int lo,int hi){size_t used=0;int x=std::stoi(s,&used);if(used!=s.size()||x<lo||x>hi)throw std::runtime_error("Integer out of range: "+s);return x;}
static double parse_double(const std::string&s){size_t used=0;double x=std::stod(s,&used);if(used!=s.size()||!std::isfinite(x))throw std::runtime_error("Invalid number: "+s);return x;}
int main(int argc,char**argv){
 std::signal(SIGPIPE,SIG_IGN);std::signal(SIGINT,on_signal);std::signal(SIGTERM,on_signal);
 std::string out,error;int count=0,lock5=-1,lock12=-1;double exposure=20000,gain5=0,gain12=0,fps=8;std::array<int,4> roi[2]={{{0,0,2448,2048}},{{0,0,4096,3000}}};bool test_pattern=false,restoration_ok=true;int rc=1;std::vector<int>owned_locks;std::vector<Device> dev;std::vector<std::thread> readers;std::atomic<bool> stop(false);std::atomic<int> reader_errors(0);std::mutex error_mu;std::vector<int> missing_acks;
 SystemPtr system;CameraList cameras;std::ofstream frames,clocks,actions;std::atomic<double> latest_temp[2];latest_temp[0].store(NAN);latest_temp[1].store(NAN);
 auto fail=[&](const std::string&s){std::lock_guard<std::mutex>g(error_mu);if(error.empty())error=s;stop=true;event("ERROR\t"+s);};
 try{
  bool has_out=false,has_pairs=false,live_gain=false;
  for(int i=1;i<argc;i++){std::string a=argv[i];auto value=[&](){if(++i>=argc)throw std::runtime_error("Missing value for "+a);return std::string(argv[i]);};
   if(a=="--out"){out=value();has_out=true;}else if(a=="--pairs"){count=parse_int(value(),1,108000);has_pairs=true;}
   else if(a=="--fps")fps=parse_double(value());
   else if(a=="--roi5"||a=="--roi12"){auto v=value();std::replace(v.begin(),v.end(),',',' ');std::istringstream in(v);auto&r=roi[a=="--roi5"?0:1];for(auto&x:r)if(!(in>>x))throw std::runtime_error("ROI needs x,y,width,height");std::string extra;if(in>>extra)throw std::runtime_error("Extra ROI fields");}
   else if(a=="--exposure-us")exposure=parse_double(value());else if(a=="--gain5-db")gain5=parse_double(value());else if(a=="--gain12-db")gain12=parse_double(value());
   else if(a=="--lock-fds"){auto v=value();auto comma=v.find(',');if(comma==std::string::npos)throw std::runtime_error("Expected FD5,FD12");lock5=parse_int(v.substr(0,comma),0,1048576);lock12=parse_int(v.substr(comma+1),0,1048576);}
   else if(a=="--live-gain")live_gain=true;
   else if(a=="--test-pattern")test_pattern=true;else throw std::runtime_error("Unknown option "+a);
  }
  if(!has_out||!has_pairs||out.empty()||exposure<=0||exposure>=120000||gain5<0||gain12<0||(lock5<0)!=(lock12<0))throw std::runtime_error("Usage: --out DIR --pairs 1..28800 [--exposure-us 20000 --gain5-db 0 --gain12-db DB --lock-fds FD5,FD12 --test-pattern]");
  if(fps<=0||fps>30||exposure+2000>1e6/fps)throw std::runtime_error("Rate/exposure exceeds bounded profile");
  for(int j=0;j<2;j++){auto&r=roi[j];if(r[0]<0||r[1]<0||r[2]<64||r[3]<64||r[0]+r[2]>(j?4096:2448)||r[1]+r[3]>(j?3000:2048))throw std::runtime_error("ROI bounds");for(auto x:r)if(x%8)throw std::runtime_error("ROI must align to eight pixels");}
  // Full transport remains at its validated 8Hz ceiling; smaller ROI profile is experimental.
  if(fps>8&&(roi[0][2]>1024||roi[0][3]>1024||roi[1][2]>1024||roi[1][3]>1024))throw std::runtime_error("High rate requires both ROIs <=1024 square");
  const uint64_t period_ns=uint64_t(std::llround(1e9/fps));
  // Pace full-resolution camera bursts below the shared 2.5Gb/s ingress,
  // leaving headroom for the camera servers. 12MP still transfers within4Hz.
  const int64_t packet_delay_ns=fps<=4?40000:1000;
  const uint64_t horizon_ns=std::min<uint64_t>(750000000ULL,6*period_ns);
  if(access(out.c_str(),F_OK)!=0)throw std::runtime_error("Output directory must already exist: "+out);
  evidence.open(out+"/native-events.tsv",std::ios::out|std::ios::trunc);if(!evidence)throw std::runtime_error("Cannot open evidence log");
  frames.open(out+"/frames.tsv");clocks.open(out+"/clocks.tsv");actions.open(out+"/actions.tsv");if(!frames||!clocks||!actions)throw std::runtime_error("Cannot open sidecars");
  frames<<"serial\tcamera_index\tschedule_index\tframe_id\tcamera_ns\tscheduled_ns\tarrival_mono_ns\twidth\theight\tbytes\texposure_us\tgain_db\ttemperature_c\treception_ns\tprocessing_ns\n";
  clocks<<"kind\tserial\tbefore_mono_ns\tafter_mono_ns\tcamera_ns\tstatus\toffset_ns\tparent\n";
  actions<<"index\tscheduled_ns\tsend_mono_ns\treturn_mono_ns\tack_count\taddress0\tstatus0\taddress1\tstatus1\n";
  int flags=fcntl(STDOUT_FILENO,F_GETFL);if(flags<0||fcntl(STDOUT_FILENO,F_SETFL,flags|O_NONBLOCK)<0)throw std::runtime_error("Cannot set stdout nonblocking");
  for(int j=0;j<2;j++){std::string sn=j?"21440326":"19476401",path="/tmp/flir-roi-sweep-"+sn+".lock";int fd=j?lock12:lock5;
   if(fd>=0){struct stat a{},b{};if(fstat(fd,&a)||stat(path.c_str(),&b)||a.st_dev!=b.st_dev||a.st_ino!=b.st_ino||!S_ISREG(a.st_mode))throw std::runtime_error("Inherited lock inode mismatch "+sn);if(flock(fd,LOCK_EX|LOCK_NB))throw std::runtime_error("Inherited camera lock unavailable "+sn);}
   else{fd=open(path.c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);if(fd<0||flock(fd,LOCK_EX|LOCK_NB))throw std::runtime_error("Camera lock occupied "+sn);owned_locks.push_back(fd);}
  }
  system=System::GetInstance();cameras=system->GetCameras();if(cameras.GetSize()!=2)throw std::runtime_error("Expected exactly two cameras on 10.0 interface");
  for(auto sn:{"19476401","21440326"}){Device d;d.sn=sn;d.c=cameras.GetBySerial(sn);if(!d.c)throw std::runtime_error("Missing camera "+d.sn);d.c->Init();d.initialized=true;dev.push_back(std::move(d));}
  for(size_t j=0;j<dev.size();j++){auto&d=dev[j];auto expected=d.sn=="19476401"?"2103.0.340.0":"2103.0.333.0";if(read(d.n(),"DeviceSerialNumber")!=d.sn||read(d.n(),"DeviceFirmwareVersion")!=expected)throw std::runtime_error("Identity/firmware mismatch "+d.sn);CIntegerPtr ip=d.n().GetNode("GevCurrentIPAddress");if(!IsReadable(ip)||ip->GetValue()!=(d.sn=="19476401"?167772211:167772212))throw std::runtime_error("Wrong 10.0 camera address "+d.sn);latest_temp[j].store(d.temp());d.snapshot();}
  for(size_t j=0;j<dev.size();j++){auto&d=dev[j];auto&n=d.n();for(auto k:{"BinningHorizontal","BinningVertical","DecimationHorizontal","DecimationVertical"})if(read(n,k)!="1")throw std::runtime_error("Calibration requires unit binning/decimation");d.settings_touched=true;set(n,"TriggerMode","Off");set(n,"TriggerSelector","FrameStart");set(n,"TriggerSource","Action0");set(n,"TriggerDelay","100");set(n,"AcquisitionMode","Continuous");set(n,"AcquisitionFrameRateEnable","false");set(n,"ExposureAuto","Off");set(n,"ExposureTime",std::to_string(exposure));set(n,"GainAuto","Off");set(n,"Gain",std::to_string(d.sn=="19476401"?gain5:gain12));set(n,"IspEnable","false");set(n,"ImageCompressionMode","Off");set(n,"PixelFormat","BayerRG8");
   set(n,"TestPatternGeneratorSelector","PipelineStart");set(n,"TestPattern","Off");set(n,"TestPatternGeneratorSelector","Sensor");set(n,"TestPattern",test_pattern?"SensorTestPattern":"Off");
   integer(n,"OffsetX",0);integer(n,"OffsetY",0);integer(n,"Width",roi[j][2]);integer(n,"Height",roi[j][3]);integer(n,"OffsetX",roi[j][0]);integer(n,"OffsetY",roi[j][1]);
   for(int k=0;k<4;k++)if(std::stoi(read(n,std::array<const char*,4>{"OffsetX","OffsetY","Width","Height"}[k]))!=roi[j][k])throw std::runtime_error("ROI readback mismatch");
   integer(n,"GevSCPSPacketSize",9000);integer(n,"GevSCPD",packet_delay_ns);integer(n,"ActionDeviceKey",701624);integer(n,"ActionGroupKey",701625);integer(n,"ActionGroupMask",1);command(n,"ActionQueueEmpty");set(n,"GevIEEE1588Mode","Auto");set(n,"GevIEEE1588","true");
   set(d.stream(),"StreamBufferCountMode","Manual");integer(d.stream(),"StreamBufferCountManual",16);set(d.stream(),"StreamBufferHandlingMode","OldestFirst");set(d.stream(),"StreamPacketResendEnable","true");
   boolean(n,"ChunkModeActive",true,d.sn);
   for(auto key:{"FrameID","Timestamp","CRC"}){set(n,"ChunkSelector",key);boolean(n,"ChunkEnable",true,d.sn+" chunk "+key);event("CHUNK_ENABLED\t"+d.sn+"\t"+key+"\t1");}
   event("IDENTITY_SOURCE\t"+d.sn+"\tsensor_chunk_frame_id_timestamp_crc");
   d.exposure=std::stod(read(n,"ExposureTime"));d.gain=std::stod(read(n,"Gain"));if(std::abs(d.exposure-exposure)>100)throw std::runtime_error("Exposure readback differs >100us "+d.sn);
   for(auto k:{"GevSCPSPacketSize","GevSCPD","DeviceLinkThroughputLimit","TriggerDelay","ExposureTime","Gain","PixelFormat","Width","Height","OffsetX","OffsetY","GevTimestampTickFrequency","ImageCompressionMode","IspEnable","GevIEEE1588","GevIEEE1588Mode","TriggerSource"}){auto v=read(n,k);d.config_actual[k]=v;event("CONFIG\t"+d.sn+"\t"+k+"\t"+v);}
   for(auto k:{"StreamBufferCountMode","StreamBufferCountManual","StreamBufferHandlingMode","StreamPacketResendEnable"}){auto v=read(d.stream(),k);d.config_actual[k]=v;event("CONFIG\t"+d.sn+"\t"+k+"\t"+v);}
   set(n,"TestPatternGeneratorSelector","Sensor");d.config_actual["SensorTestPattern"]=read(n,"TestPattern");set(n,"TestPatternGeneratorSelector","PipelineStart");d.config_actual["PipelineTestPattern"]=read(n,"TestPattern");set(n,"TestPatternGeneratorSelector","Sensor");
  }
  int master=-1;for(int i=0;i<60&&!stop&&!signal_seen;i++){auto a=read(dev[0].n(),"GevIEEE1588Status"),b=read(dev[1].n(),"GevIEEE1588Status");if(i%5==0)event("PTP_WAIT\t"+std::to_string(i)+"\t"+a+"\t"+b);if((a=="Master"&&b=="Slave")||(a=="Slave"&&b=="Master")){master=a=="Master"?0:1;break;}std::this_thread::sleep_for(std::chrono::seconds(1));}
  if(signal_seen)throw std::runtime_error("Stopped by signal");if(master<0)throw std::runtime_error("No PTP Master/Slave within 60s");
  for(int i=0;i<50&&!signal_seen;i++)std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if(signal_seen)throw std::runtime_error("Stopped by signal");
  auto latch=[&](){auto&d=dev[master];auto t0=mono();command(d.n(),"TimestampLatch");CIntegerPtr v=d.n().GetNode("TimestampLatchValue");uint64_t cam=v->GetValue(),t1=mono();clocks<<"clock\t"<<d.sn<<"\t"<<t0<<"\t"<<t1<<"\t"<<cam<<"\t-\t-\t-\n";clocks.flush();return std::pair<uint64_t,uint64_t>{cam,(t0+t1)/2};};
  auto ptp=[&](){for(size_t j=0;j<dev.size();j++){auto&d=dev[j];latest_temp[j].store(d.temp());command(d.n(),"GevIEEE1588DataSetLatch");auto s=read(d.n(),"GevIEEE1588StatusLatched");auto t=mono();clocks<<"ptp\t"<<d.sn<<"\t"<<t<<"\t"<<t<<"\t0\t"<<s<<"\t"<<read(d.n(),"GevIEEE1588OffsetFromMasterLatched")<<"\t"<<read(d.n(),"GevIEEE1588ParentClockIdLatched")<<"\n";if(s!=(d.sn==dev[master].sn?"Master":"Slave"))throw std::runtime_error("PTP role changed "+d.sn);}clocks.flush();};
  ptp();for(auto&d:dev){set(d.n(),"TriggerMode","On");d.begin();d.stats(true);}
  for(auto&d:dev){CIntegerPtr port=d.n().GetNode("GevSCPHostPort");if(!IsReadable(port))throw std::runtime_error("GevSCPHostPort unreadable after BeginAcquisition "+d.sn);auto value=port->GetValue();if(value<1||value>65535)throw std::runtime_error("GevSCPHostPort unavailable after BeginAcquisition "+d.sn);d.stream_port=uint16_t(value);d.config_actual["GevSCPHostPort"]=std::to_string(value);event("STREAM_PORT\t"+d.sn+"\t"+std::to_string(value));}
  {std::ofstream ready(out+"/ready.json.tmp",std::ios::out|std::ios::trunc);if(!ready)throw std::runtime_error("Cannot write ready.json");ready<<"{\"serials\":[\"19476401\",\"21440326\"],\"ptp_roles\":{\"19476401\":\""<<(master==0?"Master":"Slave")<<"\",\"21440326\":\""<<(master==1?"Master":"Slave")<<"\"},\"profile\":{\"packet_bytes\":9000,\"gev_scpd_ns\":"<<packet_delay_ns<<",\"sdk_buffers\":16,\"handling\":\"OldestFirst\",\"resend\":true,\"rate_hz\":"<<fps<<",\"action_horizon_ms\":"<<horizon_ns/1000000<<",\"trigger_delay_us\":100,\"pixel_format\":\"BayerRG8\",\"test_pattern\":"<<(test_pattern?"true":"false")<<"},\"actual_settings\":{\"19476401\":"<<map_json(dev[0].config_actual)<<",\"21440326\":"<<map_json(dev[1].config_actual)<<"},\"stream_ports\":{\"19476401\":"<<dev[0].stream_port<<",\"21440326\":"<<dev[1].stream_port<<"},\"actual_exposure_us\":{\"19476401\":"<<dev[0].exposure<<",\"21440326\":"<<dev[1].exposure<<"},\"actual_gain_db\":{\"19476401\":"<<dev[0].gain<<",\"21440326\":"<<dev[1].gain<<"}}\n";ready.flush();if(!ready)throw std::runtime_error("Cannot flush ready.json");ready.close();if(std::rename((out+"/ready.json.tmp").c_str(),(out+"/ready.json").c_str())!=0)throw std::runtime_error("Cannot publish ready.json");}
  auto anchor=latch();uint64_t first_cam=anchor.first+1000000000ULL,first_host=anchor.second+1000000000ULL;
  for(size_t j=0;j<dev.size();j++)readers.emplace_back([&,j](){auto&d=dev[j];uint64_t prev=0;unsigned incomplete_streak=0;VerifiedFrameHistory verified;HeaderCounterRelation header_relation;ScheduledSequence sequence;auto last_good=Clock::now();try{
   for(int i=0;i<count&&!stop&&!signal_seen;i++){ImagePtr im;auto deadline=last_good+std::chrono::seconds(5);while(!stop&&!signal_seen){try{im=d.c->GetNextImage(500);break;}catch(const Spinnaker::Exception&e){if(e.GetError()!=SPINNAKER_ERR_TIMEOUT)throw;if(Clock::now()>=deadline)throw std::runtime_error("Missing frame for 5s "+d.sn);}}
    if(stop||signal_seen)break;if(!im)throw std::runtime_error("Null image");
    bool released=false;try{auto arrival=mono();if(im->IsIncomplete()){
     const auto status=im->GetImageStatus();
     if(status!=SPINNAKER_IMAGE_STATUS_MISSING_PACKETS && status!=SPINNAKER_IMAGE_STATUS_DATA_INCOMPLETE)throw std::runtime_error("Incomplete frame "+d.sn+" status "+std::to_string(status));
     ++d.incomplete_discarded;++incomplete_streak;
     event("INCOMPLETE_FRAME_DISCARDED\t"+d.sn+"\tstatus="+std::to_string(status)+"\texpected_schedule="+std::to_string(i)+"\tuntrusted_transport_id="+std::to_string(im->GetFrameID()));
     if(d.incomplete_discarded<=2){auto size=im->GetValidPayloadSize();if(size&&size<=16777216&&im->GetData()){std::ofstream raw(out+"/incomplete-"+d.sn+"-"+std::to_string(d.incomplete_discarded)+".bin",std::ios::binary);raw.write(static_cast<const char*>(im->GetData()),size);if(!raw)throw std::runtime_error("Cannot preserve incomplete-frame evidence");}}
     if(incomplete_streak>4 || d.incomplete_discarded>std::max<uint64_t>(2,(uint64_t(i)+100)/100) || Clock::now()>=deadline)
      throw std::runtime_error("Incomplete-frame quarantine budget/freshness exceeded "+d.sn);
     im->Release();released=true;--i;continue; // no pixels, identity, pairing or freshness from an incomplete image
    }
    const auto header_id=im->GetFrameID(),header_ts=im->GetTimeStamp();
    FrameIdentity identity;
    try {
     if(!im->HasChunkData())throw std::runtime_error("Missing sensor chunks");
     auto&chunk=im->GetChunkData();
     identity=payload_identity(header_id,header_ts,chunk.GetFrameID(),chunk.GetTimestamp(),true,im->CheckCRC());
     identity.header_corrected=header_relation.mismatch(header_id,header_ts,identity.id,identity.timestamp);
     if(!i)event("HEADER_COUNTER_BASE\t"+d.sn+"\t"+std::to_string(header_id)+"\t"+std::to_string(identity.id));
    }catch(const std::exception&e){
     event("SENSOR_IDENTITY_REJECTED\t"+d.sn+"\t"+std::to_string(header_id)+"\t"+e.what());
     auto size=im->GetValidPayloadSize();
     if(size&&size<=16777216&&im->GetData()){std::ofstream raw(out+"/rejected-payload-"+d.sn+".bin",std::ios::binary);raw.write(static_cast<const char*>(im->GetData()),size);}
     throw;
    }
    auto id=identity.id,ts=identity.timestamp;size_t bytes=im->GetImageSize();uint32_t w=im->GetWidth(),h=im->GetHeight();uint64_t scheduled=first_cam+uint64_t(i)*period_ns;
    const bool geometry_ok=w==uint32_t(roi[j][2])&&h==uint32_t(roi[j][3])&&bytes==size_t(w)*h&&!im->IsCompressed()&&im->GetData();
    if(i&&id<=prev&&geometry_ok&&verified.exact(id,ts,im->GetData(),bytes)){
     if(Clock::now()>=deadline)throw std::runtime_error("No new verified frame for5s "+d.sn);
     if(d.exact_duplicates>=128)throw std::runtime_error("Exact duplicate quarantine budget128 exceeded "+d.sn);
     d.exact_duplicates++;std::string file=out+"/duplicate-"+d.sn+"-"+std::to_string(d.exact_duplicates)+".bin";
     {std::ofstream raw(file,std::ios::binary);raw.write(static_cast<const char*>(im->GetData()),bytes);if(!raw)throw std::runtime_error("Cannot preserve exact duplicate "+d.sn);}
     event("EXACT_DUPLICATE_QUARANTINED\t"+d.sn+"\t"+std::to_string(id)+"\t"+std::to_string(ts)+"\t"+std::to_string(prev+1)+"\t"+file);
     im->Release();released=true;--i;continue; // no re-trigger, output, or freshness increment
    }
    if(!geometry_ok){
     const auto* cached=verified.find(id);
     std::ostringstream detail;detail<<"Frame geometry/compression/ID integrity "<<d.sn<<" schedule_index="<<i<<" frame_id="<<id<<" expected_id="<<(i?prev+1:id)<<" width="<<w<<" expected_width="<<roi[j][2]<<" height="<<h<<" expected_height="<<roi[j][3]<<" bytes="<<bytes<<" expected_bytes="<<size_t(roi[j][2])*roi[j][3]<<" compressed="<<im->IsCompressed()<<" timestamp="<<ts<<" scheduled="<<scheduled<<" cached_timestamp="<<(cached?cached->timestamp:0)<<" exact_cached_replay="<<(geometry_ok&&verified.exact(id,ts,im->GetData(),bytes));
     std::ofstream rejected(out+"/rejected-frame.txt");rejected<<detail.str()<<"\n";
     if(bytes>0&&bytes<=16777216&&im->GetData()){std::ofstream raw(out+"/rejected-frame.bin",std::ios::binary);raw.write(static_cast<const char*>(im->GetData()),bytes);}
     throw std::runtime_error(detail.str());
    }
    const auto actual_index=sequence.accept(id,ts,first_cam,period_ns,uint64_t((d.exposure+100)*1000+5000000),count);
    if(actual_index!=uint64_t(i))event("MISSING_SCHEDULED_FRAMES\t"+d.sn+"\t"+std::to_string(i)+"\t"+std::to_string(actual_index)+"\t"+std::to_string(actual_index-i));
    i=int(actual_index);scheduled=first_cam+actual_index*period_ns;d.missing_frames=sequence.missing();
    if(identity.header_corrected){
     if(d.header_corrections>=128)throw std::runtime_error("Transport header correction budget128 exceeded "+d.sn);
     ++d.header_corrections;
     std::string file=out+"/header-mismatch-"+d.sn+"-"+std::to_string(d.header_corrections)+".bin";
     {std::ofstream raw(file,std::ios::binary);raw.write(static_cast<const char*>(im->GetData()),im->GetValidPayloadSize());if(!raw)throw std::runtime_error("Cannot preserve transport header mismatch");}
     event("TRANSPORT_HEADER_CORRECTED\t"+d.sn+"\t"+std::to_string(header_id)+"\t"+std::to_string(header_ts)+"\t"+std::to_string(id)+"\t"+std::to_string(ts)+"\tCRC_OK\t"+file);
    }
    prev=id;char hdr[92]{};std::memcpy(hdr,"FLIRPTP1",8);put32(hdr+8,uint32_t(j));put32(hdr+12,6|(test_pattern?1:0));put64(hdr+16,i);put64(hdr+24,id);put64(hdr+32,ts);put64(hdr+40,scheduled);put64(hdr+48,arrival);put32(hdr+56,w);put32(hdr+60,h);put32(hdr+64,uint32_t(bytes));put_double(hdr+68,d.exposure);put_double(hdr+76,d.gain);
    double temperature=latest_temp[j].load();if(!std::isfinite(temperature)||temperature>=80)throw std::runtime_error("Invalid or high cached temperature "+d.sn);put_double(hdr+84,temperature);
    verified.remember(id,ts,im->GetData(),bytes);
    // Release SDK storage before any downstream pipe or filesystem wait.
    im->Release();released=true;im=nullptr;
    {std::lock_guard<std::mutex>g(pipe_mu);write_all(hdr,sizeof(hdr),stop);write_all(reinterpret_cast<const char*>(verified.find(id)->pixels.data()),bytes,stop);}
    {std::lock_guard<std::mutex>g(file_mu);frames<<d.sn<<"\t"<<j<<"\t"<<i<<"\t"<<id<<"\t"<<ts<<"\t"<<scheduled<<"\t"<<arrival<<"\t"<<w<<"\t"<<h<<"\t"<<bytes<<"\t"<<d.exposure<<"\t"<<d.gain<<"\t"<<temperature<<"\t"<<read(d.stream(),"StreamFrameReceptionTimeLast")<<"\t"<<read(d.stream(),"StreamFrameProcessingTimeLast")<<"\n";frames.flush();if(!frames)throw std::runtime_error("frames.tsv write failed");}
    d.frames++;incomplete_streak=0;last_good=Clock::now();
    if(live_gain){std::ifstream request(out+"/"+d.sn+"-gain.txt");double value;
     if(request>>value){if(!std::isfinite(value)||value<0||value>24)throw std::runtime_error("Invalid bounded live gain");
      if(std::abs(value-d.gain)>.025){set(d.n(),"Gain",std::to_string(value));d.gain=std::stod(read(d.n(),"Gain"));event("LIVE_GAIN\t"+d.sn+"\t"+std::to_string(d.gain));}}
    }
    }catch(...){if(!released)try{im->Release();}catch(...){}throw;}
   }
  }catch(const std::exception&e){reader_errors++;fail(e.what());}});
  for(int i=0;i<count&&!stop&&!signal_seen;i++){
   uint64_t send_at=first_host+uint64_t(i)*period_ns-horizon_ns;while(mono()<send_at&&!stop&&!signal_seen)std::this_thread::sleep_for(std::chrono::milliseconds(2));if(stop||signal_seen)break;
   if(i%std::max(1,int(std::ceil(fps)))==0){ptp();latch();}if(stop||signal_seen)break;
   uint64_t when=first_cam+uint64_t(i)*period_ns;unsigned n=2;ActionCommandResult a[2]{};auto t0=mono();system->SendActionCommand(701624,701625,1,when,true,&n,a);auto t1=mono();
   actions<<i<<"\t"<<when<<"\t"<<t0<<"\t"<<t1<<"\t"<<n<<"\t"<<a[0].DeviceAddress<<"\t"<<a[0].Status<<"\t"<<a[1].DeviceAddress<<"\t"<<a[1].Status<<"\n";actions.flush();if(!actions)throw std::runtime_error("actions.tsv write failed");
   if(n>2)throw std::runtime_error("Too many ACKs");for(unsigned k=0;k<n;k++)if(a[k].Status||(a[k].DeviceAddress!=855638026U&&a[k].DeviceAddress!=872415242U))throw std::runtime_error("Action ACK error/address");if(n==2&&a[0].DeviceAddress==a[1].DeviceAddress)throw std::runtime_error("Duplicate action ACK");if(n!=2){missing_acks.push_back(i);event("ACK_MISSING\t"+std::to_string(i)+"\t"+std::to_string(n));}
  }
  for(auto&t:readers)if(t.joinable())t.join();readers.clear();
  if(signal_seen)throw std::runtime_error("Stopped by signal");if(reader_errors||stop)throw std::runtime_error(error.empty()?"Reader failed":error);
  latch();ptp();for(auto&d:dev){d.stats(false);d.end();if(d.frames+d.missing_frames!=uint64_t(count))throw std::runtime_error("Frame count mismatch "+d.sn);}
  rc=0;
 }catch(const std::exception&e){fail(e.what());}
 stop=true;for(auto&t:readers)if(t.joinable())t.join();
 for(auto&d:dev){if(d.acquiring){try{d.stats(false);}catch(const std::exception&e){event("STATS_ERROR\t"+d.sn+"\t"+e.what());}}if(!d.restore())restoration_ok=false;try{if(d.initialized)d.c->DeInit();}catch(const std::exception&e){restoration_ok=false;event("DEINIT_ERROR\t"+d.sn+"\t"+e.what());}d.c=nullptr;}
 if(!restoration_ok){rc=1;if(error.empty())error="Camera restoration failed";}
 try{cameras.Clear();}catch(const std::exception&e){restoration_ok=false;event("CAMERALIST_CLEAR_ERROR\t"+std::string(e.what()));}catch(...){restoration_ok=false;event("CAMERALIST_CLEAR_ERROR\tunknown");}
 if(system)try{system->ReleaseInstance();}catch(const std::exception&e){restoration_ok=false;event("SYSTEM_RELEASE_ERROR\t"+std::string(e.what()));}catch(...){restoration_ok=false;event("SYSTEM_RELEASE_ERROR\tunknown");}
 for(int fd:owned_locks)close(fd);if(lock5>=0)close(lock5);if(lock12>=0)close(lock12);
 if(!restoration_ok){rc=1;if(error.empty()||error=="Stopped by signal")error="Camera/system cleanup failed";}
 if(signal_seen&&restoration_ok&&(error.empty()||error=="Stopped by signal")){rc=128+signal_seen;if(error.empty())error="Stopped by signal";}
 if(!out.empty()&&access(out.c_str(),F_OK)==0){std::ofstream result(out+"/result.json");if(result){result<<"{\"exit_code\":"<<rc<<",\"stopped_by_signal\":"<<(signal_seen?"true":"false")<<",\"requested_pairs\":"<<count<<",\"frames_received\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<dev[i].frames;}result<<"},\"missing_scheduled_frames\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<dev[i].missing_frames;}result<<"},\"incomplete_frames_discarded\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<dev[i].incomplete_discarded;}result<<"},\"exact_duplicates_quarantined\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<dev[i].exact_duplicates;}result<<"},\"transport_headers_corrected\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<dev[i].header_corrections;}result<<"},\"missing_ack_actions\":[";for(size_t i=0;i<missing_acks.size();i++){if(i)result<<",";result<<missing_acks[i];}result<<"],\"restoration_ok\":"<<(restoration_ok?"true":"false")<<",\"error\":\""<<js(error)<<"\",\"stream_counters_before\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<map_json(dev[i].before);}result<<"},\"stream_counters_after\":{";for(size_t i=0;i<dev.size();i++){if(i)result<<",";result<<"\""<<dev[i].sn<<"\":"<<map_json(dev[i].after);}result<<"}}\n";result.flush();if(!result)event("RESULT_WRITE_ERROR");}else event("RESULT_OPEN_ERROR");}
 event("EXIT\t"+std::to_string(rc));return rc;
}
