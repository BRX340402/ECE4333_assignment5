#include "ResultTiming.h"
#include <Arduino.h>
#include <atomic>
// ECE4333 Figure-8 RACE build (from Test22): traffic light (start on green, stop on red), STOP signs (FOMO 160x160 check),
// obstacle avoidance / overtaking on the outside, EKF track localizer + EKF-SLAM landmark map, logs for the race report.
#include <Preferences.h>
#include <cmath>
#include "Config.h"
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"
#include "JpegBuffer.h"
#include "camera_pins.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include <esp_heap_caps.h>
#include "CameraDecode.h"
#include "AIAdapter.h"
#include "TrafficPage.h"
#include "TrafficPageGzip.h"
#include "ConeProgress.h"
#include "DriverSizes.h"
#include "LandmarkGeometry.h"
#include "PageTransfer.h"
#include "CalibrationStore.h"
#include "CaptureCheck.h"
#include "RedCamera.h"
#include "RedAction.h"
#include "JpegSize.h"
#include "Localizer.h"
#include "Slam.h"
WebServer web(80);
WebServer previewWeb(81); // JPEG transfer cannot block control/heartbeat on port 80.
int analysisW=400,analysisH=300;
bool inputBGR=true;
ViewMap aiView=makeView(400,300,1,500,500);
int viewMode=1,viewCx=500,viewCy=500;
float aiThreshold=AI_THRESHOLD,bestScore=0;
std::atomic<int> pendingThreshold{-1};
std::atomic<int> pendingResolution{-1};
std::atomic<bool> resolutionBusy{false};
uint32_t resolutionId=0;int requestedResolution=FRAMESIZE_CIF;
String resolutionState="idle",resolutionMessage="No resolution change requested";
int verifiedWidth=800,verifiedHeight=600;
int stopCount=0,photoW=800,photoH=600;
int calibrationResolution=FRAMESIZE_CIF;
uint16_t geometryEpoch=0;
String cameraStatus="{}";
bool cameraRestartPending=false;
uint32_t cameraRestartRequestedAt=0;

Preferences calibration;
bool calibrationReady=false;
float distanceK[5]={STOP_K,0,0,0,0}; // stop, red, blue, green, orange
int calibrationSlot(int id){return id==1?0:(id>=6&&id<=9?id-5:-1);}
const char *calibrationKeys[5]={"stop_fomo6","red","blue","green","orange"};
bool usableSize(const ColorBlob &b){return b.pixels && b.x1-b.x0+1>=6 && b.x0>0 && b.y0>0 && b.x1<analysisW-1 && b.y1<analysisH-1;}

struct Detection { ColorBlob box;int color,id,distance;float confidence;uint32_t inference_ms;int aiX,aiY; const char *sizeReason;int borderRays,textPixels;bool sizeOk; } detections[8];
uint8_t *rgb=nullptr;
void prepareEiArena();bool eiArenaInternal();
uint32_t decodeMs=0,cycleMs=0;
std::atomic<bool> previewEnabled{true}; // Browser display flag; capture stays active for detection.
camera_fb_t *frame=nullptr;
uint8_t objectCount=0;uint16_t sequence=0;
bool cameraOK=false,rgbOK=false;int aiError=0;
bool frameValid=false;int lineX=-1;bool lineValid=false;
uint32_t captureMs=0,processMs=0,totalInferenceMs=0,frameTime=0,dspMs=0,nnMs=0;
SemaphoreHandle_t frameMutex,stateMutex,cameraMutex,decoderMutex;
struct RedStatus {bool valid=false,seen=false,greenSeen=false,blueSeen=false;uint32_t captured=0,ms=0;uint16_t seq=0;RedRegion region,green,blueRegion;};
RedStatus redStatus;
std::atomic<int> redMinPixels{100};
std::atomic<int> trafficMode{0},trafficState{0},trafficRequest{0},raceZone{0}; // raceZone (N221 Z): 0 none, 1 traffic light, 2 STOP sign
std::atomic<int> aiCaptured{0};
std::atomic<int> lastRedWn{0}; // Test15: width of the largest red region, per mille of the image width (for STOP ranging)
int raceStartOff=83;          // start S: cm after O (from /traffic-start "so") // request id whose AI frame was copied (sent to the UNO as N219)
std::atomic<bool> unoA5{false}; // Test18: the UNO runs the Assignment 5 build (N221 "A5":1): no race zones, colour always on for the cone map
bool zoneAllowsColour(){return trafficMode.load()!=6||(raceZone.load()==1||raceZone.load()==2)||unoA5.load();} // race build: colour detection only in a zone
std::atomic<uint32_t> targetSelectedAt{0};
std::atomic<int> followColor{0}; // target following: 0 = green, 1 = red, 2 = blue, 3 = auto (set by /follow-start)
std::atomic<int> autoLock{-1};   // auto: the colour being followed (0 green, 1 red, 2 blue), -1 none
std::atomic<int> lastLocked{-1}; // auto: the colour locked most recently (kept when the lock times out)
std::atomic<int> followStopPm{188}; // target following: stop width, per mille of the image width (set by /follow-start)
uint32_t autoSeenAt=0;
#define AUTO_HOLD_MS 1500           // auto: a locked colour that is briefly lost is kept this long before re-choosing
void setFollowColor(char c){followColor=c=='r'?1:(c=='b'?2:(c=='a'?3:0));autoLock=-1;targetSelectedAt=millis();} // colour selection never changes the detector
// Auto target (Test22): the first colour seen is followed (largest if several at once) and stays locked; after a target is
// reached the next one is any colour except the one just reached (NextTarget.h, tests/next_target_test.cpp).
#include "NextTarget.h"
template<typename R> int pickAutoColour(const R &s){
 auto see=[&](int c){return c==1?s.seen:(c==0?s.greenSeen:s.blueSeen);};
 auto reg=[&](int c)->const RedRegion&{return c==1?s.region:(c==0?s.green:s.blueRegion);};
 auto size=[&](int c){return reg(c).pixels;};
 int cur=autoLock.load();
 if(cur>=0&&see(cur)){autoSeenAt=millis();return cur;}
 if(cur>=0&&uint32_t(millis()-autoSeenAt)<AUTO_HOLD_MS)return cur;
 bool sn[3];int px[3];for(int c=0;c<3;c++){sn[c]=see(c);px[c]=size(c);}
 int best=chooseColour(sn,px,lastReached.load());
 if(best>=0){autoLock=best;lastLocked=best;autoSeenAt=millis();return best;}
 autoLock=-1;return -1;
}
std::atomic<uint32_t> trafficReceived{0},verifySince{0};
std::atomic<float> stopColourK{0},lightColourK{0},greenColourK{0};
struct StopMeasurement {bool valid=false,seen=false,matched=false;uint32_t completed=0,captured=0;int resolution=-1;uint32_t inferenceMs=0,decodeMs=0;RedRegion region,displayRegion;};
StopMeasurement stopMeasurement;
uint8_t *aiRedCells=nullptr;uint16_t *aiRedQueue=nullptr;RedRegion inferenceRed;
uint8_t *previewJpeg=nullptr;size_t previewLen=0,previewCapacity=0;uint32_t previewCaptured=0;
uint16_t previewEpoch=0;
int previewWidth=0,previewHeight=0;
uint32_t cameraFrameCount=0,cameraFrameErrors=0;
std::atomic<int> colourCalResolution{-1};
// Focal length normalized by image width: measure before using bearing fusion.
static const float A3_FX_NORMALIZED=0.0f;
void sendJSON(const String &s);
void locSample(const char *line); // Test15 track localizer (defined before loop)
void mapLogPush(const String &line);   // Test18: used by onUnoMode() above its definition
bool camSize(int id,int &w,int &h);   // Test18: frame size from the camera driver table
TrackEKF loc;bool locPending=false;
// Test16 EKF-SLAM (Slam.h) + cone sequence
SlamEKF slam;bool slamOn=false;int slamMode=0;float slamRaw=0,slamYaw=0;uint16_t slamQ=0,slamN=0;int camFov=62; // deg, negative = image mirrored
// Target following (Test22): the targets are not fixed. followTargets = targets to reach in Auto (0 = keep going until
// STOP CAR or nothing is found after a full look-around), followReached = reached so far. A fixed colour = one target.
int followTargets=0,followReached=0;ConeProgress coneProgress;
static const float ROBOT_CAM_CM=8,ROBOT_US_CM=10;  // camera / ultrasonic ahead of the robot centre (the SLAM pose point)
void onUnoMode(int was,int now){
 if(was==7&&now!=7){coneProgress.reset();lastReached=-1;}
 if(now==6&&was!=6)setFollowColor('g'); // figure 8: green first (the A5 build then alternates green / blue)
}
struct DriveSettings {int sc=25,bl=600,bh=1023,ra=180,sa=360,ct=1500,gs=0,cs=60,rs=0,ds=40,rpx=100,rps=0,rpl=0,wst=0,sdc=20,cws=0,cdc=30;}; // Test16: cws = cone width (per mille of the image) at cdc cm, for SLAM range (0 = cones not used) // Test15: wst = STOP-sign width (per mille of the image) at the stop distance sdc cm (0 = use RP pixels) // Test14: rps = STOP slow-down pixels (0 = RP/3), rpl = red-light pixels (0 = any red region)
static const size_t OLD_DRIVE_SETTINGS=11*sizeof(int);
DriveSettings driveSettings;
int slowPixels(){return driveSettings.rps>0?driveSettings.rps:driveSettings.rpx/3;} // (Test17: moved below the variable it uses)
int settingsID=1;bool settingsApplied=false;uint32_t settingsSent=0;
String driveSettingsJSON(){char c[240];snprintf(c,sizeof(c),"{\"SC\":%d,\"BL\":%d,\"BH\":%d,\"RA\":%d,\"SA\":%d,\"CT\":%d,\"GS\":%d,\"CS\":%d,\"RS\":%d,\"DS\":%d,\"RP\":%d,\"RPS\":%d,\"RPL\":%d,\"WST\":%d,\"SDC\":%d,\"CWS\":%d,\"CDC\":%d,\"applied\":%d}",driveSettings.sc,driveSettings.bl,driveSettings.bh,driveSettings.ra,driveSettings.sa,driveSettings.ct,driveSettings.gs,driveSettings.cs,driveSettings.rs,driveSettings.ds,driveSettings.rpx,driveSettings.rps,driveSettings.rpl,driveSettings.wst,driveSettings.sdc,driveSettings.cws,driveSettings.cdc,settingsApplied);return String(c);}
void sendDriveSettings(){char c[150];snprintf(c,sizeof(c),"{\"N\":206,\"ID\":%d,\"SC\":%d,\"BL\":%d,\"BH\":%d,\"RA\":%d,\"SA\":%d,\"CT\":%d,\"GS\":%d,\"CS\":%d,\"RS\":%d,\"DS\":%d}",settingsID,driveSettings.sc,driveSettings.bl,driveSettings.bh,driveSettings.ra,driveSettings.sa,driveSettings.ct,driveSettings.gs,driveSettings.cs,driveSettings.rs,driveSettings.ds);sendJSON(String(c));settingsSent=millis();}
CalibrationStore savedCalibration;
CalibrationSample pendingCalibration;String pendingProfile="";int sampleToken=0;bool sampleAvailable=false;
void syncColourCalibration(){
 int res=esp_camera_sensor_get()->status.framesize;colourCalResolution=res;
 stopColourK=savedCalibration.stop.resolution==res?savedCalibration.stop.k():0;
 lightColourK=savedCalibration.light.resolution==res?savedCalibration.light.k():0;
 greenColourK=savedCalibration.green.resolution==res?savedCalibration.green.k():0;
}
String calibrationJSON(){
 String out="{";
 for(int i=0;i<3;i++){
  const CalibrationSample &v=i==0?savedCalibration.stop:(i==1?savedCalibration.light:savedCalibration.green);char b[200];
  snprintf(b,sizeof(b),"%s\"%s\":{\"valid\":%d,\"width\":%ld,\"image_w\":%ld,\"distance_cm\":%ld,\"framesize\":%ld,\"active\":%d}",i?",":"",(i==0?"stop":(i==1?"light":"green")),v.valid(),(long)v.width,(long)v.imageWidth,(long)v.cm,(long)v.resolution,v.valid()&&v.resolution==esp_camera_sensor_get()->status.framesize);out+=b;

 }
 return out+"}";
}
String trafficTelemetry="{}";int unoFirmware=0;
uint8_t *greenCells=nullptr,*blueCells=nullptr;
uint8_t *redCells=nullptr;uint16_t *redQueue=nullptr;
camera_fb_t copiedFrame={};size_t copiedCapacity=0;
void releaseFrame(){frame=nullptr;} // AI owns copiedFrame.buf and reuses it.
// Read a private copy while the capture task may replace the shared JPEG cache.
bool copyPreview(camera_fb_t &out,size_t &capacity,uint32_t &captured,uint16_t &epoch,uint32_t after=0){
 bool ok=false;
 xSemaphoreTake(stateMutex,portMAX_DELAY);
 if(!resolutionBusy&&previewJpeg&&previewLen&&previewEpoch==geometryEpoch&&
    millis()-previewCaptured<1200&&(!after||previewCaptured!=after)&&
    reserveJpeg(out.buf,capacity,previewLen)){
  memcpy(out.buf,previewJpeg,previewLen);out.len=previewLen;
  out.width=previewWidth;out.height=previewHeight;out.format=PIXFORMAT_JPEG;
  captured=previewCaptured;epoch=previewEpoch;ok=true;
 }
 xSemaphoreGive(stateMutex);return ok;
}
uint32_t copiedCaptured=0;
camera_fb_t *copyCameraFrame(){
 uint16_t epoch=0;
 return copyPreview(copiedFrame,copiedCapacity,copiedCaptured,epoch)?&copiedFrame:nullptr;
}

QueueHandle_t visionQueue;
String cachedResults="{\"seq\":0,\"ai\":0,\"objects\":[]}",unoStatus="{}",lastReply="";
uint32_t lastUno=0;
std::atomic<bool> detectEnabled{true},colorEnabled{true};

String unoRx;
// ---- Test10: every UNO line is stored with its ESP32 receive time (PSRAM ring) ----
struct MapLine{uint32_t esp;char text[MAP_LOG_LINE_BYTES];};
MapLine *mapLog=nullptr;uint32_t mapLogCap=0,mapLogNext=0,mapLogTruncated=0; // mapLogNext = total lines ever stored
void mapLogPush(const String &line){
 if(!mapLog)return;
 MapLine &m=mapLog[mapLogNext%mapLogCap];m.esp=millis();
 size_t n=line.length();if(n>=MAP_LOG_LINE_BYTES){n=MAP_LOG_LINE_BYTES-1;mapLogTruncated++;}
 memcpy(m.text,line.c_str(),n);m.text[n]=0;mapLogNext++;
}
// GET /map-log?from=N&max=M  ->  text/plain
//   #next=<idx> oldest=<idx> lines=<n> truncated=<n> esp_ms=<t>
//   <idx>\t<esp_ms>\t<raw UNO JSON line>
void sendMapLog(){
 uint32_t from=0,maxLines=120;
 if(web.hasArg("from"))from=strtoul(web.arg("from").c_str(),nullptr,10);
 if(web.hasArg("max")){uint32_t m=strtoul(web.arg("max").c_str(),nullptr,10);if(m>=1&&m<=200)maxLines=m;}
 uint32_t oldest=mapLogNext>mapLogCap?mapLogNext-mapLogCap:0;
 if(from<oldest)from=oldest;if(from>mapLogNext)from=mapLogNext;
 uint32_t to=from+maxLines;if(to>mapLogNext)to=mapLogNext;
 // Streamed in ~2 kB chunks: never builds a large String in the small internal heap.
 web.sendHeader("Cache-Control","no-store");web.setContentLength(CONTENT_LENGTH_UNKNOWN);web.send(200,"text/plain","");
 String chunk;chunk.reserve(2400);
 chunk+="#next=";chunk+=String(to);chunk+=" oldest=";chunk+=String(oldest);chunk+=" lines=";chunk+=String(mapLogNext);
 chunk+=" capacity=";chunk+=String(mapLogCap);chunk+=" truncated=";chunk+=String(mapLogTruncated);chunk+=" esp_ms=";chunk+=String(millis());chunk+=mapLog?"":" error=no_psram_buffer";chunk+="\n";
 for(uint32_t i=from;i<to;i++){
  const MapLine &m=mapLog[i%mapLogCap];chunk+=String(i);chunk+='\t';chunk+=String(m.esp);chunk+='\t';chunk+=m.text;chunk+='\n';
  if(chunk.length()>2000){web.sendContent(chunk);chunk="";}
 }
 if(chunk.length())web.sendContent(chunk);
 web.sendContent("");
}
uint32_t appLastSeen=0,appHeartbeat=0;
int owner=0; // 0 none/local, 1 browser, 2 official APP
struct VisionPayload { uint16_t seq;bool ai,valid;int confidence,distance,cx,cy,w,h;uint32_t captured;bool observed;uint32_t completed;uint16_t request; };
void sendJSON(const String &s){Serial2.println(s);}
uint16_t frameTrafficRequest=0;
void publish(){
  VisionPayload v={sequence,(bool)A2_ENABLE_AI,frameValid,0,-1,-1,-1,0,0,frameTime,false,millis(),0};
  v.request=frameTrafficRequest;
  if(!detectEnabled)v.ai=false;
  for(int i=0;i<objectCount;i++){
    Detection &d=detections[i];
    if(d.id==1 && d.confidence*1000>v.confidence){
      v.observed=frameValid&&detectEnabled;
      v.confidence=(int)(d.confidence*1000);v.distance=d.distance;
      v.cx=d.box.x;v.cy=d.box.y;v.w=d.box.x1-d.box.x0+1;v.h=d.box.y1-d.box.y0+1;
    }
  }
  // Stop-on-red already latched the red event. Count accepted STOP detections
  // from this scan even when inference outlives the colour frame or its box jitters.
  if(trafficMode==6&&!driveSettings.rs){
   xSemaphoreTake(stateMutex,portMAX_DELAY);RedStatus r=redStatus;xSemaphoreGive(stateMutex);
   float nx=v.cx/(float)analysisW,ny=v.cy/(float)analysisH;
   bool matched=r.valid&&r.seen&&millis()-r.captured<1200&&r.region.imageW>0&&r.region.imageH>0&&
    nx>=r.region.x/(float)r.region.imageW&&nx<=(r.region.x+r.region.w)/(float)r.region.imageW&&
    ny>=r.region.y/(float)r.region.imageH&&ny<=(r.region.y+r.region.h)/(float)r.region.imageH;
   if(!matched)v.confidence=0;
  }
  xQueueOverwrite(visionQueue,&v);
}
String results(){
  String s;s.reserve(3500);
  s="{\"seq\":"+String(sequence)+",\"device_ms\":"+String(frameTime)+",\"ai\":"+String(A2_ENABLE_AI)+",\"valid\":"+String(frameValid);
  s+=",\"frame_age_ms\":"+String(millis()-frameTime)+",\"capture_ms\":"+String(captureMs)+",\"process_ms\":"+String(processMs);
  s+=",\"dsp_ms\":"+String(dspMs)+",\"nn_ms\":"+String(nnMs);
  s+=",\"inference_ms\":"+String(totalInferenceMs)+",\"heap_free\":"+String(ESP.getFreeHeap())+",\"psram_free\":"+String(ESP.getFreePsram());
  s+=",\"decode_ms\":"+String(decodeMs)+",\"cycle_ms\":"+String(cycleMs)+",\"arena_internal\":"+String(eiArenaInternal())+",\"preview_enabled\":"+String((bool)previewEnabled);
  s+=",\"line_x\":"+String(lineX)+",\"line_valid\":"+String(lineValid)+",\"objects\":[";
  for(int i=0;i<objectCount;i++){
    Detection &d=detections[i];ColorBlob &b=d.box;if(i)s+=',';
    s+="{\"index\":"+String(i)+",\"color\":"+String(d.color)+",\"id\":"+String(d.id)+",\"label\":\""+className(d.id)+"\",\"confidence\":"+String(d.confidence,4);
    s+=",\"cx\":"+String(b.x)+",\"cy\":"+String(b.y)+",\"x\":"+String(b.x0)+",\"y\":"+String(b.y0)+",\"w\":"+String(b.x1-b.x0+1)+",\"h\":"+String(b.y1-b.y0+1);
    bool measured=d.sizeOk;int slot=calibrationSlot(d.id);
    const char *reason=!measured?(d.sizeReason?d.sizeReason:"no_matched_red_region"):(!usableSize(b)?"clipped_or_too_small":(slot<0||(d.id==1?stopColourK.load():distanceK[slot])<=0?"not_calibrated":(d.distance<0?"out_of_range":"ok")));
    s+=",\"ai_cx\":"+String(d.aiX)+",\"ai_cy\":"+String(d.aiY);
    s+=",\"size_source\":\""+String(d.id==1?("FOMO_centroid_plus_red_region"):"colour_region")+"\",\"size_valid\":"+String(d.sizeOk&&usableSize(b));
    s+=",\"distance_valid\":"+String(d.distance>=0)+",\"distance_reason\":\""+reason+"\"";
    s+=",\"border_rays\":"+String(d.borderRays)+",\"text_pixels\":"+String(d.textPixels);
    s+=",\"pixels\":"+String(b.pixels)+",\"distance_cm\":"+String(d.distance)+",\"inference_ms\":"+String(d.inference_ms)+"}";
  }
  s+="],\"camera_ok\":"+String(cameraOK)+",\"rgb_ok\":"+String(rgbOK)+",\"ai_error\":"+String(aiError);
  s+=",\"heap_largest\":"+String(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
  s+=",\"image_w\":"+String(analysisW)+",\"image_h\":"+String(analysisH)+",\"photo_w\":"+String(photoW)+",\"photo_h\":"+String(photoH);
  s+=",\"best_score\":"+String(bestScore,4)+",\"threshold\":"+String(aiThreshold,2)+",\"model_min_score\":0.5,\"stop_count\":"+String(stopCount);
  s+=",\"raw_diagnostic\":{\"available\":"+String(rawDiagnostic.available&&frameValid&&detectEnabled)+",\"count\":"+String(rawDiagnostic.count);
  s+=",\"score\":"+String(rawDiagnostic.score,6)+",\"x\":"+String(rawDiagnostic.x,3)+",\"y\":"+String(rawDiagnostic.y,3);
  s+=",\"w\":"+String(rawDiagnostic.w,3)+",\"h\":"+String(rawDiagnostic.h,3)+",\"space\":\"model_160x160\",\"before_score_filter_and_merging\":true,\"kind\":\"fomo_cell\"}";
  s+=",\"roi\":{\"x\":"+String(aiView.x)+",\"y\":"+String(aiView.y)+",\"w\":"+String(aiView.w)+",\"h\":"+String(aiView.h)+"}";
  s+=",\"framesize\":"+String((int)esp_camera_sensor_get()->status.framesize)+",\"epoch\":"+String(geometryEpoch)+",\"calibration_k\":[";
  for(int i=0;i<5;i++){if(i)s+=',';s+=String(distanceK[i],2);}
  return s+"]}";
}
int colourRange(const RedRegion &r,float k);
void acquire(){
 uint32_t start=millis();frameTrafficRequest=(uint16_t)trafficRequest.load();frameValid=false;objectCount=0;lineValid=false;lineX=-1;sequence++;
 decodeMs=0;totalInferenceMs=0;dspMs=nnMs=0;aiError=0;cameraOK=false;rgbOK=false;bestScore=0;stopCount=0;rawDiagnostic={};inferenceRed={};
 releaseFrame();
 frame=copyCameraFrame();frameTime=frame?copiedCaptured:millis();captureMs=millis()-start;
 if(frame&&trafficMode.load()==6&&trafficState.load()==4)aiCaptured=frameTrafficRequest; // frame copied: the UNO may move the servo (N219)
 cameraOK=frame && frame->format==PIXFORMAT_JPEG && frame->len>0;
 if(cameraOK){photoW=frame->width;photoH=frame->height;}
 uint32_t ds=millis();
 xSemaphoreTake(decoderMutex,portMAX_DELAY);
 bool decoded=cameraOK && decodeModelInput(frame,rgb,analysisW,analysisH,aiView,viewMode,viewCx,viewCy,aiRedCells,aiRedQueue,&inferenceRed,redMinPixels.load());
 xSemaphoreGive(decoderMutex);
 if(!decoded){processMs=millis()-start;xSemaphoreTake(stateMutex,portMAX_DELAY);stopMeasurement={};xSemaphoreGive(stateMutex);publish();return;}
 decodeMs=millis()-ds;rgbOK=true;frameValid=true;aiPixels=rgb;
 StopPrediction stop={};
 if(detectEnabled){if(!inferFrame(rgb,stop))frameValid=false;totalInferenceMs=stop.duration;dspMs=stop.dspMs;nnMs=stop.nnMs;aiError=stop.error;bestScore=stop.best;}
 stopCount=stop.count;
 for(int i=0;i<stop.count;i++){
  Detection &d=detections[objectCount++];d.box=stop.box[i];d.color=0;d.id=1;d.confidence=stop.confidence[i];d.inference_ms=stop.duration;d.distance=-1;d.aiX=stop.box[i].x;d.aiY=stop.box[i].y;
  d.sizeOk=inferenceRed.components==1&&inferenceRed.pixels>=redMinPixels.load()&&
   d.aiX>=inferenceRed.x&&d.aiX<inferenceRed.x+inferenceRed.w&&d.aiY>=inferenceRed.y&&d.aiY<inferenceRed.y+inferenceRed.h;
  d.sizeReason=d.sizeOk?"matched_red_region":"no_matching_red_region";
  d.borderRays=d.textPixels=0;
  if(d.sizeOk){const RedRegion&r=inferenceRed;d.box={d.aiX,d.aiY,r.x,r.y,r.x+r.w-1,r.y+r.h-1,(uint32_t)r.pixels};d.distance=colourRange(r,stopColourK.load());}
 }
 StopMeasurement measured;measured.valid=frameValid&&detectEnabled;measured.seen=measured.valid&&stop.count>0;
 measured.completed=millis();measured.captured=frameTime;measured.resolution=frame->width>0?esp_camera_sensor_get()->status.framesize:-1;
 measured.region=inferenceRed;measured.inferenceMs=totalInferenceMs;measured.decodeMs=decodeMs;
 if(objectCount){const ColorBlob &b=detections[0].box;RedRegion &v=measured.displayRegion;v.x=b.x0;v.y=b.y0;v.w=b.x1-b.x0+1;v.h=b.y1-b.y0+1;v.imageW=analysisW;v.imageH=analysisH;}
 for(int i=0;i<objectCount;i++)if(detections[i].sizeOk){measured.matched=true;measured.displayRegion=inferenceRed;break;}
 xSemaphoreTake(stateMutex,portMAX_DELAY);stopMeasurement=measured;xSemaphoreGive(stateMutex);
 processMs=millis()-start;publish();
}

bool cameraInit(){
  camera_config_t c={};c.ledc_channel=LEDC_CHANNEL_0;c.ledc_timer=LEDC_TIMER_0;
  c.pin_d0=Y2_GPIO_NUM;c.pin_d1=Y3_GPIO_NUM;c.pin_d2=Y4_GPIO_NUM;c.pin_d3=Y5_GPIO_NUM;
  c.pin_d4=Y6_GPIO_NUM;c.pin_d5=Y7_GPIO_NUM;c.pin_d6=Y8_GPIO_NUM;c.pin_d7=Y9_GPIO_NUM;
  c.pin_xclk=XCLK_GPIO_NUM;c.pin_pclk=PCLK_GPIO_NUM;c.pin_vsync=VSYNC_GPIO_NUM;c.pin_href=HREF_GPIO_NUM;
  c.pin_sscb_sda=SIOD_GPIO_NUM;c.pin_sscb_scl=SIOC_GPIO_NUM;c.pin_pwdn=PWDN_GPIO_NUM;c.pin_reset=RESET_GPIO_NUM;
  // Profile from the supplied ESP32-WROVER-Camera.zip, not FAST19/FullUI.
  c.xclk_freq_hz=10000000;c.pixel_format=PIXFORMAT_JPEG;
  if(psramFound()){c.frame_size=FRAMESIZE_UXGA;c.jpeg_quality=10;c.fb_count=2;}
  else{c.frame_size=FRAMESIZE_SVGA;c.jpeg_quality=12;c.fb_count=1;}
  if(esp_camera_init(&c)!=ESP_OK)return false;
  sensor_t*s=esp_camera_sensor_get();
  // V16: remain at V12 runtime resolution; user lowers it from the web UI.
  if(!s||s->set_framesize(s,FRAMESIZE_CIF)!=0)return false; // Test18: CIF 400x296 = the analysis size: smallest JPEG, most frames
  // Vendor's final orientation (its intermediate mirror=1 is overwritten).
  if(s->set_vflip(s,0)!=0||s->set_hmirror(s,0)!=0)return false;
  // No extra AWB, WB mode, exposure, gain, saturation or effect writes.
  return true;
}
void restoreCameraDefaults(){
 sendJSON("{\"N\":100}");owner=0;sampleAvailable=false;
 detectEnabled=false;colorEnabled=false;
 cameraRestartRequestedAt=millis();cameraRestartPending=true;
 web.send(202,"text/plain","Restoring CIF camera defaults. ESP32 will restart; reconnect Wi-Fi and refresh this page. Calibration remains saved.");
}
void loadCalibration(int resolution){
 calibrationResolution=resolution;for(int i=0;i<5;i++)distanceK[i]=0;
 if(calibrationReady && calibration.getInt("res",-1)==resolution)for(int i=0;i<5;i++){float k=calibration.getFloat(calibrationKeys[i],0);if(std::isfinite(k)&&k>=0&&k<=1000)distanceK[i]=k;}
}
String makeCameraStatus(){
 sensor_t *s=esp_camera_sensor_get();String j="{";
 j+="\"framesize\":"+String((int)s->status.framesize);
 {j+=",\"framesizes\":[";bool first=true;for(int i=0;i<(int)FRAMESIZE_INVALID;i++){int w,h;if(!camSize(i,w,h))continue;j+=String(first?"":",")+"["+String(i)+","+String(w)+","+String(h)+"]";first=false;}j+="]";}
 j+=",\"quality\":"+String((int)s->status.quality);
 j+=",\"brightness\":"+String((int)s->status.brightness);
 j+=",\"contrast\":"+String((int)s->status.contrast);
 j+=",\"saturation\":"+String((int)s->status.saturation);
 j+=",\"special_effect\":"+String((int)s->status.special_effect);
 j+=",\"wb_mode\":"+String((int)s->status.wb_mode);
 j+=",\"awb\":"+String((int)s->status.awb);
 j+=",\"awb_gain\":"+String((int)s->status.awb_gain);
 j+=",\"aec\":"+String((int)s->status.aec);
 j+=",\"aec2\":"+String((int)s->status.aec2);
 j+=",\"ae_level\":"+String((int)s->status.ae_level);
 j+=",\"aec_value\":"+String((int)s->status.aec_value);
 j+=",\"agc\":"+String((int)s->status.agc);
 j+=",\"agc_gain\":"+String((int)s->status.agc_gain);
 j+=",\"gainceiling\":"+String((int)s->status.gainceiling);
 j+=",\"bpc\":"+String((int)s->status.bpc);
 j+=",\"wpc\":"+String((int)s->status.wpc);
 j+=",\"raw_gma\":"+String((int)s->status.raw_gma);
 j+=",\"lenc\":"+String((int)s->status.lenc);
 j+=",\"vflip\":"+String((int)s->status.vflip);
 j+=",\"hmirror\":"+String((int)s->status.hmirror);
 j+=",\"dcw\":"+String((int)s->status.dcw);
 j+=",\"colorbar\":"+String((int)s->status.colorbar);
 j+=",\"detect\":"+String((bool)detectEnabled)+",\"input_bgr\":"+String(inputBGR)+",\"view_mode\":"+String(viewMode)+",\"view_cx\":"+String(viewCx)+",\"view_cy\":"+String(viewCy)+",\"threshold\":"+String((int)(aiThreshold*100+0.5f));
 j+=",\"sensor_pid\":"+String(s->id.PID)+",\"firmware\":\"ECE4333 F8 race / STOP 160x160 / deploy 5\"}";return j;
}
bool cameraRange(const String &key,int val){
 if(key=="framesize"){int w,h;return camSize(val,w,h);}
 if(key=="quality")return val>=10&&val<=63;
 if(key=="brightness"||key=="contrast"||key=="saturation"||key=="ae_level")return val>=-2&&val<=2;
 if(key=="agc_gain")return val>=0&&val<=30;
 if(key=="aec_value")return val>=0&&val<=1200;
 if(key=="special_effect"||key=="gainceiling")return val>=0&&val<=6;
 if(key=="wb_mode")return val>=0&&val<=4;
 if(key=="view_mode")return val>=0&&val<=3;
 if(key=="view_cx"||key=="view_cy")return val>=0&&val<=1000;
 if(key=="threshold")return val>=50&&val<=99;
 return val==0||val==1;
}
void cameraControl(){
 String key=web.arg("var");if(key.startsWith("face_")||key=="color_detect"){web.send(410,"text/plain","Not included: red, green and STOP only");return;}String value=web.arg("val");char *end=nullptr;long n=strtol(value.c_str(),&end,10);
 if(!value.length()||value.length()>6||*end||!cameraRange(key,n)){web.send(400,"text/plain","Invalid setting/value");return;}
 sendJSON("{\"N\":100}");owner=0;sampleAvailable=false;
 if(key=="threshold"){pendingThreshold.store((int)n);web.send(202,"text/plain","Queued for next frame; check Applied threshold");return;}
 if(key=="framesize"){
  if(resolutionBusy.exchange(true)){web.send(409,"text/plain","A resolution change is already pending");return;}
  xSemaphoreTake(stateMutex,portMAX_DELAY);resolutionId++;requestedResolution=n;resolutionState="queued";resolutionMessage="Waiting for current inference to finish";uint32_t id=resolutionId;xSemaphoreGive(stateMutex);
  pendingResolution=n;web.send(202,"application/json",String("{\"id\":")+String(id)+"}");return;
 }
 if(resolutionBusy){web.send(503,"text/plain","Resolution change pending; retry shortly");return;}
 if(xSemaphoreTake(frameMutex,pdMS_TO_TICKS(20))!=pdTRUE){web.send(503,"text/plain","Vision busy; retry");return;}
 if(xSemaphoreTake(cameraMutex,pdMS_TO_TICKS(20))!=pdTRUE){xSemaphoreGive(frameMutex);web.send(503,"text/plain","Camera busy; retry shortly");return;}
 sensor_t *s=esp_camera_sensor_get();int val=n,res=0;
 if(key=="quality")res=s->set_quality(s,val);
 else if(key=="contrast")res=s->set_contrast(s,val);
 else if(key=="brightness")res=s->set_brightness(s,val);
 else if(key=="saturation")res=s->set_saturation(s,val);
 else if(key=="gainceiling")res=s->set_gainceiling(s,(gainceiling_t)val);
 else if(key=="colorbar")res=s->set_colorbar(s,val);
 else if(key=="awb")res=s->set_whitebal(s,val);
 else if(key=="agc")res=s->set_gain_ctrl(s,val);
 else if(key=="aec")res=s->set_exposure_ctrl(s,val);
 else if(key=="hmirror")res=s->set_hmirror(s,val);
 else if(key=="vflip")res=s->set_vflip(s,val);
 else if(key=="awb_gain")res=s->set_awb_gain(s,val);
 else if(key=="agc_gain")res=s->set_agc_gain(s,val);
 else if(key=="aec_value")res=s->set_aec_value(s,val);
 else if(key=="aec2")res=s->set_aec2(s,val);
 else if(key=="dcw")res=s->set_dcw(s,val);
 else if(key=="bpc")res=s->set_bpc(s,val);
 else if(key=="wpc")res=s->set_wpc(s,val);
 else if(key=="raw_gma")res=s->set_raw_gma(s,val);
 else if(key=="lenc")res=s->set_lenc(s,val);
 else if(key=="special_effect")res=s->set_special_effect(s,val);
 else if(key=="wb_mode")res=s->set_wb_mode(s,val);
 else if(key=="ae_level")res=s->set_ae_level(s,val);

 else if(key=="detect")detectEnabled=val;
 else if(key=="input_bgr")inputBGR=val;
 else if(key=="view_mode")viewMode=val;
 else if(key=="view_cx")viewCx=val;
 else if(key=="view_cy")viewCy=val;
 else if(key=="threshold")aiThreshold=val/100.0f;
 else res=-1;
 if(!res){xSemaphoreTake(stateMutex,portMAX_DELAY);geometryEpoch++;redStatus={};stopMeasurement={};xSemaphoreGive(stateMutex);}
 xSemaphoreTake(stateMutex,portMAX_DELAY);cameraStatus=makeCameraStatus();xSemaphoreGive(stateMutex);
 xSemaphoreGive(cameraMutex);
 xSemaphoreGive(frameMutex);
 web.send(res?400:200,"text/plain",res?"Unsupported setting / sensor rejected value":"Applied; vehicle stopped");
}

void printSerialResult(const String &json){
#if A2_SERIAL_MODE == 1
 int best=-1;for(int i=0;i<objectCount;i++)if(detections[i].id==1&&(best<0||detections[i].confidence>detections[best].confidence))best=i;
 // One labelled numeric row per completed inference, also when no STOP is found.
 bool found=frameValid&&best>=0;
 Serial.printf("Valid:%d\tSTOP:%d\tConfidence_pct:%.1f\tRaw_pct:%.1f\tCellWidth_px:%d\tCellHeight_px:%d\tDistance_cm:%d\tInference_ms:%lu\tAI_error:%d\n",
  frameValid,found,found?detections[best].confidence*100:0,
  frameValid&&rawDiagnostic.available?rawDiagnostic.score*100:0,
  found?detections[best].box.x1-detections[best].box.x0+1:0,
  found?detections[best].box.y1-detections[best].box.y0+1:0,
  -1,(unsigned long)totalInferenceMs,aiError);
#elif A2_SERIAL_MODE == 2
 Serial.println(json);
#else
 Serial.printf("\nFrame %u | STOP %d | AI error %d\nCapture %lu ms | Decode %lu ms | DSP %lu ms | NN %lu ms | Total %lu ms | Arena %s\n",sequence,stopCount,aiError,(unsigned long)captureMs,(unsigned long)decodeMs,(unsigned long)dspMs,(unsigned long)nnMs,(unsigned long)processMs,eiArenaInternal()?"internal":"PSRAM");
 for(int i=0;i<objectCount;i++){Detection &d=detections[i];Serial.printf("STOP %.1f%% x=%d y=%d w=%d h=%d distance=%d cm\n",d.confidence*100,d.box.x0,d.box.y0,d.box.x1-d.box.x0+1,d.box.y1-d.box.y0+1,d.distance);}

#endif
}

// Snapshot storage is separate from preview and updated only on explicit request.
std::atomic<bool> snapshotPending{false};
uint32_t snapshotId=0;
uint8_t *snapshotJpeg=nullptr,*snapshotBmp=nullptr;
size_t snapshotJpegLen=0;
String snapshotMeta="{}",snapshotError="No snapshot yet";
void bmp32(uint8_t*p,uint32_t v){for(int i=0;i<4;i++)p[i]=(v>>(8*i))&255;}
void saveRequestedSnapshot(const String &result){
 if(!snapshotPending)return;
 uint8_t *jpg=nullptr,*bmp=nullptr;size_t n=0;String failure="";int reference=-1;
 if(!cameraOK||!frame||!rgbOK)failure="Camera/decode failed; retry";
 else{
  n=frame->len;jpg=(uint8_t*)ps_malloc(n);bmp=(uint8_t*)ps_malloc(54+MODEL_RGB_BYTES);
  if(!jpg||!bmp){free(jpg);free(bmp);jpg=bmp=nullptr;failure="Snapshot allocation failed";}
  else{
   memcpy(jpg,frame->buf,n);memset(bmp,0,54);bmp[0]='B';bmp[1]='M';bmp32(bmp+2,54+MODEL_RGB_BYTES);bmp32(bmp+10,54);bmp32(bmp+14,40);bmp32(bmp+18,MODEL_SIDE);bmp32(bmp+22,MODEL_SIDE);bmp[26]=1;bmp[28]=24;
   for(int y=0;y<MODEL_SIDE;y++)for(int x=0;x<MODEL_SIDE;x++){uint32_t c=packedPixel(rgb+3*(y*MODEL_SIDE+x));int k=54+3*((MODEL_SIDE-1-y)*MODEL_SIDE+x);bmp[k]=c&255;bmp[k+1]=(c>>8)&255;bmp[k+2]=(c>>16)&255;}
   xSemaphoreTake(decoderMutex,portMAX_DELAY);reference=checkSnapshotInput(frame,rgb,analysisW,analysisH,aiView);xSemaphoreGive(decoderMutex);
  }
 }
 xSemaphoreTake(stateMutex,portMAX_DELAY);
 free(snapshotJpeg);free(snapshotBmp);snapshotJpeg=jpg;snapshotBmp=bmp;snapshotJpegLen=jpg?n:0;snapshotId++;snapshotError=failure;
 snapshotMeta=result;if(snapshotMeta.endsWith("}"))snapshotMeta.remove(snapshotMeta.length()-1);
 snapshotMeta+=",\"snapshot_id\":"+String(snapshotId)+",\"input_reference_match\":"+String(reference)+",\"input_bgr\":"+String(inputBGR)+",\"view_mode\":"+String(viewMode)+"}";
 snapshotPending=false;xSemaphoreGive(stateMutex);
}
void requestSnapshot(){
 if(resolutionBusy){web.send(409,"text/plain","Wait for the resolution change to finish before capture");return;}
 sendJSON("{\"N\":100}");owner=0;
 xSemaphoreTake(stateMutex,portMAX_DELAY);snapshotPending=true;uint32_t target=snapshotId+1;xSemaphoreGive(stateMutex);
 web.send(202,"application/json","{\"id\":"+String(target)+"}");
}
void snapshotState(){
 xSemaphoreTake(stateMutex,portMAX_DELAY);String s="{\"id\":"+String(snapshotId)+",\"pending\":"+String((bool)snapshotPending)+",\"ready\":"+String(snapshotJpeg&&snapshotBmp)+",\"error\":\""+snapshotError+"\"}";xSemaphoreGive(stateMutex);
 web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",s);
}
void sendSnapshot(int kind){
 uint8_t *copy=nullptr;size_t n=0;String meta;uint32_t id=0;bool mismatch=false;
 xSemaphoreTake(stateMutex,portMAX_DELAY);id=snapshotId;
 mismatch=web.hasArg("id")&&web.arg("id")!=String(id);
 if(!mismatch&&snapshotJpeg){
  meta=snapshotMeta;
  if(kind<2){n=kind==0?snapshotJpegLen:(54+MODEL_RGB_BYTES);copy=(uint8_t*)ps_malloc(n);if(copy)memcpy(copy,kind==0?snapshotJpeg:snapshotBmp,n);}
 }
 xSemaphoreGive(stateMutex);
 if(mismatch){web.send(409,"text/plain","Snapshot changed; request a new capture");return;}
 if(meta==""){if(!web.hasArg("id"))snapshotPending=true;web.send(503,"text/plain","Waiting for capture; retry shortly or use the Capture button");return;}
 if(kind<2&&!copy){web.send(503,"text/plain","Snapshot copy allocation failed");return;}
 web.sendHeader("Cache-Control","no-store");web.sendHeader("X-Snapshot-Id",String(id));
 if(kind==2){if(web.arg("download")=="1")web.sendHeader("Content-Disposition",String("attachment; filename=\"esp32_")+String(id)+".json\"");web.send(200,"application/json",meta);return;}
 if(web.arg("download")=="1")web.sendHeader("Content-Disposition",String("attachment; filename=\"esp32_")+String(id)+(kind==0?".jpg\"":"_input.bmp\""));
 web.setContentLength(n);web.send(200,kind==0?"image/jpeg":"image/bmp","");web.client().write(copy,n);free(copy);
}
int colourRange(const RedRegion &r,float k){
 if(k<=0||r.w<8||r.x<=0||r.y<=0||r.x+r.w>=r.imageW||r.y+r.h>=r.imageH||colourCalResolution.load()!=esp_camera_sensor_get()->status.framesize)return -1;
 float d=k*r.imageW/r.w;return std::isfinite(d)&&d<=10000?(int)(d+0.5f):-1;
}
// Green light / start card: only a CARD-SIZED green blob counts, i.e. a card held about 20-40 cm from the camera, never a
// small green thing further away in the room (that started the car before the card was shown). With a green calibration
// (Camera tab) the measured range must be <= GREEN_MAX_CM; without one (or when the card fills the image and touches its
// border) the blob must be >= GREEN_MIN_WN per mille of the image width. It must also fill >= GREEN_FILL_PCT % of its box
// (a card, not scattered green pixels). The UNO then needs 3 such frames in a row.
static const int GREEN_MAX_CM=45,GREEN_MIN_WN=120,GREEN_FILL_PCT=30;
bool greenCard(const RedRegion &g){
 if(g.imageW<=0||g.w<=0||g.h<=0)return false;
 if((long)g.pixels*100<(long)g.w*g.h*GREEN_FILL_PCT)return false;
 int d=colourRange(g,greenColourK.load());
 if(d>0)return d<=GREEN_MAX_CM;
 return (long)g.w*1000>=(long)g.imageW*GREEN_MIN_WN;
}
String redResults(){
 xSemaphoreTake(stateMutex,portMAX_DELAY);RedStatus r=redStatus;xSemaphoreGive(stateMutex);
 bool enabled=colorEnabled.load();bool fresh=!resolutionBusy&&r.valid&&(millis()-r.captured)<1200;
 String j="{\"red_regions\":"+String(r.region.components)+",\"green_regions\":"+String(r.green.components)+",\"green_seen\":"+String(enabled&&fresh&&r.greenSeen&&greenCard(r.green))+",\"stop_distance_cm\":"+String(colourRange(r.region,stopColourK.load()))+",\"light_distance_cm\":"+String(colourRange(r.region,lightColourK.load()))+",\"stop_k\":"+String(stopColourK.load(),4)+",\"light_k\":"+String(lightColourK.load(),4)+",\"enabled\":"+String(enabled)+",\"valid\":"+String(fresh&&enabled)+",\"seen\":"+String(enabled&&fresh&&r.seen);
 j+=",\"pixels\":"+String(r.region.pixels)+",\"min_pixels\":"+String(redMinPixels.load())+",\"age_ms\":"+String(millis()-r.captured)+",\"processing_ms\":"+String(r.ms);
 j+=",\"x\":"+String(r.region.x)+",\"y\":"+String(r.region.y)+",\"w\":"+String(r.region.w)+",\"h\":"+String(r.region.h)+",\"image_w\":"+String(r.region.imageW)+",\"image_h\":"+String(r.region.imageH)+"}";return j;
}
String liveObjectsJSON(){
 xSemaphoreTake(stateMutex,portMAX_DELAY);RedStatus r=redStatus;StopMeasurement stop=stopMeasurement;xSemaphoreGive(stateMutex);
 bool fresh=colorEnabled&&!resolutionBusy&&r.valid&&millis()-r.captured<1200;
 bool sf=detectEnabled&&!resolutionBusy&&stop.valid&&millis()-stop.completed<5000&&stop.resolution==esp_camera_sensor_get()->status.framesize;
 bool associated=sf&&fresh&&r.seen&&r.region.components==1&&stop.region.imageW==r.region.imageW&&
  abs((r.region.x+r.region.w/2)-(stop.region.x+stop.region.w/2))<max(12,stop.region.w/2)&&
  abs((r.region.y+r.region.h/2)-(stop.region.y+stop.region.h/2))<max(12,stop.region.h/2);
 bool stopSeen=sf&&stop.seen;
 String out="{";
 for(int i=0;i<4;i++){
  const RedRegion &v=i==3?r.blueRegion:(i==1?r.green:(i==2?stop.region:r.region));
  bool valid=i==2?sf:fresh;
  bool seen=valid&&(i==0?r.seen:(i==2?stopSeen:(i==3?r.blueSeen:r.greenSeen)));
  int distance=seen&&(i!=2||stop.matched)?colourRange(v,i==0?lightColourK.load():(i==1?greenColourK.load():(i==2?stopColourK.load():0.0f))):-1;
  char b[200];snprintf(b,sizeof(b),"%s\"%s\":{\"valid\":%d,\"seen\":%d,\"pixels\":%d,\"width\":%d,\"distance_cm\":%d}",i?",":"",i==0?"red":(i==1?"green":(i==2?"stop":"blue")),valid,seen,seen&&(i!=2||stop.matched)?v.pixels:0,seen&&(i!=2||stop.matched)?v.w:0,distance);out+=b;
  const RedRegion &box=i==2?(associated?r.region:stop.displayRegion):v;
  bool boxValid=i==2?(sf&&stop.seen):seen;
  out.remove(out.length()-1);
  out+=",\"box_valid\":"+String(boxValid)+",\"x\":"+String(box.x)+",\"y\":"+String(box.y)+",\"w\":"+String(box.w)+",\"h\":"+String(box.h)+",\"image_w\":"+String(box.imageW)+",\"image_h\":"+String(box.imageH)+",\"captured\":"+String(i==2?(associated?r.captured:stop.captured):r.captured)+",\"fomo_cell\":"+String(i==2&&!stop.matched)+",\"inference_ms\":"+String(i==2?stop.inferenceMs:0)+",\"decode_ms\":"+String(i==2?stop.decodeMs:r.ms)+"}";
 }
 return out+"}";
}
// The only normal caller of esp_camera_fb_get. No JPEG decode or AI here.
void captureTask(void*){
 uint8_t *staging=nullptr;size_t capacity=0;
 for(;;){
  if(!resolutionBusy){
   xSemaphoreTake(cameraMutex,portMAX_DELAY);
   if(resolutionBusy){xSemaphoreGive(cameraMutex);vTaskDelay(pdMS_TO_TICKS(20));continue;}
   camera_fb_t *rf=esp_camera_fb_get();uint32_t stamp=millis();int w=0,h=0;
   bool ok=rf&&rf->format==PIXFORMAT_JPEG&&jpegSize(rf->buf,rf->len,w,h)&&
    w==(int)rf->width&&h==(int)rf->height;
   size_t n=ok?rf->len:0;
   ok=ok&&reserveJpeg(staging,capacity,n);
   if(ok)memcpy(staging,rf->buf,n);
   if(rf)esp_camera_fb_return(rf); // Return driver storage before any processing.
   xSemaphoreTake(stateMutex,portMAX_DELAY);
   if(ok){
    uint8_t *old=previewJpeg;size_t oldCapacity=previewCapacity;
    previewJpeg=staging;previewCapacity=capacity;previewLen=n;
    previewCaptured=stamp;previewWidth=w;previewHeight=h;previewEpoch=geometryEpoch;
    staging=old;capacity=oldCapacity;cameraFrameCount++;
   }else cameraFrameErrors++;
   xSemaphoreGive(stateMutex);xSemaphoreGive(cameraMutex);
  }
  vTaskDelay(pdMS_TO_TICKS(100));
 }
}
void colourTask(void*){
 camera_fb_t local={};size_t capacity=0;uint32_t lastStamp=0;uint16_t seq=0;
 for(;;){
  uint32_t start=millis(),captured=0;uint16_t epoch=0;
  if(!colorEnabled||!zoneAllowsColour()||!copyPreview(local,capacity,captured,epoch,lastStamp)){
   vTaskDelay(pdMS_TO_TICKS(40));continue;
  }
  lastStamp=captured;RedStatus next;next.seq=++seq;next.captured=captured;
  // Test21: all three colours are classified in the same decoded JPEG.
  xSemaphoreTake(decoderMutex,portMAX_DELAY);
  next.valid=decodeRed(&local,redCells,redQueue,next.region,greenCells,&next.green,redMinPixels.load(),blueCells,&next.blueRegion);
  xSemaphoreGive(decoderMutex);
  next.seen=next.valid&&next.region.pixels>=redMinPixels.load();
  next.blueSeen=next.valid&&next.blueRegion.pixels>=redMinPixels.load();
  next.greenSeen=next.valid&&next.green.pixels>=redMinPixels.load();next.ms=millis()-start;
  xSemaphoreTake(stateMutex,portMAX_DELAY);
  // A settings change must not republish a result from the previous geometry.
  if(!resolutionBusy&&colorEnabled&&epoch==geometryEpoch)redStatus=next;
  xSemaphoreGive(stateMutex);
  vTaskDelay(pdMS_TO_TICKS(20));
 }
}
void sendLivePreview(){
 static uint8_t *copy=nullptr;static size_t capacity=0;
 size_t n=0;uint32_t stamp=0,age=0;bool same=false,ready=false;
 xSemaphoreTake(stateMutex,portMAX_DELAY);
 if(!resolutionBusy&&previewJpeg&&previewEpoch==geometryEpoch&&millis()-previewCaptured<1500){
  stamp=previewCaptured;age=millis()-stamp;
  same=previewWeb.hasArg("after")&&previewWeb.arg("after")==String(stamp);
  if(!same){n=previewLen;ready=reserveJpeg(copy,capacity,n);if(ready)memcpy(copy,previewJpeg,n);}
 }
 xSemaphoreGive(stateMutex);
 previewWeb.sendHeader("Cache-Control","no-store");
 // Only the read-only JPEG endpoint is cross-origin; control stays on port 80.
 previewWeb.sendHeader("Access-Control-Allow-Origin","*");
 previewWeb.sendHeader("Access-Control-Expose-Headers","X-Frame-Stamp,X-Frame-Age");
 previewWeb.sendHeader("X-Frame-Stamp",String(stamp));previewWeb.sendHeader("X-Frame-Age",String(age));
 if(same){previewWeb.send(204,"text/plain","");return;}
 if(!ready){previewWeb.send(503,"text/plain","Waiting for a fresh camera frame");return;}
 previewWeb.setContentLength(n);previewWeb.send(200,"image/jpeg","");
 auto client=previewWeb.client();size_t sent=0;uint32_t started=millis();
 while(sent<n&&client.connected()&&millis()-started<5000){
  size_t wrote=client.write(copy+sent,min((size_t)1460,n-sent));
  if(!wrote)break;
  sent+=wrote;vTaskDelay(pdMS_TO_TICKS(1));
 }
 if(sent<n)client.stop(); // Do not leave a partial JPEG response hanging.
}
void previewTask(void*){for(;;){previewWeb.handleClient();vTaskDelay(pdMS_TO_TICKS(5));}}
void resolutionProgress(const char *state,const char *message){
 xSemaphoreTake(stateMutex,portMAX_DELAY);resolutionState=state;resolutionMessage=message;xSemaphoreGive(stateMutex);
}
// Test18: frame sizes come from the camera driver's own table, so the numbering of any ESP32 core works
// (newer cores: 5 = QVGA, 6 = CIF 400x296, 9 = SVGA; the old fixed table expected 5 = CIF and rejected the frames).
bool camSize(int id,int &w,int &h){if(id<0||id>=(int)FRAMESIZE_INVALID)return false;w=sizeWidth(resolution[id]);h=sizeHeight(resolution[id]);return w>=160&&w<=1600;}
bool checkCameraSize(int id){
 int expectedW,expectedH;if(!camSize(id,expectedW,expectedH))return false;
 for(int i=0;i<10;i++){
  camera_fb_t *test=esp_camera_fb_get();int w=0,h=0;
  bool ok=test&&test->format==PIXFORMAT_JPEG&&jpegSize(test->buf,test->len,w,h)&&w==expectedW&&h==expectedH;
  if(test)esp_camera_fb_return(test);
  // Discard the first two frames after the register change.
  if(i>=1&&ok){xSemaphoreTake(stateMutex,portMAX_DELAY);verifiedWidth=w;verifiedHeight=h;xSemaphoreGive(stateMutex);return true;}
  vTaskDelay(pdMS_TO_TICKS(20));
 }
 return false;
}
void applyPendingResolution(){
 int target=pendingResolution.exchange(-1);if(target<0)return;
 resolutionProgress("applying","Pausing red analysis and switching camera resolution");
 if(xSemaphoreTake(cameraMutex,pdMS_TO_TICKS(3000))!=pdTRUE){resolutionProgress("failed","Camera busy; previous resolution retained. Retry or check serial output.");resolutionBusy=false;return;}
 sensor_t *sensor=esp_camera_sensor_get();int old=(int)sensor->status.framesize;
 releaseFrame();objectCount=0;stopCount=0;frameValid=false;cameraOK=false;rgbOK=false;rawDiagnostic={};
 xQueueReset(visionQueue);
 xSemaphoreTake(stateMutex,portMAX_DELAY);geometryEpoch++;redStatus={};stopMeasurement={};free(previewJpeg);previewJpeg=nullptr;previewLen=previewCapacity=0;cachedResults="{\"seq\":0,\"valid\":0,\"objects\":[]}";xSemaphoreGive(stateMutex);
 bool success=sensor->set_framesize(sensor,(framesize_t)target)==0;
 if(success){resolutionProgress("verifying","Waiting for a JPEG with the requested dimensions");success=checkCameraSize(target);}
 if(success){loadCalibration(target);resolutionProgress("applied","Resolution verified from a new JPEG; analysis resumes automatically");}
 else {
  bool restored=sensor->set_framesize(sensor,(framesize_t)old)==0;
  restored=restored&&checkCameraSize(old);
  resolutionProgress("failed",restored?"Requested resolution failed; previous resolution restored":"Camera did not produce a valid frame. Check serial output and power-cycle if needed");
 }
 xSemaphoreTake(stateMutex,portMAX_DELAY);cameraStatus=makeCameraStatus();xSemaphoreGive(stateMutex);
 xSemaphoreGive(cameraMutex);resolutionBusy=false;
 Serial.printf("Resolution request %d: %s; JPEG %dx%d\n",target,success?"verified":"failed",verifiedWidth,verifiedHeight);
}
String resolutionStatus(){
 xSemaphoreTake(stateMutex,portMAX_DELAY);
 String j="{\"id\":"+String(resolutionId)+",\"requested\":"+String(requestedResolution)+",\"state\":\""+resolutionState+"\",\"message\":\""+resolutionMessage+"\",\"width\":"+String(verifiedWidth)+",\"height\":"+String(verifiedHeight)+"}";
 xSemaphoreGive(stateMutex);return j;
}
void visionTask(void*){
 uint32_t previousStart=0;
 for(;;){
  uint32_t cycleStart=millis();cycleMs=previousStart?cycleStart-previousStart:0;previousStart=cycleStart;
  if(xSemaphoreTake(frameMutex,portMAX_DELAY)==pdTRUE){
   applyPendingResolution();
   int nextThreshold=pendingThreshold.exchange(-1);if(nextThreshold>=50&&nextThreshold<=99)aiThreshold=nextThreshold/100.0f;
   bool captureThisFrame=snapshotPending.load();
   bool a3=trafficMode.load()==6;
   xSemaphoreTake(stateMutex,portMAX_DELAY);RedStatus gate=redStatus;xSemaphoreGive(stateMutex);
   bool redCandidate=colorEnabled&&gate.valid&&gate.seen&&millis()-gate.captured<1200;
   bool needAI=detectEnabled&&trafficState.load()!=5&&trafficMode.load()!=7&&(a3?(raceZone.load()==2&&trafficState.load()==4&&millis()-trafficReceived.load()<1500):(!colorEnabled||redCandidate));
   if(needAI&&a3){xSemaphoreTake(stateMutex,portMAX_DELAY);bool still=previewCaptured>=verifySince.load()+150;xSemaphoreGive(stateMutex);if(!still)needAI=false;} // wait for a frame taken after the car stopped
   if(!needAI&&!captureThisFrame){
    xSemaphoreGive(frameMutex);vTaskDelay(pdMS_TO_TICKS(40));continue;
   }
   acquire();String result=results();
   result.remove(result.length()-1);result+=",\"detect_enabled\":"+String((bool)detectEnabled)+",\"color_enabled\":"+String((bool)colorEnabled)+"}";
   xSemaphoreTake(stateMutex,portMAX_DELAY);cachedResults=result;cameraStatus=makeCameraStatus();xSemaphoreGive(stateMutex);
   if(captureThisFrame)saveRequestedSnapshot(result);
   releaseFrame();
   xSemaphoreGive(frameMutex);printSerialResult(result);
  }
  vTaskDelay(pdMS_TO_TICKS(FRAME_INTERVAL_MS));
 }
}
bool strictInt(const String &s,int lo,int hi,int &v){
 if(!s.length()||s.length()>6)return false;
 for(size_t i=0;i<s.length();i++)if(s[i]<'0'||s[i]>'9')return false;
 v=s.toInt();return v>=lo&&v<=hi;
}
void webCommand(){
 String action=web.arg("action");String j;
 int value;
 if(action=="preview"){previewEnabled=web.arg("value")=="1";web.send(200,"text/plain","Preview updated");return;}
 if(action=="red_min"){if(!strictInt(web.arg("value"),2,2000,value)){web.send(400,"text/plain","Red minimum must be 2-2000 pixels");return;}redMinPixels=value;web.send(200,"text/plain","Red minimum updated");return;}
 if(action=="gyro_navigation"){
  if(trafficMode!=0||millis()-trafficReceived.load()>1500){web.send(409,"text/plain","Stop car and wait for fresh OFF telemetry");return;}
  if(!strictInt(web.arg("value"),1,2,value)){web.send(400,"text/plain","Use 1 (zero) or 2 (re-measure bias)");return;}
  sendJSON(String("{\"N\":213,\"D1\":")+String(value)+"}");web.send(200,"text/plain","Requested; wait for UNO confirmation");return;
 }
 if(action=="team_pd"){if(trafficMode!=0){web.send(409,"text/plain","Stop car before changing controller");return;}if(!strictInt(web.arg("value"),0,1,value)){web.send(400,"text/plain","Use 0 or 1");return;}j=String("{\"N\":208,\"D1\":")+String(value)+"}";}
 else if(action=="stop"){j="{\"N\":100}";owner=0;}
 else if(action=="mode"){
  if(!strictInt(web.arg("value"),0,4,value)){web.send(400,"text/plain","Bad mode");return;}
  if(value==4&&(!A2_ENABLE_AI||!detectEnabled)){web.send(409,"text/plain","Import model and enable AI first");return;}
  j="{\"N\":101,\"D1\":"+String(value)+"}";owner=value==0?0:1;
 }else if(action=="live_speed"){ // Test14: race speed while driving (not saved; Cruise PWM in Settings is the start value)
  if(!strictInt(web.arg("value"),40,180,value)){web.send(400,"text/plain","Race speed must be 40-180 PWM");return;}
  j="{\"N\":217,\"D1\":"+String(value)+"}";
 }else if(action=="speed"){
  if(!strictInt(web.arg("value"),0,180,value)){web.send(400,"text/plain","Bad speed");return;}
  j="{\"N\":104,\"D1\":"+String(value)+"}";
 }else if(action=="led"){
  int r,g,b;if(!strictInt(web.arg("r"),0,255,r)||!strictInt(web.arg("g"),0,255,g)||!strictInt(web.arg("b"),0,255,b)){web.send(400,"text/plain","Bad RGB");return;}
  j="{\"N\":8,\"D1\":0,\"D2\":"+String(r)+",\"D3\":"+String(g)+",\"D4\":"+String(b)+"}";
 }else if(action=="guard"){
  if(!strictInt(web.arg("value"),0,1,value)){web.send(400,"text/plain","Bad guard flag");return;}
  if(value&&(!A2_ENABLE_AI||!detectEnabled)){web.send(409,"text/plain","No AI model");return;}
  j="{\"N\":201,\"D1\":"+String(value)+"}";owner=0;
 }else if(action=="reset_stop"){j="{\"N\":202}";owner=0;}
 else if(action=="detect"||action=="color"){
  if(!strictInt(web.arg("value"),0,1,value)){web.send(400,"text/plain","Bad flag");return;}
  if(action=="detect"&&value&&!A2_ENABLE_AI){web.send(409,"text/plain","Firmware has no model");return;}
  // Changing either analysis setting stops the car first.
  sendJSON("{\"N\":100}");owner=0;
  sampleAvailable=false;if(action=="detect")detectEnabled=value;else colorEnabled=value;
  xSemaphoreTake(stateMutex,portMAX_DELAY);geometryEpoch++;redStatus={};stopMeasurement={};xSemaphoreGive(stateMutex);
  web.send(200,"text/plain","Changed; vehicle stopped");return;
 }else{web.send(400,"text/plain","Unknown action");return;}
 sendJSON(j);web.send(200,"application/json",j);
}
void bridge(){
 while(Serial2.available()){
  char c=Serial2.read();if(c=='{')unoRx="";
  if(unoRx.length()<352)unoRx+=c;else unoRx="";
  if(c=='}'){
   mapLogPush(unoRx);
   if(unoRx.startsWith("{\"N\":230,"))locSample(unoRx.c_str()); // Test15 track localizer
   if(unoRx.startsWith("{\"N\":210,")){unoStatus=unoRx;lastUno=millis();}
   else if(unoRx.startsWith("{\"N\":221,")){
    unsigned m,t,id;if(sscanf(unoRx.c_str(),"{\"N\":221,\"M\":%u,\"TS\":%u,\"ID\":%u",&m,&t,&id)==3){if(m==6&&t==4&&(trafficMode!=6||trafficState!=4||trafficRequest!=(int)id))verifySince=millis();trafficMode=m;trafficState=t;trafficRequest=id;trafficReceived=millis();trafficTelemetry=unoRx;const char *uv=strstr(unoRx.c_str(),"\"UV\":");unoFirmware=uv?atoi(uv+5):0;unoA5=strstr(unoRx.c_str(),"\"A5\":1")!=nullptr;const char *z=strstr(unoRx.c_str(),"\"Z\":");raceZone=((m==6||m==7)&&z)?atoi(z+4):0;}
   }else if(unoRx.startsWith("{\"N\":222,")){
    int id,ok,cs,rs,ds;if(sscanf(unoRx.c_str(),"{\"N\":222,\"ID\":%d,\"OK\":%d,\"CS\":%d,\"RS\":%d,\"DS\":%d",&id,&ok,&cs,&rs,&ds)==5&&id==settingsID&&ok==1&&cs==driveSettings.cs&&rs==driveSettings.rs&&ds==driveSettings.ds)settingsApplied=true;
   }else lastReply=unoRx;

   unoRx="";
  }
 }
}
void sendHomePage(){
 bool plain=web.hasArg("plain")&&web.arg("plain")=="1";
 web.sendHeader("X-Firmware","ECE4333-F8-race");
 const uint8_t *body=plain?(const uint8_t*)TRAFFIC_PAGE:TRAFFIC_PAGE_GZ;
 size_t length=plain?sizeof(TRAFFIC_PAGE)-1:sizeof(TRAFFIC_PAGE_GZ);
 Serial.printf("UI request: %s, %u bytes, free heap %u\n",plain?"plain":"gzip",(unsigned)length,(unsigned)ESP.getFreeHeap());
 web.sendHeader("Cache-Control","no-store, max-age=0");
 if(!plain)web.sendHeader("Content-Encoding","gzip");
 web.setContentLength(length);web.send(200,"text/html; charset=utf-8","");
 auto client=web.client();
 size_t sent=writePageBody(client,body,length,[]{return millis();},[]{vTaskDelay(pdMS_TO_TICKS(1));});
 Serial.printf("UI body queued: %u/%u bytes %s\n",(unsigned)sent,(unsigned)length,sent==length?"OK":"INCOMPLETE");
}
void setup(){
 Serial.begin(115200);Serial2.begin(UNO_LINK_BAUD,SERIAL_8N1,UART_RX,UART_TX);sendJSON("{\"N\":214}"); // Reset frame sequence filters, never motor state.
 frameMutex=xSemaphoreCreateMutex();stateMutex=xSemaphoreCreateMutex();cameraMutex=xSemaphoreCreateMutex();decoderMutex=xSemaphoreCreateMutex();visionQueue=xQueueCreate(1,sizeof(VisionPayload));
 if(!frameMutex||!stateMutex||!visionQueue||!cameraMutex||!decoderMutex){Serial.println("ERROR synchronization allocation");while(true)delay(1000);}
#if A2_ENABLE_AI
 if(strcmp(ei_classifier_inferencing_categories[0],MODEL_LABEL)){
  Serial.println("ERROR: expected model class stopsign (install Stop_Sign_Detection_inferencing)");while(true)delay(1000);
 }
#endif
 if(!psramFound()){Serial.println("ERROR: enable PSRAM");while(true)delay(1000);}
 for(uint32_t cap=MAP_LOG_LINES;cap>=250&&!mapLog;cap/=2){mapLog=(MapLine*)ps_malloc(sizeof(MapLine)*cap);if(mapLog)mapLogCap=cap;}
 Serial.printf("Map log %s: %u lines, PSRAM free %u\n",mapLog?"ready":"ALLOCATION FAILED",(unsigned)mapLogCap,(unsigned)ESP.getFreePsram());
 prepareEiArena();
 redCells=(uint8_t*)ps_malloc(10000);redQueue=(uint16_t*)ps_malloc(20000);
 rgb=(uint8_t*)ps_malloc(MODEL_RGB_BYTES);
 greenCells=(uint8_t*)ps_malloc(10000);blueCells=(uint8_t*)ps_malloc(10000);
 aiRedCells=(uint8_t*)ps_malloc(10000);aiRedQueue=(uint16_t*)ps_malloc(20000);
 if(!rgb||!redCells||!redQueue||!greenCells||!blueCells||!aiRedCells||!aiRedQueue||!cameraInit()){Serial.println("ERROR: camera/memory");while(true)delay(1000);}
 calibrationReady=calibration.begin("a2-cam-v2",false);
 if(calibrationReady){
  size_t saved=calibration.getBytesLength("a3drive24");
  if(saved>=OLD_DRIVE_SETTINGS&&saved<=sizeof(driveSettings)&&saved%sizeof(int)==0)calibration.getBytes("a3drive24",&driveSettings,saved); // older saves lack the newer fields // Test13 saves lack RPS/RPL
  else if(calibration.getBytesLength("a3drive23")==10*sizeof(int))calibration.getBytes("a3drive23",&driveSettings,10*sizeof(int));
  else if(calibration.getBytesLength("a3drive21")==9*sizeof(int))calibration.getBytes("a3drive21",&driveSettings,9*sizeof(int));
  else if(calibration.getBytesLength("a3drive2")==7*sizeof(int))calibration.getBytes("a3drive2",&driveSettings,7*sizeof(int));
 }
 if(driveSettings.cs<50||driveSettings.cs>150)driveSettings.cs=100;
 if(driveSettings.ds<0||driveSettings.ds>driveSettings.cs)driveSettings.ds=min(60,driveSettings.cs);
 if(driveSettings.rpx<0||driveSettings.rpx>160000)driveSettings.rpx=100;
 if(driveSettings.rs<0||driveSettings.rs>1)driveSettings.rs=0;
 if(calibrationReady&&calibration.getBytesLength("a3cal5")==sizeof(savedCalibration)){
  CalibrationStore stored;if(calibration.getBytes("a3cal5",&stored,sizeof(stored))==sizeof(stored)&&stored.magic==0xA3C50001UL)savedCalibration=stored;
 }else if(calibrationReady&&calibration.getBytesLength("a3cal3")==sizeof(LegacyCalibrationStore)){
  LegacyCalibrationStore old;if(calibration.getBytes("a3cal3",&old,sizeof(old))==sizeof(old)&&old.magic==0xA3C30001UL){savedCalibration.stop=old.stop;savedCalibration.light=old.light;}
 }
 // One-time migration requested for V15: known STOP reference and wider search.
 if(!calibrationReady||calibration.getInt("a3v15",0)!=1){
  savedCalibration.stop.width=96;savedCalibration.stop.imageWidth=400;savedCalibration.stop.cm=10;savedCalibration.stop.resolution=5;
  driveSettings.ra=150;driveSettings.sa=300;
  if(calibrationReady){
   bool ok=calibration.putBytes("a3cal5",&savedCalibration,sizeof(savedCalibration))==sizeof(savedCalibration);
   ok=(calibration.putBytes("a3drive24",&driveSettings,sizeof(driveSettings))==sizeof(driveSettings))&&ok;
   if(ok)calibration.putInt("a3v15",1);
  }
 }
 // V18 replaces the saved 150/300 scan once, including custom legacy angles.
 if(!calibrationReady||calibration.getInt("a3v18",0)!=1){
  driveSettings.ra=90;driveSettings.sa=180;
  if(calibrationReady&&calibration.putBytes("a3drive24",&driveSettings,sizeof(driveSettings))==sizeof(driveSettings))calibration.putInt("a3v18",1);
 }
 // A3 update: only migrate the original 90/180 default to the new 120/240.
 // Existing custom angles remain untouched. This runs once per ESP32 device.
 if(!calibrationReady||calibration.getInt("a3v27scan",0)!=1){
  if(driveSettings.ra==90&&driveSettings.sa==180){driveSettings.ra=120;driveSettings.sa=240;}
  if(calibrationReady&&calibration.putBytes("a3drive24",&driveSettings,sizeof(driveSettings))==sizeof(driveSettings))calibration.putInt("a3v27scan",1);
 }
 if(calibrationReady&&calibration.getInt("a3v35scan",0)!=1){
  driveSettings.ra=120;driveSettings.sa=360;
  if(calibration.putBytes("a3drive24",&driveSettings,sizeof(driveSettings))==sizeof(driveSettings))calibration.putInt("a3v35scan",1);
 }
 if(calibrationReady&&calibration.getInt("a3v39scan",0)!=1){
  if(driveSettings.ra==120&&driveSettings.sa>=180)driveSettings.ra=180;
  if(calibration.putBytes("a3drive24",&driveSettings,sizeof(driveSettings))==sizeof(driveSettings))calibration.putInt("a3v39scan",1);
 }
 syncColourCalibration();
 loadCalibration((int)esp_camera_sensor_get()->status.framesize);
 cameraStatus=makeCameraStatus();
 detectEnabled=A2_ENABLE_AI;
 WiFi.mode(WIFI_AP);WiFi.softAP(AP_SSID,AP_PASSWORD,AP_CHANNEL);
 web.on("/",HTTP_GET,sendHomePage);
 web.on("/index.html",HTTP_GET,sendHomePage);
 web.on("/resolution-status",HTTP_GET,[]{web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",resolutionStatus());});
 web.on("/red",HTTP_GET,[]{web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",redResults());});
 web.on("/results",HTTP_GET,[]{
  xSemaphoreTake(stateMutex,portMAX_DELAY);String s=cachedResults;xSemaphoreGive(stateMutex);
  if(s.endsWith("}"))s.remove(s.length()-1);
  s+=",\"uno\":"+unoStatus+",\"uno_age_ms\":"+String(millis()-lastUno)+",\"detect_enabled\":"+String((bool)detectEnabled)+",\"color_enabled\":"+String((bool)colorEnabled)+"}";
  web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",s);
 });
 web.on("/frame",HTTP_GET,[]{web.sendHeader("Location","http://192.168.4.1:81/preview");web.send(302,"text/plain","");});
 web.on("/snapshot",HTTP_POST,requestSnapshot);
 web.on("/snapshot",HTTP_GET,snapshotState);
 web.on("/capture",HTTP_GET,[]{sendSnapshot(0);});
 web.on("/model-input",HTTP_GET,[]{sendSnapshot(1);});
 web.on("/snapshot-meta",HTTP_GET,[]{sendSnapshot(2);});
 web.on("/status",HTTP_GET,[]{
  xSemaphoreTake(stateMutex,portMAX_DELAY);String s=cameraStatus;uint32_t captured=previewCaptured;bool available=previewJpeg!=nullptr;uint32_t count=cameraFrameCount,errors=cameraFrameErrors;xSemaphoreGive(stateMutex);
  if(s.endsWith("}"))s.remove(s.length()-1);
  s+=",\"uptime_ms\":"+String(millis())+",\"preview_age_ms\":"+(available?String(millis()-captured):String(-1))+",\"camera_frames\":"+String(count)+",\"camera_errors\":"+String(errors)+"}";
  web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",s);
 });
 web.on("/camera-defaults",HTTP_POST,restoreCameraDefaults);
 web.on("/control",HTTP_GET,cameraControl);web.on("/control",HTTP_POST,cameraControl);
 web.on("/cmd",HTTP_POST,webCommand);
 web.on("/traffic-settings",HTTP_GET,[]{web.send(200,"application/json",driveSettingsJSON());});
 web.on("/traffic-settings",HTTP_POST,[]{
  if(trafficMode!=0||millis()-trafficReceived.load()>1500){sendJSON("{\"N\":100}");owner=0;web.send(409,"text/plain","Stop requested. Wait for UNO OFF, then save again.");return;}
  DriveSettings next;
  if(!strictInt(web.arg("SC"),5,150,next.sc)||!strictInt(web.arg("BL"),0,1022,next.bl)||!strictInt(web.arg("BH"),1,1023,next.bh)||next.bl>=next.bh||!strictInt(web.arg("RA"),30,360,next.ra)||!strictInt(web.arg("SA"),60,360,next.sa)||next.sa<next.ra||!strictInt(web.arg("CT"),300,5000,next.ct)||!strictInt(web.arg("GS"),0,1,next.gs)||!strictInt(web.arg("CS"),50,150,next.cs)||!strictInt(web.arg("RS"),0,1,next.rs)||!strictInt(web.arg("DS"),0,next.cs,next.ds)||!strictInt(web.arg("RP"),0,160000,next.rpx)||(web.hasArg("RPS")&&!strictInt(web.arg("RPS"),0,160000,next.rps))||(web.hasArg("RPL")&&!strictInt(web.arg("RPL"),0,160000,next.rpl))||(web.hasArg("WST")&&!strictInt(web.arg("WST"),0,1000,next.wst))||(web.hasArg("SDC")&&!strictInt(web.arg("SDC"),5,100,next.sdc))||(web.hasArg("CWS")&&!strictInt(web.arg("CWS"),0,1000,next.cws))||(web.hasArg("CDC")&&!strictInt(web.arg("CDC"),5,150,next.cdc))){web.send(400,"text/plain","Invalid settings; black low must be less than black high.");return;}
  if(!calibrationReady||calibration.putBytes("a3drive24",&next,sizeof(next))!=sizeof(next)){web.send(500,"text/plain","Save failed");return;}
  driveSettings=next;settingsID=settingsID%30000+1;settingsApplied=false;sendDriveSettings();web.send(200,"text/plain","Saved. Waiting for UNO acknowledgement; check Applied status.");
 });
 web.on("/traffic",HTTP_GET,sendHomePage);
 web.on("/traffic-status",HTTP_GET,[]{web.sendHeader("Cache-Control","no-store");web.send(200,"application/json",String("{\"esp_ms\":")+String(millis())+",\"firmware\":\"F8 race\",\"follow\":{\"color\":\""+String(followColor==1?"r":(followColor==2?"b":(followColor==3?"a":"g")))+"\",\"locked\":\""+String(autoLock.load()==1?"r":(autoLock.load()==2?"b":(autoLock.load()==0?"g":"")))+"\",\"last\":\""+String(lastReached.load()==1?"r":(lastReached.load()==2?"b":(lastReached.load()==0?"g":"")))+"\",\"reached\":"+String(followReached)+",\"targets\":"+String(followTargets)+",\"waiting_departure\":"+String(coneProgress.awaitDeparture)+"},\"red_wpm\":"+String(lastRedWn.load())+",\"loc\":{\"P\":"+String(loc.P,1)+",\"K\":"+String(loc.k,3)+",\"S\":"+String(sqrtf(loc.p00),1)+",\"E\":"+String(loc.events)+",\"H\":"+String(loc.hOff,1)+"}"+",\"sensors\":"+unoStatus+",\"sensors_age_ms\":"+String(millis()-lastUno)+",\"vision_health\":"+redResults()+",\"uno\":"+trafficTelemetry+",\"age_ms\":"+String(millis()-trafficReceived.load())+",\"calibration\":"+calibrationJSON()+",\"settings\":"+driveSettingsJSON()+",\"framesize\":"+String(esp_camera_sensor_get()->status.framesize)+",\"objects\":"+liveObjectsJSON()+",\"detect_enabled\":"+String((bool)detectEnabled)+",\"color_enabled\":"+String((bool)colorEnabled)+"}");});
 web.on("/traffic-start",HTTP_POST,[]{
  if(esp_camera_sensor_get()->status.colorbar){web.send(409,"text/plain","Turn off sensor test colour bars before driving");return;}
  if(trafficMode!=0){web.send(409,"text/plain","Already active. Use STOP CAR before starting a new run.");return;}
  if(!unoA5.load()&&driveSettings.rs&&(!detectEnabled||!colorEnabled)){web.send(409,"text/plain","Enable STOP AI and red/green detection for Stop on red mode");return;}
  if(!settingsApplied||millis()-trafficReceived.load()>1500){web.send(409,"text/plain","Wait for fresh UNO telemetry and settings acknowledgement");return;}
  if(unoFirmware!=MAP_UNO_VERSION){web.send(409,"text/plain","Upload the matching UNO_Figure8Race sketch (UV=60) before starting");return;}
  if(!colorEnabled){web.send(409,"text/plain","The race needs red / green detection (traffic light, STOP signs): turn it on in the Camera tab");return;}
  if(trafficTelemetry.indexOf("\"GN\":1")>=0&&trafficTelemetry.indexOf("\"GY\":0")>=0){web.send(409,"text/plain","Gyro not working (see Gyro line in Road mapping): power-cycle with the car still. Start blocked.");return;}
  // Race run options -> UNO N101 (ranges must match the UNO sketch): D2 wait for green at the start (race start);
  // D4 start offset after O (cm), D5 speed % while a STOP sign is ahead, D6 map stop line before O (cm, 0 off);
  // obstacle avoidance: D7 on/off, D8 detect distance, D9 first leg, D10 straight (obstacle length), D11 return leg (cm),
  // D12 turn angle (deg), D13 side 2 = outside of the loop (race rule) / 1 right / 0 left; D14 laps (0 = no limit),
  // D15 feed the EKF track localizer back to the car (N218), D16 moose detour speed (PWM 100-255, out and passing)
  int green=1;if(web.hasArg("green")&&!strictInt(web.arg("green"),0,1,green)){web.send(400,"text/plain","Bad value for green");return;}
  struct{const char*n;int lo,hi,v;}o[]={{"so",20,150,83},{"slow",20,100,50},{"line",0,60,20},{"ovt",0,1,1},{"trig",15,120,20},
   {"out",5,60,20},{"pass",5,150,65},{"ret",5,60,20},{"ang",30,90,90},{"side",0,2,2},{"laps",0,9,3},{"locfb",0,1,0},{"aspd",100,255,160}};
  for(auto&q:o)if(web.hasArg(q.n)&&!strictInt(web.arg(q.n),q.lo,q.hi,q.v)){web.send(400,"text/plain",String("Bad value for ")+q.n);return;}
  raceStartOff=o[0].v;setFollowColor('g');
  String j=String("{\"N\":101,\"D1\":6,\"D2\":")+String(green);
  for(int i=0;i<13;i++)j+=",\"D"+String(i+4)+"\":"+String(o[i].v);
  sendJSON(j+"}");owner=1;web.send(200,"text/plain",green?"Race start requested: the car waits for the green light":"Start requested (no green wait); check UNO state acknowledgement");
 });
 web.on("/map-log",HTTP_GET,sendMapLog);
 web.begin();
 previewWeb.on("/preview",HTTP_GET,sendLivePreview);previewWeb.begin();
 if(xTaskCreatePinnedToCore(previewTask,"preview",6144,nullptr,1,nullptr,0)!=pdPASS){Serial.println("ERROR preview task");while(true)delay(1000);}
 if(xTaskCreatePinnedToCore(captureTask,"capture",4096,nullptr,1,nullptr,0)!=pdPASS){Serial.println("ERROR capture task");while(true)delay(1000);}
 if(xTaskCreatePinnedToCore(colourTask,"colour",8192,nullptr,1,nullptr,0)!=pdPASS){Serial.println("ERROR colour task");while(true)delay(1000);}
 if(xTaskCreatePinnedToCore(visionTask,"vision",16384,nullptr,1,nullptr,1)!=pdPASS){Serial.println("ERROR vision task");while(true)delay(1000);}
 Serial.println("ECE 4333 Figure-8 race (ESP32) http://192.168.4.1 ; map log at /map-log");
}
// ---- Test15 track localizer: runs on every UNO sample (Localizer.h) ----
void slamLogLm(int l){if(l<0)return;int ix=3+2*l;char m[150];snprintf(m,sizeof(m),"{\"N\":252,\"q\":%u,\"l\":%d,\"c\":%d,\"x\":%.1f,\"y\":%.1f,\"a\":%.1f,\"b\":%.1f,\"d\":%.1f}",
 slamQ,l,slam.cls[l],slam.x[ix],slam.x[ix+1],slam.P[ix][ix],slam.P[ix][ix+1],slam.P[ix+1][ix+1]);mapLogPush(String(m));}
// N230 sample -> SLAM prediction (gyro heading change + odometer distance); new run = new map
void slamSample(unsigned q,int mode,float raw,float yaw){
 if(mode!=6&&mode!=7){slamOn=false;return;}
 if(!slamOn||mode!=slamMode||(uint16_t)(q-slamQ)>50){slam.reset();slamOn=true;slamMode=mode;slamRaw=raw;slamYaw=yaw;slamN=0;}
 float k=1.0f; // A5 feature map: no correction from the known route drawing
 slam.predict((raw-slamRaw)*k,(yaw-slamYaw)*0.0174533f);slamRaw=raw;slamYaw=yaw;slamQ=q;
 if(++slamN%5==0){char m[150];snprintf(m,sizeof(m),"{\"N\":250,\"q\":%u,\"x\":%.1f,\"y\":%.1f,\"h\":%.1f,\"sx\":%.1f,\"sy\":%.1f,\"sh\":%.2f,\"n\":%d}",
  q,slam.x[0],slam.x[1],slam.x[2]*57.2958f,sqrtf(slam.P[0][0]),sqrtf(slam.P[1][1]),sqrtf(slam.P[2][2])*57.2958f,slam.n);mapLogPush(String(m));}
}
// one coloured blob from the camera -> range (known width) + bearing (image position) -> SLAM update
uint16_t slamDropped=0;static const float STOP_REC_CM=5,STOP_SIGN_BEFORE_O=22; // STOP sign: stop line ~22 cm before O (red circles)
 // STOP landmark at the stopped car (range > 0 for the EKF)
int slamObsRB(float r,float b,uint8_t cls){ // one range (cm, from the robot centre) + bearing (rad, + left) measurement of a landmark of colour class cls
 int l=slam.observe(r,b,cls);
 char m[110];snprintf(m,sizeof(m),"{\"N\":251,\"q\":%u,\"c\":%d,\"r\":%.1f,\"b\":%.1f,\"l\":%d,\"new\":%d}",slamQ,cls,r,b*57.2958f,l,(int)slam.lastNew);mapLogPush(String(m));
 slamLogLm(l);return l;
}
// one coloured blob from the camera -> range (known cone width) + bearing (image position) -> SLAM update
void slamObserve(const RedRegion &t,uint8_t cls){
 static uint32_t last[4]={0,0,0,0};if(!slamOn||t.imageW<=0||t.w<=0||millis()-last[cls]<200)return;
 int wn=(int)((long)t.w*1000/t.imageW);if(wn<20){slamDropped++;return;}
 // Test18: in the Assignment 5 build every colour is a cone (CWS/CDC). Not calibrated yet: assume an 8 cm cone (190 per mille at
 // 30 cm with the 62 deg camera) so the map still gets landmarks; calibrate CWS for correct distances.
 bool cone=unoA5.load()||slamMode==7||cls>=2;int ref=cone?driveSettings.cws:driveSettings.wst,dist=cone?driveSettings.cdc:driveSettings.sdc;
 if(ref<=0){if(!cone){slamDropped++;return;}ref=190;dist=30;}
 float r,b;
 if(!landmarkRB(t.imageW,t.x,t.w,ref,dist,camFov,ROBOT_CAM_CM,r,b)){slamDropped++;return;}
 last[cls]=millis();slamObsRB(r,b,cls);
}
// ---- Target following, targets not fixed (driven by the UNO's 10 Hz samples): ARRIVED (follow state 2, stopped by the
// ultrasonic or the stop width) for 0.6 s = this target is done: the ultrasonic range is a precise SLAM measurement of it
// (bearing 0). Auto: the next target is any colour except this one, and the UNO is told to look around for it (N220); with
// a target count set the car stops after that many targets. A fixed colour (Red / Green / Blue only) = one target, then stop.
void coneStep(int mode,int fs,int u,uint32_t sampleTime){
 if(mode!=7){coneProgress.reset();return;}
 if(!coneProgress.update(fs,sampleTime))return;
 int c=followColor.load();if(c==3){c=autoLock.load();if(c<0)c=lastLocked.load();} // colour of the target just reached (0 green, 1 red, 2 blue)
 if(u>3&&u<80&&slamOn&&c>=0)slamObsRB(u+ROBOT_US_CM,0,c==1?1:(c==2?3:2));
 followReached++;char m[80];snprintf(m,sizeof(m),"{\"N\":253,\"q\":%u,\"i\":%d,\"n\":%d}",slamQ,followReached,followTargets);mapLogPush(String(m));
 lastReached=c;
 if(followColor.load()!=3||(followTargets>0&&followReached>=followTargets)){sendJSON("{\"N\":100}");return;}
 autoLock=-1;targetSelectedAt=millis();sendJSON("{\"N\":220}");
}
void locSample(const char *line){
 unsigned q,st,kk,sm;unsigned long t;int l,c,r,pl,pr,g10,x,y,u,kh,kx,ky;long yaw10,dmm;
 if(sscanf(line,"{\"N\":230,\"d\":[%u,%lu,%d,%d,%d,%d,%d,%d,%ld,%ld,%d,%d,%d,%u,%u,%d,%d,%d,%u",
  &q,&t,&l,&c,&r,&pl,&pr,&g10,&yaw10,&dmm,&x,&y,&u,&st,&kk,&kh,&kx,&ky,&sm)!=19)return;
 int mode=st>>4,s=sm&15,sg=(sm>>4)&7;float raw=dmm/10.0f,yaw=yaw10/10.0f;
 {static int lastMode=0;if(mode!=lastMode){onUnoMode(lastMode,mode);lastMode=mode;}} // Test18: run start/stop seen in the 10 Hz samples (remote start too)
 slamSample(q,mode,raw,yaw); // EKF-SLAM prediction every sample (the map is kept through red-light / STOP holds; the light is
                             // never observed as a landmark: loop() skips SLAM observations while waiting for green, TS 5)
 // EKF-SLAM landmarks from the race events (2026-12-02): every STOP hold puts the STOP landmark where the car stands (the
 // stop line, ~20 cm before O: the red circles), every moose detour the obstacle at the ultrasonic range straight ahead
 {static int prevS=-1;if(mode==6&&slamOn){if(s==6&&prevS!=6)slamObsRB(STOP_REC_CM,0,1);if(s==9&&prevS!=9&&u>0&&u<60)slamObsRB(u+11,0,4);}prevS=s;}
 coneStep(mode,st&7,u,(uint32_t)t);     // Test18 cone sequence
 if(mode!=6){loc.prevMode=mode;return;}
 if(loc.prevMode!=6||!loc.have||(uint16_t)(q-loc.lastQ)>50){loc.setup(raceStartOff);loc.have=true;loc.lastRaw=raw;loc.prevSm=-1;locPending=false;} // prevSm -1: the first state (e.g. wait for green) is logged too // new run: P = 0 at S
 loc.prevMode=6;loc.lastQ=q;
 bool detour=s>=9&&s<=11,wasDetour=loc.prevSm>=9&&loc.prevSm<=11; // 8 = standing behind a robot: not an obstacle
 if(detour&&!wasDetour)loc.yawRef=yaw;                       // track heading when the detour starts
 loc.predict(raw-loc.lastRaw,detour,yaw);loc.lastRaw=raw;
 int ev=-1;
 if(s!=loc.prevSm){
  // corner pivot / crossing O = fixed landmark. A crossing pattern counts as O only when the UNO's map has just moved past O
  // (segment O-A / O-S): the black STOP-line tape on E-O (~22 cm before O) and corner patterns are not O
  if(s==3)ev=loc.landmark(true);else if(s==2&&(sg==3||sg==7))ev=loc.landmark(false);
  if(ev>=0)locPending=true;
  int obj=0,R=-1;                                             // objects for the map, at the EKF track position
  float Pobj=loc.P;
  if(s==6){obj=1;R=0; // the STOP sign of this approach is at its stop line (the red circle): put it there, not where the
   // localizer happens to be (E-O: segments 2 / 3 after a stop at O; C-O: 6 / 7)
   int a=(sg==2||sg==3)?3:((sg==6||sg==7)?7:-1);
   if(a>0){float q=loc.P-loc.lapPos()+loc.start[a]-STOP_SIGN_BEFORE_O;if(q-loc.P>loc.lap/2)q-=loc.lap;if(loc.P-q>loc.lap/2)q+=loc.lap;Pobj=q;}}
  else if(s==7)obj=2;                                         // red light: the car stopped in front of the traffic light
  else if(s==9&&!wasDetour){obj=3;R=(u>0&&u<250)?u+11:-1;}    // the moose only (range from the sensor + 11 cm to the axle); a robot ahead (8) is not recorded
  if(obj){char m[90];snprintf(m,sizeof(m),"{\"N\":241,\"q\":%u,\"O\":%d,\"P\":%ld,\"R\":%d}",q,obj,(long)(Pobj*10),R);mapLogPush(String(m));}
 }
 if(s==1){float e=TrackEKF::norm180(yaw-TrackEKF::H8[sg]-loc.hOff);if(fabsf(e)<15)loc.hOff+=0.02f*e;} // gyro drift vs the known straight heading
 loc.prevSm=s;
 static uint32_t lastSend=0;float prog;
 if((s==1||s==5)&&(locPending||millis()-lastSend>=1000)){   // correction to the UNO, only while it follows the line
  if(loc.progress(sg,prog)){char m[90];snprintf(m,sizeof(m),"{\"N\":218,\"D1\":%d,\"D2\":%ld,\"D3\":%ld,\"D4\":%d}",sg,(long)(prog*10),dmm,(int)(loc.k*1000));sendJSON(m);}
  else loc.mismatch++;
  lastSend=millis();locPending=false;
 }
 if(ev>=0||++loc.n%5==0){char m[140];snprintf(m,sizeof(m),"{\"N\":240,\"q\":%u,\"P\":%ld,\"K\":%d,\"S\":%d,\"E\":%d,\"I\":%d,\"H\":%d,\"G\":%d,\"M\":%u}",
  q,(long)(loc.P*10),(int)(loc.k*1000),(int)(sqrtf(loc.p00)*10),ev,ev>=0?(int)(loc.lastInnov*10):0,(int)(loc.hOff*10),sg,loc.mismatch);mapLogPush(String(m));}
}

void loop(){
 if(cameraRestartPending){
  // Do not accept drive commands between the stop and the requested restart.
  sendJSON("{\"N\":100}");
  if(millis()-cameraRestartRequestedAt>=750)ESP.restart();
  delay(20);return;
 }
 web.handleClient();if(cameraRestartPending)return;bridge();syncColourCalibration();
 if(millis()-trafficReceived.load()>1800)settingsApplied=false;
 // Re-send while OFF, so a UNO reset cannot silently lose the saved settings.
 if(trafficMode==0&&millis()-trafficReceived.load()<1500&&millis()-settingsSent>1200)sendDriveSettings();
 VisionPayload v;
 if(xQueueReceive(visionQueue,&v,0)==pdTRUE){
  char s[160];snprintf(s,sizeof(s),"{\"N\":200,\"S\":%u,\"A\":%d,\"V\":%d,\"P\":%d,\"R\":%d,\"X\":%d,\"Y\":%d,\"W\":%d,\"H\":%d,\"O\":%d}",
   v.seq,v.ai,(v.valid&&millis()-v.captured<=2000),v.confidence,v.distance,v.cx,v.cy,v.w,v.h,stopIndicatorReady(v.observed,v.completed,millis(),detectEnabled,resolutionBusy));
  sendJSON(s);
  static uint16_t answered=0;
  if(trafficMode==6&&v.request&&v.request==trafficRequest.load()&&v.request!=answered&&v.ai){answered=v.request;
   char ai[100];snprintf(ai,sizeof(ai),"{\"N\":205,\"S\":%u,\"ID\":%u,\"V\":%u,\"P\":%d}",v.seq,v.request,(unsigned)(v.valid&&detectEnabled&&!resolutionBusy&&millis()-v.completed<1000),v.confidence);sendJSON(ai);
  }
 }
 static int sentCapture=0;int cap=aiCaptured.load();
 if(cap!=sentCapture){sentCapture=cap;char m[40];snprintf(m,sizeof(m),"{\"N\":219,\"ID\":%d}",cap);sendJSON(m);}
 static uint32_t lastRedSend=0;
 if(millis()-lastRedSend>=100){
  lastRedSend=millis();xSemaphoreTake(stateMutex,portMAX_DELAY);RedStatus r=redStatus;xSemaphoreGive(stateMutex);
  bool ok=!resolutionBusy&&colorEnabled&&r.valid&&millis()-r.captured<1200;
  sendJSON(String("{\"N\":203,\"R\":")+String(ok&&r.seen)+"}");
  static uint16_t sentColour=0;
  if(r.seq!=sentColour){sentColour=r.seq;
   int sd=colourRange(r.region,stopColourK.load()),ld=colourRange(r.region,lightColourK.load());
   int zone=(trafficMode==6||trafficState==5)?raceZone.load():2;
   // R level for the UNO: zone 1 (traffic light) 1 = red light; zone 2 (STOP sign) 1 = blob >= RPS (slow), 2 = blob >= RP (stop)
   int wn=(r.seen&&r.region.imageW>0)?(int)((long)r.region.w*1000/r.region.imageW):0;lastRedWn=wn;
   bool byWidth=zone==2&&driveSettings.wst>0; // Test15: STOP level from the blob WIDTH (known sign size, less lighting-sensitive than pixel count)
   int level=byWidth?(wn>=driveSettings.wst?2:(wn>=driveSettings.wst/2?1:0)):zone==1?(r.seen&&r.region.pixels>=driveSettings.rpl):(redActionTriggered(r.seen,r.region.pixels,driveSettings.rpx)?2:(redActionTriggered(r.seen,r.region.pixels,slowPixels())?1:0));
   bool redAction=level>0;
   bool singleRed=r.region.components==1;
   int d=singleRed?ld:-1; // Red-light distance is independent of STOP calibration.
   if(!singleRed)sd=-1;
   bool lightCalibrated=lightColourK.load()>0;
   // Green need not appear where red was seen. The UNO uses green only while it waits for green (start / red light) and
   // needs 3 green frames in a row.
   bool g=r.greenSeen&&greenCard(r.green);   // a green card at about 20-40 cm (see greenCard)
   float beta=(A3_FX_NORMALIZED>0&&r.region.imageW)?atan((0.5f-(r.region.x+r.region.w*0.5f)/r.region.imageW)/A3_FX_NORMALIZED):0;
   if(trafficMode==7&&r.region.imageW>0){ // target following: the chosen colour's largest region, same detector and camera settings as Stop on red
    int selected=followColor.load();if(selected==3)selected=pickAutoColour(r);bool colourChosen=selected>=0;if(selected<0)selected=0; /* three independent colour regions */ bool green=selected!=1; const RedRegion &t=selected==2?r.blueRegion:(green?r.green:r.region);bool targetFresh=int32_t(r.captured-targetSelectedAt.load())>=0;bool seen=ok&&colourChosen&&targetFresh&&(selected==2?r.blueSeen:(green?r.greenSeen:r.seen))&&t.w>0;
    int cx=seen?(int)((long)(t.x+t.w/2)*1000/t.imageW):500,wp=seen?(int)((long)t.w*1000/t.imageW):0;
    char f[100];snprintf(f,sizeof(f),"{\"N\":215,\"S\":%u,\"V\":%u,\"T\":%u,\"X\":%d,\"W\":%d,\"A\":%d}",r.seq,(unsigned)(ok&&targetFresh),(unsigned)seen,cx,wp,(int)(millis()-r.captured));sendJSON(f);
   }
   // (2026-12-02) no camera STOP landmarks any more: their range (sign width) scattered STOP signs over the map. The STOP
   // landmark comes only from the STOP hold (locSample), where the car stands at the stop line.
   (void)redAction;char c[160];snprintf(c,sizeof(c),"{\"N\":204,\"S\":%u,\"V\":%u,\"R\":%u,\"G\":%u,\"Z\":%d,\"D\":%d,\"SD\":%d,\"B\":%d,\"LC\":%u}",r.seq,(unsigned)ok,(unsigned)(ok?level:0),(unsigned)(ok&&g&&zone==1),zone,d,sd,(int)(beta*1000),(unsigned)lightCalibrated);sendJSON(c);
  }
 }
 delay(1);
}
