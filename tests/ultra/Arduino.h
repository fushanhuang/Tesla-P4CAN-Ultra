#pragma once
#include <cstdint>
#include <cstring>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
struct String:std::string {
  using std::string::string;
  String()=default;
  bool endsWith(const char*s) const {return size()>=strlen(s) && compare(size()-strlen(s),strlen(s),s)==0;}
  template<typename T> explicit String(T n):std::string(std::to_string(n)) {}
};
using portMUX_TYPE=int; using TickType_t=int;using esp_err_t=int;
constexpr int ESP_OK=0,ESP_ERR_INVALID_ARG=1,ESP_ERR_TIMEOUT=2,ESP_ERR_INVALID_STATE=3,portMUX_INITIALIZER_UNLOCKED=0,pdTRUE=1;
constexpr uint8_t P4_CAN_COUNT=3,P4_BODY=0,P4_PARTY=2,P4_CHASSIS=1;
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
#define pdMS_TO_TICKS(x) (x)
static int canTxBarrierMutex=1;
static bool canTxAdministrativeHold=false,gateParked=false,gateAPActive=false,gateSummoning=false;
static uint32_t tmMs=1000;
uint32_t millis(){return tmMs;}
int64_t esp_timer_get_time(){return tmMs*1000LL;}
bool passive=false,yl=false,held=false;
uint8_t activeVehicleProfile=5;
bool canUsbPassive(){return passive;}
bool canUsbTxHeld(){return passive;}
bool canMaintenanceActive(){return false;}
bool activeProfileIsYl(){return yl;}
int p4CanBusB(){return yl?0:1;}
bool p4CanAllRunning(){return true;}
bool twaiNonSummonAdmissionOpen(){return true;}
int xSemaphoreTake(int,int){if(held)return 0;held=true;return 1;}
void xSemaphoreGive(int){assert(held);held=false;}
struct {uint32_t epoch;} canTxBarrierState={1};
uint32_t canTxEpochSnapshot(){return held?0:canTxBarrierState.epoch;}
struct CanFrame {uint32_t can_id; uint8_t bus,can_dlc,data[8];};
static int countTx=0,rc=2;
static CanFrame lastTxFrame={};
int p4CanSendFrame(const CanFrame* f){assert(held);++countTx;if(f)lastTxFrame=*f;return rc;}
static bool failOpen=false,failWrite=false;
struct Preferences{
 bool begin(const char*,bool){return !failOpen;}
 template<class T> T get(const char*,T v){return v;}
 bool getBool(const char*,bool v){return v;}
 uint8_t getUChar(const char*,uint8_t v){return v;}
 uint16_t getUShort(const char*,uint16_t v){return v;}
 uint32_t getUInt(const char*,uint32_t v){return v;}
 String getString(const char*,String v){return v;}
 int putString(const char*,const char* v){return failWrite?0:strlen(v);}
 int putBool(const char*,bool){return !failWrite;}
 int putUChar(const char*,uint8_t){return !failWrite;}
 int putUInt(const char*,uint32_t){return failWrite?0:4;}
 int putUShort(const char*,uint16_t){return failWrite?0:2;}
 void end(){}
};
bool dasAutopilotStateValid=true;
uint8_t dasAutopilotState4=0;
bool r79ApDasFreshLocked(uint32_t){return dasAutopilotStateValid;}
bool manualDrivingGateOpen(uint32_t){return dasAutopilotStateValid&&!gateAPActive;}
std::map<String,String> kv;
struct JsonWriterArduino{
 JsonWriterArduino(String&){kv.clear();}
 void string(String k,String v){kv[k]=v;}
 void u32(String k,unsigned v){kv[k]=String(v);}
 void i32(String k,int v){kv[k]=String(v);}
 void boolean(String k,bool v){kv[k]=String(v);}
 void finish(){}
};
