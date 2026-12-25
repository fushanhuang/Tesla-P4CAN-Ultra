#include "Arduino.h"
#include "vehicle_profile.h"
#include "can_gpio_pure.h"
#define FW_VERSION "test"
uint8_t activeVehicleProfile=5,activeVehicleTopology=2,activeTurnSignalVariant=1;
bool vehicleProfileSetupMode=false,vehicleProfileNvsError=false,p4CanGpioValid=true;
bool canUsbTransitionHeld=false,chinaRestoreEnabled=true,eapNrEnabled=true,eapNrFrameValid=false;
int p4CanTxPins[3]={20,22,26},p4CanRxPins[3]={21,23,27};
uint8_t eapNrFrameLen=0, eapNrFrame[8]={};
using nvs_handle_t=int;
constexpr int NVS_READONLY=0,NVS_READWRITE=1;
String blob;bool eraseFail=false;
int nvs_open(const char*,int,int*h){*h=1;return 0;}
int nvs_commit(int){return 0;}
void nvs_close(int){}
int nvs_erase_key(int,const char*){if(eraseFail)return 1;blob.clear();return 0;}
int nvs_get_blob(int,const char*,void* dst,size_t*len){if(*len!=blob.size())return 1;memcpy(dst,blob.data(),*len);return 0;}
int nvs_set_blob(int,const char*,void* data,size_t len){blob.assign((const char*)data,len);return 0;}
#include "ultra_fast_boot.h"
int main(){
 UltraFastBootBlob b{};
 assert(ultraFastBootSave() && ultraFastBootTryLoad(b) && ultraFastBootMatches(b));
 eraseFail=true;passive=true;ultraFastBootInvalidate();
 assert(ultraFastBootTryLoad(b) && !ultraFastBootMatches(b) && canUsbPassive());
 passive=false;activeVehicleProfile=3;assert(!ultraFastBootMatches(b));
 activeVehicleProfile=5;p4CanTxPins[1]=50;assert(!ultraFastBootMatches(b));
 canUsbTransitionHeld=true;assert(!ultraFastBootSave());
 blob.back()^=1;assert(!ultraFastBootTryLoad(b));
 puts("PASS stale snapshot, transition, wiring, profile and CRC");
}
