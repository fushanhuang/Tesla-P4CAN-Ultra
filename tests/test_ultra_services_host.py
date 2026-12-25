"""Exercise the actual watchdog, BLE scene writer, reset keys and power-save branch."""
from pathlib import Path
import os,subprocess,tempfile
from test_s3xy_pairing_host import source_block
root=Path(__file__).resolve().parents[1]
web=(root/'web_api.h').read_text()
amb=(root/'ultra_ambient_ble.h').read_text()
cpp=r'''
#include "Arduino.h"
#include <sys/select.h>
#include <set>
using SemaphoreHandle_t=int*;
constexpr unsigned portMAX_DELAY=UINT32_MAX;
int xSemaphoreTake(int*,unsigned){return 1;}
void xSemaphoreGive(int*){}
bool otaInProgress=false;
int closed=0;
#define shutdown(fd,how) (++closed)
#define select(...) (1)
struct Middleware{using Callback=bool(*)();};
struct WebServer{
 struct Uri{operator String()const{return "/";}};
 String uri(){return "/";}
 WebServer& client(){return *this;}
 int fd(){return 12;}
};
'''
cpp+=web[web.index('static SemaphoreHandle_t webWdgMutex'):web.index('static bool httpLowHeapGuard')]
cpp+=r'''
static bool during(){
 assert(webWdgActiveFd==12);
 webServerWatchdogTick();
 assert(!closed);
 return true;
}
static bool stalled(){tmMs+=17000;webServerWatchdogTick();return true;}
using nvs_handle_t=int;constexpr int NVS_READWRITE=1,ESP_ERR_NVS_NOT_FOUND=101;
std::set<String> removed;
int nvs_open(const char*,int,int*h){*h=1;return 0;}
int nvs_commit(int){return failWrite?1:0;}
int nvs_erase_key(int,const char*k){removed.insert(k);return 0;}
void nvs_close(int){}
struct Radio{bool disconnect=false;
 bool softAPdisconnect(bool){return disconnect;}
 int softAPgetStationNum(){return 0;}
}WiFi;
bool p4NetworkApStarted=true;
#define P4CAN_SERIAL_PRINTLN(x) ((void)0)
#include "ultra_wifi_sleep.h"
'''
cpp+=source_block(web,'static bool resetUltraFeatureKeys()')
cpp+=source_block(amb,'enum UltraAmbProto')+';\n'
cpp+=source_block(amb,'struct UltraAmbDesired')+';\n'
cpp+=r'''
bool uAmbForceSync=true,uAmbPushedValid=false,uAmbBleDropped=false;
UltraAmbDesired uAmbLastPushed{};
uint8_t uAmbLiveR,uAmbLiveG,uAmbLiveB,uAmbLiveBri,uAmbLiveMode;
char uAmbActiveScene[64]={};
void vTaskDelay(int){}
bool ultraAmbCmdPower(int,bool){return true;}
bool ultraAmbCmdBrightness(int,int){return true;}
bool ultraAmbCmdEffect(int,int){return true;}
bool ultraAmbCmdSpeed(int,int){return true;}
int nRgb=0;bool ultraAmbCmdRgb(int,int,int,int){return ++nRgb>1;}
'''
for sig in ('static void ultraAmbUpperCopy(', 'static uint8_t ultraAmbResolveProto(', 'static void ultraAmbPushIfChanged('):
 cpp+='\n'+source_block(amb,sig)
cpp+=r'''
static bool canMaintActive=false,canMaintenanceStopped=false;
static int otaSafeRestarts=0,otaEspRestarts=0;
static void restartP4CanSafely(){++otaSafeRestarts;}
struct EspStub{void restart(){++otaEspRestarts;}}ESP;
static void *uAmbTaskHandle=nullptr,*s3xyTaskHandle=nullptr;
static volatile bool uAmbOtaParked=true,s3xyOtaParked=true;
#define canMaintenanceActive() (canMaintActive)
'''+web[web.index('static volatile uint32_t otaLastProgressMs'):web.index('static void httpOtaUpload()')]+r'''
#undef canMaintenanceActive
int main(){
 WebServer srv;webWdgMutex=&canTxBarrierMutex;
 for(unsigned t:{0u,1u,2000u,2001u,UINT32_MAX}){
   tmMs=t;assert(webServerWatchdogMiddleware(srv,during));
   assert(webWdgActiveFd==-1);
 }
 assert(webServerWatchdogMiddleware(srv,stalled));assert(closed==1 && webWdgStallPeakMs==17000);
 assert(resetUltraFeatureKeys() && removed.count("apWiperOff") && removed.count("ambEn") && removed.count("kdOn"));
 assert(!removed.count("rbLog") && !removed.count("ambMac") && !removed.count("pb060"));
 failWrite=true;assert(!resetUltraFeatureKeys());
 assert(!ultraWifiSleepNow() && !uWifiAsleep && uWifiSleepFailed);
 WiFi.disconnect=true;assert(ultraWifiSleepNow() && uWifiAsleep && !uWifiSleepFailed);
 for(const char *name:{"LED DMX 02","LED DMX04","LED DMX-02","LEDCAR_02"})
  assert(ultraAmbResolveProto(0,name)==3);
 assert(ultraAmbResolveProto(0,"LED DMX 01")==2);
 assert(ultraAmbResolveProto(0,"LED BLE")==1);
 assert(ultraAmbResolveProto(1,"LED DMX 04")==1);
 UltraAmbDesired want{true,1,0,99,15,10,90,0,0,"test"};
 ultraAmbPushIfChanged(want);assert(nRgb==1 && !uAmbPushedValid && uAmbLiveR!=99);
 ultraAmbPushIfChanged(want);assert(nRgb==2 && uAmbPushedValid && uAmbLiveR==99);
 ultraAmbPushIfChanged(want);assert(nRgb==2);
 // Verify OTA post-failure 8 s grace auto-reboot and 45 s stall failsafe
 canMaintActive=true;canMaintenanceStopped=true;otaInProgress=false;
 tmMs=10000;otaArmFailReboot();
 tmMs=17999;otaFailsafeRebootTick();assert(otaSafeRestarts==0);
 tmMs=18002;otaFailsafeRebootTick();assert(otaSafeRestarts==1);
 otaFailsafeRebootTick();assert(otaSafeRestarts==1);
 otaInProgress=true;otaLastProgressMs=20000;
 tmMs=64999;otaFailsafeRebootTick();assert(otaEspRestarts==0);
 tmMs=65000;otaFailsafeRebootTick();assert(otaEspRestarts==1);
 canMaintActive=false;otaInProgress=false;
 puts("PASS watchdog rollover, Ultra reset, sleep failures, DMX selection, RGB retry, OTA failsafe reboot");
}
'''
with tempfile.TemporaryDirectory() as tmp:
 src=Path(tmp)/'service.cpp';exe=Path(tmp)/'service'
 src.write_text(cpp)
 subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-fsanitize=undefined','-fno-sanitize-recover=all','-Itests/ultra','-I.',str(src),'-o',str(exe)],cwd=root,check=True)
 subprocess.run([str(exe)],check=True)
