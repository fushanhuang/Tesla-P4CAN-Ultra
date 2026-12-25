"""Offline production adapters. No BLE controller, NVS or CAN device is opened."""
from pathlib import Path
import os,subprocess,tempfile
from test_s3xy_pairing_host import source_block as block
ROOT=Path(__file__).resolve().parents[1]
ble=(ROOT/'s3xy_ble.h').read_text()
amb=(ROOT/'ultra_ambient_ble.h').read_text()
board=(ROOT/'ultra_board_diag.h').read_text()
web=(ROOT/'web_api.h').read_text()

def run(name,code):
 with tempfile.TemporaryDirectory() as tmp:
  src=Path(tmp)/(name+'.cpp')
  src.write_text('#include "Arduino.h"\n'+code)
  out=Path(tmp)/name
  subprocess.run([os.getenv('CXX','c++'),'-std=c++17','-Itests/ultra','-I.','-fsanitize=undefined','-fno-sanitize-recover=all',str(src),'-o',str(out)],cwd=ROOT,check=True)
  subprocess.run([str(out)],check=True)

# The lease protects SDK operations. The button worker must not wait for that lease.
dispatch=block(ble,'static void s3xyActionTask(')
assert 's3xyDispatchActions()' in dispatch and 'P4BleLease' not in dispatch
assert 'P4BleLease' not in block(ble,'static void s3xyDispatchActions(')
assert 'if (!uAmbOwnsHost)' in block(ble,'static void s3xyRuntimeShutdown()')
stream=block(amb,'static void ultraAmbientTask(')
assert stream.index('ultraAmbPushIfChanged(')<stream.index('P4BleLease lease')
assert 'p4BleHasCapacity(uAmbClient)' in stream
run('links',r'''
constexpr unsigned CONFIG_BT_NIMBLE_MAX_CONNECTIONS=3;
static int destroyed=0;
struct BLEClient{
 bool up=false; bool isConnected(){return up;}
 ~BLEClient(){destroyed++;}
};
struct Slot{BLEClient *client;};
Slot s3xyDevices[3]={};
static BLEClient *s3xyProbeClient=nullptr,*p4RetiredClient=nullptr,*s3xyLastCreatedClient=nullptr;
static bool light=false,createOk=false;
bool ultraAmbLinkUp(){return light;}
struct BLEDevice{static BLEClient *createClient(){return createOk?new BLEClient:nullptr;}};
'''+block(ble,'static bool p4BleHasCapacity(')+block(ble,'static BLEClient *p4CreateSharedClient(')+r'''
int main(){
 BLEClient a{true},b{true},c{true};
 s3xyDevices[0].client=&a;s3xyDevices[1].client=&b;
 assert(p4BleHasCapacity());light=true;
 assert(!p4BleHasCapacity() && p4BleHasCapacity(&a));
 a.up=false;assert(p4BleHasCapacity());
 s3xyProbeClient=&c;assert(!p4BleHasCapacity());
 light=false;assert(p4BleHasCapacity());
 p4RetiredClient=s3xyLastCreatedClient=new BLEClient;
 assert(!p4CreateSharedClient() && destroyed==0);
 createOk=true;auto *current=p4CreateSharedClient();
 assert(current && s3xyLastCreatedClient==current && !p4RetiredClient && destroyed==1);
 delete current;
 puts("PASS BLE link limit, released slots, identity probe and retired client lifetime");
}
''')

# Simulated legacy store and a single failure-injectable blob operation.
run('settings',r'''
#include "ultra_ambient_config.h"
#include <algorithm>
#include <cstdlib>
#include <map>
static const char *ULTRA_AMB_NVS_NS="ultra";
constexpr uint8_t UAMB_PROTO_AUTO=0,UAMB_PROTO_DMX_7B=3;
struct UltraStorageGuard{operator bool()const{return true;}};
static bool stored=false,readFault=false;
static UltraAmbientConfig disk{},uAmbConfig{};
static bool uAmbStorageFault=false,uAmbReleased=false,uAmbForceSync=false,uAmbBleDropped=false;
static unsigned uAmbManualPreviewEnd=0,uAmbTrigPreviewEnd=0;
static uint8_t uAmbTrigPreviewR=0,uAmbTrigPreviewG=0,uAmbTrigPreviewB=0;
struct FakeStore {
 bool begin(const char*,bool){return !failOpen;}
 bool isKey(const char*){return stored;}
 bool ok(){return true;}
 void end(){}
 size_t getBytes(const char*,void*p,size_t n){if(readFault||!stored)return 0;memcpy(p,&disk,n);return n;}
 size_t putBytes(const char*,const void*p,size_t n){if(failWrite)return 0;stored=true;memcpy(&disk,p,n);return n;}
 bool getBool(const char* key,bool def){return strcmp(key,"ambEn")==0 ? true:def;}
 uint8_t getUChar(const char*,uint8_t v){return v;}
 uint32_t getUInt(const char*,uint32_t v){return v;}
 String getString(const char* key,String def){return strcmp(key,"ambMac")==0 ? String("00:11:22:33:44:55"):def;}
};
#define Preferences FakeStore
#define CheckedPreferences FakeStore
struct Text : String {
 using String::String;
 Text(const String& s):String(s){}
 void trim(){}bool startsWith(const char*s)const{return find(s)==0;}
 void remove(unsigned i,unsigned n){erase(i,n);}
 int toInt()const{return atoi(c_str());}
};
struct Server {
 std::map<String,String> args;int status;
 bool hasArg(const char* key){return args.count(key)!=0;}
 Text arg(const char* key){return Text(args[key]);}
 void send(int code,const char*,String){status=code;}
}server;
void ultraWifiTouch(){}
bool httpBoolArg(const char*k,bool& v){v=server.arg(k)=="1";return true;}
String ultraAmbientStatsJson(){return {};}
int constrain(int a,int b,int c){return std::min(c,std::max(a,b));}
'''+block(amb,'static bool ultraAmbWriteConfig(')+block(amb,'static void ultraAmbientLoad(')+block(amb,'static bool resetAmbientFeatureConfig(')+
block(web,'static void httpUltraAmbientUpdate(').replace('String hx=', 'Text hx=').replace('String bm=', 'Text bm=').replace('String bn=', 'Text bn=').replace('String("LED")','Text("LED")')+r'''
int main(){
 ultraAmbientLoad();assert(uAmbConfig.enabled && strlen(uAmbConfig.mac)==17);
 server.args={{"power","0"},{"bri","35"},{"color","abcdef"}};
 failWrite=true;httpUltraAmbientUpdate();
 assert(server.status==503 && uAmbStorageFault && !stored && uAmbConfig.bri==70 && uAmbConfig.power);
 failWrite=false;httpUltraAmbientUpdate();
 assert(server.status==200 && !uAmbStorageFault && stored && disk.bri==35 && uAmbConfig.r==0xab);
 uAmbConfig={};ultraAmbientLoad();assert(uAmbConfig.bri==35 && !uAmbConfig.power);
 // Verify independent per-trigger toggle & custom color persistence
 server.args={{"syncAccel","1"},{"syncRegen","0"},{"colAccel","ff0088"},{"colGearR","ff2200"}};
 httpUltraAmbientUpdate();
 assert(server.status==200 && uAmbConfig.syncAccel && !uAmbConfig.syncRegen && uAmbConfig.colAccel[0]==0xff && uAmbConfig.colAccel[1]==0x00 && uAmbConfig.colAccel[2]==0x88 && uAmbTrigPreviewEnd>0);
 uAmbConfig={};ultraAmbientLoad();assert(uAmbConfig.syncAccel && !uAmbConfig.syncRegen && uAmbConfig.colAccel[2]==0x88 && uAmbConfig.colGearR[1]==0x22);
 server.args={{"bri","77"}};readFault=true;httpUltraAmbientUpdate();
 assert(server.status==503 && uAmbStorageFault && uAmbConfig.bri==35);
 readFault=false;assert(resetAmbientFeatureConfig());
 uAmbConfig={};ultraAmbientLoad();assert(!uAmbConfig.enabled && uAmbConfig.bri==70 && strlen(uAmbConfig.mac)==17);
 disk.mode=250;uAmbStorageFault=false;ultraAmbientLoad();assert(uAmbStorageFault && !uAmbConfig.enabled);
 puts("PASS legacy migration, staged settings, write/read faults, reboot and binding-preserving reset");
}
''')
run('admission',r'''
constexpr uint8_t ULTRA_RB_FLAG_PRIME_OK=4,ULTRA_RB_FLAG_PRIME_SECONDS=8,ULTRA_BOARD_LOG_CAP=12;
struct UltraRebootEntry{uint32_t bootSeq=0;uint8_t flags=0;uint16_t bootPrimeMsX10=65535;};
struct UltraRebootLogBlob{uint8_t count=0,head=0;UltraRebootEntry entries[12];};
struct UltraStorageGuard{explicit UltraStorageGuard(int){}operator bool()const{return true;}};
uint32_t uBoardBootSeq=7, uBootPrimeUs=9100000;
bool uBootPrimeRecorded=true, uBoardLogLoaded=true, uBoardLogPersisted=false;
int saves=0;UltraRebootLogBlob uBoardLogCache{};
bool ultraBoardSaveLogToNvs(UltraRebootLogBlob&){++saves;return !failWrite;}
'''+block(board,'static uint16_t ultraBoardUsToTenthsMs(')+block(board,'static void ultraBoardStampAdmission(')+block(board,'static void ultraBoardPatchAdmission(')+r'''
int main(){
 ultraBoardPatchAdmission();assert(!saves);
 uBoardLogCache.count=1;uBoardLogCache.head=1;auto &e=uBoardLogCache.entries[0];
 ultraBoardPatchAdmission();assert(!saves);
 e.bootSeq=7;failWrite=true;ultraBoardPatchAdmission();assert(!uBoardLogPersisted && saves==1);
 failWrite=false;ultraBoardPatchAdmission();assert(uBoardLogPersisted && saves==2 && e.flags==12 && e.bootPrimeMsX10==9);
 ultraBoardPatchAdmission();assert(saves==2);
 puts("PASS delayed boot record, failed commit retry, skip cleared or different boot");
}
''')

# Exercise the real S3XY tear-down with the light as the SDK's last client
# and with a button as the last client. Both ownership orders must survive.
run('shared_host',r'''
constexpr int S3XY_MAX_DEVICES=3,S3XY_MAP_OFF=0,S3XY_DISCONNECT_SETTLE_MS=120,S3XY_LOG_INFO=0;
static int clientsAlive=0,deinitCount=0;
struct BLEClient{
 bool up=true;
 BLEClient(){++clientsAlive;}
 bool isConnected(){return up;}
 void disconnect(){up=false;}
 ~BLEClient(){assert(!up);--clientsAlive;}
};
struct BLEScan{void stop(){}};
struct Slot{
 BLEClient *client=nullptr;
 bool connected=false,subscribed=false,secureOk=false,used=true;
 void *notifyChar=nullptr,*idChar=nullptr;
 int rssi=0,state=0,nextAttemptMs=0;
};
static Slot s3xyDevices[3];
static BLEClient *s3xyLastCreatedClient=nullptr,*s3xyProbeClient=nullptr,*p4RetiredClient=nullptr;
static BLEClient *uAmbClient=nullptr;
static bool uAmbOwnsHost=false,s3xyRuntimeStopping=false,s3xyRuntimeStopRequested=false,s3xyBleInitialized=false;
static void *s3xyTaskHandle=nullptr;
static int uAmbConnState=0;
static bool uAmbForceSync=false;
constexpr int UAMB_WAIT_NET=1;
void ultraAmbDisconnect(){if(uAmbClient)uAmbClient->disconnect();}
void p4BleSecurityShutdown(){}
void s3xyClearTarget(){}
void s3xyClearBatchTargets(){}
void s3xyLogPush(int,const char*){}
void vTaskDelay(unsigned){}
struct BLEDevice{
 static BLEClient *createClient(){return new BLEClient;}
 static BLEScan *getScan(){return nullptr;}
 static void deinit(bool release){assert(!release && !uAmbOwnsHost);++deinitCount;delete s3xyLastCreatedClient;}
};
'''+block(ble,'static BLEClient *p4CreateSharedClient(')+block(amb,'static void ultraAmbBeforeHostStop(')+block(ble,'static void s3xyRuntimeShutdown(')+r'''
int main(){
 for (int i=0;i<100;i++) {
   uAmbOwnsHost=true;s3xyBleInitialized=true;
   if(i%2==0)uAmbClient=p4CreateSharedClient();
   s3xyDevices[0].client=p4CreateSharedClient();
   if(i%2)uAmbClient=p4CreateSharedClient();
   s3xyRuntimeShutdown();
   assert(uAmbClient && uAmbClient->isConnected() && deinitCount==i);
   assert(!s3xyDevices[0].client && !s3xyBleInitialized);
   s3xyBleInitialized=true;
   s3xyDevices[0].client=p4CreateSharedClient();
   assert(clientsAlive==2);
   uAmbOwnsHost=false;s3xyRuntimeShutdown();
   assert(!uAmbClient && !clientsAlive && deinitCount==i+1);
 }
 puts("PASS 100 shared BLE host shutdown/restart cycles with both client creation orders");
}
''')

# Pause between capture and enqueue. Changing the input must not match the
# identical-repeat fast path. A true driver error must consume its brake edge.
adapter=(ROOT/'tests/test_automatic_shift_adapter.cpp').read_text()
adapter=adapter.split(' assert(!duplicateAtUnlock && gearShiftEngine.state.sends')[0]
changed=adapter.replace(' auto copy=gearShiftTemplateObserver.v12;', '''
 auto copy=gearShiftTemplateObserver.v12;
 copy.data[1]=(copy.data[1]+1)&15;
 copy.data[0]=gearshift::v12Checksum(0,copy.data[1]);''')
def run_shift(name,text):
 with tempfile.TemporaryDirectory() as tmp:
  src=Path(tmp)/(name+'.cpp')
  src.write_text(text)
  exe=Path(tmp)/name
  subprocess.run([os.getenv('CXX','c++'),'-std=c++17','-fsanitize=undefined','-fno-sanitize-recover=all','-I.',str(src),'-o',str(exe)],cwd=ROOT,check=True)
  subprocess.run([str(exe)],check=True)
run_shift('different',changed+'''
 assert(!sent && !gearShiftEngine.state.sends && !gearShiftEngine.state.failures);
 assert(gearShiftLastDeny==gearshift::Deny::InputChanged && !barrierHeld);
 puts("PASS changed template rejected before admission, no fictional send");
}
''')
run_shift('failed',adapter.replace('f.brake=0xcf;duplicateAtUnlock=true;', 'f.brake=0xcf;sendResult=-1;duplicateAtUnlock=true;')+'''
 assert(sent==1 && !gearShiftEngine.state.sends && gearShiftEngine.state.failures==1);
 assert(gearShiftLastDeny==gearshift::Deny::TxFailed);
 sendResult=0;
 for(int i=0;i<50;i++)tick(f);
 assert(sent==1 && !gearShiftEngine.state.sends && !barrierHeld);
 puts("PASS failed TX consumes one press, no repeated actuation");
}
''')
