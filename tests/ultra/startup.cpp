#include "Arduino.h"
int p4CanHandles[]={1,1,1},p4CanOnline[]={1,1,1};
uint32_t p4CanTxAccepted[3]={},p4CanTxRejected[3]={},p4CanLastRxMs[3]={};
struct twai_message_t{uint32_t identifier;uint8_t extd,rtr,data_length_code,data[8];};
static twai_message_t lastTwaiTx={};
int twai_transmit_v2(int,twai_message_t* m,int){assert(held);++countTx;if(m)lastTwaiTx=*m;return rc;}
#include "service_settings.h"
static bool ultraFastBootSave(){return true;}
#include "eap_anti_restart.h"
#include "summon_range_unlock.h"
int main(){
 chinaRestoreEnabled=eapNrFrameValid=eapNrEnabled=true;eapNrFrameLen=6;
 gateParked=true;rc=ESP_OK;
 for(int i=0;i<20;i++){tmMs+=50;eapNrTick();}
 assert(!countTx && !uBootPrimeRecorded);
 p4CanLastRxMs[P4_CHASSIS]=tmMs;
 passive=true;eapNrTick();assert(countTx==0);
 passive=false;yl=true;eapNrTick();assert(countTx==0);
 yl=false;eapNrTick();assert(countTx==1 && uBootPrimeRecorded);
 tmMs+=3000;eapNrTick();assert(countTx==1);
 // An isolated last frame cannot authorize a 2.5s tail of transmissions.
 tmMs+=100;p4CanLastRxMs[1]=tmMs;eapNrTick();int before=countTx;
 for(int i=0;i<3000;i++){++tmMs;eapNrTick();}
 assert(countTx==before);
 uint8_t stock[8]={};eapNrObserve331(1,0x331,6,stock,tmMs);
 rc=ESP_ERR_TIMEOUT;before=countTx;
 for(int i=0;i<1000;++i){p4CanLastRxMs[1]=++tmMs;eapNrTick();}
 assert(countTx>before && countTx-before<=20);
 rc=0;tmMs+=6000;before=countTx;
 for(int i=0;i<500;++i){p4CanLastRxMs[1]=++tmMs;eapNrTick();}
 assert(countTx==before);
 eapNrAwaitStock=true;eapNrStockMs=0;eapNrTick();assert(countTx==before);
 p4CanLastRxMs[1]=tmMs; eapNrObserve331(1,0x331,6,stock,tmMs);eapNrTick();assert(countTx==before+1);
 assert(eapNrArmedMs==tmMs);
 eapNrPersisted=true;eapNrSetEnabled(false);stock[1]=2;eapNrObserve331(1,0x331,6,stock,++tmMs);
 assert(!eapNrPersisted);assert(eapNrSetEnabled(true)&&eapNrPersisted);
 // The adapter records each successful receive before the service tick.
 p4CanLastRxMs[1]=tmMs;eapNrTick();
 // Stable 10 Hz chassis traffic must still allow the configured 50 ms cadence.
 before=countTx;
 for(int n=1;n<=100;n++){
   tmMs+=10;
   if(n%10==0)p4CanLastRxMs[1]=tmMs;
   eapNrTick();
 }
 assert(countTx-before==20);
 before=countTx;
 for(int n=1;n<=100;n++) {
   tmMs+=10;
   if(n%10==0)p4CanLastRxMs[1]=tmMs;
   eapNrTick();
 }
 assert(countTx-before==20);
 // Cold-boot blind window must cap at 10 s (never 60 s) when 0x331 was never seen
 eapNrStockMs=0; eapNrArmedMs=tmMs; eapNrWakeConfirmPending=false; eapNrAwaitStock=false;
 tmMs+=10001; p4CanLastRxMs[P4_CHASSIS]=tmMs;
 before=countTx; eapNrTick();
 assert(countTx==before);
 String sleepJson; eapNrStatsAppend(sleepJson);
 assert(sleepJson.find("\"gate\":3")!=String::npos && sleepJson.find("\"gateName\":\"sleep_blocked\"")!=String::npos);
 // After >=6 s sleep gap, a single stray 0x331 frame must NOT trigger continuous 20 Hz replay
 eapNrStockMs=tmMs-10000;
 eapNrObserve331(P4_CHASSIS,0x331,6,stock,tmMs);
 assert(eapNrWakeConfirmPending);
 before=countTx;
 for(int i=0;i<30;i++){tmMs+=30;p4CanLastRxMs[P4_CHASSIS]=tmMs;eapNrTick();}
 assert(countTx==before); // stayed silent on 1-frame sleep check!
 // 2nd stock 0x331 within 2.5 s confirms real wake and resumes replay (gate=1 stock)
 eapNrObserve331(P4_CHASSIS,0x331,6,stock,tmMs);
 assert(!eapNrWakeConfirmPending);
 eapNrTick();
 assert(countTx==before+1);
 String awakeJson; eapNrStatsAppend(awakeJson);
 assert(awakeJson.find("\"gate\":1")!=String::npos && awakeJson.find("\"gateName\":\"stock\"")!=String::npos);
 // Summon Range Unlock (0x309 -> 0x3DB) must work on P4_CHASSIS even if BODY/PARTY are asleep
 p4CanOnline[P4_BODY]=0; p4CanOnline[P4_PARTY]=0; p4CanOnline[P4_CHASSIS]=1;
 assert(sruSetEnabled(true));
 uint8_t car309[8]={0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x01};
 uint8_t phone3db[8]={0xAA,0xBB,0xCC,0xDD,0xEE,0xFF,0x00,0xF0};
 sruObserve(P4_CHASSIS,0x309,8,car309,1,tmMs);
 before=countTx;
 sruObserve(P4_CHASSIS,0x3DB,8,phone3db,1,tmMs);
 assert(countTx==before+1 && lastTwaiTx.identifier==0x3DBu && lastTwaiTx.data[0]==0x11u && lastTwaiTx.data[7]==0xF1u);
 tmMs+=110; sruTick();
 assert(countTx==before+2 && lastTwaiTx.identifier==0x3DBu);
 puts("PASS silent boot, USB passive and YL, live CHASSIS, expired CHASSIS, sleep-wake gate, and partial-wake SRU");
}
