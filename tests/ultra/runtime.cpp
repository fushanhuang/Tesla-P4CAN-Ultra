#include "Arduino.h"
#include "summon_state_pure.h"
#include "runtime_gate_pure.h"
#include "ultra_drive_modes.h"
#include "ultra_away_park.h"
#include "ultra_battery_health.h"
#include "ultra_hud_drag.h"
#include "auto_blinker_pure.h"
constexpr int STALK_IDLE=0; int activeTurn=0;
BlinkerTxRequestStatePure blinkerTxRequestState{};
#include "ultra_strobe.h"
static bool blinkAccept=false;static int blinkCalls=0;
uint32_t blinkLegacyWinkOwner=0;
uint8_t oneShotSource=0;
void blinkerTxCancelLegacyLocked(){oneShotSource=0;}
bool requestBlinkerTx(uint8_t d,uint8_t src,uint32_t token,uint32_t now,bool wink){
 assert(wink);
 ++blinkCalls;
 return blinkAccept&&blinkerTxArmPure(blinkerTxRequestState,d,src,token,now);
}
#include "ultra_wink_wiper.h"
bool sruCarValid=true,sruStockValid=true,sruGoalValid=true;
uint32_t sruCarEpoch=1,sruStockEpoch=1,eapNrStockMs=1;
bool eapNrAwaitStock=false,eapNrWakeConfirmPending=false;
uint32_t eapNrAttemptMs=0,eapNrConsumedRxMs=0;
#include "ultra_recovery.h"
static void sample(bool ready=true,int gear=4,bool parked=false) {
  auto &c=uApStock293[0];c.valid=true;c.dlc=8;c.ms=tmMs;
  uApSlotMs=tmMs;uApSlotType=1;
  uApDasMs=tmMs;uApDasReady=ready;uApDasParked=parked;
  uint8_t g[8]={};g[2]=gear<<5;
  ultraDriveObserve(P4_BODY,0x118,8,g,1,tmMs);
  uint8_t v[8]={0,0x40,0x1f};
  ultraDriveObserve(P4_BODY,0x257,8,v,1,tmMs);
}
int main(){
 String err;
 // 1. 0x39B DAS_status2 must NEVER corrupt 0x399 DAS_status autopark flags
 uint8_t d399[8]={0,0,0,0x01,0,0,0,0}; // ready=1, parked=0, waitBrake=0
 uint8_t d39b[8]={0,0,0,0x06,0,0,0,0}; // unrelated DAS_status2 bits
 ultraAwayParkObserve(P4_CHASSIS,0x399,8,d399,tmMs);
 ultraAwayParkObserve(P4_CHASSIS,0x39B,8,d39b,tmMs);
 assert(uApDasReady && !uApDasParked && !uApDasWaitBrake);

 // 2. Master switch enables seat/belt/door sim immediately (driver can exit before motion)
 sample(false);ultraAwayParkSetEnabled(true);
 assert(uApSimActiveLocked());
 assert(ultraAwayParkBegin(err));
 assert(uApPhase==UAP_ARMED && !countTx);
 // 3. 0x24E is optional (Vision Autopark) & waitBrake does NOT block ready transition; code=12 when stock dir=0
 uApSlotMs=0;uApSlotType=0xFF;uApDasReady=true;uApDasWaitBrake=true;ultraAwayParkTick();
 assert(uApPhase==UAP_BEGIN && uApActiveDir==0);
 // Drive mode interlock while away-park active
 ultraDriveSetModes(1,-1,-1,-1);
 assert(!uSlipStartOn);
 // 4. TX stall triggers FAULT when controller refuses TX
 rc=2;
 for(int i=0;i<50;i++){tmMs+=50;sample();ultraAwayParkTick();}
 assert(uApPhase==UAP_FAULT && uApLastReason==UAP_REASON_TX_STALL);
 assert(!uApSessionTxOk);
 // 5. Healthy TX promotes BEGIN -> PARKING even if DAS_autoparkReady drops 1->0 or gear shifts through N
 rc=0;sample();assert(ultraAwayParkBegin(err));
 assert(uApSessionTxOk>0 && uApPhase==UAP_BEGIN);
 for(int i=0;i<35;i++){tmMs+=50;sample(false,3,false);ultraAwayParkTick();}
 assert(uApPhase==UAP_PARKING && uApSimActiveLocked());
 // 6. Vehicle 0x399 parked=1 requires >=400 ms sustained confirmation (rejects single-frame glitch)
 sample(false,1,true);ultraAwayParkTick();
 assert(uApPhase==UAP_PARKING && uApSimActiveLocked());
 tmMs+=200;sample(false,1,true);ultraAwayParkTick();
 assert(uApPhase==UAP_PARKING && uApSimActiveLocked());
 tmMs+=200;sample(false,1,true);ultraAwayParkTick();
 assert(uApPhase==UAP_DONE && !uApSimActiveLocked() && uApRestoreRemain==3);
 // 7. Abort while BUSY retries until accepted
 ultraAwayParkSetEnabled(true);sample();assert(ultraAwayParkBegin(err));
 assert(uApPhase==UAP_BEGIN);
 int prev=countTx;
 held=true;assert(!ultraAwayParkSetEnabled(false));held=false;
 assert(uApLastErr!=0 && uApPhase==UAP_ABORTING && !uApEnabled);
 tmMs+=50;sample();ultraAwayParkTick();
 assert(uApPhase==UAP_IDLE && countTx==prev+1 && uApLastErr==0);
 // 8. Drive mode & Kickdown checks remain intact
 ultraResetForCanRecovery();
 gateParked=false;ultraDriveSetModes(-1,-1,1,-1);
 assert(!uEspOffOn);
 uKdActive=uKdEnabled=true;uKdPreemptLeft=2;u334TplMs=tmMs;u334TplDlc=8;
 countTx=0;gateAPActive=true;ultraDriveTick();gateAPActive=false;
 gateSummoning=true;tmMs+=25;ultraDriveTick();gateSummoning=false;assert(!countTx);
 uKdActive=true;uKdGear=4;uint8_t g[8]={};g[2]=32;g[4]=255;
 ultraDriveObserve(P4_BODY,0x118,8,g,1,tmMs);assert(!uKdActive&&uKdGear!=4);
 // 9. Aborting a never-launched, timed-out session must not generate 0x293 abort
 ultraResetForCanRecovery();countTx=0;
 sample(false);ultraAwayParkSetEnabled(true);assert(ultraAwayParkBegin(err));
 tmMs+=30001;sample(false);ultraAwayParkTick();assert(uApPhase==UAP_FAULT);
 ultraAwayParkAbort();assert(!countTx);
 ultraResetForCanRecovery();
 yl=true;uint8_t stopped[8]={0,0x40,0x1f};ultraDriveObserve(P4_PARTY,0x257,8,stopped,1,tmMs);
 uint8_t parked[8]={};parked[2]=32;
 ultraDriveObserve(P4_PARTY,0x118,8,parked,1,tmMs);
 assert(uKdGear==1 && ultraDriveSetModes(-1,-1,1,-1));
 uint8_t drive[8]={};drive[2]=128;
 ultraDriveObserve(P4_PARTY,0x118,8,drive,1,tmMs+1);
 assert(uKdGear==4 && !uEspOffOn && !ultraOwnsChassis());
 yl=false;ultraResetForCanRecovery();
 countTx=0;ultraAwayParkSetEnabled(false);countTx=0;
 uApStock102[0].valid=true;uApStock102[0].ms=tmMs-9000;uApStock102[0].dlc=8;
 ultraAwayParkSetEnabled(false);
 for(int i=0;i<5;++i){tmMs+=25;ultraAwayParkTick();}
 assert(countTx==0 && uApRestoreCount==0);
 ultraStrobeSetRunning(true);ultraStrobeTick();assert(!countTx);
 uint8_t stalk[4]={};stalk[0]=leftStalkChecksumPure(stalk,0);
 ultraStrobeObserve(0,0x249,4,stalk,tmMs);ultraStrobeSetRunning(true);ultraStrobeTick();
 assert(countTx==1);tmMs+=350;ultraStrobeTick();assert(countTx==1);
 uint8_t volt[8]={0x40,0x9c,0x9c,0xff},v[8]={0,0,100};
 ultraHudDragObserve(0,0x257,8,v,tmMs);
 ultraBatteryObserve(0,0x132,8,volt,tmMs);
 ultraHudStatsJson();assert(kv["speedOk"]=="1" && kv["powerKw"]=="-4.0");
 tmMs+=60000;ultraHudStatsJson();assert(kv["speedOk"]=="0" && kv["powerOk"]=="0");
 ultraBatteryStatsJson();assert(kv["hvSeen"]=="0");
 for(unsigned nominal:{512u,513u,514u}) {
   ultraResetForCanRecovery();
   uint64_t raw=uint64_t(nominal)|(200ULL<<11)|(200ULL<<22)|(200ULL<<33);
   uint8_t d[8];memcpy(d,&raw,8);
   for(int k=0;k<20;k++){
     tmMs+=100;ultraBatteryObserve(P4_BODY,0x352,8,d,tmMs);
     if(k==0)assert(!uBatt352Seen);
   }
   assert(uBatt352Seen && !uBatt352MuxMode && uBattFullKwhX10==nominal);
 }
 ultraResetForCanRecovery();
 uint64_t legacy=514ULL|(200ULL<<11);
 uint8_t energy[8]={};memcpy(energy,&legacy,8);ultraBatteryObserve(0,0x352,8,energy,tmMs);
 assert(!uBatt352MuxMode);
 legacy=600ULL|(220ULL<<11);memcpy(energy,&legacy,8);ultraBatteryObserve(0,0x352,8,energy,tmMs);
 assert(uBatt352Seen && uBattFullKwhX10==600);
 uint8_t mux0[8]={0,0,0xb8,0xb,0xdc,5};
 ultraBatteryObserve(0,0x352,8,mux0,tmMs);
 assert(uBatt352MuxMode && uBattFullKwhX10==600 && uBattRemKwhX10==300);
 uPbDirty=true;failOpen=true;ultraDragSavePbIfDirty();assert(uPbDirty);
 failOpen=false;failWrite=true;ultraDragSavePbIfDirty();assert(uPbDirty);
 failWrite=false;ultraDragSavePbIfDirty();assert(!uPbDirty);
 auto speed=[](unsigned raw){
   uint8_t f[8]={};f[1]=(raw&15)<<4;f[2]=raw>>4;
   ultraHudDragObserve(0,0x257,8,f,tmMs);
 };
 speed(500);tmMs+=20;speed(525);tmMs+=25000;
 auto stale=ultraDragStatsJson();
 assert(stale.find("\"speedOk\":false")!=String::npos && uDragState==UDRAG_IDLE && !uHudSpeedKphX10);
 speed(1750);assert(!uPb0100Ms);
 uint8_t stock;passive=true;ultraDriveSetModes(-1,-1,-1,1);
 assert(ultraDriveEffectiveModeSnapshot(stock)==stock && stock==255);
 passive=false;ultraDriveSetModes(-1,-1,-1,0);
 speed(500);tmMs+=20;speed(525);
 for(int i=1;i<=20;i++){tmMs+=250;speed(525+62*i);}
 assert(uPb0100Ms==5000 && uPbDirty);
 ultraWinkStart();
 for(int i=0;i<15;++i){ultraWinkTick();if(i<14){assert(uWinkRunning && !uWinkStepIdx);tmMs+=30;}}
 assert(!uWinkRunning && !uWinkStepIdx && blinkCalls==15 && uWinkRejected==1);
 blinkAccept=true;ultraWinkStart();ultraWinkTick();assert(uWinkRunning && uWinkStepIdx==1);
 ultraWinkStop();assert(!blinkerTxRequestState.pendingDir);
 sample();uApEnabled=true;uApPhase=UAP_PARKING;
 uKdPreemptLeft=2;uStrobeRunning=true;uWinkRunning=true;
 const auto previous=uApSession;
 ultraResetForCanRecovery();
 assert(previous!=uApSession && !uApEnabled && !uApStock293[0].valid);
 assert(!uKdPreemptLeft && !uWinkRunning && !uStrobeRunning && !sruStockValid && !uHudSpeedMs);

 // 10. Walk-Away Autopark: Model 3 0x3A1 seed 0x34 + dual-mux + auto-learned seed + CRC rejection + 0x102 full patch
 rc=0; tmMs=50000;
 ultraResetForCanRecovery();
 ultraAwayParkSetEnabled(true);
 // 10a. Real Model 3 0x3A1 capture (seed 0x34, mux0 driver frame d[6]=0xE2, d[7]=0xCB)
 uint8_t m3_3a1_m0[8]={0x08,0x62,0x0B,0x18,0x00,0x28,0xE2,0xCB};
 countTx=0;
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m0,tmMs);
 assert(countTx==1 && lastTxFrame.can_id==0x3A1 && lastTxFrame.bus==P4_BODY);
 assert((lastTxFrame.data[0]&0x80u)!=0u);                // driverPresent=1
 assert((lastTxFrame.data[1]&0x20u)==0u);                // driverIsLeavingAnySpeed=0
 assert((lastTxFrame.data[3]&0xC0u)==0xC0u);             // driverDoorStatus=1, driverBuckleStatus=1
 assert((lastTxFrame.data[3]&0x10u)==0u);                // driverIsLeaving=0
 assert((lastTxFrame.data[4]&0x03u)==0u);                // driverUnbuckled=0
 assert((lastTxFrame.data[6]>>4)==0x0Fu);                // ctr 0xE -> 0xF
 assert(lastTxFrame.data[7]==uApChecksum3a1(lastTxFrame.data,0x34u));
 // 10b. Anti-loop guard: bridged echo of our own TX within <12 ms must be ignored
 tmMs+=3;
 ultraAwayParkObserve(P4_BODY,0x3A1,8,lastTxFrame.data,tmMs);
 assert(countTx==1 && uApStock3a1[P4_BODY].data[3]==0x18u); // stock cache not polluted
 // 10c. Dual-mux 0x3A1 requires >=2 alternating +1/+1 transitions before proven sharedDualMux
 tmMs+=22;
 uint8_t m3_3a1_m1[8]={0xC3,0xFF,0xFF,0xFF,0x3D,0x00,0xF0,0x21};
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m1,tmMs);
 assert(uAp3a1AltHits[P4_BODY]==1 && countTx==1);        // 1st transition not yet proven
 // 10d. 2nd transition (mux1 ctr=F -> mux0 ctr=0) proves sharedDualMux; un-locked driver frame still patched (ctr=1)
 tmMs+=25;
 uint8_t m3_3a1_m0_next[8]={0x08,0x62,0x0B,0x18,0x00,0x28,0x02,0xEB};
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m0_next,tmMs);
 assert(uAp3a1AltHits[P4_BODY]==2 && countTx==2 && (lastTxFrame.data[6]>>4)==0x01u);
 // 10d2. Proven sharedDualMux: mux1 (ctr=1) arriving even <12 ms later is NOT dropped by ctr-echo guard and pre-locks mux0 (ctr=2)
 tmMs+=5;
 uint8_t m3_3a1_m1_2[8]={0xC3,0xFF,0xFF,0xFF,0x3D,0x00,0x10,0x00};
 m3_3a1_m1_2[7]=uApChecksum3a1(m3_3a1_m1_2,0x34u);
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m1_2,tmMs);
 assert(countTx==3 && lastTxFrame.can_id==0x3A1 && (lastTxFrame.data[6]&0x0Fu)==2u);
 assert((lastTxFrame.data[6]>>4)==0x02u);                // pre-locks upcoming mux0 ctr=2
 assert(lastTxFrame.data[7]==uApChecksum3a1(lastTxFrame.data,0x34u));
 // 10d3. Real mux0 arrives 25 ms later with ctr=2 -> already pre-locked, skips duplicate TX!
 tmMs+=25;
 uint8_t m3_3a1_m0_pre[8]={0x08,0x62,0x0B,0x18,0x00,0x28,0x22,0x00};
 m3_3a1_m0_pre[7]=uApChecksum3a1(m3_3a1_m0_pre,0x34u);
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m0_pre,tmMs);
 assert(countTx==3);
 // 10e. Auto-learning arbitrary additive seed (0x5B) on CHASSIS takes 2 frames with advancing counter
 uint8_t custom1[8]={0x80,0x00,0x00,0xC0,0x00,0x28,0x12,0x00};
 custom1[7]=uApChecksum3a1(custom1,0x5Bu);
 ultraAwayParkObserve(P4_CHASSIS,0x3A1,8,custom1,tmMs);
 assert(countTx==3 && !uApSeed3a1[P4_CHASSIS].locked);
 tmMs+=50;
 uint8_t custom2[8]={0x80,0x00,0x00,0xC0,0x00,0x28,0x22,0x00}; // seated & closed -> single-mux pre-lock still sends ctr+1!
 custom2[7]=uApChecksum3a1(custom2,0x5Bu);
 ultraAwayParkObserve(P4_CHASSIS,0x3A1,8,custom2,tmMs);
 assert(uApSeed3a1[P4_CHASSIS].locked && uApSeed3a1[P4_CHASSIS].seed==0x5Bu);
 assert(countTx==4 && (lastTxFrame.data[6]>>4)==3u && lastTxFrame.data[7]==uApChecksum3a1(lastTxFrame.data,0x5Bu));
 // 10f. Non-additive/CRC frame on PARTY never locks a false seed
 uint8_t crc1[8]={0x00,0x00,0x00,0x00,0x00,0x28,0x12,0x77};
 uint8_t crc2[8]={0x00,0x00,0x00,0x00,0x00,0x28,0x22,0x99};
 ultraAwayParkObserve(P4_PARTY,0x3A1,8,crc1,tmMs);
 tmMs+=50;
 ultraAwayParkObserve(P4_PARTY,0x3A1,8,crc2,tmMs);
 assert(!uApSeed3a1[P4_PARTY].locked && countTx==4);
 // 10g. 0x102 learns closed frontLatchSwitch=1, then clears open/intSwitch/handle/relActuator & keeps rear door
 uint8_t d102_closed[8]={0x22,0x01,0x00,0x00,0x00,0x00,0x00,0x00};
 ultraAwayParkObserve(P4_BODY,0x102,8,d102_closed,tmMs);
 assert(uApClosedLatchSwKnown && uApClosedLatchSwVal && countTx==4);
 tmMs+=50;
 uint8_t d102_open[8]={0x51,0x14,0x00,0x80,0x00,0x00,0x00,0x40}; // rear=5, front=1 OPEN, latchSw=0, handle+rel+intSw+persist=1
 ultraAwayParkObserve(P4_BODY,0x102,8,d102_open,tmMs);
 assert(countTx==5 && lastTxFrame.can_id==0x102);
 assert(lastTxFrame.data[0]==0x52u); // rear=5 preserved, front=2 CLOSED
 assert(lastTxFrame.data[1]==0x01u); // learned closed latchSw=1 restored, handle/rel cleared
 assert((lastTxFrame.data[3]&0x80u)==0u && (lastTxFrame.data[7]&0x40u)==0u);
 // 10h. 0x30A pre-locks ctr+1 even while already seated & buckled
 uint8_t d30a[4]={0x09,0x00,0x40,0x00}; // occupied=1, buckled=1, ctr=4
 d30a[3]=uApChecksum30a(d30a,4,0x0Du);
 ultraAwayParkObserve(P4_PARTY,0x30A,4,d30a,tmMs);
 assert(countTx==6 && lastTxFrame.can_id==0x30A && (lastTxFrame.data[2]>>4)==5u);
 assert(lastTxFrame.data[3]==uApChecksum30a(lastTxFrame.data,4,0x0Du));
 // 10i. Proven dual-mux 0x3A1 with closed door waits cleanly for mux1 (zero mux1 collision)
 tmMs+=50;
 uint8_t m3_3a1_m0_closed[8]={0x88,0x02,0x0B,0xC0,0x00,0x28,0x40,0x00}; // lo=0, bit0=0 (mux0), closed & seated
 m3_3a1_m0_closed[7]=uApChecksum3a1(m3_3a1_m0_closed,0x34u);
 assert(uApIs3a1DriverFrame(m3_3a1_m0_closed,8));
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m0_closed,tmMs);
 assert(countTx==6); // dual-mux closed frame did not collide with upcoming mux1!
 tmMs+=25;
 uint8_t m3_3a1_m1_b[8]={0xC3,0xFF,0xFF,0xFF,0x3D,0x00,0x50,0x00};
 m3_3a1_m1_b[7]=uApChecksum3a1(m3_3a1_m1_b,0x34u);
 ultraAwayParkObserve(P4_BODY,0x3A1,8,m3_3a1_m1_b,tmMs);
 assert(countTx==7 && (lastTxFrame.data[6]>>4)==6u && lastTxFrame.data[7]==uApChecksum3a1(lastTxFrame.data,0x34u));
 // 10j. Restore pass advances from lastTxCtr (6 -> 7) on Pass 1 using learned seed 0x34
 ultraAwayParkSetEnabled(false);
 countTx=0;
 tmMs+=20;
 ultraAwayParkTick();
 assert(countTx>0 && uApRestoreCount==1);
 // Verify 0x3A1 restore on P4_BODY used ctr = lastTxCtr + 1 = 7 and seed 0x34
 ultraAwayParkStatsJson();
 assert(kv["seed3a1"]=="52" && kv["dual3a1"]=="1" && kv["shared3a1"]=="1" && kv["bus3a1"]=="3");
 // 10k. Seed re-lock after >2 s pause with new arbitrary seed (0x77)
 tmMs+=3000;
 uint8_t re1[8]={0x80,0x00,0x00,0xC0,0x00,0x28,0x12,0x00};
 re1[7]=uApChecksum3a1(re1,0x77u);
 ultraAwayParkObserve(P4_CHASSIS,0x3A1,8,re1,tmMs);
 assert(uApSeed3a1[P4_CHASSIS].seed==0x5Bu); // 1 frame not enough to overwrite locked seed
 tmMs+=50;
 uint8_t re2[8]={0x80,0x00,0x00,0xC0,0x00,0x28,0x22,0x00};
 re2[7]=uApChecksum3a1(re2,0x77u);
 ultraAwayParkObserve(P4_CHASSIS,0x3A1,8,re2,tmMs);
 assert(uApSeed3a1[P4_CHASSIS].seed==0x77u); // 2 consecutive advancing frames re-locked cleanly!
 // 10l. 0x293 periodic resend advances rolling counter sequentially (never freezes at stockCtr+1)
 ultraResetForCanRecovery();
 tmMs=90000; countTx=0;
 sample(true,4,false);
 uApStock293[0].data[6]=0x30u; // stock ctr=3
 ultraAwayParkSetEnabled(true);
 assert(ultraAwayParkBegin(err));
 assert(countTx==1 && lastTxFrame.can_id==0x293 && (lastTxFrame.data[6]>>4)==4u);
 tmMs+=55; sample(true,4,false); uApStock293[0].data[6]=0x30u; ultraAwayParkTick();
 assert(countTx==2 && lastTxFrame.can_id==0x293 && (lastTxFrame.data[6]>>4)==5u);
 tmMs+=55; sample(true,4,false); uApStock293[0].data[6]=0x30u; ultraAwayParkTick();
 assert(countTx==3 && lastTxFrame.can_id==0x293 && (lastTxFrame.data[6]>>4)==6u);
 // 10m. Counterless 0x3C2 fires exactly 1 mid-period reinforcement at +15 ms, never twice
 ultraResetForCanRecovery();
 tmMs=120000; countTx=0;
 ultraAwayParkSetEnabled(true);
 uint8_t d3c2_off[8]={0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}; // mux0, unbuckled & unoccupied
 ultraAwayParkObserve(P4_BODY,0x3C2,8,d3c2_off,tmMs);
 assert(countTx==1 && lastTxFrame.can_id==0x3C2 && (lastTxFrame.data[6]&0x0Fu)==0x0Au);
 tmMs+=10; ultraAwayParkTick();
 assert(countTx==1); // <15 ms: not yet reinforced
 tmMs+=6; ultraAwayParkTick();
 assert(countTx==2 && lastTxFrame.can_id==0x3C2 && (lastTxFrame.data[6]&0x0Fu)==0x0Au);
 tmMs+=10; ultraAwayParkTick();
 assert(countTx==2); // already reinforced once for this stock frame -> no duplicate!
 // 10n. Vehicle motion keeps 120 s idle auto-disarm alive; stopping allows normal 120 s auto-disarm
 ultraResetForCanRecovery();
 tmMs=200000;
 ultraAwayParkSetEnabled(true);
 uint8_t vMove[8]={0,0xE0,0x25,0,0,0,0,0}; // raw ~606 -> ~8.5 kph -> uKdMoving=true
 ultraDriveObserve(P4_BODY,0x257,8,vMove,1,tmMs);
 assert(uKdMoving);
 tmMs+=70000; ultraAwayParkTick();
 assert(uApEnabled);
 tmMs+=70000; ultraAwayParkTick();
 assert(uApEnabled); // 140 s elapsed while moving -> still alive!
 uint8_t vStop[8]={0,0x40,0x1F,0,0,0,0,0}; // raw 500 -> 0 kph -> uKdMoving=false
 ultraDriveObserve(P4_BODY,0x257,8,vStop,1,tmMs);
 assert(!uKdMoving);
 tmMs+=120001; ultraAwayParkTick();
 assert(!uApEnabled); // 120 s idle after stop -> auto-disarms cleanly!

 // 11. Issue #10: Torque Nag Killer pauses during active ALC (9/10) + 1500 ms settle cooldown
 assert(!nagAlcInProgressPure(false, 9u));
 assert(!nagAlcInProgressPure(true, 8u));
 assert(nagAlcInProgressPure(true, 9u));
 assert(nagAlcInProgressPure(true, 10u));
 assert(!nagLaneChangeBlocksPure(true, 8u, 0u, 5000u));
 assert(nagLaneChangeBlocksPure(true, 9u, 0u, 5000u));
 assert(nagLaneChangeBlocksPure(true, 10u, 0u, 5000u));
 assert(nagLaneChangeBlocksPure(true, 8u, 5000u, 6499u));  // within 1500 ms settle
 assert(!nagLaneChangeBlocksPure(true, 8u, 5000u, 6500u)); // resumed after 1500 ms settle

 // 12. Issue #8A: Wink 6-step sequence compensates beat 0->1, holds final flash +150 ms,
 //     retries transient busy, and ALWAYS sends final cancel even when 0x3F5 is stale/dark!
 ultraResetForCanRecovery();
 tmMs=300000; blinkAccept=true; blinkCalls=0; uWinkCycles=3; uWinkStepMs=650;
 uHudTurnMs=0; uHudTurnDir=0; // stale 0x3F5 (Model YL worst-case)
 ultraWinkStart();
 ultraWinkTick(); // step 0 (LEFT) -> next at +530 ms (650 - 120)
 assert(uWinkRunning && uWinkStepIdx==1 && uWinkNextMs==tmMs+530u && blinkCalls==1);
 blinkerTxRequestState.pendingDir=0; // simulate stock 0x249 consumed step 0
 tmMs+=530; ultraWinkTick(); // step 1 (RIGHT) -> next at +650 ms
 assert(uWinkRunning && uWinkStepIdx==2 && uWinkNextMs==tmMs+650u && blinkCalls==2);
 blinkerTxRequestState.pendingDir=0;
 // Simulate transient busy on step 2 -> retries cleanly after 30 ms without aborting!
 blinkAccept=false; tmMs+=650; ultraWinkTick();
 assert(uWinkRunning && uWinkStepIdx==2 && uWinkNextMs==tmMs+30u);
 blinkAccept=true; tmMs+=30; ultraWinkTick();
 assert(uWinkRunning && uWinkStepIdx==3);
 blinkerTxRequestState.pendingDir=0;
 tmMs+=650; ultraWinkTick(); assert(uWinkStepIdx==4); blinkerTxRequestState.pendingDir=0;
 tmMs+=650; ultraWinkTick(); assert(uWinkStepIdx==5); blinkerTxRequestState.pendingDir=0;
 tmMs+=650; ultraWinkTick(); // final flash (step 5, RIGHT) -> cancel scheduled at +800 ms (650+150)!
 assert(uWinkRunning && uWinkStepIdx==6 && uWinkNextMs==tmMs+800u && uWinkLastDir==2u);
 blinkerTxRequestState.pendingDir=0;
 // Even with stale/dark 0x3F5, cancel step MUST fire dir=2 and stop cleanly!
 const int beforeCancel=blinkCalls;
 tmMs+=800; ultraWinkTick();
 assert(!uWinkRunning && blinkCalls==beforeCancel+1 && blinkerTxRequestState.pendingDir==2u);
 // If driver activated hazards (live==3) on fresh 0x3F5, cancel yields cleanly
 ultraResetForCanRecovery();
 tmMs=320000; uWinkCycles=1; uWinkStepMs=650; blinkAccept=true; blinkCalls=0;
 ultraWinkStart();
 ultraWinkTick(); blinkerTxRequestState.pendingDir=0; tmMs+=530;
 ultraWinkTick(); blinkerTxRequestState.pendingDir=0; tmMs+=800;
 uHudTurnDir=3u; uHudTurnMs=tmMs;
 const int beforeHazardCancel=blinkCalls;
 ultraWinkTick();
 assert(!uWinkRunning && blinkCalls==beforeHazardCancel);

 // 13. Issue #8B: High-Beam Strobe dual-path (0x249 counter advance + mutex retry + release,
 //     AND 0x3C2 MUX 1 steering-wheel high-beam for Model YL / Juniper / Highland)
 ultraResetForCanRecovery();
 yl=false; activeVehicleProfile=5; rc=0; tmMs=400000; countTx=0;
 uint8_t s249[4]={0x00,0x05,0x00,0x00}; // ctr=5, idle
 s249[0]=leftStalkChecksumPure(s249,5);
 ultraStrobeObserve(P4_BODY,0x249,4,s249,tmMs);
 ultraStrobeSetRunning(true);
 // 13a. Mutex busy on edge does NOT drop the edge; retries on next tick
 held=true; ultraStrobeTick(); assert(countTx==0); held=false;
 ultraStrobeTick();
 assert(countTx==1 && lastTxFrame.can_id==0x249 && ((lastTxFrame.data[1]>>4)&3u)==1u && (lastTxFrame.data[1]&0x0Fu)==6u);
 // 13b. Next half-cycle edge without new stock RX advances counter 6 -> 7 (zero duplicate ctr!)
 tmMs+=115; ultraStrobeTick();
 assert(countTx==2 && lastTxFrame.can_id==0x249 && ((lastTxFrame.data[1]>>4)&3u)==0u && (lastTxFrame.data[1]&0x0Fu)==7u);
 // 13c. Stopping during ON half-cycle emits 1 clean OFF release frame
 tmMs+=115; ultraStrobeObserve(P4_BODY,0x249,4,s249,tmMs); ultraStrobeTick(); // back to ON
 assert(countTx==3 && ((lastTxFrame.data[1]>>4)&3u)==1u);
 ultraStrobeSetRunning(false); ultraStrobeTick();
 assert(countTx==4 && ((lastTxFrame.data[1]>>4)&3u)==0u);
 // 13d. Model YL: 0x3C2 MUX 1 steering-wheel high-beam preferred even when 0x249 turn stalk exists!
 ultraResetForCanRecovery();
 yl=true; activeVehicleProfile=1; rc=0; tmMs=500000; countTx=0; uStrobeAuth=true; uStrobeMode=0; uStrobeSec=0;
 ultraStrobeObserve(P4_BODY,0x249,4,s249,tmMs); // YL has turn-only 0x249
 uint8_t s3c2Idle[8]={0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x80}; // mux1, hb=0, opaque d7=0x80
 uint8_t s3c2Press[8]={0x01,0x00,0x00,0x00,0x00,0x80,0x00,0x80}; // mux1, hb=0b10 (0x80)
 ultraStrobeObserve(P4_BODY,0x3C2,8,s3c2Idle,tmMs);
 // Web UI manual start on YL selects 0x3C2 MUX 1 (not 0x249!) and preserves byte 7
 ultraStrobeSetRunning(true); ultraStrobeTick();
 assert(countTx==1 && lastTxFrame.can_id==0x3C2 && lastTxFrame.can_dlc==8);
 assert((lastTxFrame.data[5]&0xC0u)==0x80u && lastTxFrame.data[7]==0x80u);
 ultraStrobeSetRunning(false); ultraStrobeTick();
 assert(countTx==2 && lastTxFrame.can_id==0x3C2 && (lastTxFrame.data[5]&0xC0u)==0x00u);
 // 13e. Short + Long press on 0x3C2 MUX 1 triggers hold-to-run strobe and stops cleanly on release!
 tmMs+=100; ultraStrobeObserve(P4_BODY,0x3C2,8,s3c2Press,tmMs);
 tmMs+=150; ultraStrobeObserve(P4_BODY,0x3C2,8,s3c2Idle,tmMs); // short press 150 ms
 assert(uStrobeWaitLong && !uStrobeRunning);
 tmMs+=200; ultraStrobeObserve(P4_BODY,0x3C2,8,s3c2Press,tmMs); // long press down
 tmMs+=300; ultraStrobeObserve(P4_BODY,0x3C2,8,s3c2Press,tmMs); // held >=280 ms -> fires!
 assert(uStrobeRunning && uStrobePath3c2 && uStrobeHoldToRun);
 ultraStrobeTick();
 assert(countTx==3 && lastTxFrame.can_id==0x3C2 && (lastTxFrame.data[5]&0xC0u)==0x80u);
 // Release stops hold-to-run immediately and emits OFF release frame
 tmMs+=50; ultraStrobeObserve(P4_BODY,0x3C2,8,s3c2Idle,tmMs);
 assert(!uStrobeRunning);
 ultraStrobeTick();
 assert(countTx==4 && lastTxFrame.can_id==0x3C2 && (lastTxFrame.data[5]&0xC0u)==0x00u);
 yl=false; activeVehicleProfile=5;

 puts("PASS park, drive, recovery, stale HUD, energy, Drag PB, wink timing/cancel, strobe 0x249+0x3C2, ALC nag gate, and away-park");
}
