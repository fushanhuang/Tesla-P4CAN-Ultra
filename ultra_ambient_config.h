#pragma once
#include <stdint.h>
#include <string.h>

// Legacy v1 NVS layout (69 bytes, key "ambCfg1") retained strictly for seamless OTA migration.
struct UltraAmbientConfigV1 {
  uint8_t version=1, enabled=0, power=1, protoCfg=0, mode=0;
  uint8_t r=0x0e, g=0xa5, b=0xe9, bri=70, effect=0x89, speed=50;
  uint8_t syncAp=1, syncKd=1, syncTurn=1, syncGear=1, syncSleep=1, addrType=0;
  char mac[20]={}, name[32]={};

  bool valid() const {
    return version==1 && enabled<=1 && power<=1 && protoCfg<=3 && mode<=1 &&
        bri<=100 && effect>=0x80 && effect<=0x9f && speed<=100 &&
        syncAp<=1 && syncKd<=1 && syncTurn<=1 && syncGear<=1 && syncSleep<=1 &&
        addrType<=1 && !mac[sizeof(mac)-1] && !name[sizeof(name)-1];
  }
};
static_assert(sizeof(UltraAmbientConfigV1)==69,"Ambient v1 storage layout changed");

// Single NVS value (v2, 97 bytes, key "ambCfg2"). All fields are bytes so the on-disk
// format has no ABI-dependent alignment. Legacy v1 & individual keys auto-migrate on boot.
struct UltraAmbientConfig {
  uint8_t version=2, enabled=0, power=1, protoCfg=0, mode=0;
  uint8_t r=0x0e, g=0xa5, b=0xe9, bri=70, effect=0x89, speed=50;
  // 9 independent CAN sync toggles
  uint8_t syncAp=1, syncNoa=1, syncAccel=1, syncRegen=1;
  uint8_t syncTurn=1, syncWink=1, syncGearP=1, syncGearR=1, syncSleep=1;
  // 8 independent trigger RGB colors
  uint8_t colAp[3]    = {0x00, 0xA8, 0xFF}; // AP 冰蓝
  uint8_t colNoa[3]   = {0x00, 0xF5, 0xD4}; // NOA 科技青
  uint8_t colAccel[3] = {0xFF, 0x10, 0x00}; // 地板电 / 急加速 战斗红
  uint8_t colRegen[3] = {0x00, 0xE6, 0x76}; // 强动能回收 翡翠绿
  uint8_t colTurn[3]  = {0x10, 0xFF, 0x40}; // 转向灯 / 双闪 闪绿
  uint8_t colWink[3]  = {0x10, 0xFF, 0x40}; // 眨眼致谢 闪绿
  uint8_t colGearP[3] = {0xFF, 0xD2, 0x9A}; // P 挡迎宾 暖白
  uint8_t colGearR[3] = {0xFF, 0x55, 0x00}; // R 挡倒车 警戒橙
  uint8_t addrType=0;
  char mac[20]={}, name[32]={};

  bool valid() const {
    return version==2 && enabled<=1 && power<=1 && protoCfg<=3 && mode<=1 &&
        bri<=100 && effect>=0x80 && effect<=0x9f && speed<=100 &&
        syncAp<=1 && syncNoa<=1 && syncAccel<=1 && syncRegen<=1 &&
        syncTurn<=1 && syncWink<=1 && syncGearP<=1 && syncGearR<=1 && syncSleep<=1 &&
        addrType<=1 && !mac[sizeof(mac)-1] && !name[sizeof(name)-1];
  }
  void resetSyncColors() {
    colAp[0]=0x00;    colAp[1]=0xA8;    colAp[2]=0xFF;
    colNoa[0]=0x00;   colNoa[1]=0xF5;   colNoa[2]=0xD4;
    colAccel[0]=0xFF; colAccel[1]=0x10; colAccel[2]=0x00;
    colRegen[0]=0x00; colRegen[1]=0xE6; colRegen[2]=0x76;
    colTurn[0]=0x10;  colTurn[1]=0xFF;  colTurn[2]=0x40;
    colWink[0]=0x10;  colWink[1]=0xFF;  colWink[2]=0x40;
    colGearP[0]=0xFF; colGearP[1]=0xD2; colGearP[2]=0x9A;
    colGearR[0]=0xFF; colGearR[1]=0x55; colGearR[2]=0x00;
  }
  static UltraAmbientConfig fromV1(const UltraAmbientConfigV1 &v1) {
    UltraAmbientConfig c{};
    c.enabled   = v1.enabled;
    c.power     = v1.power;
    c.protoCfg  = v1.protoCfg;
    c.mode      = v1.mode;
    c.r         = v1.r; c.g = v1.g; c.b = v1.b;
    c.bri       = v1.bri;
    c.effect    = v1.effect;
    c.speed     = v1.speed;
    c.syncAp    = v1.syncAp;
    c.syncNoa   = v1.syncAp;
    c.syncAccel = v1.syncKd;
    c.syncRegen = v1.syncKd;
    c.syncTurn  = v1.syncTurn;
    c.syncWink  = v1.syncTurn;
    c.syncGearP = v1.syncGear;
    c.syncGearR = v1.syncGear;
    c.syncSleep = v1.syncSleep;
    c.addrType  = v1.addrType;
    memcpy(c.mac, v1.mac, sizeof(c.mac));
    memcpy(c.name, v1.name, sizeof(c.name));
    return c;
  }
  UltraAmbientConfig resetFeatures() const {
    UltraAmbientConfig defaults{};
    memcpy(defaults.mac, mac, sizeof(mac));
    memcpy(defaults.name, name, sizeof(name));
    defaults.addrType = addrType;
    return defaults;
  }
};
static_assert(sizeof(UltraAmbientConfig)==97,"Ambient v2 storage format changed");

template<class Store>
static bool ultraAmbientCommit(Store &s,const UltraAmbientConfig &next) {
  if (!next.valid()) return false;
  constexpr const char *key="ambCfg2";
  if (s.putBytes(key,&next,sizeof(next))!=sizeof(next)) return false;
  UltraAmbientConfig check{};
  return s.getBytes(key,&check,sizeof(check))==sizeof(check) &&
      memcmp(&check,&next,sizeof(check))==0;
}
