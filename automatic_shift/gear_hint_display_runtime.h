#pragma once
#include "gear_hint_display_pure.h"
#include "gear_hint_v12_raw_pure.h"
#include "gear_hint_v12_live_pure.h"
#include "gear_shift_pure.h"

#define P4CAN_GEAR_HINT_DISPLAY 1
static gearhint::DisplayHintObserver gearHintDisplayObserver;
static gearhint::DisplayHintObserver gearHintPrearmVisionObserver = [] {
  gearhint::DisplayHintObserver observer;
  observer.brakeGated = false;
  return observer;
}();
static uint32_t gearHintRevision=0;
static portMUX_TYPE gearHintDisplayMux = portMUX_INITIALIZER_UNLOCKED;
static gearhintv12::RawObserver gearHintV12RawObserver;
static gearhintv12live::Observer gearHintV12LiveObserver;
static gearshift::TemplateObserver gearShiftTemplateObserver;

// Physical identities are fixed: BODY=0, CHASSIS=1, PARTY=2. This observer is
// independent of the feature A/B routes. It never modifies a receive buffer.
static inline void gearHintDisplayObserveRaw(uint8_t bus, uint32_t id,
    uint8_t dlc, bool extended, bool remote, const uint8_t *data) {
  const bool legacy = (bus == 1 && (id == 0x118 || id == 0x145)) ||
      (bus == 2 && (id == 0x255 || id == 0x12B));
  const bool v12 = gearhintv12::accepts(bus, id);
  const bool shiftTemplate = bus == 0 && (id == 0x229 || id == 0x678);
  if (!legacy && !v12 && !shiftTemplate) return;
  const uint32_t now = static_cast<uint32_t>(millis());
  portENTER_CRITICAL(&gearHintDisplayMux);
  // A byte-identical repeat of an already qualified shift template does not
  // change the candidate. Other publications, including malformed input,
  // still invalidate an outstanding decision.
  bool duplicate=false;
  if (shiftTemplate && !legacy && !v12 && !extended && !remote && data && dlc<=8) {
    const auto &last=id==0x229 ? gearShiftTemplateObserver.v12 : gearShiftTemplateObserver.v13V14;
    duplicate=gearshift::templateReady(last,now) && last.dlc==dlc && memcmp(last.data,data,dlc)==0;
  }
  if (!duplicate) __atomic_add_fetch(&gearHintRevision,1u,__ATOMIC_RELEASE);
  if (legacy) {
    gearHintDisplayObserver.observe(bus, id, dlc, extended, remote, data, now);
    gearHintPrearmVisionObserver.observe(bus, id, dlc, extended, remote, data, now);
  }
  if (v12) gearHintV12RawObserver.observe(bus, id, dlc, extended, remote, data, now);
  if (v12) gearHintV12LiveObserver.observe(bus, id, dlc, extended, remote, data, now);
  if (shiftTemplate) gearShiftTemplateObserver.observe(bus, id, dlc, extended, remote, data, now);
  portEXIT_CRITICAL(&gearHintDisplayMux);
}

static inline void gearHintDisplayInvalidateBus(uint8_t bus) {
  if (bus >= gearhintv12::kBusCount) return;
  portENTER_CRITICAL(&gearHintDisplayMux);
  __atomic_add_fetch(&gearHintRevision,1u,__ATOMIC_RELEASE);
  if (bus == 1 || bus == 2) {
    gearHintDisplayObserver = {};
    gearHintPrearmVisionObserver = {};
    gearHintPrearmVisionObserver.brakeGated = false;
  }
  if (bus == 0) gearShiftTemplateObserver.reset();
  gearHintV12RawObserver.reset();
  gearHintV12LiveObserver.reset();
  portEXIT_CRITICAL(&gearHintDisplayMux);
}
