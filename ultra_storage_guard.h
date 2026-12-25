#pragma once
// Serialize configuration publication, boot-record amendments and maintenance.
// Never wait on storage while holding an ISR spinlock.
class UltraStorageGuard {
  SemaphoreHandle_t held=nullptr;
public:
  explicit UltraStorageGuard(TickType_t wait=pdMS_TO_TICKS(500)) {
    static SemaphoreHandle_t mutex=xSemaphoreCreateMutex();
    if (mutex && xSemaphoreTake(mutex,wait)==pdTRUE) held=mutex;
  }
  explicit operator bool() const { return held!=nullptr; }
  ~UltraStorageGuard(){ if (held) xSemaphoreGive(held); }
  UltraStorageGuard(const UltraStorageGuard&)=delete;
  UltraStorageGuard& operator=(const UltraStorageGuard&)=delete;
};
