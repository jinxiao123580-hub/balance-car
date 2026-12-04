
#include "param_store.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>

using namespace ParamStore;

// 模拟 NOR flash：只能把 1 写成 0，擦除恢复成 0xFFFFFFFF
struct FakePort : public FlashPort {
    std::vector<uint8_t> mem;
    uint32_t bytesPerSector;
    uint32_t sectors;
    uint32_t eraseCount = 0;

    FakePort(uint32_t sectorBytes, uint32_t count)
        : mem(static_cast<size_t>(sectorBytes) * count, 0xFF),
          bytesPerSector(sectorBytes), sectors(count) {}

    uint32_t sectorSizeBytes() const override { return bytesPerSector; }
    uint32_t sectorCount() const override { return sectors; }

    const uint32_t* readWords(uint32_t sector) const override {
        return reinterpret_cast<const uint32_t*>(mem.data() + sector * bytesPerSector);
    }
    uint32_t* raw(uint32_t sector) {
        return reinterpret_cast<uint32_t*>(mem.data() + sector * bytesPerSector);
    }
    bool eraseSector(uint32_t sector) override {
        eraseCount++;
        std::memset(mem.data() + sector * bytesPerSector, 0xFF, bytesPerSector);
        return true;
    }
    bool programWord(uint32_t sector, uint32_t wordIndex, uint32_t value) override {
        uint32_t* w = raw(sector);
        if (wordIndex * 4u >= bytesPerSector) return false;
        w[wordIndex] &= value;          // NOR：1 才能写成 0
        return true;
    }
};

static void fill(float* v, float base) {
    for (uint8_t i = 0; i < PARAM_COUNT; ++i) v[i] = base + i * 0.5f;
}


int main() {
  Store store; FakePort port(sizeof(Record)*2,2);
  float values[PARAM_COUNT]={}, loaded[PARAM_COUNT]={};
  fill(values,0);
  auto sc=store.scan(port,loaded); bool erased=false,deferred=false;
  assert(!sc.found);
  assert(!store.save(port,values,sc,erased,false,deferred));
  assert(deferred && !erased && port.eraseCount==0);
  assert(store.save(port,values,sc,erased,true,deferred));
  assert(erased && !deferred && sc.seq==1 && port.eraseCount==1);
  values[0]=1;
  assert(store.save(port,values,sc,erased,false,deferred));
  assert(!erased && !deferred && sc.seq==2);
  values[0]=2;
  assert(!store.save(port,values,sc,erased,false,deferred));
  assert(deferred && port.eraseCount==1 && sc.seq==2);
  assert(store.save(port,values,sc,erased,true,deferred));
  assert(erased && sc.seq==3 && sc.sector==1 && port.eraseCount==2);
  auto boot=store.scan(port,loaded);
  assert(boot.seq==3 && loaded[0]==2);
  port.raw(boot.sector)[RECORD_WORDS-1]^=1;
  auto fallback=store.scan(port,loaded);
  assert(fallback.seq==2 && loaded[0]==1);
  std::puts("PASS current parameter API: erase deferral, append, rollover, boot, CRC fallback");
}
