// The storage harness's control panel over the host shims: the clock, the
// sensors Store samples, simulated resets and power cuts, and the emulated
// flash itself. Only test/littlefs/store_harness.cpp includes this.
#pragma once
#include <csetjmp>
#include <cstdint>
#include <string>
#include <vector>

extern "C" {
#include "lfs.h"
}

namespace shim {

// The board's spiffs partition (partitions_wifi16.csv: 0xE0000 bytes) in
// esp_littlefs's 4 KB blocks.
constexpr uint32_t kBlockSize  = 4096;
constexpr uint32_t kBlockCount = 0xE0000 / kBlockSize;   // 224

void eraseFlash();                      // every block back to 0xFF (an unformatted part)
void formatFlash();                     // eraseFlash + lfs_format, as LittleFS.begin(true) would
// A reset: littlefs's RAM state is gone, open files are abandoned (never
// closed), flash keeps exactly what was programmed. Rebuilding the Store
// object is the harness's job.
void reboot();

// NVS: a whole-flash erase (esptool erase_flash) - the one thing the crank-seq
// floor does not survive. formatFlash() leaves NVS alone, as a USB flash that
// moves LittleFS does.
void eraseNvs();
uint32_t nvsWrites();                   // putUInt calls since start, all namespaces
// The floor mutex: takes and gives so far, and whether one is held right now.
uint32_t mutexTakes();
bool mutexHeld();

void advanceMs(uint32_t ms);
void setEpoch(uint32_t e);
void setSynced(bool s);
// 0.47.0: what clk::rtcSetByPhone() answers on the next boot's first poll
// (false = a power-loss boot: Store holds rows for the first SetTime).
void setRtcSetByPhone(bool p);
void setSampler(float volts, float amps);
void setInCrank(bool c);

const std::string &serialText();
void serialClear();
uint32_t coreErrors();                  // "[E]" lines the core stand-ins printed
uint32_t wdtFeeds();

struct FlashStats {
  uint64_t erases = 0;
  uint64_t progBytes = 0;
  uint64_t readBytes = 0;
  uint32_t maxBlockErases = 0;          // the most-erased single block so far
};
FlashStats stats();
void resetStats();
uint32_t freeBlocks();                  // straight from littlefs, not via Store

// Power cuts. armCut(n): the n-th program or erase from now does not happen;
// control longjmps to the jmp_buf the harness set with setjmp(cutPoint()).
std::jmp_buf &cutPoint();
void armCut(uint64_t afterOps);
void disarmCut();
uint64_t flashOps();                    // programs + erases since the last resetStats()

std::vector<uint8_t> image();
void setImage(const std::vector<uint8_t> &img);

// Direct littlefs access, for building the legacy (pre-0.30) files a board
// carries today without running the old firmware.
lfs_t *lfs();
bool writeWholeFile(const char *path, const void *data, size_t n);

}  // namespace shim
