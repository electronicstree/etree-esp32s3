// ============================================================================
//  etree-esp32s3.exe - runs ESP32-S3 firmware in QEMU (lcgamboa fork, PICSimLab
//  0.9.3 build of libqemu-xtensa.dll, Espressif's plain machine "esp32s3") and
//  keeps it in lockstep with a simulator that talks to it through esp32link.h.
//  One engine for every ESP32-S3 board: it knows the chip (GPIO numbers), the
//  board pins come from the pinmap the simulator gives.
//
//  SPDX-License-Identifier: GPL-2.0-or-later
//
//  Usage (started by the simulator, not by hand):
//    etree-esp32s3.exe --link <tag> --parent <pid> --flash <merged.bin>
//                      [--slice-us 20] [--shift 2] [--mac <wifi mac>]
//
//  Folder layout:
//    etree-esp32s3.exe + libglib-2.0-0.dll, libgcrypt-20.dll, libgpg-error-0.dll,
//    libintl-8.dll, libiconv-2.dll, libpcre2-8-0.dll, libwinpthread-1.dll, zlib1.dll
//    qemu\libqemu-xtensa.dll
//    qemu\fw\esp32s3_rev0_rom.bin
//
//  The plain S3 machine has no PICSimLab pin link (unlike the ESP32 / C3
//  machines): GPIO, IO MUX and the CPU clock register are the engine's own
//  register blocks. UART bytes still come through PICSimLab's uart_tx_event
//  (the S3 UART is the ESP32 UART device).
//
//  Threads:
//    main thread : qemu_init + qemu_main_loop (must be the same thread).
//                  The lockstep timer runs here, holding the QEMU big lock,
//                  so while it waits for the simulator the guest is frozen.
//    vCPU thread : created by QEMU (both cores, round robin with -icount).
//                  Register reads / writes of our blocks arrive here.
// ============================================================================
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#include <algorithm>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <share.h>
#include <set>

#include "esp32link.h"
#include "qemu_s3_api.h"
#include "bt.h"
#include "nowlink.h"
#include "wpa.h"

static bool g_btOn = false;                   // Bluetooth sketch: the engine's virtual controller (bt.cpp)

// ---------------------------------------------------------------------------
//  globals
// ---------------------------------------------------------------------------
enum { S3_GPIOS = 49 };                  // GPIO0..48 (GPIO22..25 do not exist)
static bool gpioExists(int g) { return g >= 0 && g < S3_GPIOS && (g < 22 || g > 25); }

static E32Shared*  g_sh = nullptr;
static HANDLE      g_grantEvt = nullptr;
static HANDLE      g_reachedEvt = nullptr;
static HANDLE      g_parent = nullptr;
static CRITICAL_SECTION g_pushLock;      // vCPU thread and main thread both push to toModel

static int64_t     g_sliceNs = 20000;
static QemuTimerStorage g_timer;
static short       g_pinmap[E32LINK_MAX_PINS];
static int         g_gpioToBoard[S3_GPIOS];  // board pin of each GPIO, 0 = not on the board
static bool        g_enHeld = false;     // EN pin low: chip held in reset
static bool        g_heldAnnounced = false;
struct BusPins { uint32_t b, c; };
static BusPins     g_busPins[6];              // last routing sent to the model, per bus (link numbering)
static bool        g_busPinsSent[6];
static uint8_t     g_lastPull[E32LINK_MAX_PINS];
static int8_t      g_inLevel[E32LINK_MAX_PINS];   // input level the model sent per board pin, -1 = none yet
static std::string g_flashCopy;
static std::string g_efuseCopy;              // per-run eFuse file (MAC, ADC calibration), deleted at exit

// ---- temp files (flash copy) ----
// QEMU opens them without FILE_SHARE_DELETE, so DeleteFile fails while it runs: close QEMU's handles first.
// Only for the very end of the process.
static void deleteTempFile(const std::string& path)
{
    if (path.empty() || DeleteFileA(path.c_str()) || GetLastError() == ERROR_FILE_NOT_FOUND) return;
    BY_HANDLE_FILE_INFORMATION want, have;
    HANDLE f = CreateFileA(path.c_str(), 0, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, 0, nullptr);
    if (f == INVALID_HANDLE_VALUE) return;
    const bool known = GetFileInformationByHandle(f, &want) != 0;
    CloseHandle(f);
    if (!known) return;
    for (ULONG_PTR v = 4; v < 0x10000; v += 4)       // handle values are small multiples of 4
    {
        HANDLE h = (HANDLE)v;
        DWORD flags;
        if (!GetHandleInformation(h, &flags) || GetFileType(h) != FILE_TYPE_DISK || !GetFileInformationByHandle(h, &have)) continue;
        if (have.dwVolumeSerialNumber == want.dwVolumeSerialNumber && have.nFileIndexHigh == want.nFileIndexHigh
            && have.nFileIndexLow == want.nFileIndexLow) CloseHandle(h);
    }
    if (!DeleteFileA(path.c_str())) fprintf(stderr, "[etree-esp32s3] temp file not deleted (error %lu): %s\n", GetLastError(), path.c_str());
}

static void deleteTempFiles()
{
    deleteTempFile(g_flashCopy);
    deleteTempFile(g_efuseCopy);
    fflush(stderr);
}

// At the start: files of engines that were killed (etree-esp32s3_<pid>.bin, etree-esp32s3_efuse_<pid>.bin).
// The file of a running process is never touched (it may not be open yet).
static void sweepTempFiles()
{
    char tmp[MAX_PATH];
    GetTempPathA(MAX_PATH, tmp);
    WIN32_FIND_DATAA fd;
    HANDLE find = FindFirstFileA((std::string(tmp) + "etree-esp32s3_*.bin").c_str(), &fd);
    if (find == INVALID_HANDLE_VALUE) return;
    int n = 0;
    do
    {
        const char* p = fd.cFileName + strlen("etree-esp32s3_");
        if (strncmp(p, "efuse_", 6) == 0) p += 6;
        char* end;
        const DWORD pid = strtoul(p, &end, 10);
        if (end == p || _stricmp(end, ".bin") != 0) continue;
        HANDLE proc = OpenProcess(SYNCHRONIZE, FALSE, pid);
        const bool gone = proc ? WaitForSingleObject(proc, 0) == WAIT_OBJECT_0 : GetLastError() == ERROR_INVALID_PARAMETER;
        if (proc) CloseHandle(proc);
        if (gone && DeleteFileA((std::string(tmp) + fd.cFileName).c_str())) n++;
    } while (FindNextFileA(find, &fd));
    FindClose(find);
    if (n) fprintf(stderr, "[etree-esp32s3] %d old temp file(s) deleted\n", n);
}

// ---------------------------------------------------------------------------
//  live QEMU state: Esp32s3SocState ("/machine/soc"), offsets from the DWARF of this DLL build
// ---------------------------------------------------------------------------
static uint8_t* g_soc = nullptr;
enum
{
    SOC_INTMATRIX   = 0x76a0,     // Esp32s3IntMatrixState
    SOC_UART        = 0x7f00,     // ESP32S3UARTState[3], 0x610 each
    UART_SIZE       = 0x610,
    UART_BAUD       = 0x4e4,      // ESPUARTState.baud_rate (APB 80 MHz / clkdiv)
    UART_ID         = 0x598,      // ESPUARTState.id (0, 1, 2 in realize order)
    SOC_GPIO        = 0x9130,     // ESP32S3GPIOState = Esp32GpioState (QEMU's, hidden by ours)
    GPIO_STRAP      = 0x450,
    SOC_CLOCK       = 0xcf60,     // ESP32S3ClockState
    SOC_GDMA        = 0xd3e0,     // GDMA state (QEMU's esp_gdma.c)
    SOC_CPU         = 0xa0,       // XtensaCPU[2], 0x3b00 each
    OFS_CPU_HALTED  = 0x31c,      // CPUState.halted (waiti)
    CPU_SIZE        = 0x3b00,
    CPU_RUNSTALL_IRQ = 0x2800 + 0x1278,   // env (CPUXtensaState) .runstall_irq
    CPU_ENV_PC      = 0x2800 + 0x48,      // env .pc (after config pointer and regs[16])
    SOC_SYSTIMER    = 0x11e60,    // ESP32S3SysTimerState (ESPSysTimerState: iomem +0x330)
    CLOCK_CPUPERCONF = 0x440,
};

// QEMU entry points
static qemu_init_fn                     q_init;
static qemu_main_loop_fn                q_main_loop;
static qemu_cleanup_fn                  q_cleanup;
static qemu_register_callbacks_fn       q_register_callbacks;
static uart_receive_fn                  q_uart_receive;
static object_resolve_path_fn           q_resolve_path;
static timer_init_full_fn               q_timer_init_full;
static timer_mod_ns_fn                  q_timer_mod_ns;
static qemu_clock_get_ns_fn             q_clock_get_ns;
static vm_start_fn                      q_vm_start;
static qemu_system_reset_request_fn     q_reset_request;
static qemu_register_reset_fn           q_register_reset;

// ---------------------------------------------------------------------------
//  helpers
// ---------------------------------------------------------------------------
static void elog(const char* fmt, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    fprintf(stderr, "[etree-esp32s3] %s\n", buf);
    fflush(stderr);
}

static void fail(const char* fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    fprintf(stderr, "[etree-esp32s3] ERROR: %s\n", buf);
    fflush(stderr);
    if (g_sh)
    {
        strncpy_s(g_sh->errorText, sizeof(g_sh->errorText), buf, _TRUNCATE);
        InterlockedExchange(&g_sh->engineState, E32_STATE_FAILED);
        if (g_reachedEvt) SetEvent(g_reachedEvt);
    }
    deleteTempFiles();
    ExitProcess(2);
}

static std::string exeDir()
{
    char p[MAX_PATH];
    DWORD n = GetModuleFileNameA(nullptr, p, MAX_PATH);
    std::string s(p, n);
    size_t k = s.find_last_of("\\/");
    return k == std::string::npos ? std::string(".") : s.substr(0, k);
}

static int64_t now_ns()
{
    return q_clock_get_ns(QEMU_CLOCK_VIRTUAL_);
}

// Push an event to the model. Waits if the ring is full (the model drains
// the ring while it waits for us, so this can't dead-lock).
static void pushModel(int64_t ns, uint16_t type, uint16_t a, uint32_t b, uint32_t c = 0, uint32_t res = 0)
{
    E32Event e;
    memset(&e, 0, sizeof(e));
    e.ns = ns;
    e.type = type;
    e.a = a;
    e.b = b;
    e.c = c;
    e.reserved = res;
    EnterCriticalSection(&g_pushLock);
    while (!e32_push(&g_sh->toModel, e))
    {
        if (g_sh->quit) break;
        SetEvent(g_reachedEvt);   // wake the model so it drains
        Sleep(0);
    }
    LeaveCriticalSection(&g_pushLock);
}

static bool padLocked(int boardPin);
static void toModelAt(int64_t ns, uint16_t type, uint16_t a, uint32_t b, uint32_t c = 0, uint32_t res = 0)
{
    // a held pad (or a pad in RTC mode) does not follow the GPIO matrix
    if ((type == E32_EV_PIN_OUT || type == E32_EV_PIN_DIR || (type == E32_EV_RMT && c)) && padLocked(a)) return;
    pushModel(ns, type, a, b, c, res);
}

static void toModel(uint16_t type, uint16_t a, uint32_t b, uint32_t c = 0)
{
    toModelAt(now_ns(), type, a, b, c);
}

static void quitNow()
{
    InterlockedExchange(&g_sh->engineState, E32_STATE_EXITED);
    deleteTempFiles();
    ExitProcess(0);   // QEMU state is thrown away on purpose: nothing to save
}

// ===========================================================================
//  Own register blocks over QEMU's (priority 10: above QEMU's devices and its
//  "unimplemented device" placeholders)
// ===========================================================================
static get_system_memory_fn                   q_get_system_memory;
static memory_region_init_io_fn               q_mr_init_io;
static memory_region_add_subregion_overlap_fn q_mr_add_overlap;
typedef void (*qemu_set_irq_fn)(void* irq, int level);
static qemu_set_irq_fn q_set_irq;
static void* (*q_gpio_in)(void* dev, int n) = nullptr;                                    // qdev_get_gpio_in

struct Block { QemuMemoryRegionOps ops; QemuMemoryRegionStorage mr; };
static Block g_blocks[128];
static int   g_nBlocks = 0;

static void installBlock(const char* name, uint64_t addr, uint64_t size,
                         uint64_t (*rd)(void*, uint64_t, unsigned), void (*wr)(void*, uint64_t, uint64_t, unsigned), void* opaque)
{
    if (g_nBlocks >= (int)(sizeof(g_blocks) / sizeof(g_blocks[0]))) fail("too many register blocks");
    Block& B = g_blocks[g_nBlocks++];
    memset(&B, 0, sizeof(B));
    B.ops.read = rd;
    B.ops.write = wr;
    B.ops.endianness = 2;
    B.ops.valid_min_access_size = 1;
    B.ops.valid_max_access_size = 4;
    B.ops.impl_min_access_size = 4;
    B.ops.impl_max_access_size = 4;
    q_mr_init_io(&B.mr, nullptr, &B.ops, opaque, name, size);
    q_mr_add_overlap(q_get_system_memory(), addr, &B.mr, 10);
}

// ===========================================================================
//  Interrupt matrix map registers (0x600C2000: core 0 source n at 4 n, core 1 at 0x800 + 4 n).
//  QEMU's S3 matrix keeps no source levels: it only passes level CHANGES to the CPU line the
//  source is mapped to at that moment. A source that is high when the firmware maps it (the
//  IDF's SPI driver raises trans_done before esp_intr_alloc, to start its first DMA
//  transaction from the interrupt) never reached the CPU, and a high source moved to another
//  line left the old line high.
//  Fix: the map writes go through here. They are stored in QEMU's table (irq_map[2][512] at
//  +0x450, as QEMU's write does), and for the engine's own sources (levels known) the old
//  line is lowered before and the new one raised after the change.
//  Not fixed: QEMU's own sources (UART, timers, systimer...), and two high sources on one line
//  (one going low lowers the line).
// ===========================================================================
enum { ETS_GPIO_INTR_SOURCE = 16, ETS_LEDC_INTR_SOURCE = 35, INTMATRIX_ADDR = 0x600C2000, IM_INPUTS = 512, IM_MAP = 0x450 };
struct SrcIrq { void* irq; int source; int level; };
static SrcIrq g_srcIrq[64];
static int    g_nSrcIrq = 0;

// input line of the interrupt matrix for one of the engine's sources (interrupts.h of the S3)
static void* irqOf(int source)
{
    void* irq = q_gpio_in(g_soc + SOC_INTMATRIX, source);
    if (g_nSrcIrq < 64) g_srcIrq[g_nSrcIrq++] = { irq, source, 0 };
    return irq;
}

static void setSrcIrq(void* irq, int level)
{
    for (int i = 0; i < g_nSrcIrq; i++) if (g_srcIrq[i].irq == irq) g_srcIrq[i].level = level;
    q_set_irq(irq, level);
}

static uint64_t intmatrix_read(void*, uint64_t addr, unsigned)
{
    const uint8_t* map = g_soc + SOC_INTMATRIX + IM_MAP;
    return (addr / 4 < 2 * IM_INPUTS) ? map[addr / 4] : 0;
}

static void intmatrix_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    if (addr / 4 >= 2 * IM_INPUTS) return;
    uint8_t* map = g_soc + SOC_INTMATRIX + IM_MAP;
    const int source = (int)(addr / 4) % IM_INPUTS;
    SrcIrq* own = nullptr;
    for (int i = 0; i < g_nSrcIrq; i++) if (g_srcIrq[i].source == source && g_srcIrq[i].level) own = &g_srcIrq[i];
    if (own) q_set_irq(own->irq, 0);              // the old line goes low
    map[addr / 4] = (uint8_t)(data & 0x1F);
    if (own) q_set_irq(own->irq, 1);              // the new line sees the level
}

// ===========================================================================
//  IO MUX (0x60009000): PIN_CTRL at 0x00, pad of GPIOn at 0x04 + 4 n.
//  MCU_SEL bits 12-14 (1 = GPIO / matrix), FUN_IE bit 9, FUN_WPU bit 8, FUN_WPD bit 7.
//  QEMU has only an "unimplemented device" here.
// ===========================================================================
enum { IOMUX_ADDR = 0x60009000, IOMUX_DATE = 0xFC };
static uint32_t g_iomux[S3_GPIOS];
static uint32_t g_pinCtrl;

static void iomuxReset()
{
    g_pinCtrl = 0x7FF;
    for (int g = 0; g < S3_GPIOS; g++)
    {
        uint32_t m = (1u << 9) | (2u << 10) | (1u << 12);            // input enabled, drive 2, GPIO
        if ((g >= 26 && g <= 32) || g == 43 || g == 44) m &= ~(7u << 12);   // flash pads, U0TXD / U0RXD: function 0
        if (g == 0) m |= 1u << 8;                                     // boot strap pins: GPIO0 pull-up,
        if (g == 45 || g == 46) m |= 1u << 7;                         // GPIO45 / 46 pull-down
        g_iomux[g] = m;
    }
}

static void onSync();
static uint64_t iomux_read(void*, uint64_t addr, unsigned)
{
    if (addr == 0) return g_pinCtrl;
    if (addr == IOMUX_DATE) return 0x2101150;
    int g = (int)(addr - 4) / 4;
    return (addr >= 4 && g < S3_GPIOS) ? g_iomux[g] : 0;
}

static void updatePulls();
static void iomux_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    if (addr == 0) { g_pinCtrl = (uint32_t)data; return; }
    int g = (int)(addr - 4) / 4;
    if (addr < 4 || g >= S3_GPIOS) return;
    g_iomux[g] = (uint32_t)data;
    updatePulls();                                   // at once: software I2C with INPUT_PULLUP changes the pull every few us
    onSync();
}

static int muxFn(int gpio) { return (int)((g_iomux[gpio] >> 12) & 7); }

// ===========================================================================
//  GPIO (0x60004000), layout of gpio_struct.h (S3):
//   0x04 OUT (W1TS 0x08, W1TC 0x0C), 0x10 OUT1 (GPIO32..), 0x20 ENABLE, 0x2C ENABLE1,
//   0x38 STRAP, 0x3C IN, 0x40 IN1, 0x44 STATUS (0x48 / 0x4C), 0x50 STATUS1,
//   0x5C PCPU_INT, 0x68 PCPU_INT1, 0x74 PIN[54], 0x154 FUNC_IN_SEL_CFG[256],
//   0x554 FUNC_OUT_SEL_CFG[54], 0x62C CLOCK_GATE.
//  PINn: bits 7-9 int type (1 rise, 2 fall, 3 any, 4 low, 5 high), bit 13 interrupt enable
//  (S3: one bit for both cores; the status is in PCPU_INT for both).
//  IN_SEL: bits 0-5 GPIO (0x38 = constant 1, 0x3C = constant 0), 6 invert, 7 through matrix.
//  OUT_SEL: bits 0-8 signal (256 = plain GPIO), 9 invert, 10 OE from GPIO_ENABLE.
//  Events to the model (as the C3's QEMU GPIO): PIN_OUT for an enabled output when its level
//  or its enable changes, PIN_DIR when the enable changes.
// ===========================================================================
enum { GPIO_ADDR = 0x60004000, SIG_GPIO = 256 };
struct GpioRegs
{
    uint32_t out[2], en[2], status[2];
    uint32_t pin[54];
    uint32_t inSel[256];
    uint32_t outSel[54];
    uint32_t strap, btSelect, sdioSelect, clockGate, cpusdio[2];
};
static GpioRegs g_gpio;
static uint32_t g_inPrev[2];             // IN levels at the last interrupt check
static void*    g_gpioIrq = nullptr;
static int      g_gpioIrqLevel = -1;

static bool bitOf(const uint32_t* r, int g) { return (r[g >> 5] >> (g & 31)) & 1; }

// level the pad reads: its output when enabled, else what the model drives, else its pull
static int gpioPull(int gpio);
static uint32_t gpioOutLevel(int g);

// Pad hold (gpio_hold_en, rtc_gpio_hold_en, gpio_deep_sleep_hold_en): while its hold bit is on, a pad keeps the output enable,
// level and pull it had at that moment. Registers in RTC_CNTL: they stay over deep sleep and esp_restart(), only EN clears them.
//   0x88 PWC bit 21 = all RTC pads, 0xD8 PAD_HOLD bit n = GPIOn (0-21), 0xDC DIG_PAD_HOLD bit n - 21 = GPIOn (22-48),
//   0x94 DIG_ISO bit 15 = all digital pads, bit 11 AUTOHOLD_EN (deep sleep: without it the digital pads lose their hold), bit 14 off.
// Pads in RTC mode (RTC IO MUX_SEL, GPIO0-21) take enable / level from RTC IO ENABLE / OUT (rtc_gpio_set_level).
enum { RTC_PWC = 0x88, RTC_DIG_ISO = 0x94, RTC_PAD_HOLD = 0xD8, RTC_DIG_PAD_HOLD = 0xDC, DIG_ISO_RESET = 0xAA805080 };
struct PadHold { bool on, en; int lv, pull; };
static PadHold  g_hold[S3_GPIOS];
static uint32_t g_holdPwc = 0, g_holdIso = DIG_ISO_RESET, g_holdRtc = 0, g_holdDig = 0;
static uint32_t g_rtcio[0x200 / 4];               // RTC IO registers (0x60008400), see the sleep part

static bool rtcMode(int g) { return g < 22 && (g_rtcio[(0x84 + 4 * g) / 4] & (1u << 19)); }
static bool padEn(int g)
{
    if (g_hold[g].on) return g_hold[g].en;
    if (!rtcMode(g)) return bitOf(g_gpio.en, g);
    if (((g_rtcio[(0x84 + 4 * g) / 4] >> 17) & 3) == 3) return false;                                  // RTC function 3: RTC I2C drives it
    if ((g_rtcio[(0x28 + 4 * g) / 4] & 4) && ((g_rtcio[0] >> (10 + g)) & 1)) return false;             // open drain, level 1
    return (g_rtcio[0x0C / 4] >> (10 + g)) & 1;
}
static int padOut(int g)
{
    if (g_hold[g].on) return g_hold[g].lv;
    return rtcMode(g) ? (int)((g_rtcio[0] >> (10 + g)) & 1) : (int)gpioOutLevel(g);
}
static bool padLocked(int boardPin)
{
    if (boardPin < 1 || boardPin >= E32LINK_MAX_PINS) return false;
    const int g = g_pinmap[boardPin];
    return gpioExists(g) && g_gpioToBoard[g] == boardPin && (g_hold[g].on || rtcMode(g));
}
static void padSend(int g)                        // the pad as it is now -> model
{
    const int b = g_gpioToBoard[g];
    if (!b) return;
    if (padEn(g)) pushModel(now_ns(), E32_EV_PIN_OUT, (uint16_t)b, (uint32_t)padOut(g));
    pushModel(now_ns(), E32_EV_PIN_DIR, (uint16_t)b, padEn(g) ? 1u : 0u);
}
// reset of the digital part: the model floats every pin except the ones in this list (bit = board pin)
static void resetToModel(uint32_t running)
{
    uint64_t keep = 0;
    for (int g = 0; g < S3_GPIOS; g++)
    {
        const int b = g_gpioToBoard[g];
        if (b > 0 && b < 64 && (g_hold[g].on ? (g_hold[g].en || g_hold[g].pull) : rtcMode(g) && padEn(g))) keep |= 1ull << b;
    }
    pushModel(now_ns(), E32_EV_RESET, 0, running, (uint32_t)keep, (uint32_t)(keep >> 32));
}

// A parallel display on the model's direct link (E32_EV_LCD_RDPIN): its byte is fetched at the falling RD edge and stands on D0..D7
// until RD rises (or the pin is no output any more).
static int      g_lcdRdPin = 0;              // board pin of RD, 0 = no such display
static uint8_t  g_lcdRdData[8];              // board pins of D0..D7
static uint32_t g_lcdRdByte = 0;             // 0x100 | byte while RD is low
static uint32_t busCall(uint16_t type, uint16_t bus, uint32_t b, uint32_t c);
static void lcdRdEdge()
{
    if (!g_lcdRdPin) return;
    static bool was = false;
    bool low = false;
    for (int g = 0; g < S3_GPIOS; g++) if (g_gpioToBoard[g] == g_lcdRdPin) low = padEn(g) && !padOut(g) && !padLocked(g_lcdRdPin);
    if (low == was) return;
    was = low;
    g_lcdRdByte = low ? busCall(E32_EV_LCD_READ, (uint16_t)g_lcdRdPin, 0, 0) & 0x1FF : 0;
}

static int padLevel(int g)
{
    if (padEn(g)) return padOut(g);
    int b = g_gpioToBoard[g];
    if (b && (g_lcdRdByte & 0x100)) for (int k = 0; k < 8; k++) if (g_lcdRdData[k] == b) return (g_lcdRdByte >> k) & 1;
    if (b && g_inLevel[b] >= 0) return g_inLevel[b];
    return gpioPull(g) == 1 ? 1 : 0;     // weak pull-up = 1, else 0
}

static void gpioIn(uint32_t in[2])
{
    in[0] = in[1] = 0;
    for (int g = 0; g < S3_GPIOS; g++)
        if (gpioExists(g) && padLevel(g)) in[g >> 5] |= 1u << (g & 31);
}

static void gpioIrqUpdate()
{
    uint32_t ena[2] = { 0, 0 };
    for (int g = 0; g < S3_GPIOS; g++)
        if (g_gpio.pin[g] & (1u << 13)) ena[g >> 5] |= 1u << (g & 31);
    int level = ((g_gpio.status[0] & ena[0]) | (g_gpio.status[1] & ena[1])) ? 1 : 0;
    if (level != g_gpioIrqLevel && g_gpioIrq)
    {
        g_gpioIrqLevel = level;
        setSrcIrq(g_gpioIrq, level);
    }
}

// Edge / level detection: called after anything that can change a pad level.
static void gpioCheckInts()
{
    uint32_t in[2];
    gpioIn(in);
    for (int g = 0; g < S3_GPIOS; g++)
    {
        uint32_t t = (g_gpio.pin[g] >> 7) & 7;
        if (!t) continue;
        int now = (in[g >> 5] >> (g & 31)) & 1, was = (g_inPrev[g >> 5] >> (g & 31)) & 1;
        bool hit = (t == 1 && !was && now) || (t == 2 && was && !now) || (t == 3 && was != now)
                || (t == 4 && !now) || (t == 5 && now);
        if (hit) g_gpio.status[g >> 5] |= 1u << (g & 31);
    }
    g_inPrev[0] = in[0];
    g_inPrev[1] = in[1];
    gpioIrqUpdate();
}

// Level of an enabled output. A pad routed to the TWAI signal idles recessive (1): with the plain GPIO register (0)
// the model put a short dominant pulse on the CAN bus until E32_EV_CAN_CONF (one stuff error at the start).
static const uint32_t SIG_TWAI_TX = 116;
static int mcOutLevel(int sig);
static uint32_t gpioOutLevel(int g)
{
    const uint32_t sel = g_gpio.outSel[g];
    if ((sel & 0x1FF) >= 160 && (sel & 0x1FF) < 172) return (uint32_t)mcOutLevel((int)(sel & 0x1FF)) ^ ((sel >> 9) & 1);   // MCPWM
    if ((sel & 0x1FF) == SIG_TWAI_TX) return (sel & 0x200) ? 0 : 1;
    const uint32_t sg = sel & 0x1FF;
    if ((sg >= 178 && sg <= 187) || (sg >= 213 && sg <= 220)) return 1;              // SD host CMD / DAT: idle high
    return (g_gpio.out[g >> 5] >> (g & 31)) & 1;
}

static void gpioOutputs(const uint32_t oldOut[2], const uint32_t oldEn[2])
{
    for (int r = 0; r < 2; r++)
    {
        uint32_t diff = (g_gpio.out[r] ^ oldOut[r]) | (g_gpio.en[r] ^ oldEn[r]);
        uint32_t endiff = g_gpio.en[r] ^ oldEn[r];
        for (int i = 0; i < 32; i++)
        {
            int g = r * 32 + i;
            if (g >= S3_GPIOS || !g_gpioToBoard[g]) continue;
            int b = g_gpioToBoard[g];
            if (((diff >> i) & 1) && ((g_gpio.en[r] >> i) & 1)) toModel(E32_EV_PIN_OUT, (uint16_t)b, gpioOutLevel(g));
            if ((endiff >> i) & 1) toModel(E32_EV_PIN_DIR, (uint16_t)b, (g_gpio.en[r] >> i) & 1);
        }
    }
    gpioCheckInts();
}

static void gpioReset()
{
    uint32_t strap = g_gpio.strap;
    memset(&g_gpio, 0, sizeof(g_gpio));
    g_gpio.strap = strap;
    for (int i = 0; i < 54; i++) g_gpio.outSel[i] = SIG_GPIO;
    for (int i = 0; i < 256; i++) g_gpio.inSel[i] = 0x3C;      // not connected: constant 0
    g_inPrev[0] = g_inPrev[1] = 0;
    gpioIrqUpdate();
}

static uint64_t gpio_read(void*, uint64_t addr, unsigned)
{
    uint32_t in[2];
    switch (addr)
    {
    case 0x00: return g_gpio.btSelect;
    case 0x04: return g_gpio.out[0];
    case 0x10: return g_gpio.out[1];
    case 0x1C: return g_gpio.sdioSelect;
    case 0x20: return g_gpio.en[0];
    case 0x2C: return g_gpio.en[1];
    case 0x38: return g_gpio.strap;
    case 0x3C: gpioIn(in); return in[0];
    case 0x40: gpioIn(in); return in[1] & 0x3FFFFF;
    case 0x44: return g_gpio.status[0];
    case 0x50: return g_gpio.status[1];
    case 0x64: return g_gpio.cpusdio[0];
    case 0x70: return g_gpio.cpusdio[1];
    case 0x62C: return g_gpio.clockGate;
    case 0x6FC: return 0x1907040;                              // DATE
    }
    if (addr == 0x5C || addr == 0x68)                          // PCPU_INT / PCPU_INT1: status & enabled
    {
        int r = addr == 0x5C ? 0 : 1;
        uint32_t v = 0;
        for (int i = 0; i < 32; i++)
        {
            int g = r * 32 + i;
            if (g < S3_GPIOS && (g_gpio.pin[g] & (1u << 13))) v |= g_gpio.status[r] & (1u << i);
        }
        return v;
    }
    if (addr >= 0x74 && addr < 0x74 + 54 * 4) return g_gpio.pin[(addr - 0x74) / 4];
    if (addr >= 0x154 && addr < 0x154 + 256 * 4) return g_gpio.inSel[(addr - 0x154) / 4];
    if (addr >= 0x554 && addr < 0x554 + 54 * 4) return g_gpio.outSel[(addr - 0x554) / 4];
    return 0;
}

static void gpio_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    const uint32_t v = (uint32_t)data;
    uint32_t oldOut[2] = { g_gpio.out[0], g_gpio.out[1] }, oldEn[2] = { g_gpio.en[0], g_gpio.en[1] };
    switch (addr)
    {
    case 0x00: g_gpio.btSelect = v; return;
    case 0x04: g_gpio.out[0] = v; break;
    case 0x08: g_gpio.out[0] |= v; break;
    case 0x0C: g_gpio.out[0] &= ~v; break;
    case 0x10: g_gpio.out[1] = v & 0x3FFFFF; break;
    case 0x14: g_gpio.out[1] |= v & 0x3FFFFF; break;
    case 0x18: g_gpio.out[1] &= ~v; break;
    case 0x1C: g_gpio.sdioSelect = v; return;
    case 0x20: g_gpio.en[0] = v; break;
    case 0x24: g_gpio.en[0] |= v; break;
    case 0x28: g_gpio.en[0] &= ~v; break;
    case 0x2C: g_gpio.en[1] = v & 0x3FFFFF; break;
    case 0x30: g_gpio.en[1] |= v & 0x3FFFFF; break;
    case 0x34: g_gpio.en[1] &= ~v; break;
    case 0x38: g_gpio.strap = v; return;
    case 0x44: g_gpio.status[0] = v; gpioCheckInts(); return;
    case 0x48: g_gpio.status[0] |= v; gpioCheckInts(); return;
    case 0x4C: g_gpio.status[0] &= ~v; gpioCheckInts(); return;     // (a level type sets it again at once)
    case 0x50: g_gpio.status[1] = v & 0x3FFFFF; gpioCheckInts(); return;
    case 0x54: g_gpio.status[1] |= v & 0x3FFFFF; gpioCheckInts(); return;
    case 0x58: g_gpio.status[1] &= ~v; gpioCheckInts(); return;
    case 0x64: g_gpio.cpusdio[0] = v; return;
    case 0x70: g_gpio.cpusdio[1] = v; return;
    case 0x62C: g_gpio.clockGate = v; return;
    default:
        if (addr >= 0x74 && addr < 0x74 + 54 * 4)
        {
            const uint32_t old = g_gpio.pin[(addr - 0x74) / 4];
            g_gpio.pin[(addr - 0x74) / 4] = v;
            if (((old ^ v) >> 7) & 7) gpioCheckInts();             // a new type looks at the level now
            else gpioIrqUpdate();
        }
        else if (addr >= 0x154 && addr < 0x154 + 256 * 4) { g_gpio.inSel[(addr - 0x154) / 4] = v; onSync(); }
        else if (addr >= 0x554 && addr < 0x554 + 54 * 4) 
        {
            const int g = (addr - 0x554) / 4;
            const bool wasTwai = (g_gpio.outSel[g] & 0x1FF) == SIG_TWAI_TX;
            g_gpio.outSel[g] = v;
            if (!wasTwai && (v & 0x1FF) == SIG_TWAI_TX && ((g_gpio.en[g >> 5] >> (g & 31)) & 1) && g_gpioToBoard[g])
                toModel(E32_EV_PIN_OUT, (uint16_t)g_gpioToBoard[g], gpioOutLevel(g));   // output already enabled
            onSync();
        }
        return;
    }
    gpioOutputs(oldOut, oldEn);
    lcdRdEdge();
}

// APB clock as the time of 80 ticks in ns: 1000 = 80 MHz (CPU clock from the PLL). With the CPU on the XTAL
// (setCpuFrequencyMhz(40 / 20 / 10), and for a moment around a light sleep) APB = CPU clock. Set by sysclk_write().
static uint32_t g_apbNs80 = 1000;
static double apbHz() { return 80e9 / g_apbNs80; }

// ===========================================================================
//  General purpose timers (TIMG0 0x6001F000 / TIMG1 0x60020000, 2 timers each: timerBegin()).
//  QEMU's restart the counter when the interrupt is handled, not at the alarm time: a 500 us
//  alarm came every 503.8 us. Here the counter is exact: value `val` at time `at`, and an alarm
//  with auto reload goes on from its exact time.
//    T0 0x00 CONFIG: 31 enable, 30 count up, 29 auto reload, 13-28 divider, 10 alarm enable
//    (cleared by the alarm, as on the chip), 9 XTAL 40 MHz (else APB); 0x04 / 0x08 LO / HI,
//    0x0C UPDATE (latch), 0x10 / 0x14 ALARM, 0x18 / 0x1C LOAD value, 0x20 LOAD now; T1 at + 0x24.
//    0x70 INT_ENA, 0x74 RAW, 0x78 ST, 0x7C CLR (bits 0 / 1). Sources 50, 51 / 53, 54.
//  The watchdogs (0x48-0x64) stay QEMU's (switched off), the RTC calibration is "etree.cali".
// ===========================================================================
struct GpTimer
{
    uint32_t conf = 0x60002000, lo = 0, hi = 0, alo = 0, ahi = 0, llo = 0, lhi = 0;
    uint64_t val = 0;                                       // 54 bits
    int64_t  at = 0;                                        // time of val (ns)
    void*    irq = nullptr;
    int      irqLevel = -1;
};
static GpTimer          g_gpt[4];                           // group * 2 + timer
static uint32_t         g_gptEna[2], g_gptRaw[2];
static QemuTimerStorage g_gptTm[4];
static const uint64_t   GPT_ADDR[2] = { 0x6001F000ull, 0x60020000ull }, GPT_MASK = (1ull << 54) - 1;

static uint64_t gptDivNs(const GpTimer& T)                  // time of 80 ticks of an undivided 80 MHz clock ...
{
    uint64_t d = (T.conf >> 13) & 0xFFFF;
    d = d == 0 ? 65536 : d == 1 ? 2 : d;
    return d * (((T.conf >> 9) & 1) ? 2000 : g_apbNs80);        // ... = ns per 80 counter ticks
}
static uint64_t gptMulDiv(uint64_t a, uint64_t b, uint64_t c, bool up)
{
    uint64_t hi, lo = _umul128(a, b, &hi), r;
    if (hi >= c) return UINT64_MAX;
    uint64_t q = _udiv128(hi, lo, c, &r);
    return up && r ? q + 1 : q;
}
static void gptSync(GpTimer& T, int64_t now)                // count up to now
{
    if (!(T.conf >> 31) || now <= T.at) { if (!(T.conf >> 31)) T.at = now; return; }
    const uint64_t n = gptMulDiv((uint64_t)(now - T.at), 80, gptDivNs(T), false);
    T.val = (((T.conf >> 30) & 1) ? T.val + n : T.val - n) & GPT_MASK;
    T.at += (int64_t)gptMulDiv(n, gptDivNs(T), 80, false);  // the rest of a tick stays (at most 1 ns lost)
}
static void gptIrq(int i)
{
    const int g = i >> 1, level = (int)((g_gptRaw[g] & g_gptEna[g]) >> (i & 1)) & 1;
    if (level != g_gpt[i].irqLevel && g_gpt[i].irq) { g_gpt[i].irqLevel = level; setSrcIrq(g_gpt[i].irq, level); }
}
static void gptPlan(int i)                                  // alarm now, or a QEMU timer for it
{
    GpTimer& T = g_gpt[i];
    const int64_t now = now_ns();
    if (!(T.conf >> 31) || !((T.conf >> 10) & 1)) { q_timer_mod_ns(&g_gptTm[i], INT64_MAX / 2); return; }
    const uint64_t alarm = (T.alo | ((uint64_t)T.ahi << 32)) & GPT_MASK;
    uint64_t left = (((T.conf >> 30) & 1) ? alarm - T.val : T.val - alarm) & GPT_MASK;
    if (left >> 53) left = 0;                               // already passed: at once
    const uint64_t ns = gptMulDiv(left, gptDivNs(T), 80, true);
    const int64_t due = ns > (uint64_t)(INT64_MAX / 4) ? INT64_MAX / 2 : T.at + (int64_t)ns;
    if (due > now) { q_timer_mod_ns(&g_gptTm[i], due); return; }
    T.conf &= ~(1u << 10);
    if ((T.conf >> 29) & 1) { T.val = (T.llo | ((uint64_t)T.lhi << 32)) & GPT_MASK; T.at = left ? due : now; }
    gptSync(T, now);
    g_gptRaw[i >> 1] |= 1u << (i & 1);
    gptIrq(i);
    q_timer_mod_ns(&g_gptTm[i], INT64_MAX / 2);
}
static void gptTimerCb(void* opaque) { gptPlan((int)(intptr_t)opaque); }

static uint64_t gpt_read(void* opaque, uint64_t addr, unsigned)
{
    const int g = (int)(intptr_t)opaque;
    const GpTimer& T = g_gpt[g * 2 + (addr >= 0x24 ? 1 : 0)];
    switch (addr >= 0x24 ? addr - 0x24 : addr)
    {
    case 0x00: return T.conf;
    case 0x04: return T.lo;
    case 0x08: return T.hi;
    case 0x10: return T.alo;
    case 0x14: return T.ahi;
    case 0x18: return T.llo;
    case 0x1C: return T.lhi;
    }
    return 0;                                               // UPDATE: done at once
}
static void gpt_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    const int i = (int)(intptr_t)opaque * 2 + (addr >= 0x24 ? 1 : 0);
    GpTimer& T = g_gpt[i];
    const uint32_t v = (uint32_t)data;
    // an alarm due before this access belongs to the old settings (QEMU's timer may be a little late)
    if (T.conf >> 31) gptPlan(i);
    gptSync(T, now_ns());
    switch (addr >= 0x24 ? addr - 0x24 : addr)
    {
    case 0x00: T.conf = v & ~(1u << 12); break;             // (bit 12: divcnt_rst)
    case 0x0C: T.lo = (uint32_t)T.val; T.hi = (uint32_t)(T.val >> 32); return;
    case 0x10: T.alo = v; break;
    case 0x14: T.ahi = v & 0x3FFFFF; break;
    case 0x18: T.llo = v; return;
    case 0x1C: T.lhi = v & 0x3FFFFF; return;
    case 0x20: T.val = (T.llo | ((uint64_t)T.lhi << 32)) & GPT_MASK; T.at = now_ns(); break;
    default: return;
    }
    gptPlan(i);
}
static uint64_t gptint_read(void* opaque, uint64_t addr, unsigned)
{
    const int g = (int)(intptr_t)opaque;
    return addr == 0 ? g_gptEna[g] : addr == 4 ? g_gptRaw[g] : addr == 8 ? (g_gptRaw[g] & g_gptEna[g]) : 0;
}
static void gptint_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    const int g = (int)(intptr_t)opaque;
    if (addr == 0) g_gptEna[g] = (uint32_t)data & 7;
    else if (addr == 0xC) g_gptRaw[g] &= ~(uint32_t)data;
    gptIrq(g * 2); gptIrq(g * 2 + 1);
}
static int64_t g_gptSleepNs = 0;
static void gptSleep(bool begin)                            // light sleep: the counters stand still
{
    const int64_t now = now_ns();
    if (begin) for (int i = 0; i < 4; i++) { if (g_gpt[i].conf >> 31) gptPlan(i); gptSync(g_gpt[i], now); q_timer_mod_ns(&g_gptTm[i], INT64_MAX / 2); }
    else for (int i = 0; i < 4; i++) { g_gpt[i].at += now - g_gptSleepNs; gptPlan(i); }
    g_gptSleepNs = now;
}
static void gptReset()
{
    for (int i = 0; i < 4; i++)
    {
        void* irq = g_gpt[i].irq;
        g_gpt[i] = GpTimer();
        g_gpt[i].irq = irq;
        q_timer_mod_ns(&g_gptTm[i], INT64_MAX / 2);
    }
    for (int g = 0; g < 2; g++) g_gptEna[g] = g_gptRaw[g] = 0;
    for (int i = 0; i < 4; i++) gptIrq(i);
}
static void gptInstall()
{
    static const int SRC[4] = { 50, 51, 53, 54 };
    for (int i = 0; i < 4; i++)
    {
        memset(&g_gptTm[i], 0, sizeof(g_gptTm[i]));
        q_timer_init_full(&g_gptTm[i], nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, gptTimerCb, (void*)(intptr_t)i);
        g_gpt[i].irq = irqOf(SRC[i]);
    }
    gptReset();
    for (int g = 0; g < 2; g++)
    {
        installBlock("etree.gptimer", GPT_ADDR[g], 0x48, gpt_read, gpt_write, (void*)(intptr_t)g);
        installBlock("etree.gptimer.int", GPT_ADDR[g] + 0x70, 0x10, gptint_read, gptint_write, (void*)(intptr_t)g);
    }
}

// ===========================================================================
//  Signal routing: which board pin carries a peripheral signal
//  Signal numbers (gpio_sig_map.h, S3): U0 TXD / RXD 12, U1 15, U2 18.
// ===========================================================================
enum { SIG_U0 = 12, SIG_U1 = 15, SIG_U2 = 18, SIG_I2C0_SCL = 89, SIG_I2C0_SDA = 90, SIG_I2C1_SCL = 91, SIG_I2C1_SDA = 92,
       SIG_FSPICLK = 101, SIG_FSPIQ = 102, SIG_FSPID = 103, SIG_FSPICS0 = 110, SIG_FSPICS1 = 111, SIG_FSPICS2 = 112,
       SIG_SPI3CLK = 66, SIG_SPI3Q = 67, SIG_SPI3D = 68, SIG_SPI3CS0 = 71, SIG_SPI3CS1 = 72, SIG_SPI3CS2 = 127 };

// IO MUX "native" functions (not through the matrix). out = 1: the pin
// outputs the signal, out = 0: the pin feeds the signal in.
struct NativeFn { int gpio, mux, sig, out; };
static const NativeFn NATIVE[] = {
    { 43, 0, SIG_U0, 1 }, { 44, 0, SIG_U0, 0 },               // U0TXD / U0RXD (reset default)
    { 17, 2, SIG_U1, 1 }, { 18, 2, SIG_U1, 0 },               // U1TXD / U1RXD (Arduino's Serial1 on 17 / 18)
    { 12, 4, SIG_FSPICLK, 1 }, { 11, 4, SIG_FSPID, 1 },       // FSPI on its IO MUX pins (SPI2_FUNC_NUM 4)
    { 13, 4, SIG_FSPIQ, 0 }, { 10, 4, SIG_FSPICS0, 1 },
    { 12, 4, SIG_FSPICLK, 0 }, { 11, 4, SIG_FSPID, 0 },       // ... the other direction: SPI slave
    { 13, 4, SIG_FSPIQ, 1 }, { 10, 4, SIG_FSPICS0, 0 },
};

// signal a pin outputs through its IO MUX function, -1 = none
static int nativeOutSig(int gpio)
{
    int m = muxFn(gpio);
    for (const NativeFn& n : NATIVE) if (n.out && n.gpio == gpio && n.mux == m) return n.sig;
    return -1;
}

// board pin that outputs 'sig', 0 = none
static int outPinFor(int sig, int* gpio = nullptr)
{
    for (int g = 0; g < S3_GPIOS; g++)
    {
        int b = g_gpioToBoard[g];
        if (!b || g_hold[g].on) continue;                       // a held pad does not follow the signal
        if (gpio) *gpio = g;
        if (muxFn(g) == 1) { if ((int)(g_gpio.outSel[g] & 0x1FF) == sig) return b; }
        else if (nativeOutSig(g) == sig) return b;
    }
    return 0;
}

// board pin that feeds input signal 'sig', 0 = none
static int inPinFor(int sig)
{
    uint32_t v = g_gpio.inSel[sig];
    if (v & 0x80) { int g = (int)(v & 0x3F); return gpioExists(g) ? g_gpioToBoard[g] : 0; }
    for (const NativeFn& n : NATIVE)
        if (!n.out && n.sig == sig && muxFn(n.gpio) == n.mux && g_gpioToBoard[n.gpio]) return g_gpioToBoard[n.gpio];
    return 0;
}

static uint32_t pack4(int p0, int p1, int p2, int p3)
{
    return (uint32_t)(p0 & 0xFF) | ((uint32_t)(p1 & 0xFF) << 8) | ((uint32_t)(p2 & 0xFF) << 16) | ((uint32_t)(p3 & 0xFF) << 24);
}

static uint32_t uartBaud(int uart);
static int spiIdleOf(int h);
static bool spisActive(int h);
static void spisRoute(int h);
static void sdRoute();

// RTC I2C (ULP): board pins SCL | SDA << 8 of the pads with RTC function 3, 0 = not in use. It takes the model's bus 1 (or 0)
// when the sketch does not use that I2C controller.
static int g_rtcI2cBus = -1;
static uint32_t rtcI2cPins()
{
    const uint32_t sel = g_rtcio[0xE4 / 4];
    const int sda = (sel >> 30) & 1 ? 3 : 1, scl = (sel >> 28) & 1 ? 2 : 0;
    auto fn3 = [](int g) { return rtcMode(g) && ((g_rtcio[(0x84 + 4 * g) / 4] >> 17) & 3) == 3; };
    return fn3(sda) && fn3(scl) ? pack4(g_gpioToBoard[scl], g_gpioToBoard[sda], 0, 0) : 0;
}

// Called at every matrix / IO MUX change and every slice. Bus numbers are the
// link's (esp32link.h): 0 = I2C0, 1 = I2C1, 4 = UART1, 5 = UART2.
static void updateRouting()
{
    EnterCriticalSection(&g_pushLock);
    BusPins now[6] = {};
    now[0].b = pack4(outPinFor(SIG_I2C0_SCL), outPinFor(SIG_I2C0_SDA), 0, 0);          // I2C0 scl, sda
    now[1].b = pack4(outPinFor(SIG_I2C1_SCL), outPinFor(SIG_I2C1_SDA), 0, 0);          // I2C1 scl, sda
    g_rtcI2cBus = -1;
    if (const uint32_t rp = rtcI2cPins())
        for (int n = 1; n >= 0 && g_rtcI2cBus < 0; n--) if (!now[n].b) { now[n].b = rp; g_rtcI2cBus = n; }
    if (!spisActive(0))                                                                // (a slave is not a master bus)
    {
        now[2].b = pack4(outPinFor(SIG_FSPICLK), outPinFor(SIG_FSPID), inPinFor(SIG_FSPIQ), 0);   // SPI2 clk, mosi, miso
        now[2].c = pack4(outPinFor(SIG_FSPICS0), outPinFor(SIG_FSPICS1), outPinFor(SIG_FSPICS2), 0);
    }
    if (!spisActive(1))
    {
        now[3].b = pack4(outPinFor(SIG_SPI3CLK), outPinFor(SIG_SPI3D), inPinFor(SIG_SPI3Q), 0);   // SPI3
        now[3].c = pack4(outPinFor(SIG_SPI3CS0), outPinFor(SIG_SPI3CS1), outPinFor(SIG_SPI3CS2), 0);
    }
    now[4].b = pack4(outPinFor(SIG_U1), inPinFor(SIG_U1), 0, 0); now[4].c = uartBaud(1);   // UART1 tx, rx
    now[5].b = pack4(outPinFor(SIG_U2), inPinFor(SIG_U2), 0, 0); now[5].c = uartBaud(2);   // UART2 tx, rx
    for (int k = 0; k < 6; k++)
    {
        if (g_busPinsSent[k] && now[k].b == g_busPins[k].b && now[k].c == g_busPins[k].c) continue;
        bool wasEmpty = !g_busPinsSent[k] || g_busPins[k].b == 0;
        g_busPins[k] = now[k];
        g_busPinsSent[k] = true;
        if (wasEmpty && now[k].b == 0) continue;           // nothing routed, nothing to say
        toModel(E32_EV_BUSPINS, (uint16_t)k, now[k].b, now[k].c);
        if ((k == 2 || k == 3) && now[k].b && spiIdleOf(k - 2)) toModel(E32_EV_SPI, (uint16_t)(k - 2), 2u | (1u << 8));   // (the model starts with CLK low)
        static const char* NAMES[6] = { "I2C0", "I2C1", "SPI2", "SPI3", "UART1", "UART2" };
        elog("%s pins (board pins): %u %u %u %u  extra 0x%08X", NAMES[k],
             now[k].b & 0xFF, (now[k].b >> 8) & 0xFF, (now[k].b >> 16) & 0xFF, now[k].b >> 24, now[k].c);
    }
    for (int h = 0; h < 2; h++) spisRoute(h);
    sdRoute();
    LeaveCriticalSection(&g_pushLock);
}

static void updatePwm();
static void rmtRxRoute();
static void pcntRoute();
static void mcRoute();
static void onSync() { updateRouting(); updatePwm(); rmtRxRoute(); pcntRoute(); mcRoute(); }

// ===========================================================================
//  Pulls: IO MUX FUN_WPU (bit 8) / FUN_WPD (bit 7) of every pad. On the S3 the
//  IO MUX has the pulls of every pad (SOC_GPIO_SUPPORT_RTC_INDEPENDENT).
// ===========================================================================
static bool usbPullUp();                          // USB Serial/JTAG owns IO19 / IO20: pull-up on D+ (IO20)
static int gpioPull(int gpio)
{
    if (g_hold[gpio].on) return g_hold[gpio].pull;
    if (gpio == 20 && usbPullUp()) return 1;
    if (gpio < 22 && (g_rtcio[(0x84 + 4 * gpio) / 4] & (1u << 19)))     // pad in RTC mode (MUX_SEL): RTC IO pulls RUE / RDE
    {
        const uint32_t r = g_rtcio[(0x84 + 4 * gpio) / 4];
        return (r & (1u << 27)) ? 1 : (r & (1u << 28)) ? 2 : 0;
    }
    uint32_t m = g_iomux[gpio];
    if (m & (1u << 8)) return 1;
    if (m & (1u << 7)) return 2;
    return 0;
}

// Called at every IO MUX write and once per slice: report pull changes to the model.
static void updatePulls()
{
    for (int g = 0; g < S3_GPIOS; g++)
    {
        int i = g_gpioToBoard[g];
        if (!i) continue;
        uint8_t p = (uint8_t)gpioPull(g);
        if (p != g_lastPull[i])
        {
            g_lastPull[i] = p;
            toModel(E32_EV_PULL, (uint16_t)i, p);
        }
    }
}

// ===========================================================================
//  LEDC (0x60019000). Not in QEMU's S3 machine: the engine is the whole block.
//  8 channels (signals 73..80), 4 timers. The model makes the waveform from
//  E32_EV_PWM (duty, frequency) per board pin.
//  CH CONF0 (0x00 + 0x14 n): bits 0-1 timer, 2 output enable, 3 idle level, 4 para_up.
//  CH DUTY (0x08): duty << 4 (4 fraction bits). CH CONF1 (0x0C): 0-9 scale, 10-19 cycle,
//  20-29 num, 30 inc, 31 duty_start. DUTY_R (0x10): the duty now.
//  TIMER CONF (0xA0 + 8 t): 0-3 resolution bits, 4-21 divider (8 fraction bits), 25 para_up.
//  LEDC_CONF (0xD0): bits 0-1 clock (1 APB 80 MHz, 2 RC_FAST 17.5 MHz, 3 XTAL 40 MHz).
//  The S3 has no per-timer clock choice (tick_sel unused).
//  A new duty starts at para_up with duty_start set: the duty goes "num" steps of "scale"
//  (each step "cycle" PWM periods) and then the fade-end interrupt (INT_RAW bit 4 + n,
//  source 35) is set. A plain duty change is one step of scale 0 (the IDF's way).
//  Not simulated: hpoint (phase), timer pause / reset, timer overflow interrupts and
//  the overflow counter. VALUE reads 0.
// ===========================================================================
enum { LEDC_ADDR = 0x60019000, SIG_LEDC0 = 73, LEDC_NCH = 8 };
static uint32_t g_ledc[0x100 / 4];
struct LedcCh { uint32_t duty16; bool fading; int64_t t0; uint32_t d0, num, cycle, scale; bool inc; };
static LedcCh   g_lch[LEDC_NCH];
static void*    g_ledcIrq = nullptr;
static int      g_ledcIrqLevel = -1;
struct PwmOut { bool on; uint32_t duty1000; uint32_t freq; };
static PwmOut   g_pwm[E32LINK_MAX_PINS];   // what each board pin outputs from the LEDC

static double ledcTimerHz(int t)
{
    const uint32_t sel = g_ledc[0xD0 / 4] & 3, conf = g_ledc[(0xA0 + 8 * t) / 4];
    const double sclk = sel == 1 ? apbHz() : sel == 2 ? 17.5e6 : sel == 3 ? 40e6 : 0.0;
    const uint32_t div = (conf >> 4) & 0x3FFFF, res = conf & 0xF;
    if (!div || sclk == 0.0) return 0.0;
    return sclk * 256.0 / div / (double)(1u << res);
}

static void ledcIrqUpdate()
{
    const int level = (g_ledc[0xC0 / 4] & g_ledc[0xC8 / 4]) ? 1 : 0;
    if (level != g_ledcIrqLevel && g_ledcIrq) { g_ledcIrqLevel = level; setSrcIrq(g_ledcIrq, level); }
}

// Moves the fades on to 'now'; ends the ones that are done (interrupt).
static void ledcRun(int64_t now)
{
    for (int c = 0; c < LEDC_NCH; c++)
    {
        LedcCh& ch = g_lch[c];
        if (!ch.fading) continue;
        const double hz = ledcTimerHz((int)(g_ledc[(0x14 * c) / 4] & 3));
        const double stepNs = hz > 0 ? 1e9 / hz * (ch.cycle ? ch.cycle : 1) : 0;
        uint64_t k = stepNs > 0 ? (uint64_t)((double)(now - ch.t0) / stepNs) : ch.num;
        if (k > ch.num) k = ch.num;
        int64_t d = (int64_t)ch.d0 + (ch.inc ? 1 : -1) * (int64_t)k * ch.scale * 16;
        ch.duty16 = (uint32_t)std::min<int64_t>(std::max<int64_t>(d, 0), 0x7FFFF);
        if (k >= ch.num)
        {
            ch.fading = false;
            g_ledc[0xC0 / 4] |= 1u << (4 + c);
        }
    }
    ledcIrqUpdate();
}

// duty_start: latch DUTY and start the steps of CONF1
static void ledcStart(int c)
{
    const uint32_t conf1 = g_ledc[(0x14 * c + 0x0C) / 4];
    LedcCh& ch = g_lch[c];
    ch.d0 = ch.duty16 = g_ledc[(0x14 * c + 0x08) / 4] & 0x7FFFF;
    ch.scale = conf1 & 0x3FF;
    ch.cycle = (conf1 >> 10) & 0x3FF;
    ch.num = (conf1 >> 20) & 0x3FF;
    ch.inc = (conf1 >> 30) & 1;
    ch.t0 = now_ns();
    ch.fading = true;
    g_ledc[(0x14 * c + 0x0C) / 4] &= ~(1u << 31);
    ledcRun(ch.t0);
}

// What every LEDC-driven board pin outputs; tells the model about changes.
static void updatePwm()
{
    EnterCriticalSection(&g_pushLock);           // vCPU thread (writes) and main thread (slices)
    for (int g = 0; g < S3_GPIOS; g++)
    {
        int i = g_gpioToBoard[g];
        if (!i) continue;
        const uint32_t sel = g_gpio.outSel[g];
        const int sig = muxFn(g) == 1 && !padLocked(i) ? (int)(sel & 0x1FF) : -1;
        PwmOut st = { false, 0, 0 };
        if (sig >= SIG_LEDC0 && sig < SIG_LEDC0 + LEDC_NCH)
        {
            const int c = sig - SIG_LEDC0;
            const uint32_t conf = g_ledc[(0x14 * c) / 4];
            const int timer = (int)(conf & 3);
            const uint32_t res = g_ledc[(0xA0 + 8 * timer) / 4] & 0xF;
            double duty;
            if (conf & (1u << 2)) duty = g_lch[c].duty16 / 16.0 / (double)(1u << res) * 100.0;   // output enabled
            else duty = (conf & (1u << 3)) ? 100.0 : 0.0;                                         // idle level
            if (sel & (1u << 9)) duty = 100.0 - duty;                                             // inverted in the matrix
            duty = std::min(std::max(duty, 0.0), 100.0);
            st.on = true;
            st.duty1000 = (uint32_t)(duty * 1000.0 + 0.5);
            st.freq = (uint32_t)(ledcTimerHz(timer) + 0.5);
        }
        PwmOut& old = g_pwm[i];
        if (st.on != old.on || (st.on && (st.duty1000 != old.duty1000 || st.freq != old.freq)))
        {
            old = st;
            if (st.on) toModel(E32_EV_PWM, (uint16_t)i, st.duty1000, st.freq);
            else toModel(E32_EV_PWM, (uint16_t)i, 0xFFFFFFFFu, 0);
            static int logged = 0;
            if (logged < 30)
            {
                logged++;
                if (st.on) elog("PWM on GPIO%d: %u Hz, duty %.3f %%", g, st.freq, st.duty1000 / 1000.0);
                else elog("PWM off on GPIO%d", g);
            }
        }
    }
    LeaveCriticalSection(&g_pushLock);
}

static uint64_t ledc_read(void*, uint64_t addr, unsigned)
{
    addr &= 0xFC;
    if (addr < 0x14 * LEDC_NCH)
    {
        const int c = (int)(addr / 0x14);
        switch (addr % 0x14)
        {
        case 0x00: return g_ledc[addr / 4] & ~(1u << 4);
        case 0x10: ledcRun(now_ns()); return g_lch[c].duty16;
        }
        return g_ledc[addr / 4];
    }
    if (addr >= 0xA0 && addr < 0xC0) return (addr & 4) ? 0 : (g_ledc[addr / 4] & ~(1u << 25));
    if (addr == 0xC4) return g_ledc[0xC0 / 4] & g_ledc[0xC8 / 4];
    if (addr == 0xCC) return 0;
    return g_ledc[addr / 4];
}

static void ledc_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    addr &= 0xFC;
    const uint32_t v = (uint32_t)data;
    ledcRun(now_ns());
    if (addr == 0xCC) g_ledc[0xC0 / 4] &= ~v;                          // INT_CLR
    else if (addr == 0xC4) {}                                          // INT_ST: read only
    else g_ledc[addr / 4] = v;
    if (addr < 0x14 * LEDC_NCH)
    {
        const int c = (int)(addr / 0x14);
        const uint32_t k = (uint32_t)(addr % 0x14);
        const bool start = (g_ledc[(0x14 * c + 0x0C) / 4] >> 31) & 1;
        if (start && ((k == 0x00 && (v & (1u << 4))) || k == 0x0C)) ledcStart(c);
    }
    ledcIrqUpdate();
    updatePwm();
}

static void ledcReset()
{
    memset(g_ledc, 0, sizeof(g_ledc));
    memset(g_lch, 0, sizeof(g_lch));
    memset(g_pwm, 0, sizeof(g_pwm));             // the model forgets its PWM outputs on reset
    ledcIrqUpdate();
}

// ===========================================================================
//  SAR ADC, one-shot reads (analogRead): the IDF uses the RTC controller in the SENS
//  block (0x60008800, not in QEMU). ADC1 = MEAS1_CTRL2 (0x0C), ADC2 = MEAS2_CTRL2 (0x30):
//  bits 19-28 channel mask (en_pad), 17 start, 16 done, 0-15 data. Attenuation per channel
//  in SAR_ATTEN1 (0x14) / SAR_ATTEN2 (0x38), 2 bits each. A conversion is done at once
//  (start 0 -> 1). Link channel numbers (E32_EV_ADC a): ADC1 ch n = n (GPIO1-10),
//  ADC2 ch n = 10 + n (GPIO11-20).
//  The model sends 12-bit values with 3.3 V = 4095, whatever the attenuation is.
//  12 dB (the Arduino default): passed on as they are (as the C3 engine). 0 / 2.5 / 6 dB:
//  the chip's smaller input range, full scale 950 / 1250 / 1750 mV (S3 datasheet); above it 4095.
//  Not simulated: the digital controller (analogContinuous), ADC2 arbiter conflicts with Wi-Fi.
// ===========================================================================
enum { SENS_ADDR = 0x60008800, ADC_NCH = 20 };
static uint32_t g_sens[0x400 / 4];
static uint16_t g_adcRaw[ADC_NCH];             // from the model: 3.3 V = 4095

static uint32_t adcConvert(int unit, int ch)
{
    if (ch < 0 || ch > 9) return 0;
    const int atten = (int)(g_sens[(unit ? 0x38 : 0x14) / 4] >> (ch * 2)) & 3;
    uint32_t v = g_adcRaw[unit * 10 + ch];
    if (atten < 3)
    {
        static const uint32_t FULL_MV[3] = { 950, 1250, 1750 };
        v = (uint32_t)((uint64_t)v * 3300u / FULL_MV[atten]);
        if (v > 4095) v = 4095;
    }
    static int logged = 0;
    if (logged < 20) { logged++; elog("ADC%d ch%d (atten %d) -> %u", unit + 1, ch, atten, v); }
    return v;
}

static bool touchSensRead(uint32_t a, uint32_t& v);
static void touchSensWritten(uint32_t a, uint32_t v);
static bool ulpSensRead(uint32_t a, uint32_t& v);
static void ulpSensWritten(uint32_t a, uint32_t v, uint32_t old);
// Temperature sensor: T = 0.4386 x out - 27.88 x offset - 20.52 (IDF, S3). The offset is the measuring range, set by the driver in
// the analog register 0x69 / 6 bits 0-3 (radio_write sees it). The IDF cuts the result to whole degrees towards 0: out is rounded so
// that a whole temperature comes back as itself.
static int g_tempC100 = 2500;                     // chip temperature in 1/100 C (E32_EV_TEMP)
static uint8_t g_tsensDac = 15;                   // range setting
static uint32_t tsensOut()
{
    int offset = 0;                               // 15: -10..80 C
    switch (g_tsensDac) { case 5: offset = -2; break; case 7: offset = -1; break; case 11: offset = 1; break; case 10: offset = 2; break; }
    const double x = (g_tempC100 / 100.0 + 27.88 * offset + 20.52) / 0.4386;
    const double r = g_tempC100 >= 0 ? ceil(x - 1e-6) : floor(x + 1e-6);
    return r < 0 ? 0u : r > 255 ? 255u : (uint32_t)r;
}

static uint64_t sens_read(void*, uint64_t addr, unsigned)
{
    addr &= 0x3FC;
    uint32_t tv;
    if (touchSensRead((uint32_t)addr, tv) || ulpSensRead((uint32_t)addr, tv)) return tv;
    if (addr == 0x40) return g_sens[addr / 4] & ~(0xFFu << 22);       // SAR_SLAVE_ADDR1: meas_status = 0 (idle)
    // SAR_TSENS_CTRL: temperature sensor always ready (the Wi-Fi PHY start waits on tsens_ready)
    if (addr == 0x50) return (g_sens[addr / 4] & ~0x1FFu) | 0x100u | tsensOut();
    return g_sens[addr / 4];
}

static void sens_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    addr &= 0x3FC;
    uint32_t v = (uint32_t)data;
    const uint32_t old = g_sens[addr / 4];
    if (addr == 0x0C || addr == 0x30)                                  // MEAS1_CTRL2 / MEAS2_CTRL2
    {
        v = (v & ~0x1FFFFu) | (old & 0x1FFFFu);                        // done + data: read only
        if (!(v & (1u << 17))) v &= ~(1u << 16);                       // start 0: not done
        else if (!(old & (1u << 17)))                                  // start 0 -> 1: convert
        {
            const uint32_t pads = (v >> 19) & 0x3FF;
            int ch = -1;
            for (int i = 0; i < 10; i++) if (pads & (1u << i)) { ch = i; break; }
            v = (v & ~0xFFFFu) | adcConvert(addr == 0x30, ch) | (1u << 16);
        }
    }
    g_sens[addr / 4] = v;
    touchSensWritten((uint32_t)addr, v);
    ulpSensWritten((uint32_t)addr, v, old);
}

// ===========================================================================
//  Bus steps (I2C, SPI): the engine asks the model and WAITS for the answer while
//  the model clocks the bits on the pins in Proteus; QEMU's clock stands still.
//  Afterwards the clock is moved forward by the time the step took in Proteus
//  (icount: virtual time = qemu_icount_bias + instructions x 2^shift ns), so millis(),
//  delay() and timeouts include the bus time, as on the real chip.
//  Written like QEMU does: spin lock + seqlock. TimersState layout as the C3's (DWARF).
// ===========================================================================
enum { OFS_TS_SEQLOCK = 0x10, OFS_TS_SPIN = 0x14, OFS_TS_SHIFT = 0x1a, OFS_TS_ICOUNT_BIAS = 0x28 };
static uint8_t* g_timersState = nullptr;

static void advanceVirtualClock(int64_t ns)
{
    if (!g_timersState || ns <= 0) return;
    volatile LONG* spin = (volatile LONG*)(g_timersState + OFS_TS_SPIN);
    volatile LONG* seq = (volatile LONG*)(g_timersState + OFS_TS_SEQLOCK);
    while (InterlockedCompareExchange(spin, 1, 0) != 0) YieldProcessor();
    InterlockedIncrement(seq);                    // odd: readers retry
    *(volatile int64_t*)(g_timersState + OFS_TS_ICOUNT_BIAS) += ns;
    InterlockedIncrement(seq);                    // even again
    InterlockedExchange(spin, 0);
}

// The firmware polls a register until something is done at 'until' (virtual ns): every poll leaves QEMU's fast code (~0.4 us), a loop
// can make 28 million a second. While the other core sleeps, the wait is jumped over instead: never past QEMU's next timer (our slice
// is one). The polling core leaves its loop afterwards, so that QEMU counts its instruction budget again and timers stay on time.
static int64_t (*q_deadline_ns_all)(int, int) = nullptr;
static void (*q_cpu_exit)(void*) = nullptr;
static void skipWait(int64_t until)
{
    static const bool off = getenv("ETREE_NOSKIP") != nullptr;
    if (off || !q_deadline_ns_all || !q_cpu_exit) return;
    uint8_t* cpu[2] = { g_soc + SOC_CPU, g_soc + SOC_CPU + CPU_SIZE };
    const bool h0 = *(uint32_t*)(cpu[0] + OFS_CPU_HALTED) != 0, h1 = *(uint32_t*)(cpu[1] + OFS_CPU_HALTED) != 0;
    if (h0 == h1) return;                         // both work: the other one would lose the time
    int64_t n = until - now_ns();
    const int64_t d = q_deadline_ns_all(QEMU_CLOCK_VIRTUAL_, -1);
    if (d >= 0 && d < n) n = d;
    if (n < 200) return;
    advanceVirtualClock(n);
    q_cpu_exit(h0 ? cpu[1] : cpu[0]);
}

static uint32_t busCall(uint16_t type, uint16_t bus, uint32_t b, uint32_t c)
{
    updateRouting();
    LONG seq = InterlockedIncrement(&g_sh->busReqSeq);
    E32Event e;
    memset(&e, 0, sizeof(e));
    e.ns = now_ns();
    e.type = type;
    e.a = bus;
    e.b = b;
    e.c = c;
    e.reserved = (uint32_t)seq;
    EnterCriticalSection(&g_pushLock);
    while (!e32_push(&g_sh->toModel, e))
    {
        if (g_sh->quit) quitNow();
        SetEvent(g_reachedEvt);
        Sleep(0);
    }
    LeaveCriticalSection(&g_pushLock);
    SetEvent(g_reachedEvt);                      // wake the model: it stops its slice and does the bus step

    HANDLE h[2] = { g_grantEvt, g_parent };
    for (;;)
    {
        if (g_sh->quit) quitNow();
        if (InterlockedCompareExchange(&g_sh->busRespSeq, 0, 0) == seq) break;
        DWORD w = WaitForMultipleObjects(2, h, FALSE, 200);
        if (w == WAIT_OBJECT_0 + 1) quitNow();
    }
    advanceVirtualClock(g_sh->busElapsedNs);      // the firmware's clock catches up with Proteus
    return (uint32_t)g_sh->busResp;
}

// ===========================================================================
//  I2C master x2 (I2C0 0x60013000, I2C1 0x60027000; sources 42 / 43). Not in QEMU's
//  S3 machine: the engine is the whole block (the command logic of QEMU's esp32_i2c.c,
//  C3 opcodes). A transaction runs inside the CTR write that sets trans_start (bit 5):
//  the commands COMD0..7 (0x58.., bits 0-7 byte count, 8 ack check, 9 ack expected,
//  10 ack value, 11-13 opcode: 6 (RE)START, 1 WRITE, 3 READ, 2 STOP, 4 END; bit 31 done)
//  run until STOP (trans_complete, INT bit 7) or END (end_detect, bit 3: the bus stays
//  taken, the next trans_start goes on). A NACK with ack check: nack (bit 10), it stops.
//  FIFO: DATA (0x1C) pushes TX / pops RX, 32 bytes each; also the FIFO RAM at 0x100 / 0x180.
//  Each START / byte / STOP is a bus step (E32_EV_I2C, see esp32link.h): the model clocks
//  it on the pins and answers ACK / NACK or the byte read.
//  Not simulated: 10-bit addresses, non-FIFO mode, arbitration,
//  SCL stretching timeouts.
// ===========================================================================
enum { ETS_I2C0_INTR_SOURCE = 42, ETS_I2C1_INTR_SOURCE = 43 };
static const uint64_t I2C_ADDR[2] = { 0x60013000ull, 0x60027000ull };
struct I2cState
{
    uint32_t reg[0x100 / 4];
    uint8_t  tx[32], rx[32];
    int      txR, txN, rxR, rxN;
    bool     busTaken;                           // after START, until STOP
    void*    irq;
    int      irqLevel;
};
static I2cState g_i2c[2];

static void i2cIrqUpdate(int n)
{
    I2cState& s = g_i2c[n];
    const int level = (s.reg[0x20 / 4] & s.reg[0x28 / 4]) ? 1 : 0;
    if (level != s.irqLevel && s.irq) { s.irqLevel = level; setSrcIrq(s.irq, level); }
}

// SCL frequency from the timing registers (i2c_ll_set_bus_timing): period = (low + 1) + high + wait_high
// cycles of sclk = XTAL 40 MHz (or RC_FAST 17.5 MHz) / (sclk_div_num + 1).
static uint32_t i2cHz(int n)
{
    const uint32_t* r = g_i2c[n].reg;
    const uint32_t clk = r[0x54 / 4];
    const double sclk = (((clk >> 20) & 1) ? 17.5e6 : 40e6) / ((clk & 0xFF) + 1);
    const uint32_t lo = r[0x00 / 4] & 0x1FF, hi = r[0x38 / 4] & 0x1FF, wait = (r[0x38 / 4] >> 9) & 0x7F;
    const uint32_t cyc = lo + 1 + hi + wait;
    if (cyc < 10) return 100000;
    uint32_t f = (uint32_t)(sclk / cyc + 0.5);
    return f > 1000000 ? 1000000 : f;
}

static uint8_t i2cTxPop(I2cState& s)
{
    if (!s.txN) { s.reg[0x20 / 4] |= 1u << 6; return 0xFF; }     // TX FIFO underflow
    uint8_t v = s.tx[s.txR];
    s.txR = (s.txR + 1) & 31;
    s.txN--;
    return v;
}

static void i2cRxPush(I2cState& s, uint8_t v)
{
    if (s.rxN == 32) { s.reg[0x20 / 4] |= 1u << 2; return; }      // RX FIFO overflow
    s.rx[(s.rxR + s.rxN) & 31] = v;
    s.rxN++;
}

static void i2cTransaction(int n)
{
    I2cState& s = g_i2c[n];
    const uint32_t hz = i2cHz(n);
    bool restart = false;                       // a START was given: the next WRITE starts with the address
    for (int i = 0; i < 8; i++)
    {
        uint32_t& cmd = s.reg[(0x58 + 4 * i) / 4];
        const uint32_t op = (cmd >> 11) & 7, num = cmd & 0xFF;
        const bool ackCheck = (cmd >> 8) & 1, ackExp = (cmd >> 9) & 1;
        cmd |= 1u << 31;                         // done
        if (op == 6) { restart = true; continue; }
        if (op == 1)                             // WRITE
        {
            for (uint32_t k = 0; k < num; k++)
            {
                const uint8_t b = i2cTxPop(s);
                uint32_t ack;
                if (restart)                     // the address byte: START (repeated if the bus is taken) + address
                {
                    restart = false;
                    s.busTaken = true;
                    ack = busCall(E32_EV_I2C, (uint16_t)n, ((b & 1) ? 0u : 1u) | ((uint32_t)(b >> 1) << 8), hz);
                }
                else ack = busCall(E32_EV_I2C, (uint16_t)n, 5u | ((uint32_t)b << 8), hz);
                if (ackCheck && (ack & 1) != (uint32_t)ackExp)
                {
                    s.reg[0x20 / 4] |= 1u << 10;          // NACK: the controller stops here
                    s.reg[0x08 / 4] |= 1u;                // resp_rec
                    busCall(E32_EV_I2C, (uint16_t)n, 3u, hz);   // (STOP: the bus is free again for the model)
                    s.busTaken = false;
                    i2cIrqUpdate(n);
                    return;
                }
            }
            continue;
        }
        if (op == 3)                             // READ (the model ACKs / NACKs from what follows)
        {
            for (uint32_t k = 0; k < num; k++) i2cRxPush(s, (uint8_t)(busCall(E32_EV_I2C, (uint16_t)n, 6u, hz) & 0xFF));
            continue;
        }
        if (op == 2)                             // STOP
        {
            busCall(E32_EV_I2C, (uint16_t)n, 3u, hz);
            s.busTaken = false;
            s.reg[0x20 / 4] |= 1u << 7;
            break;
        }
        if (op == 4) { s.reg[0x20 / 4] |= 1u << 3; break; }   // END: wait for the next trans_start
    }
    i2cIrqUpdate(n);
}

// ---------------------------------------------------------------------------
//  I2C slave (Wire.begin(address)), copy of the C3 engine's for two buses: CTR bit 4
//  ms_mode = 0 and an address in SLAVE_ADDR (0x10). The model is the slave on the pins:
//  E32_EV_I2CS_CONF / _TX to it, E32_EV_I2CS back.
//  Clock stretching (SCL_STRETCH_CONF 0x84: bit 10 enable, 11 clear): the model holds SCL
//  low by itself at the exact moment and tells the cause (SR bits 14-15: 0 the master starts
//  a read, 1 TX FIFO empty, 2 RX FIFO full) -> interrupt 16; the firmware fills / empties the
//  FIFO and writes the clear bit -> SCL released. trans_complete (7) comes at STOP only.
//  Not simulated: 10-bit addresses, general call.
// ---------------------------------------------------------------------------
enum { I2C_FIFO_LEN = 32 };
enum { I2CI_RX_WM = 1 << 0, I2CI_TX_WM = 1 << 1, I2CI_RX_OVF = 1 << 2, I2CI_TRANS_DONE = 1 << 7, I2CI_START = 1 << 9, I2CI_STRETCH = 1 << 16 };
struct I2cSlave
{
    uint32_t cause = 0, rxTaken = 0;                        // rxTaken: bytes read by the firmware, not yet told to the model
    bool rw = false, addressed = false, busy = false, stretching = false;
};
static I2cSlave             g_i2cs[2];
static std::deque<uint32_t> g_i2csQueue[2];                 // events from the model that still wait (i2csDrain)
static uint64_t             g_i2csSent[2];
static QemuTimerStorage     g_i2csTimer[2];
static bool                 g_i2csTimerOn[2];

static bool i2csActive(int n) { return !(g_i2c[n].reg[0x04 / 4] & 0x10) && (g_i2c[n].reg[0x10 / 4] & 0x7FFF) != 0; }
static bool i2csTxLow(int n) { return (uint32_t)g_i2c[n].txN <= ((g_i2c[n].reg[0x18 / 4] >> 5) & 0x1F); }

static void i2csConf(int n)                                 // tell the model when the slave starts / stops / changes
{
    const uint32_t* r = g_i2c[n].reg;
    const uint32_t addr = i2csActive(n) ? 0x80000000u | (r[0x10 / 4] & 0x7F) : 0;
    const uint32_t stretch = addr ? (r[0x84 / 4] >> 10) & 1 : 0;
    const uint64_t want = addr | ((uint64_t)stretch << 32);
    if (want == g_i2csSent[n]) return;
    const bool sameSlave = (uint32_t)g_i2csSent[n] == addr;
    g_i2csSent[n] = want;
    if (!sameSlave)
    {
        g_i2cs[n] = I2cSlave();
        g_i2csQueue[n].clear();
        I2cState& s = g_i2c[n];
        s.txR = s.txN = s.rxR = s.rxN = 0;
    }
    toModel(E32_EV_I2CS_CONF, (uint16_t)n, addr, stretch);
    if (!addr) elog("I2C%d slave off", n);
    else elog("I2C%d slave on, address 0x%02X, clock stretching %s%s", n, addr & 0x7F, stretch ? "on" : "off",
              (r[0x10 / 4] >> 31) ? " (10-bit address: not simulated)" : "");
}
static void i2csTaken(int n, bool flush)                    // the model counts the free places of the RX FIFO
{
    I2cSlave& S = g_i2cs[n];
    if (S.rxTaken && (flush || !g_i2c[n].rxN)) { toModel(E32_EV_I2CS_TX, (uint16_t)n, 0x400u | S.rxTaken); S.rxTaken = 0; }
}
static void i2csApply(int n, int op, int data)
{
    I2cSlave& S = g_i2cs[n];
    I2cState& s = g_i2c[n];
    uint32_t& raw = s.reg[0x20 / 4];
    switch (op)
    {
    case 0: S.busy = S.addressed = true; S.rw = data != 0; raw |= I2CI_START; break;   // (repeated) START with our address
    case 1:                                                 // byte from the master
        if (s.rxN < I2C_FIFO_LEN) i2cRxPush(s, (uint8_t)data);
        else { raw |= I2CI_RX_OVF; S.rxTaken++; i2csTaken(n, true); }
        if ((uint32_t)s.rxN >= (s.reg[0x18 / 4] & 0x1F)) raw |= I2CI_RX_WM;
        break;
    case 2:                                                 // byte sent to the master
        if (s.txN) i2cTxPop(s);
        if (i2csTxLow(n)) raw |= I2CI_TX_WM;
        break;
    case 3: raw |= I2CI_TRANS_DONE; S.busy = S.addressed = false; break;               // STOP
    case 4: S.cause = (uint32_t)data & 3; S.stretching = true; raw |= I2CI_STRETCH; break;   // the model holds SCL low
    }
    i2cIrqUpdate(n);
}
// The Arduino interrupt handler reads the FIFO count once and then handles every active interrupt with it: STOP + the
// next read in the same interrupt made an extra, wrong byte. On a real chip these are microseconds apart, so: while an
// interrupt that is enabled waits for the firmware, later events wait too (until 20 us after it was cleared).
static void i2csDrain(int n)
{
    const uint32_t wait = I2CI_RX_WM | I2CI_TRANS_DONE | I2CI_STRETCH;
    const uint32_t* r = g_i2c[n].reg;
    while (!g_i2csQueue[n].empty() && !g_i2csTimerOn[n] && !(r[0x20 / 4] & r[0x28 / 4] & wait))
    {
        const uint32_t e = g_i2csQueue[n].front();
        g_i2csQueue[n].pop_front();
        i2csApply(n, (int)(e & 0xFF), (int)((e >> 8) & 0xFF));
    }
}
static void i2csTimerCb(void* opaque) { const int n = (int)(intptr_t)opaque; g_i2csTimerOn[n] = false; i2csDrain(n); }
static void i2csEvent(int n, uint32_t e)                    // from the model
{
    if (n > 1 || !i2csActive(n)) return;
    g_i2csQueue[n].push_back(e);
    i2csDrain(n);
}
static uint32_t i2csStatus(int n)                           // SR in slave mode
{
    const I2cSlave& S = g_i2cs[n];
    return ((uint32_t)S.rw << 1) | ((uint32_t)S.busy << 4) | ((uint32_t)S.addressed << 5) | ((uint32_t)g_i2c[n].rxN << 8)
         | (S.cause << 14) | ((uint32_t)g_i2c[n].txN << 18);
}
static void i2csIntWritten(int n)                           // INT_CLR / INT_ENA: waiting events go on 20 us later
{
    if (g_i2csQueue[n].empty() || g_i2csTimerOn[n]) return;
    g_i2csTimerOn[n] = true;
    q_timer_mod_ns(&g_i2csTimer[n], now_ns() + 20000);
}

static uint64_t i2c_read(void* opaque, uint64_t addr, unsigned)
{
    const int n = (int)(intptr_t)opaque;
    I2cState& s = g_i2c[n];
    addr &= 0x1FC;
    switch (addr)
    {
    case 0x04: return s.reg[addr / 4] & ~((1u << 5) | (1u << 10) | (1u << 11));   // self-clearing bits
    case 0x08:
        if (i2csActive(n)) return i2csStatus(n);
        return (s.reg[addr / 4] & 1u) | (s.busTaken ? 1u << 4 : 0) | ((uint32_t)s.rxN << 8) | ((uint32_t)s.txN << 18);
    case 0x14: return (uint32_t)s.rxR | ((uint32_t)((s.rxR + s.rxN) & 31) << 5)
                    | ((uint32_t)s.txR << 10) | ((uint32_t)((s.txR + s.txN) & 31) << 15);
    case 0x1C:
    {
        if (!s.rxN) { s.reg[0x20 / 4] |= 1u << 12; i2cIrqUpdate(n); return 0; }   // RX FIFO underflow
        uint8_t v = s.rx[s.rxR];
        s.rxR = (s.rxR + 1) & 31;
        s.rxN--;
        if (i2csActive(n)) { g_i2cs[n].rxTaken++; i2csTaken(n, false); }
        return v;
    }
    case 0x2C: return s.reg[0x20 / 4] & s.reg[0x28 / 4];
    case 0x24: return 0;
    case 0xF8: return 0x20070201;                                                   // DATE
    }
    if (addr >= 0x180) return s.rx[((addr - 0x180) / 4) & 31];                     // RX FIFO RAM
    if (addr >= 0x100) return s.tx[((addr - 0x100) / 4) & 31];                     // TX FIFO RAM
    return s.reg[addr / 4];
}

static void i2c_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    const int n = (int)(intptr_t)opaque;
    I2cState& s = g_i2c[n];
    const uint32_t v = (uint32_t)data;
    addr &= 0x1FC;
    switch (addr)
    {
    case 0x04:
        s.reg[addr / 4] = v;
        if (v & (1u << 10)) s.busTaken = false;                                    // fsm_rst
        if ((v & (1u << 5)) && (v & (1u << 4))) i2cTransaction(n);                 // trans_start, master
        i2csConf(n);
        return;
    case 0x10: s.reg[addr / 4] = v; i2csConf(n); return;                           // SLAVE_ADDR
    case 0x84:                                                                     // SCL_STRETCH_CONF
        s.reg[addr / 4] = v & ~(1u << 11);
        i2csConf(n);
        if (i2csActive(n) && (v & (1u << 11)) && g_i2cs[n].stretching)
        { g_i2cs[n].stretching = false; i2csTaken(n, true); toModel(E32_EV_I2CS_TX, (uint16_t)n, 0x200); }
        return;
    case 0x08: case 0x14: case 0x2C: return;                                       // read only
    case 0x18:
        s.reg[addr / 4] = v;
        if (i2csActive(n))
        {
            if (v & (1u << 12)) { g_i2cs[n].rxTaken += (uint32_t)s.rxN; s.rxR = s.rxN = 0; i2csTaken(n, true); }
            if (v & (1u << 13)) toModel(E32_EV_I2CS_TX, (uint16_t)n, 0x100);
        }
        if (v & (1u << 12)) s.rxR = s.rxN = 0;
        if (v & (1u << 13)) s.txR = s.txN = 0;
        return;
    case 0x1C:
        if (s.txN == 32) { s.reg[0x20 / 4] |= 1u << 11; i2cIrqUpdate(n); return; } // TX FIFO overflow
        s.tx[(s.txR + s.txN) & 31] = (uint8_t)v;
        s.txN++;
        if (i2csActive(n)) toModel(E32_EV_I2CS_TX, (uint16_t)n, v & 0xFF);
        return;
    case 0x24: s.reg[0x20 / 4] &= ~v; i2cIrqUpdate(n); i2csIntWritten(n); return;   // INT_CLR
    case 0x28:                                                                     // INT_ENA
        if (i2csActive(n) && (v & ~s.reg[addr / 4] & I2CI_TX_WM) && i2csTxLow(n)) s.reg[0x20 / 4] |= I2CI_TX_WM;
        s.reg[addr / 4] = v;
        i2cIrqUpdate(n);
        i2csIntWritten(n);
        return;
    }
    if (addr >= 0x180) return;
    if (addr >= 0x100) { s.tx[((addr - 0x100) / 4) & 31] = (uint8_t)v; return; }
    s.reg[addr / 4] = v;
}

static void i2cReset()
{
    for (int n = 0; n < 2; n++)
    {
        I2cState& s = g_i2c[n];
        void* irq = s.irq;
        memset(&s, 0, sizeof(s));
        s.irq = irq;
        s.irqLevel = -1;
        s.reg[0x04 / 4] = 0x20B;                 // CTR reset (TRM)
        g_i2cs[n] = I2cSlave();                  // (the model forgets the slave at a reset too)
        g_i2csQueue[n].clear();
        g_i2csSent[n] = 0;
        i2cIrqUpdate(n);
    }
}

// ===========================================================================
//  GDMA (0x6003F000, 5 channels, QEMU's esp_gdma.c). The engine's own devices move
//  their data with QEMU's functions (esp_gdma_read_channel = OUT memory -> device,
//  esp_gdma_write_channel = IN device -> memory). S3 layout: channel n IN block at
//  0xC0 n (PERI_SEL + 0x48), OUT block at 0xC0 n + 0x60 (PERI_SEL + 0xA8).
//  Peripheral IDs: SPI2 0, SPI3 1, UHCI 2, I2S0 3, I2S1 4, LCD_CAM 5, AES 6, SHA 7, ADC 8, RMT 9.
// ===========================================================================
enum { GDMA_ADDR = 0x6003F000, GDMA_NCH = 5, GDMA_PERI_SPI2 = 0, GDMA_PERI_SPI3 = 1 };
typedef bool (*gdma_xfer_fn)(void* gdma, uint32_t chan, uint8_t* buf, uint32_t size);
static gdma_xfer_fn q_gdma_read, q_gdma_write;
static void (*q_phys_rw)(uint64_t addr, void* buf, uint64_t len, bool isWrite) = nullptr;   // cpu_physical_memory_rw

static int gdmaChannel(int periph, int dir)        // dir 0 = IN, 1 = OUT; -1 = none
{
    for (int ch = 0; ch < GDMA_NCH; ch++)
    {
        uint32_t v = 0;
        q_phys_rw(GDMA_ADDR + 0xC0ull * ch + (dir ? 0xA8 : 0x48), &v, 4, false);
        if ((int)(v & 0x3F) == periph) return ch;
    }
    return -1;
}

// ===========================================================================
//  SPI2 (FSPI, 0x60024000, source 21) and SPI3 (0x60025000, source 22) masters.
//  Not in QEMU's S3 machine: the engine is the controller (soc/spi_struct.h, the
//  C3's GP-SPI layout). A transaction starts when the firmware sets CMD.usr (bit 24):
//  command, address and data phases are clocked byte by byte by the model on the pins
//  (E32_EV_SPI a = 0 SPI2 / 1 SPI3; BUSPINS bus 2 / 3) while the firmware waits, then
//  CMD.usr reads 0 and DMA_INT_RAW.trans_done (bit 12) is set.
//  Data in CPU mode: W0..W15 (0x98..0xD4), byte 0 = bits 0-7 of W0.
//  Mode: CPOL = MISC.ck_idle_edge (bit 29), CPHA = CPOL ^ USER.ck_out_edge (bit 9),
//  bit order CTRL.wr_bit_order (bit 25). Clock: CLK_GATE.mst_clk_sel (bit 2) 1 = 80 MHz,
//  0 = XTAL 40 MHz; CLOCK bit 31 = undivided, else / (pre + 1) / (n + 1).
//  CS0..CS2: MISC bits 0-2 = disabled; low during the transaction, MISC bit 30 keeps it low.
//  DMA mode (DMA_CONF bits 27 rx / 28 tx): the data comes from / goes to the GDMA channel
//  connected to the host.
//  Slave mode (SLAVE bit 26): see "SPI slave" below.
//  Not simulated: dual / quad / octal lines, dummy cycles (skipped).
// ===========================================================================
enum { SPI_CMD = 0x00, SPI_ADDR_R = 0x04, SPI_CTRL = 0x08, SPI_CLOCK = 0x0C, SPI_USER = 0x10, SPI_USER1 = 0x14, SPI_USER2 = 0x18,
       SPI_MS_DLEN = 0x1C, SPI_MISC = 0x20, SPI_DMA_CONF = 0x30, SPI_INT_ENA = 0x34, SPI_INT_CLR = 0x38, SPI_INT_RAW = 0x3C,
       SPI_INT_ST = 0x40, SPI_INT_SET = 0x44, SPI_W0 = 0x98, SPI_SLAVE = 0xE0, SPI_CLK_GATE = 0xE8, SPI_DATE = 0xF0 };
enum { ETS_SPI2_INTR_SOURCE = 21, ETS_SPI3_INTR_SOURCE = 22 };
static const uint64_t SPI_ADDR_BASE[2] = { 0x60024000ull, 0x60025000ull };
static const int SPI_SIG[2][6] = { { SIG_FSPICLK, SIG_FSPID, SIG_FSPIQ, SIG_FSPICS0, SIG_FSPICS1, SIG_FSPICS2 },
                                   { SIG_SPI3CLK, SIG_SPI3D, SIG_SPI3Q, SIG_SPI3CS0, SIG_SPI3CS1, SIG_SPI3CS2 } };
struct SpiHost { uint32_t r[0x100 / 4]; void* irq; int irqLevel; int idle; };
static SpiHost g_spi[2];

static uint32_t& spiR(int h, uint32_t ofs) { return g_spi[h].r[ofs / 4]; }
static int spiIdleOf(int h) { return g_spi[h].idle; }

static void spiIrqUpdate(int h)
{
    const int level = (spiR(h, SPI_INT_RAW) & spiR(h, SPI_INT_ENA)) ? 1 : 0;
    if (level != g_spi[h].irqLevel && g_spi[h].irq) { g_spi[h].irqLevel = level; setSrcIrq(g_spi[h].irq, level); }
}

static uint8_t spiBuf(int h, int k) { return (uint8_t)(g_spi[h].r[SPI_W0 / 4 + ((k >> 2) & 15)] >> ((k & 3) * 8)); }
static void spiBufSet(int h, int k, uint8_t v)
{
    uint32_t& w = g_spi[h].r[SPI_W0 / 4 + ((k >> 2) & 15)];
    const int s = (k & 3) * 8;
    w = (w & ~(0xFFu << s)) | ((uint32_t)v << s);
}

// E32_EV_SPI c: bit 0 CPOL, bit 1 CPHA, bit 2 LSB first; bits 8-31 SPI clock in kHz
static uint32_t spiModeWord(int h)
{
    const uint32_t cpol = (spiR(h, SPI_MISC) >> 29) & 1;
    const uint32_t cpha = cpol ^ ((spiR(h, SPI_USER) >> 9) & 1);
    const uint32_t lsb = (spiR(h, SPI_CTRL) >> 25) & 1;
    const uint32_t clk = spiR(h, SPI_CLOCK);
    const uint32_t base = (spiR(h, SPI_CLK_GATE) & 4) ? (uint32_t)(apbHz() / 1000.0 + 0.5) : 40000u;
    uint32_t khz = (clk & 0x80000000u) ? base : base / ((((clk >> 18) & 0xF) + 1) * (((clk >> 12) & 0x3F) + 1));
    if (!khz) khz = 1;
    return cpol | (cpha << 1) | (lsb << 2) | (khz << 8);
}

static void spiLog(int h, const char* item)
{
    static int count[2];
    static char line[2][160];
    static size_t n[2];
    if (count[h] >= 2000) return;
    count[h]++;
    const size_t k = strlen(item);
    if (n[h] + k >= sizeof(line[h]) - 1) { elog("SPI%d out/in:%s", h + 2, line[h]); n[h] = 0; }
    memcpy(line[h] + n[h], item, k + 1);
    n[h] += k;
    if (count[h] == 2000) { elog("SPI%d out/in:%s", h + 2, line[h]); n[h] = 0; }
}

// The chip puts the clock on its idle level when the settings are applied (CMD.update, SPI.beginTransaction()), not at
// the first byte: CS is often pulled low in between, and a clock edge after CS is a false bit for the other chip.
static void spiIdleLevel(int h)
{
    const int idle = (int)((spiR(h, SPI_MISC) >> 29) & 1);
    if (idle == g_spi[h].idle) return;
    g_spi[h].idle = idle;
    if (outPinFor(SPI_SIG[h][0])) toModel(E32_EV_SPI, (uint16_t)h, 2u | ((uint32_t)idle << 8));
}

static uint8_t spiXfer(int h, uint8_t out, uint32_t mode)
{
    const uint8_t in = (uint8_t)busCall(E32_EV_SPI, (uint16_t)h, 0u | ((uint32_t)out << 8), mode);
    char item[16];
    sprintf_s(item, " %02X/%02X", out, in);
    spiLog(h, item);
    return in;
}

// hardware CS0..CS2 (MISC bit k = 0 and CSk routed to a pin)
static void spiCs(int h, int level, uint32_t mode)
{
    for (int k = 0; k < 3; k++)
        if (!(spiR(h, SPI_MISC) & (1u << k)) && outPinFor(SPI_SIG[h][3 + k]))
            toModel(E32_EV_SPI, (uint16_t)h, 1u | ((uint32_t)(k | (level ? 4 : 0)) << 8), mode);
}

static void spiRun(int h)
{
    const uint32_t user = spiR(h, SPI_USER), user1 = spiR(h, SPI_USER1), user2 = spiR(h, SPI_USER2);
    updateRouting();
    const uint32_t mode = spiModeWord(h);
    const bool lsb = (mode & 4) != 0;
    spiCs(h, 0, mode);
    if (user & (1u << 31))                                              // command phase
    {
        const int bits = (int)((user2 >> 28) & 0xF) + 1;                // bytes low first, as the HAL stores them
        for (int k = 0; k < (bits + 7) / 8; k++) spiXfer(h, (uint8_t)(user2 >> (8 * k)), mode);
    }
    if (user & (1u << 30))                                              // address phase
    {
        const int bits = (int)((user1 >> 27) & 0x1F) + 1;
        const uint32_t a = spiR(h, SPI_ADDR_R);                         // MSB first: from bit 31; LSB first: byte 0 first
        for (int k = 0; k < (bits + 7) / 8; k++) spiXfer(h, (uint8_t)(lsb ? a >> (8 * k) : a >> (24 - 8 * k)), mode);
    }
    const int bytes = (int)(((spiR(h, SPI_MS_DLEN) & 0x3FFFF) + 1 + 7) / 8);
    const bool mosi = (user & (1u << 27)) != 0, miso = (user & (1u << 28)) != 0, fullDuplex = (user & 1u) != 0;
    const bool dmaTx = mosi && (spiR(h, SPI_DMA_CONF) & (1u << 28)), dmaRx = miso && (spiR(h, SPI_DMA_CONF) & (1u << 27));
    const int ob = (user & (1u << 25)) ? 32 : 0, ib = (user & (1u << 24)) ? 32 : 0;   // usr_mosi / miso_highpart: W8..
    std::vector<uint8_t> out((size_t)bytes, 0xFF), in((size_t)bytes, 0xFF);
    void* gdma = g_soc + SOC_GDMA;
    const int peri = h ? GDMA_PERI_SPI3 : GDMA_PERI_SPI2;
    if (dmaTx)
    {
        const int ch = gdmaChannel(peri, 1);
        if (ch < 0 || !q_gdma_read(gdma, (uint32_t)ch, out.data(), (uint32_t)bytes))
        {
            static bool warned;
            if (!warned) { warned = true; elog("WARNING: SPI%d DMA: no data for a %d byte transfer (channel %d)", h + 2, bytes, ch); }
        }
    }
    else if (mosi) for (int k = 0; k < bytes && k < 64; k++) out[k] = spiBuf(h, ob + k);
    if (mosi && miso && !fullDuplex)                                    // half duplex: write phase, then read phase
    {
        for (int k = 0; k < bytes; k++) spiXfer(h, out[k], mode);
        for (int k = 0; k < bytes; k++) in[k] = spiXfer(h, 0xFF, mode);
    }
    else if (mosi || miso)
        for (int k = 0; k < bytes; k++) in[k] = spiXfer(h, out[k], mode);
    if (dmaRx)
    {
        const int ch = gdmaChannel(peri, 0);
        if (ch < 0 || !q_gdma_write(gdma, (uint32_t)ch, in.data(), (uint32_t)bytes))
        {
            static bool warned;
            if (!warned) { warned = true; elog("WARNING: SPI%d DMA: no room for a %d byte transfer (channel %d)", h + 2, bytes, ch); }
        }
    }
    else if (miso) for (int k = 0; k < bytes && k < 64; k++) spiBufSet(h, ib + k, in[k]);
    if (!(spiR(h, SPI_MISC) & (1u << 30))) spiCs(h, 1, mode);          // cs_keep_active: CS stays low
    spiR(h, SPI_INT_RAW) |= 1u << 12;                                   // trans_done
    spiIrqUpdate(h);
}

// ---------------------------------------------------------------------------
//  SPI slave (driver/spi_slave.h). The model is the slave on the pins (CS low
//  selects; it samples MOSI and shifts MISO out); the engine has the registers:
//    SLAVE 0xE0   bit 26 slave mode, bit 2 clk_mode_13 = CPHA; CPOL = MISC bit 29
//    CMD.usr      the firmware arms a transaction: the MISO bytes (GDMA OUT list, or
//                 W0..W15 without DMA) go to the model (E32_EV_SPIS_TX)
//    CS high      the MOSI bytes go into the GDMA IN list / W0..W15, SLAVE1 0xE4
//                 data_bitlen = bits clocked, trans_done interrupt
//  A list is used only when the firmware started it for this transaction (LINK.start,
//  QEMU's GDMA functions clear it): without this an old buffer would be overwritten.
//  With DMA the IDF ties CS to constant high between two transactions; the model keeps
//  the real CS pin and a transaction that ends while nothing is armed waits here for
//  SPIS_WAIT_NS (the interrupt handler arms the next one), then it is lost as on the chip.
//  Not simulated: half duplex slave (driver/spi_slave_hd.h), dual / quad lines.
// ---------------------------------------------------------------------------
enum { SPI_SLAVE1 = 0xE4, GDMA_IN_START = 1 << 22, GDMA_OUT_START = 1 << 21, SPIS_WAIT_NS = 100000 };
struct SpisTrans { std::vector<uint8_t> rx; uint32_t bits = 0; };
struct SpiSlaveHost
{
    bool armed = false, on = false;
    uint32_t pins = 0;
    int64_t idleSince = 0;       // when the last transaction was handed to the firmware
    std::vector<uint8_t> rx;                  // bytes of the transaction that runs now
    std::deque<SpisTrans> done;                // ended, not yet given to the firmware
};
static SpiSlaveHost     g_spis[2];
static QemuTimerStorage g_spisTimer[2];

static uint32_t gdmaReg(int ch, int dir, uint32_t ofs)   // ofs inside the channel's IN block (OUT = + 0x60)
{
    uint32_t v = 0;
    q_phys_rw(GDMA_ADDR + 0xC0ull * ch + (dir ? 0x60 : 0) + ofs, &v, 4, false);
    return v;
}

static bool spisActive(int h) { return (spiR(h, SPI_SLAVE) >> 26) & 1; }

static void spisRoute(int h)                                  // tell the model the slave and its pins
{
    const bool on = spisActive(h);
    uint32_t pins = 0;
    if (on)
    {
        int cs = inPinFor(SPI_SIG[h][3]);
        if (!cs) cs = (int)(g_spis[h].pins >> 24);           // tied high between DMA transactions: keep the pin
        pins = pack4(inPinFor(SPI_SIG[h][0]), inPinFor(SPI_SIG[h][1]), outPinFor(SPI_SIG[h][2]), cs);
    }
    if (on == g_spis[h].on && pins == g_spis[h].pins) return;
    g_spis[h].on = on;
    g_spis[h].pins = pins;
    toModel(E32_EV_SPIS_CONF, (uint16_t)h, on ? 1 : 0, pins);
    elog("SPI%d slave %s, board pins CLK %u MOSI %u MISO %u CS %u", h + 2, on ? "on" : "off",
         pins & 0xFF, (pins >> 8) & 0xFF, (pins >> 16) & 0xFF, pins >> 24);
}

// bytes in a GDMA descriptor list: OUT = sum of the lengths up to EOF, IN = sum of the buffer sizes
static uint32_t gdmaListBytes(int ch, int dir)
{
    uint32_t d = 0x3FC00000u | (gdmaReg(ch, dir, 0x20) & 0xFFFFF), sum = 0;
    for (int guard = 0; guard < 256; guard++)
    {
        uint32_t desc[3] = {};
        q_phys_rw(d, desc, sizeof(desc), false);
        sum += dir ? (desc[0] >> 12) & 0xFFF : desc[0] & 0xFFF;
        if ((dir && ((desc[0] >> 30) & 1)) || !desc[2]) break;
        d = desc[2];
    }
    return sum;
}

static int spisDma(int h, int dir)                              // channel with a list started for this transaction, -1 = none
{
    if (!(spiR(h, SPI_DMA_CONF) & (1u << (dir ? 28 : 27)))) return -1;
    int ch = gdmaChannel(h ? GDMA_PERI_SPI3 : GDMA_PERI_SPI2, dir);
    return ch >= 0 && (gdmaReg(ch, dir, 0x20) & (dir ? GDMA_OUT_START : GDMA_IN_START)) ? ch : -1;
}

static void spisTimerAt(int h, int64_t ns) { q_timer_mod_ns(&g_spisTimer[h], ns); }

static void spisArm(int h)                                    // CMD.usr in slave mode
{
    std::vector<uint8_t> tx;
    const bool dmaTx = (spiR(h, SPI_DMA_CONF) & (1u << 28)) != 0;
    if (dmaTx)
    {
        int ch = spisDma(h, 1);
        if (ch >= 0)
        {
            tx.resize(gdmaListBytes(ch, 1));
            if (!tx.empty() && !q_gdma_read(g_soc + SOC_GDMA, (uint32_t)ch, tx.data(), (uint32_t)tx.size()))
                elog("WARNING: SPI%d slave: the DMA list could not be read", h + 2);
        }
    }
    else for (int k = 0; k < 64; k++) tx.push_back(spiBuf(h, k));
    const uint32_t cpol = (spiR(h, SPI_MISC) >> 29) & 1, cpha = (spiR(h, SPI_SLAVE) >> 2) & 1;
    const uint32_t txLsb = (spiR(h, SPI_CTRL) >> 25) & 1, rxLsb = (spiR(h, SPI_CTRL) >> 23) & 1;
    updateRouting();
    toModel(E32_EV_SPIS_TX, (uint16_t)h, 0x100u | (((cpol << 1) | cpha) << 9) | (txLsb << 11) | (rxLsb << 12));
    for (uint8_t b : tx) toModel(E32_EV_SPIS_TX, (uint16_t)h, b);
    g_spis[h].armed = true;
    static int logged;
    if (logged < 5) { logged++; elog("SPI%d slave: transaction armed, mode %u, %u TX bytes%s", h + 2, (cpol << 1) | cpha, (unsigned)tx.size(), dmaTx ? " (DMA)" : ""); }
    if (!g_spis[h].done.empty()) spisTimerAt(h, q_clock_get_ns(QEMU_CLOCK_VIRTUAL_) + 10000);   // after the interrupt handler
}

static void spisFinish(int h)                                 // the oldest ended transaction -> the firmware
{
    SpisTrans T = std::move(g_spis[h].done.front());
    g_spis[h].done.pop_front();
    if (spiR(h, SPI_DMA_CONF) & (1u << 27))
    {
        int ch = spisDma(h, 0);
        if (ch >= 0)
        {
            uint32_t n = std::min<uint32_t>((uint32_t)T.rx.size(), gdmaListBytes(ch, 0));
            if (n && !q_gdma_write(g_soc + SOC_GDMA, (uint32_t)ch, T.rx.data(), n))
                elog("WARNING: SPI%d slave: the DMA list could not be written", h + 2);
        }
    }
    else for (int k = 0; k < (int)T.rx.size() && k < 64; k++) spiBufSet(h, k, T.rx[k]);
    spiR(h, SPI_SLAVE1) = (spiR(h, SPI_SLAVE1) & ~0x3FFFFu) | (T.bits & 0x3FFFF);
    g_spis[h].armed = false;
    g_spis[h].idleSince = q_clock_get_ns(QEMU_CLOCK_VIRTUAL_);
    spiR(h, SPI_INT_RAW) |= 1u << 12;                       // trans_done
    spiIrqUpdate(h);
}

static void spisDrain(int h)
{
    if (g_spis[h].done.empty()) return;
    if (g_spis[h].armed) spisFinish(h);
    if (g_spis[h].done.empty()) return;
    const int64_t now = q_clock_get_ns(QEMU_CLOCK_VIRTUAL_);
    if (now - g_spis[h].idleSince < SPIS_WAIT_NS) { spisTimerAt(h, g_spis[h].idleSince + SPIS_WAIT_NS); return; }
    static int logged;
    if (logged < 5) { logged++; elog("SPI%d slave: %u transaction(s) while the firmware was not ready - lost", h + 2, (unsigned)g_spis[h].done.size()); }
    g_spis[h].done.clear();
}
static void spisTimerCb(void* opaque) { const int h = (int)(intptr_t)opaque; if (spisActive(h)) spisDrain(h); }

static void spisEvent(int h, uint32_t b, uint32_t bits)         // from the model
{
    if (!spisActive(h)) return;
    if ((b & 0xFF) == 1) { if (g_spis[h].rx.size() < 65536) g_spis[h].rx.push_back((uint8_t)(b >> 8)); }
    else if ((b & 0xFF) == 3)
    {
        SpisTrans T;
        T.rx.swap(g_spis[h].rx);
        T.bits = bits;
        if (bits && g_spis[h].done.size() < 64) g_spis[h].done.push_back(std::move(T));
        spisDrain(h);
    }
}

static void spisStop(int h)
{
    g_spis[h].armed = false;
    g_spis[h].rx.clear();
    g_spis[h].done.clear();
}

static uint64_t spi_read(void* opaque, uint64_t addr, unsigned)
{
    const int h = (int)(intptr_t)opaque;
    addr &= 0xFC;
    switch (addr)
    {
    case SPI_CMD: return spiR(h, SPI_CMD) & ~((1u << 24) | (1u << 23));   // usr / update: done at once
    case SPI_INT_ST: return spiR(h, SPI_INT_RAW) & spiR(h, SPI_INT_ENA);
    case SPI_INT_CLR: case SPI_INT_SET: return 0;
    case SPI_DATE: return 0x2101190;
    }
    return spiR(h, (uint32_t)addr);
}

static void spi_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    const int h = (int)(intptr_t)opaque;
    const uint32_t v = (uint32_t)data;
    addr &= 0xFC;
    switch (addr)
    {
    case SPI_CMD:
        spiR(h, SPI_CMD) = v;
        if (spisActive(h)) { if (v & (1u << 24)) spisArm(h); return; }
        if (v & (1u << 23)) spiIdleLevel(h);                            // update: the settings apply now
        if (v & (1u << 24)) { spiIdleLevel(h); spiRun(h); }
        return;
    case SPI_SLAVE:
    {
        const bool was = spisActive(h);
        spiR(h, SPI_SLAVE) = v & ~(1u << 27);                           // soft_reset clears itself
        if (was != spisActive(h)) { spisStop(h); updateRouting(); }
        return;
    }
    case SPI_INT_CLR: spiR(h, SPI_INT_RAW) &= ~v; spiIrqUpdate(h); return;
    case SPI_INT_SET: spiR(h, SPI_INT_RAW) |= v; spiIrqUpdate(h); return;
    case SPI_INT_ENA: spiR(h, SPI_INT_ENA) = v; spiIrqUpdate(h); return;
    case SPI_INT_ST: case SPI_DATE: return;
    }
    spiR(h, (uint32_t)addr) = v;
    if (addr == SPI_MISC) onSync();                                     // (CS disable bits: routing)
}

static void spiResetHost(int h)
{
    SpiHost& s = g_spi[h];
    void* irq = s.irq;
    memset(&s, 0, sizeof(s));
    s.irq = irq;
    s.irqLevel = -1;
    s.r[SPI_USER / 4] = 0x800000C0u;           // reset values (TRM): usr_command, cs_setup / cs_hold
    s.r[SPI_MISC / 4] = 0x3Eu;                 // CS1..CS5 disabled
    s.r[SPI_CLOCK / 4] = 0x80003043u;
    const bool on = g_spis[h].on;
    const uint32_t pins = g_spis[h].pins;
    g_spis[h] = SpiSlaveHost();
    g_spis[h].on = on;                         // (what the model knows: the next updateRouting() tells the change)
    g_spis[h].pins = pins;
    spiIrqUpdate(h);
}
static void spiReset()
{
    for (int h = 0; h < 2; h++) { spiResetHost(h); g_spis[h] = SpiSlaveHost(); }
}

// ===========================================================================
//  UART: bytes come from QEMU's uart_tx_event (no baud timing: the model paces them)
// ===========================================================================
// Snap to a standard rate if one is within 3 %.
static uint32_t nearestStd(uint32_t b)
{
    static const uint32_t STD[] = { 300, 1200, 2400, 4800, 9600, 14400, 19200, 28800, 38400, 57600,
        74880, 76800, 115200, 128000, 230400, 250000, 256000, 460800, 500000, 921600, 1000000,
        1500000, 2000000 };
    for (uint32_t s : STD)
    {
        double e = (double)b / (double)s - 1.0;
        if (e > -0.03 && e < 0.03) return s;
    }
    return b;
}

// QEMU's UART is the ESP32's: its baud formula (80 MHz or REF_TICK by an ESP32 CONF0 bit) is wrong
// for the S3 (2880 instead of 115200), and its 0x78 is the ESP32's DATE register: a read gave the
// date (0x15100500), so the IDF's read-modify-write of the S3's CLK_CONF lost the clock source.
// CLK_CONF (0x78) of the three UARTs is ours (reset 0x03701000, TRM). The baud is computed here:
// sclk / (SCLK_DIV_NUM + 1) / (CLKDIV + FRAG / 16), SCLK_SEL bits 20-21: 1 APB 80 MHz, 2 RC_FAST
// 17.5 MHz, 3 XTAL 40 MHz (Arduino uses XTAL). CLKDIV comes from QEMU's copy of the registers
// (reg[] = every register written). The result is written back into QEMU's baud_rate too (its RX
// timeout and RX throttling use it); QEMU overwrites it at every CONF0 / CLKDIV write, so this runs
// every slice.
enum { UART_REGS = 0x51c, UART_CLK_CONF_RESET = 0x03701000 };
static const uint64_t UART_ADDR[3] = { 0x60000000ull, 0x60010000ull, 0x6002E000ull };
static uint32_t g_uartClkConf[3] = { UART_CLK_CONF_RESET, UART_CLK_CONF_RESET, UART_CLK_CONF_RESET };

static uint32_t uartBaud(int uart);
static uint64_t uartclk_read(void* opaque, uint64_t, unsigned) { return g_uartClkConf[(intptr_t)opaque]; }
static void uartclk_write(void* opaque, uint64_t, uint64_t data, unsigned)
{
    g_uartClkConf[(intptr_t)opaque] = (uint32_t)data;
    uartBaud((int)(intptr_t)opaque);
}

static uint32_t uartBaud(int uart)
{
    if (uart > 2 || !g_soc) return 115200;
    uint8_t* st = g_soc + SOC_UART + UART_SIZE * uart;
    const uint32_t* reg = (const uint32_t*)(st + UART_REGS);
    const uint32_t clkdiv = reg[0x14 / 4], clkConf = g_uartClkConf[uart];
    const uint32_t div16 = ((clkdiv & 0xFFF) << 4) | ((clkdiv >> 20) & 0xF);
    const uint32_t sel = (clkConf >> 20) & 3;
    const double sclk = sel == 2 ? 17.5e6 : sel == 3 ? 40e6 : apbHz();
    uint32_t q = div16 ? (uint32_t)(sclk * 16.0 / div16 / (((clkConf >> 12) & 0xFF) + 1) + 0.5) : 115200;
    if (q == 0) q = 115200;
    *(uint32_t*)(st + UART_BAUD) = q;
    uint32_t out = nearestStd(q);
    static uint32_t lastQ[3];
    if (q != lastQ[uart])
    {
        lastQ[uart] = q;
        elog("UART%d baud: %u -> %u", uart, q, out);
    }
    return out;
}

static void cb_uart_tx(uint8_t uart, uint8_t byte)
{
    if (uart > 2) return;
    static const int SIG[3] = { SIG_U0, SIG_U1, SIG_U2 };
    // reserved = TX board pin (0 = not routed to a board pin; the model then uses its default TX pin)
    toModelAt(now_ns(), E32_EV_UART_TX, uart, byte, uartBaud(uart), (uint32_t)outPinFor(SIG[uart]));
}

// the PICSimLab machine's other callbacks: never called on the plain S3 machine
static void cb_write_pin(int, int) {}
static void cb_dir_pin(int, int) {}
static int cb_i2c_event(const uint8_t, const uint8_t, const uint16_t) { return 0; }
static uint8_t cb_spi_event(const uint8_t, const uint16_t) { return 0xFF; }
static void cb_rmt_event(const uint8_t, const uint32_t, const uint32_t) {}

// ===========================================================================
//  SYSTEM_CPU_PER_CONF (0x600C0010): QEMU reads a fixed value and ignores writes
//  (getCpuFreqMHz() said 80). Ours keeps what the firmware writes. Reset value 0x0C (TRM):
//  bit 2 PLL_FREQ_SEL = 1 (480 MHz), bit 3 CPU_WAIT_MODE_FORCE_ON; bits 0-1 CPUPERIOD_SEL
//  80 / 160 / 240 MHz. The IDF does not set the PLL bit itself: with QEMU's 0 it read
//  "240 MHz from a 320 MHz PLL" and called abort() in rtc_clk_cpu_freq_get_config().
// ===========================================================================
static uint32_t g_cpuPerConf = 0, g_cpuPerConfReset = 0;
static uint64_t cpuconf_read(void*, uint64_t, unsigned) { return g_cpuPerConf; }
static void cpuconf_write(void*, uint64_t, uint64_t data, unsigned)
{
    if (g_cpuPerConf != (uint32_t)data)
    {
        static const int MHZ[2][4] = { { 80, 160, 0, 0 }, { 80, 160, 240, 0 } };   // [PLL 480 MHz][CPUPERIOD_SEL]
        const uint32_t v = (uint32_t)data;
        elog("CPU clock register 0x%X (%d MHz with the 480 MHz PLL)", v, MHZ[(v >> 2) & 1][v & 3]);
    }
    g_cpuPerConf = (uint32_t)data;
}

// ===========================================================================
//  I2S0 0x6000F000 / I2S1 0x6002D000 (i2s_struct.h; copy of the C3 engine's, one I2sUnit each). Not in QEMU: the engine is the whole block. Master only.
//  Each I2S has separate TX and RX units, each with its own clock and format
//  registers; the data goes through a GDMA channel (peripheral 3 / 4), not through own links.
//    0x20 RX_CONF / 0x24 TX_CONF: 0 reset, 1 fifo_reset, 2 start, 3 slave, 5 mono, TX 6 chan_equal, 7 big endian,
//         8 update (self-clearing), 13 tx_stop_en, 15 left_align, 16 24_fill_en, 17 ws_idle_pol,
//         18 bit_order (LSB first), 20 pdm_en, TX 27 sig_loopback (RX uses the TX clock: full duplex)
//    0x28 / 0x2C CONF1: 0-6 ws_width - 1, 7-12 bck_div - 1, 13-17 data bits - 1, 18-23 half frame bits - 1,
//         24-28 slot bits - 1, 29 msb_shift (Philips)
//    0x30 / 0x34 CLKM_CONF: 0-7 N, 27-28 source (0 XTAL 40 MHz, 2 PLL 160 MHz, 3 external)
//    0x38 / 0x3C CLKM_DIV: z 0-8, y 9-17, x 18-26, yn1 27:  MCLK = source / (N + b / a)
//    0x50 / 0x54 TDM_CTRL: 0-15 slot enable, 16-19 slots - 1, TX 20 skip_msk (memory holds all slots)
//    0x64 RXEOF_NUM (bytes), 0x68 single data, 0x6C STATE (bit 0 tx_idle)
//  Link ports (E32_EV_I2S_*): 2 * unit + (0 = the TX clock: TX, and RX in full duplex; 1 = RX with its own clock).
//
//  GDMA: QEMU's esp_gdma_read_channel() takes the bytes of a whole transfer at once and cannot walk an
//  endless ring of descriptors, so the engine walks the list itself and uses only QEMU's registers: the
//  firmware's LINK.start / stop bits are taken from the channel, done / EOF bits and the EOF descriptor
//  address are put into it (DmaConfigState, 80 bytes: registers at the same offsets as on the chip up to
//  +0x30, then raw +0x38, st +0x3C, ena +0x40, irq +0x48; read from the DLL's code 16 Dec 2026).
//  The IDF clears the EOF interrupt first and reads the descriptor address after it: the next EOF is given
//  only when the last one has been cleared for at least 10 us (i2sEofNext).
//  A QEMU timer runs at the end of each TX descriptor, so write() gets its buffer back at the exact time.
//  Not simulated: slave mode, PDM, TDM with more than 2 slots, MCLK output, A-law / u-law.
// ===========================================================================
enum { I2S_NREG = 0x100 / 4, OFS_GDMA_CH = 0x330, GDMA_CH_SIZE = 80, GDMA_PERI_I2S0 = 3 };
static const uint64_t I2S_ADDR[2] = { 0x6000F000ull, 0x6002D000ull };
struct I2sSig { int obck, ows, sd, ibck, iws; };
static const I2sSig I2S_SIG[2] = { { 22, 24, 25, 26, 27 }, { 28, 29, 30, 31, 32 } };
enum { I2S_INT_RAW = 0x0C, I2S_INT_ST = 0x10, I2S_INT_ENA = 0x14, I2S_INT_CLR = 0x18, I2S_RX_CONF = 0x20, I2S_TX_CONF = 0x24,
       I2S_RX_CONF1 = 0x28, I2S_TX_CONF1 = 0x2C, I2S_RX_CLKM = 0x30, I2S_TX_CLKM = 0x34, I2S_RX_DIV = 0x38, I2S_TX_DIV = 0x3C,
       I2S_RX_TDM = 0x50, I2S_TX_TDM = 0x54, I2S_EOF_NUM = 0x64, I2S_SINGLE = 0x68, I2S_STATE = 0x6C, I2S_DATE = 0x80 };
enum { GDMA_DONE = 1, GDMA_EOF = 2, GDMA_OUT_TOTAL_EOF = 8, GDMA_IN_EMPTY = 0x10 };   // QEMU's own bit numbers, both directions

// one clock: port 0 = TX (and RX in full duplex), port 1 = RX alone
struct I2sClock
{
    bool running = false, rx = false, dirty = false;
    int64_t anchorNs = 0;           // start of frame 0
    double frameNs = 0;
    int64_t frame = 0;              // next frame
    uint32_t bitPs = 0, fmt = 0;    // fmt = link format: bits | 0x100 Philips | 0x200 short sync | 0x400 RX on
    bool confSent = false;
    uint32_t pinsSent = 0, bitPsSent = 0, fmtSent = 0;
};
// one direction of the DMA (0 = IN / RX, 1 = OUT / TX)
struct I2sDma
{
    bool on = false;
    uint32_t desc = 0, w0 = 0, buf = 0, next = 0, size = 0, pos = 0, sinceEof = 0;
    std::vector<uint8_t> data;      // OUT: the descriptor's bytes
    std::deque<uint32_t> eof;       // finished descriptors not shown to the firmware yet
    bool eofCleared = false;        // the last EOF interrupt was seen cleared at the last look
};
static void gdmaRaise(uint8_t* ch, uint32_t bits)
{
    *(uint32_t*)(ch + 0x38) |= bits;
    const uint32_t st = *(uint32_t*)(ch + 0x38) & *(uint32_t*)(ch + 0x40), old = *(uint32_t*)(ch + 0x3C);
    *(uint32_t*)(ch + 0x3C) = st;
    if (st != old) q_set_irq(*(void**)(ch + 0x48), st ? 1 : 0);
}

static uint32_t i2sReverse(uint32_t v) { uint32_t r = 0; for (int k = 0; k < 32; k++) r |= ((v >> k) & 1u) << (31 - k); return r; }

struct I2sUnit
{
    int u = 0;
    uint32_t         g_i2sRegs[I2S_NREG] = {};
    I2sClock         g_i2sClk[2];
    I2sDma           g_i2sDma[2];
    QemuTimerStorage g_i2sTimer = {};
    bool             g_i2sRxLost = false;
    uint32_t         g_i2sWarned = 0;

    uint32_t& i2sR(uint32_t ofs) { return g_i2sRegs[ofs / 4]; }
    void i2sWarn(int bit, const char* text)
    {
        if (g_i2sWarned & (1u << bit)) return;
        g_i2sWarned |= 1u << bit;
        elog("WARNING: I2S%d: %s", u, text);
    }

    // ---- GDMA channel of the I2S, nullptr = none ----
    uint8_t* i2sGdma(int dir)
    {
        uint8_t* arr = *(uint8_t**)(g_soc + SOC_GDMA + OFS_GDMA_CH + 8 * dir);
        for (int ch = 0; arr && ch < GDMA_NCH; ch++)
            if ((*(uint32_t*)(arr + GDMA_CH_SIZE * ch + 0x30) & 0x3F) == (uint32_t)(GDMA_PERI_I2S0 + u)) return arr + GDMA_CH_SIZE * ch;
        return nullptr;
    }
    // the next finished descriptor to the firmware; true = call again in 10 us
    bool i2sEofNext(int dir)
    {
        I2sDma& D = g_i2sDma[dir];
        if (D.eof.empty()) return false;
        uint8_t* ch = i2sGdma(dir);
        if (!ch) { D.eof.clear(); return false; }
        const bool used = (*(uint32_t*)(ch + 0x40) & GDMA_EOF) != 0;        // does the firmware use this interrupt?
        if (used && (*(uint32_t*)(ch + 0x38) & GDMA_EOF)) { D.eofCleared = false; return true; }
        if (used && !D.eofCleared) { D.eofCleared = true; return true; }
        *(uint32_t*)(ch + 0x18) = D.eof.front();                            // OUT_EOF_DES_ADDR / IN_SUC_EOF_DES_ADDR
        D.eof.pop_front();
        D.eofCleared = false;
        gdmaRaise(ch, GDMA_EOF);
        return !D.eof.empty();
    }

    bool i2sLoad(int dir, uint32_t addr)          // the descriptor at addr becomes the current one
    {
        I2sDma& D = g_i2sDma[dir];
        D.data.clear();
        D.pos = 0;
        D.desc = addr;
        if (addr < 0x3FC88000u || addr >= 0x3FD00000u || (addr & 3)) { D.on = false; D.desc = 0; return false; }
        uint32_t w[3] = {};
        q_phys_rw(addr, w, sizeof(w), false);
        D.w0 = w[0];
        D.buf = w[1];
        D.next = w[2];
        D.size = dir ? (w[0] >> 12) & 0xFFF : w[0] & 0xFFF;
        if (dir && D.size) { D.data.resize(D.size); q_phys_rw(D.buf, D.data.data(), D.size, false); }
        return true;
    }

    // LINK.start / stop the firmware has written since the last look
    void i2sDmaPoll(int dir)
    {
        uint8_t* ch = i2sGdma(dir);
        I2sDma& D = g_i2sDma[dir];
        if (!ch) { if (D.on) D = I2sDma(); return; }
        uint32_t& link = *(uint32_t*)(ch + 0x10);
        const uint32_t start = 1u << (dir ? 21 : 22), stop = 1u << (dir ? 20 : 21);
        if (link & start)
        {
            D = I2sDma();
            D.on = true;
            i2sLoad(dir, 0x3FC00000u | (link & 0xFFFFF));
        }
        else if (link & stop) D = I2sDma();
        link &= ~(start | stop);
    }

    void i2sFinish(int dir, bool eof)             // the current descriptor is done: write back, interrupts, next one
    {
        I2sDma& D = g_i2sDma[dir];
        uint8_t* ch = i2sGdma(dir);
        if (!ch) { D = I2sDma(); return; }
        if (dir == 0 || (*(uint32_t*)ch & 4))            // IN: length + eof; OUT with auto write back: the owner bit
        {
            uint32_t w0 = dir ? D.w0 & 0x7FFFFFFFu : (D.w0 & 0xFFFu) | ((D.pos & 0xFFF) << 12) | (eof ? 1u << 30 : 0u);
            q_phys_rw(D.desc, &w0, 4, true);
        }
        uint32_t bits = GDMA_DONE;
        if (eof && D.eof.size() < 4096) D.eof.push_back(D.desc);
        if (!D.next) { bits |= dir ? GDMA_OUT_TOTAL_EOF : GDMA_IN_EMPTY; D.on = false; D.desc = 0; D.data.clear(); D.pos = 0; }
        else i2sLoad(dir, D.next);
        gdmaRaise(ch, bits);
    }

    void i2sTake(uint8_t* out, uint32_t n)        // n bytes of the TX stream, zeros when there are none
    {
        I2sDma& D = g_i2sDma[1];
        for (uint32_t k = 0; k < n; k++)
        {
            for (int guard = 0; D.on && D.pos >= D.size && guard < 64; guard++) i2sFinish(1, (D.w0 >> 30) & 1);   // empty ones
            if (!D.on || D.pos >= D.size) { memset(out + k, 0, n - k); return; }
            out[k] = D.data[D.pos++];
            if (D.pos >= D.size) i2sFinish(1, (D.w0 >> 30) & 1);
        }
    }

    // ---- format ----
    uint32_t i2sConfOf(int tx) { return i2sR(tx ? I2S_TX_CONF : I2S_RX_CONF); }
    uint32_t i2sConf1Of(int tx) { return i2sR(tx ? I2S_TX_CONF1 : I2S_RX_CONF1); }
    int i2sDataBits(int tx) { return (int)((i2sConf1Of(tx) >> 13) & 0x1F) + 1; }
    int i2sSlotBits(int tx) { return (int)((i2sConf1Of(tx) >> 24) & 0x1F) + 1; }
    uint32_t i2sSampleBytes(int tx)
    {
        const int b = i2sDataBits(tx);
        return b <= 8 ? 1u : b <= 16 ? 2u : b <= 24 ? (((i2sConfOf(tx) >> 16) & 1) ? 4u : 3u) : 4u;
    }

    // memory bytes of one sample <-> the slot's bits on the line, left-aligned to 32
    uint32_t i2sToSlot(const uint8_t* d)
    {
        const int D = i2sDataBits(1), S = i2sSlotBits(1);
        const uint32_t n = i2sSampleBytes(1), conf = i2sConfOf(1);
        uint32_t v = 0;
        for (uint32_t k = 0; k < n; k++) v |= (uint32_t)d[((conf >> 7) & 1) ? n - 1 - k : k] << (8 * k);
        v <<= 32 - D;                                                        // the data's MSB at bit 31
        if ((conf >> 18) & 1) v = i2sReverse(v) << (32 - D);                 // LSB first
        if (!((conf >> 15) & 1) && S > D) v >>= S - D;                       // right-aligned in the slot
        return v;
    }
    void i2sFromSlot(uint32_t v, uint8_t* d)
    {
        const int D = i2sDataBits(0), S = i2sSlotBits(0);
        const uint32_t n = i2sSampleBytes(0), conf = i2sConfOf(0);
        if (!((conf >> 15) & 1) && S > D) v <<= S - D;
        if ((conf >> 18) & 1) v = i2sReverse(v); else v >>= 32 - D;
        if (D < 32) v &= (1u << D) - 1;
        for (uint32_t k = 0; k < n; k++) d[((conf >> 7) & 1) ? n - 1 - k : k] = (uint8_t)(v >> (8 * k));
    }

    void i2sFrame(uint32_t* l, uint32_t* r)        // the next TX frame
    {
        const uint32_t conf = i2sConfOf(1), tdm = i2sR(I2S_TX_TDM), n = i2sSampleBytes(1);
        const bool mono = (conf >> 5) & 1, skip = (tdm >> 20) & 1;
        uint32_t v[2] = { 0, 0 };
        uint8_t d[4] = {};
        if (mono) i2sTake(d, n);                                             // one sample for every enabled slot
        int en1 = -1;
        for (int s = 0; s < 2; s++)
        {
            const bool en = (tdm >> s) & 1;
            if (!mono && (en || skip)) i2sTake(d, n);
            if (en) { v[s] = i2sToSlot(d); if (en1 < 0) en1 = s; }
        }
        for (int s = 0; s < 2; s++)                                          // a slot that is off: the same data (chan_equal; the IDF's mono
            if (!((tdm >> s) & 1))                                           // on both slots = left slot only + chan_equal), else single_data
                v[s] = ((conf >> 6) & 1) && en1 >= 0 ? v[en1] : i2sR(I2S_SINGLE) << (32 - i2sSlotBits(1));
        *l = v[0];
        *r = v[1];
    }

    // a frame the model read from DIN
    void i2sRxFrame(int port, uint32_t l, uint32_t r)
    {
        if (port > 1 || !g_i2sClk[port].rx) return;
        i2sDmaPoll(0);
        I2sDma& D = g_i2sDma[0];
        const uint32_t tdm = i2sR(I2S_RX_TDM), n = i2sSampleBytes(0), eofBytes = i2sR(I2S_EOF_NUM) & 0xFFF;
        const bool mono = (i2sConfOf(0) >> 5) & 1;
        const uint32_t v[2] = { l, r };
        for (int s = 0; s < 2; s++)
        {
            if (!((tdm >> s) & 1)) continue;
            uint8_t d[4];
            i2sFromSlot(v[s], d);
            for (uint32_t k = 0; k < n; )
            {
                if (!D.on)
                {
                    if (!g_i2sRxLost) { g_i2sRxLost = true; elog("I2S%d RX: frames received while the DMA is not running - dropped", u); }
                    return;
                }
                uint32_t take = std::min(n - k, D.size - D.pos);
                if (eofBytes) take = std::min(take, eofBytes - D.sinceEof);
                if (take) q_phys_rw(D.buf + D.pos, d + k, take, true);
                D.pos += take;
                D.sinceEof += take;
                k += take;
                const bool eof = eofBytes && D.sinceEof >= eofBytes;
                if (eof) D.sinceEof = 0;
                if (eof || D.pos >= D.size) i2sFinish(0, eof);
            }
            if (mono) break;                                                 // only the first enabled slot
        }
    }

    // ---- clock ----
    void i2sTiming(int port)
    {
        I2sClock& C = g_i2sClk[port];
        const int tx = port == 0;
        const uint32_t c = i2sR(tx ? I2S_TX_CLKM : I2S_RX_CLKM), q = i2sR(tx ? I2S_TX_DIV : I2S_RX_DIV), c1 = i2sConf1Of(tx);
        const uint32_t sel = (c >> 27) & 3, z = q & 0x1FF, y = (q >> 9) & 0x1FF, x = (q >> 18) & 0x1FF;
        if (sel == 3) i2sWarn(0, "external clock (MCLK input) is not simulated, 160 MHz is used");
        double n = (double)(c & 0xFF);
        if (n == 0) n = 256;
        if (z) { const double a = (double)(x + 1) * z + y; n += (((q >> 27) & 1) ? a - z : (double)z) / a; }
        const double bckHz = (sel == 0 ? 40e6 : sel == 1 ? 240e6 : 160e6) / n / (double)(((c1 >> 7) & 0x3F) + 1);
        const uint32_t slot = (uint32_t)i2sSlotBits(tx), slots = ((i2sR(tx ? I2S_TX_TDM : I2S_RX_TDM) >> 16) & 0xF) + 1;
        if (slots > 2 || ((c1 >> 18) & 0x3F) + 1 != slot) i2sWarn(1, "only 2 slots (stereo) are simulated, not TDM with more slots");
        const bool pol = (i2sConfOf(tx) >> 17) & 1, shortSync = pol && (c1 & 0x7F) == 0;
        if (pol && !shortSync) i2sWarn(2, "inverted WS is not simulated, the left slot has WS low");
        C.frameNs = 2.0 * slot * 1e9 / bckHz;
        C.bitPs = (uint32_t)llround(1e12 / bckHz);
        C.fmt = slot | (((c1 >> 29) & 1) << 8) | (shortSync ? 0x200u : 0u) | (C.rx ? 0x400u : 0u);
    }

    void i2sConf(int port, int64_t at)             // pins / clock / format to the model when they change
    {
        I2sClock& C = g_i2sClk[port];
        uint32_t pins = 0;
        if (C.running)
        {
            int bck = outPinFor(port ? I2S_SIG[u].ibck : I2S_SIG[u].obck), ws = outPinFor(port ? I2S_SIG[u].iws : I2S_SIG[u].ows);
            pins = pack4(bck, ws, port ? 0 : outPinFor(I2S_SIG[u].sd), C.rx ? inPinFor(I2S_SIG[u].sd) : 0);
        }
        const uint32_t bitPs = pins ? C.bitPs : 0;
        if (C.confSent ? (pins == C.pinsSent && bitPs == C.bitPsSent && C.fmt == C.fmtSent) : !bitPs) return;
        C.pinsSent = pins;
        C.bitPsSent = bitPs;
        C.fmtSent = C.fmt;
        C.confSent = bitPs != 0;
        toModelAt(at, E32_EV_I2S_CONF, (uint16_t)(2 * u + port), pins, bitPs, C.fmt);
        const char* name = port ? "RX" : C.rx ? "TX + RX" : "TX";
        if (bitPs)
            elog("I2S%d %s: %.1f Hz (BCK %.0f Hz), %d data bits in %u-bit slots, %s%s, board pins BCK %u WS %u DOUT %u DIN %u", u, name,
                 1e9 / C.frameNs, 1e12 / bitPs, i2sDataBits(port == 0), C.fmt & 0x3F,
                 (C.fmt & 0x200) ? "PCM short sync" : (C.fmt & 0x100) ? "Philips" : "MSB", ((i2sConfOf(port == 0) >> 5) & 1) ? ", mono" : "",
                 pins & 0xFF, (pins >> 8) & 0xFF, (pins >> 16) & 0xFF, pins >> 24);
        else elog("I2S%d %s off", u, name);
    }

    int64_t i2sFrameTime(const I2sClock& C, int64_t f) { return C.anchorNs + (int64_t)llround((double)f * C.frameNs); }

    // every frame that starts up to 'to'
    void i2sRun(int64_t to)
    {
        for (int port = 0; port < 2; port++)
        {
            I2sClock& C = g_i2sClk[port];
            if (!C.running || C.frameNs <= 0) continue;
            if (C.dirty)                                                     // clock / format written while running
            {
                C.dirty = false;
                const int64_t next = i2sFrameTime(C, C.frame);
                const double oldNs = C.frameNs;
                i2sTiming(port);
                if (C.frameNs != oldNs) { C.anchorNs = next; C.frame = 0; }
            }
            if (to - i2sFrameTime(C, C.frame) > 50000000) { C.anchorNs = to; C.frame = 0; }   // the chip slept: the clock stood still
            if (port == 0) i2sDmaPoll(1);
            for (;;)
            {
                const int64_t at = i2sFrameTime(C, C.frame);
                if (at > to) break;
                uint32_t l = 0, r = 0;
                if (port == 0)
                {
                    if (!g_i2sDma[1].on && ((i2sConfOf(1) >> 13) & 1)) { C.anchorNs = to + 1; C.frame = 0; break; }   // tx_stop_en: no data, no clock
                    i2sFrame(&l, &r);
                }
                if (C.confSent) toModelAt(at, E32_EV_I2S_DATA, (uint16_t)(2 * u + port), l, r);
                C.frame++;
            }
        }
    }

    // the timer: end of the current TX descriptor, or an EOF that waits
    void i2sSchedule()
    {
        const int64_t now = now_ns();
        int64_t t = INT64_MAX;
        const bool again0 = i2sEofNext(0), again1 = i2sEofNext(1);
        if (again0 || again1) t = now + 10000;
        const I2sClock& C = g_i2sClk[0];
        const I2sDma& D = g_i2sDma[1];
        if (C.running && D.on && D.size > D.pos)
        {
            uint32_t perFrame = 0;
            const uint32_t tdm = i2sR(I2S_TX_TDM);
            if ((i2sConfOf(1) >> 5) & 1) perFrame = 1;
            else for (int s = 0; s < 2; s++) perFrame += ((tdm >> s) & 1) || ((tdm >> 20) & 1) ? 1 : 0;
            perFrame *= i2sSampleBytes(1);
            if (perFrame) t = std::min(t, std::max(now + 1000, i2sFrameTime(C, C.frame + (D.size - D.pos + perFrame - 1) / perFrame - 1)));
        }
        if (t != INT64_MAX) q_timer_mod_ns(&g_i2sTimer, t);
    }
    void i2sTimer() { i2sRun(now_ns()); i2sSchedule(); }

    // start bits, slave / PDM / loopback bits changed
    void i2sStartStop()
    {
        const int64_t now = now_ns();
        const uint32_t tc = i2sConfOf(1), rc = i2sConfOf(0);
        const bool loop = (tc >> 27) & 1;                                    // full duplex: RX runs on the TX clock
        bool tx = (tc >> 2) & 1, rx = (rc >> 2) & 1;
        if (tx && ((tc >> 20) & 1)) { i2sWarn(3, "PDM output is not simulated (standard I2S only), nothing is sent"); tx = false; }
        if (rx && ((rc >> 20) & 1)) { i2sWarn(4, "PDM input is not simulated (standard I2S only), nothing is received"); rx = false; }
        if (tx && ((tc >> 3) & 1)) { i2sWarn(5, "slave mode is not simulated, nothing is sent"); tx = false; }
        if (rx && !loop && ((rc >> 3) & 1)) { i2sWarn(6, "slave mode is not simulated, nothing is received"); rx = false; }
        const bool run[2] = { tx, rx && !loop }, rxOn[2] = { tx && rx && loop, rx && !loop };
        for (int port = 0; port < 2; port++)
        {
            I2sClock& C = g_i2sClk[port];
            if (run[port] == C.running && rxOn[port] == C.rx) continue;
            if (rxOn[port] && !C.rx) g_i2sRxLost = false;
            C.rx = rxOn[port];
            if (run[port] && !C.running) { C.anchorNs = now; C.frame = 0; C.dirty = false; }
            if (C.running && !run[port] && port == 0) g_i2sDma[1].eof.clear();
            C.running = run[port];
            if (C.running) i2sTiming(port);
            i2sConf(port, now);
        }
    }

    void i2sReset()
    {
        const int64_t now = now_ns();
        for (int port = 0; port < 2; port++)
        {
            I2sClock& C = g_i2sClk[port];
            if (C.running) { C.running = C.rx = false; i2sConf(port, now); }  // the model releases the pins
            C = I2sClock();
            g_i2sDma[port] = I2sDma();
        }
        memset(g_i2sRegs, 0, sizeof(g_i2sRegs));
        i2sR(I2S_RX_CONF) = 0x9200;                                          // reset values (TRM)
        i2sR(I2S_TX_CONF) = 0xB200;
        i2sR(I2S_RX_CONF1) = i2sR(I2S_TX_CONF1) = (6u << 7) | (15u << 13) | (15u << 18) | (15u << 24) | (1u << 29);
        i2sR(I2S_RX_CLKM) = i2sR(I2S_TX_CLKM) = 2;
        i2sR(I2S_RX_DIV) = i2sR(I2S_TX_DIV) = 1u << 9;
        i2sR(I2S_RX_TDM) = i2sR(I2S_TX_TDM) = 0xFFFF;
        i2sR(I2S_EOF_NUM) = 0x40;
        i2sR(I2S_DATE) = 0x2009070;
    }

    void updateI2s()                               // every slice, before the model hears how far we are
    {
        if (!g_i2sClk[0].running && !g_i2sClk[1].running) return;
        i2sRun(now_ns());
        for (int port = 0; port < 2; port++) if (g_i2sClk[port].running) i2sConf(port, now_ns());   // the routing may have changed
        i2sSchedule();
    }

    uint64_t rd(uint64_t addr)
    {
        const uint32_t a = (uint32_t)addr & ~3u;
        if (a == I2S_INT_ST) return i2sR(I2S_INT_RAW) & i2sR(I2S_INT_ENA);
        if (a == I2S_INT_CLR) return 0;
        if (a == I2S_STATE) return g_i2sClk[0].running && g_i2sDma[1].on ? 0 : 1;
        return i2sR(a);
    }

    void wr(uint64_t addr, uint64_t data)
    {
        const uint32_t a = (uint32_t)addr & ~3u, v = (uint32_t)data;
        switch (a)
        {
        case I2S_INT_RAW: case I2S_INT_ST: case I2S_STATE: case I2S_DATE: return;
        case I2S_INT_CLR: i2sR(I2S_INT_RAW) &= ~v; return;
        case I2S_RX_CONF: case I2S_TX_CONF:
            i2sRun(now_ns());                                                // everything before this write with the old values
            i2sR(a) = v & ~0x103u;                                           // resets and update clear themselves
            g_i2sClk[0].dirty = g_i2sClk[1].dirty = true;
            i2sStartStop();
            i2sSchedule();
            return;
        case I2S_RX_CONF1: case I2S_TX_CONF1: case I2S_RX_CLKM: case I2S_TX_CLKM: case I2S_RX_DIV: case I2S_TX_DIV: case I2S_RX_TDM: case I2S_TX_TDM:
            i2sRun(now_ns());
            i2sR(a) = v;
            g_i2sClk[0].dirty = g_i2sClk[1].dirty = true;
            return;
        default:
            i2sR(a) = v;
            return;
        }
    }
};
static I2sUnit g_i2s[2];
static uint64_t i2s_read(void* opaque, uint64_t addr, unsigned) { return g_i2s[(intptr_t)opaque].rd(addr); }
static void i2s_write(void* opaque, uint64_t addr, uint64_t data, unsigned) { g_i2s[(intptr_t)opaque].wr(addr, data); }
static void i2sInstall()
{
    for (int u = 0; u < 2; u++)
    {
        g_i2s[u].u = u;
        q_timer_init_full(&g_i2s[u].g_i2sTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void* p) { ((I2sUnit*)p)->i2sTimer(); }, &g_i2s[u]);
        g_i2s[u].i2sReset();
        installBlock("etree.i2s", I2S_ADDR[u], 0x100, i2s_read, i2s_write, (void*)(intptr_t)u);
    }
}

// ===========================================================================
//  SD / MMC host (SDMMC 0x60028000, source 30, DesignWare; link version 15). QEMU's dwc_sdmmc has its card inside QEMU and
//  shows nothing on the pins. Here the engine has the registers and the DMA; commands and data blocks go to the model
//  (E32_EV_SD_CMD), which clocks them on the CLK / CMD / DAT pins. The results come back with their time (E32_EV_SD_DONE),
//  <= 2 slices late.
//    0x00 CTRL: 0 / 1 / 2 controller / FIFO / DMA reset (self-clearing), 4 interrupts on, 25 internal DMA
//    0x08 CLKDIV, 0x0C CLKSRC, 0x10 CLKENA, 0x14 TMOUT, 0x18 CTYPE (bit n card n 4 bit), 0x1C BLKSIZ, 0x20 BYTCNT
//    0x24 INTMASK, 0x28 CMDARG, 0x2C CMD (31 start, 21 only the clock, 16-20 card), 0x30.. RESP0-3
//    0x40 MINTSTS, 0x44 RINTSTS, 0x48 STATUS (9 card busy), 0x50 CDETECT, 0x54 WRTPRT
//    0x80 BMOD (0 reset, 7 on), 0x84 PLDMND, 0x88 DBADDR, 0x8C IDSTS, 0x90 IDINTEN, 0x800 CLOCK (17-20 / n + 1, 23 PLL 160 MHz)
//  DMA descriptors: word 0 = 31 owned by the DMA, 5 end of ring, 4 chained, 1 no interrupt; 1 = size; 2 = buffer; 3 = next.
//  Signals: slot 0 (card 0) CLK 172, CMD 178, DAT 180..187; slot 1 (Arduino's SD_MMC) CLK 173, CMD 179, DAT 213..220.
//  Not simulated: 8-bit bus, DDR, the FIFO without DMA, SDIO interrupts.
// ===========================================================================
enum { SDH_ADDR = 0x60028000, ETS_SDMMC_INTR_SOURCE = 30, SDH_CTRL = 0x00, SDH_CLKDIV = 0x08, SDH_CLKSRC = 0x0C, SDH_CLKENA = 0x10, SDH_TMOUT = 0x14,
       SDH_CTYPE = 0x18, SDH_BLKSIZ = 0x1C, SDH_BYTCNT = 0x20, SDH_INTMASK = 0x24, SDH_CMDARG = 0x28, SDH_CMD = 0x2C, SDH_RESP = 0x30,
       SDH_MINTSTS = 0x40, SDH_RINTSTS = 0x44, SDH_STATUS = 0x48, SDH_FIFOTH = 0x4C, SDH_CDETECT = 0x50, SDH_WRTPRT = 0x54, SDH_TCBCNT = 0x5C,
       SDH_TBBCNT = 0x60, SDH_VERID = 0x6C, SDH_HCON = 0x70, SDH_BMOD = 0x80, SDH_PLDMND = 0x84, SDH_DBADDR = 0x88, SDH_IDSTS = 0x8C,
       SDH_IDINTEN = 0x90, SDH_DSCADDR = 0x94, SDH_BUFADDR = 0x98, SDH_NREG = 0x118 / 4, SDH_CLOCK = 0x800 };
enum { SDI_CMD_DONE = 1u << 2, SDI_DATA_OVER = 1u << 3, SDI_ACD = 1u << 14, SDI_CMD_ERR = (1u << 1) | (1u << 6) | (1u << 8) };
static const int SDH_CLK_SIG[2] = { 172, 173 }, SDH_CMD_SIG[2] = { 178, 179 }, SDH_DAT_SIG[2] = { 180, 213 };

struct SdmmcHost
{
    uint32_t r[SDH_NREG] = {};
    uint32_t clock = 0;
    void*    irq = nullptr;
    int      irqLevel = -1;
    QemuTimerStorage tm = {};
    int      seq = 0, cmdSeq = 0, dataSeq = 0;
    bool     cmdBusy = false, cmdData = false, pending = false, busy = false;
    bool     data = false, wr = false, dataDone = false;    // a transfer runs / to the card / the card side has ended
    uint32_t dataBits = 0, total = 0, left = 0;             // left = bytes the DMA has not moved yet
    uint32_t desc = 0, pos = 0;                             // current descriptor, bytes used of its buffer
    bool     rxOpen = false, fifoWarned = false, wideWarned = false;
    std::deque<E32Event> ev;
    uint32_t confB = 0, confC = 0, confPer = 0;             // E32_EV_SD_CONF as last sent

    uint32_t& R(uint32_t a) { return r[a / 4]; }

    void irqUpdate()
    {
        const uint32_t idma = R(SDH_IDSTS) & R(SDH_IDINTEN) & 0x337;
        const int level = ((R(SDH_CTRL) >> 4) & 1) && ((R(SDH_RINTSTS) & R(SDH_INTMASK)) || idma) ? 1 : 0;
        if (level != irqLevel && irq) { irqLevel = level; setSrcIrq(irq, level); }
    }
    void raise(uint32_t bits) { R(SDH_RINTSTS) |= bits; }

    uint32_t periodPs(int slot)
    {
        const uint32_t n = ((clock >> 17) & 15) + 1;
        const double base = ((clock >> 23) & 1) ? 160e6 : 40e6;
        const uint32_t div = (R(SDH_CLKDIV) >> (8 * ((R(SDH_CLKSRC) >> (2 * slot)) & 3))) & 0xFF;
        return (uint32_t)llround(1e12 * n * (div ? 2 * div : 1) / base);
    }
    void conf(int slot)                                     // pins, width and clock to the model when they changed
    {
        const bool w4 = (R(SDH_CTYPE) >> slot) & 1;
        if (((R(SDH_CTYPE) >> (16 + slot)) & 1) && !wideWarned) { wideWarned = true; elog("WARNING: SDMMC: the 8-bit bus is not simulated"); }
        const int d = SDH_DAT_SIG[slot];
        const uint32_t b = pack4(outPinFor(SDH_CLK_SIG[slot]), outPinFor(SDH_CMD_SIG[slot]), outPinFor(d), w4 ? outPinFor(d + 1) : 0);
        const uint32_t c = pack4(w4 ? outPinFor(d + 2) : 0, w4 ? outPinFor(d + 3) : 0, w4 ? 4 : 1, 0), per = periodPs(slot);
        if (b == confB && c == confC && per == confPer) return;
        if (b != confB || c != confC || !confPer)
            elog("SDMMC slot %d: board pins CLK %u CMD %u D0 %u D1 %u D2 %u D3 %u, %d bit, %.0f kHz", slot, b & 0xFF, (b >> 8) & 0xFF, (b >> 16) & 0xFF, b >> 24,
                 c & 0xFF, (c >> 8) & 0xFF, w4 ? 4 : 1, 1e9 / per);
        confB = b; confC = c; confPer = per;
        toModelAt(now_ns(), E32_EV_SD_CONF, 0, b, c, per);
    }
    void route()                                            // every routing change: the sketch took the pins back (SD_MMC.end())
    {
        if (!confPer || outPinFor(SDH_CLK_SIG[0]) || outPinFor(SDH_CLK_SIG[1])) return;
        off();
    }
    void off()
    {
        if (!confPer) return;
        confB = confC = confPer = 0;
        toModelAt(now_ns(), E32_EV_SD_CONF, 0, 0, 0, 0);
        elog("SDMMC pins released");
    }

    // ---- DMA: memory <-> the link's data rings ----
    void dma()
    {
        if (!data || !left) return;
        if (!(R(SDH_BMOD) & 0x80))
        {
            if (!fifoWarned && !((R(SDH_CTRL) >> 25) & 1)) { fifoWarned = true; elog("WARNING: SDMMC: transfers without DMA (FIFO at 0x200) are not simulated"); }
            return;
        }
        if (!wr && !rxOpen)
        {
            if (InterlockedCompareExchange(&g_sh->sdRxSeq, 0, 0) != dataSeq) return;      // the model has no byte yet
            InterlockedExchange(&g_sh->sdRxTail, g_sh->sdRxStart);
            rxOpen = true;
        }
        for (int guard = 0; left && guard < 4096; guard++)
        {
            const uint32_t room = wr ? E32LINK_SD_BUF - e32_sdUsed(&g_sh->sdTxHead, &g_sh->sdTxTail) : e32_sdUsed(&g_sh->sdRxHead, &g_sh->sdRxTail);
            if (!room) return;
            uint32_t w[4] = {};
            q_phys_rw(desc, w, sizeof(w), false);
            if (!(w[0] >> 31)) { R(SDH_IDSTS) |= 1u << 4; return; }                         // DU: waits for poll demand
            const uint32_t s1 = w[1] & 0x1FFF, size = s1 + (((w[0] >> 4) & 1) ? 0 : (w[1] >> 13) & 0x1FFF);
            if (pos < size)
            {
                const bool second = pos >= s1;
                const uint32_t n = std::min({ room, left, second ? size - pos : s1 - pos, 4096u });
                const uint32_t mem = second ? w[3] + pos - s1 : w[2] + pos;
                uint8_t buf[4096];
                if (wr) { q_phys_rw(mem, buf, n, false); e32_sdPut(g_sh->sdTx, &g_sh->sdTxHead, buf, n); }
                else { e32_sdGet(g_sh->sdRx, &g_sh->sdRxTail, buf, n); q_phys_rw(mem, buf, n, true); }
                pos += n;
                left -= n;
                R(SDH_TBBCNT) += n;
                if (!wr) R(SDH_TCBCNT) += n;
            }
            if (pos >= size || !left)
            {
                w[0] &= 0x7FFFFFFFu;
                q_phys_rw(desc, w, 4, true);
                if (!((w[0] >> 1) & 1) || !left) R(SDH_IDSTS) |= (wr ? 1u : 2u) | (1u << 8);  // TI / RI + NI
                desc = ((w[0] >> 5) & 1) ? R(SDH_DBADDR) : ((w[0] >> 4) & 1) ? w[3] : desc + 16;
                R(SDH_DSCADDR) = desc;
                pos = 0;
            }
        }
    }
    void progress()                                         // move data; the end of the transfer after its last byte
    {
        dma();
        if (data && dataDone && (dataBits || wr || !left))
        {
            data = dataDone = false;
            if (wr) R(SDH_TCBCNT) = total - (dataBits ? left : 0);
            raise(dataBits | SDI_DATA_OVER);
        }
        startPending();
        irqUpdate();
    }

    // ---- commands ----
    void startPending()
    {
        if (!pending || cmdBusy) return;
        const uint32_t c = R(SDH_CMD);
        if (((c >> 13) & 1) && (data || busy)) return;       // wait_prvdata_complete
        if (((c >> 9) & 1) && data) return;                  // one data transfer at a time
        const int slot = (int)((c >> 16) & 1);
        pending = false;
        R(SDH_CMD) &= 0x7FFFFFFFu;
        conf(slot);
        seq = (seq + 1) & 0xFF;
        if (!seq) seq = 1;
        cmdSeq = seq;
        cmdBusy = true;
        cmdData = (c >> 9) & 1;
        uint32_t flags = 0, bytes = 0;
        if ((c >> 6) & 1) flags |= 1;
        if ((c >> 7) & 1) flags |= 2;
        if ((c >> 8) & 1) flags |= 4;
        if (cmdData) flags |= 8 | (((c >> 10) & 1) ? 16u : 0u) | (((c >> 12) & 1) ? 32u : 0u);
        if ((c >> 15) & 1) flags |= 64;
        if (cmdData)
        {
            data = true;
            wr = (c >> 10) & 1;
            dataDone = rxOpen = false;
            dataBits = 0;
            total = left = bytes = R(SDH_BYTCNT) & 0xFFFFFF;
            dataSeq = seq;
            desc = R(SDH_DBADDR);
            pos = 0;
            R(SDH_TCBCNT) = R(SDH_TBBCNT) = 0;
            g_sh->sdTxStart = g_sh->sdTxHead;                // the model goes to it when it takes the command
            if (!total) data = false;
        }
        toModelAt(now_ns(), E32_EV_SD_CMD, (uint16_t)(flags | ((c & 0x3F) << 8)), R(SDH_CMDARG), bytes | ((uint32_t)seq << 24), R(SDH_BLKSIZ) & 0xFFFF);
        if (getenv("ETREE_SDLOG")) elog("SD %.6f CMD%u arg %08X flags %X, %u bytes", now_ns() / 1e9, c & 0x3F, R(SDH_CMDARG), flags, bytes);
        dma();
    }
    void abort(bool all)
    {
        if (!data && !(all && (cmdBusy || pending))) return;
        data = dataDone = false;
        dataSeq = 0;
        if (all) { cmdBusy = pending = false; cmdSeq = 0; R(SDH_CMD) &= 0x7FFFFFFFu; }
        toModelAt(now_ns(), E32_EV_SD_ABORT, 0, all ? 3 : 1);
    }

    // ---- results of the model, each at its time ----
    void result(const E32Event& e) { ev.push_back(e); plan(); }
    void plan() { if (!ev.empty()) q_timer_mod_ns(&tm, std::max(ev.front().ns, now_ns() + 1)); }
    void timer()
    {
        const int64_t now = now_ns();
        while (!ev.empty() && ev.front().ns <= now)
        {
            const E32Event e = ev.front();
            ev.pop_front();
            const int kind = e.a & 0xFF, s = e.a >> 8;
            if (getenv("ETREE_SDLOG")) elog("SD %.6f done %d seq %d bits %X resp %08X", now / 1e9, kind, s, e.b, e.c);
            if (kind == 3) busy = e.b != 0;
            else if (kind == 0 && cmdBusy && s == cmdSeq)
            {
                cmdBusy = false;
                if ((R(SDH_CMD) >> 7) & 1) for (int k = 0; k < 4; k++) R(SDH_RESP + 4 * k) = g_sh->sdResp[k];
                else if ((R(SDH_CMD) >> 6) & 1) R(SDH_RESP) = e.c;
                if (e.b && cmdData) data = dataDone = false;
                raise(e.b | SDI_CMD_DONE);
            }
            else if (kind == 1 && data && s == dataSeq) { dataDone = true; dataBits = e.b; }
            else if (kind == 2) { R(SDH_RESP + 4) = e.c; raise(e.b | SDI_ACD); }
        }
        progress();
        plan();
    }

    void reset()
    {
        abort(true);
        off();
        memset(r, 0, sizeof(r));
        clock = 0;
        busy = false;
        ev.clear();
        R(SDH_TMOUT) = 0xFFFFFF40;
        R(SDH_BLKSIZ) = R(SDH_BYTCNT) = 0x200;
        R(SDH_VERID) = 0x5432270A;
        R(SDH_HCON) = 0x03444CC3;
        irqUpdate();
    }

    static uint32_t inputLevel(int sig)                      // a card detect / write protect input through the matrix
    {
        const uint32_t v = g_gpio.inSel[sig];
        const int g = (int)(v & 0x3F);
        const uint32_t l = g == 0x38 ? 1u : g == 0x3C || !gpioExists(g) ? 0u : (uint32_t)padLevel(g);
        return l ^ ((v >> 6) & 1);
    }
    uint64_t rd(uint32_t a)
    {
        switch (a)
        {
        case SDH_CLOCK: return clock;
        case SDH_MINTSTS: return R(SDH_RINTSTS) & R(SDH_INTMASK);
        case SDH_STATUS: return (1u << 2) | (1u << 8) | (busy ? 1u << 9 : 0u) | (data ? 1u << 10 : 0u);
        case SDH_CDETECT: return inputLevel(194) | (inputLevel(195) << 1);
        case SDH_WRTPRT: return inputLevel(196) | (inputLevel(197) << 1);
        }
        return a / 4 < SDH_NREG ? R(a) : 0;
    }
    void wrReg(uint32_t a, uint32_t v)
    {
        switch (a)
        {
        case SDH_CLOCK: clock = v; return;
        case SDH_CTRL:
            if (v & 3) abort((v & 1) != 0);
            R(a) = v & ~7u;
            break;
        case SDH_RINTSTS: R(a) &= ~v; break;
        case SDH_IDSTS: R(a) &= ~v; break;
        case SDH_BMOD: R(a) = v & ~1u; progress(); return;
        case SDH_PLDMND: progress(); return;
        case SDH_CMD:
            R(a) = v;
            if (!(v >> 31)) return;
            if ((v >> 21) & 1) { R(a) = v & 0x7FFFFFFFu; return; }                          // update_clk_reg: no command
            if (pending) { raise(1u << 12); break; }                                       // HLE
            pending = true;
            startPending();
            break;
        case SDH_MINTSTS: case SDH_STATUS: case SDH_CDETECT: case SDH_WRTPRT: case SDH_TCBCNT: case SDH_TBBCNT: case SDH_VERID: case SDH_HCON:
        case SDH_DSCADDR: case SDH_BUFADDR: case SDH_RESP: case SDH_RESP + 4: case SDH_RESP + 8: case SDH_RESP + 12: return;
        default:
            if (a / 4 < SDH_NREG) R(a) = v;
            break;
        }
        irqUpdate();
    }
};
static SdmmcHost g_sd;
static bool g_sdOn = false;                                  // false with --sdcard: QEMU's own SD host + card
static uint64_t sdh_read(void*, uint64_t addr, unsigned) { return g_sd.rd((uint32_t)addr & ~3u); }
static void sdh_write(void*, uint64_t addr, uint64_t data, unsigned) { g_sd.wrReg((uint32_t)addr & ~3u, (uint32_t)data); }
static void sdRoute() { if (g_sdOn) g_sd.route(); }
static void sdInstall()
{
    g_sdOn = true;
    g_sd.irq = irqOf(ETS_SDMMC_INTR_SOURCE);
    q_timer_init_full(&g_sd.tm, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_sd.timer(); }, nullptr);
    g_sd.reset();
    installBlock("etree.sdmmc", SDH_ADDR, 0x1000, sdh_read, sdh_write, nullptr);
}

// ===========================================================================
//  SAR ADC digital controller = continuous mode (APB_SARADC 0x60040000, source 65; not in QEMU). Registers (apb_saradc_reg.h):
//    0x00 CTRL: 3-4 work mode (0 one unit, 1 both, 2 alternate), 5 unit, 15-18 / 19-22 pattern length - 1, 23 / 24 pattern restart
//    0x04 CTRL2: 0 limit on, 1-8 limit, 12-23 timer target, 24 timer on; one trigger = 2 x target controller clocks
//    0x08 / 0x3C IIR filters (2), 0x18.. / 0x28.. pattern tables (4 x 6 bits a word: attenuation 0-1, channel 2-5, first = top)
//    0x44 / 0x48 / 0x58 monitors, 0x5C-0x68 interrupts, 0x6C DMA: 0-15 EOF number, 30 reset, 31 on
//    0x70 clock: 0-7 N, 8-13 b, 14-19 a, 21-22 source (2 APB 80 MHz, 1 PLL 240 MHz): source / (N + 1 + b / a)
//  Result = 4 bytes: data 0-11, channel 13-16, unit 17. DMA peripheral 8, with the I2S unit's descriptor walker.
//  The samples of a slice are made at its end, when the model's new voltages are known: straight line between the old and the
//  new value. So a frame interrupt can be up to one slice (20 us) late, the samples themselves are on time.
// ===========================================================================
enum { ETS_APB_ADC_INTR_SOURCE = 65, GDMA_PERI_ADC = 8, AD_CTRL = 0, AD_CTRL2 = 4, AD_FILT1 = 8, AD_FILT0 = 0x3C, AD_THR0 = 0x44, AD_THRCTL = 0x58,
       AD_ENA = 0x5C, AD_RAW = 0x60, AD_ST = 0x64, AD_CLR = 0x68, AD_DMA = 0x6C, AD_CLKM = 0x70 };

static uint32_t adcScale(double v, int atten)
{
    static const double FULL_MV[4] = { 950, 1250, 1750, 3300 };
    v = v * 3300.0 / FULL_MV[atten & 3];
    return v > 4095 ? 4095u : (uint32_t)(v + 0.5);
}

struct AdcDigi
{
    I2sUnit  dma;                                  // only its GDMA part is used
    uint32_t reg[0x400 / 4] = {};
    void*    irq = nullptr;
    bool     running = false, lost = false;
    int64_t  lastNs = 0;
    double   nextNs = 0;
    uint32_t idx[2] = {}, count = 0, eof = 0;
    bool     altNext = false;
    double   filt[2] = {};
    bool     filtOn[2] = {};
    uint16_t before[ADC_NCH] = {};                 // the voltages at lastNs

    uint32_t& R(uint32_t a) { return reg[a / 4]; }
    double triggerNs()
    {
        const uint32_t c = R(AD_CLKM), a = (c >> 14) & 0x3F, b = (c >> 8) & 0x3F, target = (R(AD_CTRL2) >> 12) & 0xFFF;
        const double hz = (((c >> 21) & 3) == 1 ? 240e6 : apbHz()) / ((c & 0xFF) + 1 + (a ? (double)b / a : 0.0));
        return 2.0 * (target ? target : 1) * 1e9 / hz;
    }
    void irqUpdate() { if (irq) setSrcIrq(irq, (R(AD_RAW) & R(AD_ENA)) ? 1 : 0); }

    void put(uint32_t w)                           // one result to the DMA
    {
        if (!(R(AD_DMA) >> 31)) return;
        I2sDma& D = dma.g_i2sDma[0];
        const uint32_t n = R(AD_DMA) & 0xFFFF;
        for (uint32_t k = 0; k < 4; k++)
        {
            if (!D.on) { if (!lost) { lost = true; elog("ADC continuous: the DMA has no free buffer, results are lost"); } return; }
            const uint8_t b = (uint8_t)(w >> (8 * k));
            q_phys_rw(D.buf + D.pos, (void*)&b, 1, true);
            D.pos++;
            const bool end = k == 3 && n && ++eof >= n;
            if (end) eof = 0;
            if (end || D.pos >= D.size) dma.i2sFinish(0, end);
        }
    }
    void convert(int unit, double part)            // part = where in the slice, 0..1
    {
        const uint32_t len = ((R(AD_CTRL) >> (unit ? 19 : 15)) & 0xF) + 1, i = idx[unit]++ % len;
        const uint32_t pat = (R((unit ? 0x28 : 0x18) + 4 * (i / 4)) >> (18 - 6 * (i % 4))) & 0x3F;
        const int ch = (int)(pat >> 2);
        double v = 0;
        if (ch < 10) { const int n = unit * 10 + ch; v = before[n] + (g_adcRaw[n] - (double)before[n]) * part; }
        uint32_t d = adcScale(v, (int)(pat & 3));
        for (int f = 0; f < 2; f++)
        {
            const uint32_t k = (R(AD_FILT1) >> (f ? 26 : 29)) & 7, sel = (R(AD_FILT0) >> (f ? 14 : 19)) & 0x1F;
            if (!k || sel != (uint32_t)(((unit + 1) << 3) | (ch & 7))) continue;
            if (!filtOn[f]) { filtOn[f] = true; filt[f] = d; }
            filt[f] += (d - filt[f]) / (1 << k);
            d = (uint32_t)(filt[f] + 0.5);
        }
        for (int m = 0; m < 2; m++)
        {
            const uint32_t t = R(AD_THR0 + 4 * m);
            if (!((R(AD_THRCTL) >> (31 - m)) & 1) || (t & 0x1F) != (uint32_t)((unit << 4) | ch)) continue;
            if (d > ((t >> 5) & 0x1FFF)) R(AD_RAW) |= 1u << (29 - m);
            if (d < ((t >> 18) & 0x1FFF)) R(AD_RAW) |= 1u << (27 - m);
        }
        R(AD_RAW) |= 1u << (31 - unit);
        R(unit ? 0x78 : 0x40) = d | (uint32_t)ch << 13;
        put(d | (uint32_t)ch << 13 | (uint32_t)unit << 17);
    }
    void run()                                     // every slice, after the model's events
    {
        const int64_t now = now_ns();
        if (running && now > lastNs)
        {
            dma.i2sDmaPoll(0);
            const double per = triggerNs();
            const uint32_t mode = (R(AD_CTRL) >> 3) & 3;
            while (running && nextNs <= (double)now)
            {
                const double part = std::max(0.0, (nextNs - lastNs) / (double)(now - lastNs));
                if (mode == 1) { convert(0, part); convert(1, part); }
                else if (mode == 2) { convert(altNext, part); altNext = !altNext; }
                else convert((R(AD_CTRL) >> 5) & 1, part);
                nextNs += per;
                if ((R(AD_CTRL2) & 1) && ++count >= ((R(AD_CTRL2) >> 1) & 0xFF)) running = false;
            }
            irqUpdate();
            eofs();
        }
        memcpy(before, g_adcRaw, sizeof(before));
        lastNs = now;
    }
    void eofs() { if (dma.i2sEofNext(0)) q_timer_mod_ns(&dma.g_i2sTimer, now_ns() + 10000); }
    void skip() { const int64_t now = now_ns(); if (running) nextNs += (double)(now - lastNs); lastNs = now; }   // light sleep: it stood still
    void reset()
    {
        running = lost = altNext = false;
        memset(reg, 0, sizeof(reg));
        idx[0] = idx[1] = count = eof = 0;
        filtOn[0] = filtOn[1] = false;
        dma.g_i2sDma[0] = I2sDma();
        R(AD_CTRL) = (4u << 7) | (15u << 15) | (15u << 19) | (1u << 6);
        R(AD_CTRL2) = (10u << 12) | (255u << 1);
        R(AD_FILT0) = (13u << 19) | (13u << 14);
        R(AD_THR0) = R(AD_THR0 + 4) = 13u | (0x1FFFu << 5);
        R(AD_DMA) = 255;
        R(AD_CLKM) = 4;
        irqUpdate();
    }
    uint32_t rd(uint32_t a)
    {
        if (a == AD_ST) return R(AD_RAW) & R(AD_ENA);
        return a == AD_CLR ? 0 : R(a);
    }
    void wr(uint32_t a, uint32_t v)
    {
static const bool trace = getenv("ETREE_ADCLOG") != nullptr;
        if (trace) elog("ADC reg 0x%02X = 0x%08X at %.6f s", a, v, now_ns() / 1e9);
        const uint32_t up = v & ~R(a);
        switch (a)
        {
        case AD_RAW: case AD_ST: case 0x40: case 0x78: return;
        case AD_CLR: R(AD_RAW) &= ~v; irqUpdate(); return;
        case AD_ENA: R(a) = v; irqUpdate(); return;
        case AD_CTRL:
            if (up & (1u << 23)) idx[0] = 0;
            if (up & (1u << 24)) idx[1] = 0;
            break;
        case AD_FILT0: if (up >> 31) filtOn[0] = filtOn[1] = false; break;
        case AD_DMA: if (up & (1u << 30)) { eof = 0; idx[0] = idx[1] = 0; altNext = false; } break;
        }
        R(a) = v;
        if (a != AD_CTRL2) return;
        if (!((v >> 24) & 1)) { running = false; dma.g_i2sDma[0].eof.clear(); }
        else if (up & (1u << 24))
        {
            running = true; lost = false; count = 0;
            nextNs = (double)now_ns() + triggerNs();
            static int logged;
            if (logged < 10) { logged++; elog("ADC continuous: %.0f conversions/s, mode %u, frame %u results", 1e9 / triggerNs(), (R(AD_CTRL) >> 3) & 3, R(AD_DMA) & 0xFFFF); }
        }
    }
};
static AdcDigi g_adcDigi;
static uint64_t adcdigi_read(void*, uint64_t addr, unsigned) { return g_adcDigi.rd((uint32_t)addr & 0x3FC); }
static void adcdigi_write(void*, uint64_t addr, uint64_t data, unsigned) { g_adcDigi.wr((uint32_t)addr & 0x3FC, (uint32_t)data); }
static void adcDigiInstall()
{
    g_adcDigi.dma.u = GDMA_PERI_ADC - GDMA_PERI_I2S0;
    g_adcDigi.irq = irqOf(ETS_APB_ADC_INTR_SOURCE);
    q_timer_init_full(&g_adcDigi.dma.g_i2sTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_adcDigi.eofs(); }, nullptr);
    g_adcDigi.reset();
    installBlock("etree.adcdigi", 0x60040000ull, 0x400, adcdigi_read, adcdigi_write, nullptr);
}

#include "lcdcam.inc"
#include "usbotg.inc"

// SYSTEM_PERIP_RST_EN0 (0x600C0020): the IDF resets a peripheral before every use. Without it the DMA enable bits
// of a DMA user stayed on for a later one without DMA.
static void spiResetHost(int h);
static void pcntPeriphReset();
static void mcpwmPeriphReset(int u);
static uint32_t g_periphRst0 = 0;
static uint64_t periphrst_read(void*, uint64_t, unsigned) { return g_periphRst0; }
static void periphrst_write(void*, uint64_t, uint64_t data, unsigned)
{
    const uint32_t v = (uint32_t)data, up = v & ~g_periphRst0;
    if (up & (1u << 6)) { spiResetHost(0); updateRouting(); }
    if (up & (1u << 16)) { spiResetHost(1); updateRouting(); }
    if (up & (1u << 10)) pcntPeriphReset();
    if (up & (1u << 17)) mcpwmPeriphReset(0);
    if (up & (1u << 20)) mcpwmPeriphReset(1);
    if (up & (1u << 28)) { g_adcDigi.reset(); if (getenv("ETREE_ADCLOG")) elog("ADC peripheral reset at %.6f s, PC %08X", now_ns() / 1e9, *(const uint32_t*)(g_soc + SOC_CPU + CPU_ENV_PC)); }
    if (up & (1u << 4)) g_i2s[0].i2sReset();
    if (up & (1u << 21)) g_i2s[1].i2sReset();
    if (up & (1u << 23)) g_otg.periphReset();
    g_periphRst0 = v;
}

// ===========================================================================
//  Exact edges of input pins (E32_EV_EDGE): asked from the model with
//  E32_EV_RMT_RXPIN. Users (counted per pin): RMT receive, PCNT, MCPWM capture.
// ===========================================================================
static uint8_t g_edgeWatch[E32LINK_MAX_PINS];

static void watchPin(int pin, bool on)
{
    if (pin <= 0 || pin >= E32LINK_MAX_PINS) return;
    if (on && g_edgeWatch[pin]++ == 0) toModel(E32_EV_RMT_RXPIN, (uint16_t)pin, 1);
    if (!on && g_edgeWatch[pin] && --g_edgeWatch[pin] == 0) toModel(E32_EV_RMT_RXPIN, (uint16_t)pin, 0);
}

// ===========================================================================
//  PCNT (pulse counter, 0x60017000, source 41), from the ESP32 engine; the S3 has 4 units and other offsets.
//    0x00 + 12u CONF0 (filter thres 0-9 in APB cycles, filter en 10, event enables 11 zero, 12 h_lim, 13 l_lim,
//      14 thres0, 15 thres1; channel c at bit 16 + 8c: neg, pos, hctrl, lctrl mode, 2 bits each), 0x04 CONF1
//      (thres0, thres1), 0x08 CONF2 (h_lim, l_lim), 0x30 + 4u CNT, 0x40-0x4C INT, 0x50 + 4u STATUS, 0x60 CTRL.
//  Inputs: matrix signals 33 + 4u (sig ch0, sig ch1, ctrl ch0, ctrl ch1). Every edge comes from the model with its
//  exact time and is counted at the slice boundary (grant - 2 slices), so the count is <= 2 slices late.
// ===========================================================================
enum { PCNT_ADDR = 0x60017000, ETS_PCNT_INTR_SOURCE = 41, PCNT_UNITS = 4,
       PC_CNT = 0x30, PC_RAW = 0x40, PC_ST = 0x44, PC_ENA = 0x48, PC_CLR = 0x4C, PC_STATUS = 0x50, PC_CTRL = 0x60, PC_DATE = 0xFC };
struct PcntIn { int pin = 0; int fixed = 0; bool inv = false; int64_t sinceNs = 0; };   // pin 0: constant 'fixed'
struct PcntUnit
{
    int16_t cnt = 0;
    PcntIn src[4];                  // 0 sig ch0, 1 ctrl ch0, 2 sig ch1, 3 ctrl ch1
    uint8_t lvl[4] = {};            // filtered input levels
    bool pendOn[4] = {};            // a change waiting for the filter
    uint8_t pendLvl[4] = {};
    int64_t pendNs[4] = {};
    uint32_t status = 0;
};
struct PcntEdge { int pin, level; int64_t ns; };
static uint32_t              g_pcnt[0x100 / 4];
static PcntUnit              g_pcntU[PCNT_UNITS];
static std::vector<PcntEdge> g_pcntEdges;
static int8_t                g_pcntPinLvl[E32LINK_MAX_PINS];   // pin level as far as edges are counted
static void*                 g_pcntIrq = nullptr;

static int pcntSig(int u, int k)     // GPIO matrix input signal of unit u, input k
{
    static const int ORDER[4] = { 0, 2, 1, 3 };   // signal order: sig ch0, sig ch1, ctrl ch0, ctrl ch1
    return 33 + 4 * u + ORDER[k];
}

static void pcntUpdateIrq()
{
    if (g_pcntIrq) setSrcIrq(g_pcntIrq, (g_pcnt[PC_RAW / 4] & g_pcnt[PC_ENA / 4]) ? 1 : 0);
}

static void pcntReset()
{
    memset(g_pcnt, 0, sizeof(g_pcnt));
    for (int u = 0; u < PCNT_UNITS; u++) { g_pcnt[3 * u] = 0x3C10; g_pcntU[u] = PcntUnit(); }
    g_pcnt[PC_CTRL / 4] = 0x55;                         // every counter held at 0
    g_pcntEdges.clear();
    memset(g_pcntPinLvl, -1, sizeof(g_pcntPinLvl));   // watched pins: the model forgets them at a reset
    pcntUpdateIrq();
}

// one count step (+1 / -1) of unit u: limits, thresholds, zero, interrupt
static void pcntStep(int u, int dir)
{
    PcntUnit& U = g_pcntU[u];
    uint32_t conf0 = g_pcnt[3 * u], conf1 = g_pcnt[3 * u + 1], conf2 = g_pcnt[3 * u + 2];
    int16_t hl = (int16_t)(conf2 & 0xFFFF), ll = (int16_t)(conf2 >> 16);
    int16_t t0 = (int16_t)(conf1 & 0xFFFF), t1 = (int16_t)(conf1 >> 16);
    int c = U.cnt + dir;
    uint32_t ev = 0;                                   // status bits 2-6
    if (dir > 0 && hl > 0 && c >= hl) { if (conf0 & (1u << 12)) ev |= 1u << 5; c = 0; }
    else if (dir < 0 && ll < 0 && c <= ll) { if (conf0 & (1u << 13)) ev |= 1u << 4; c = 0; }
    else
    {
        if (c == 0 && (conf0 & (1u << 11))) ev |= 1u << 6;
        if (c == t0 && (conf0 & (1u << 14))) ev |= 1u << 3;
        if (c == t1 && (conf0 & (1u << 15))) ev |= 1u << 2;
    }
    if (c < -32768) c += 65536;                        // 16-bit counter
    if (c > 32767) c -= 65536;
    int16_t before = U.cnt;
    U.cnt = (int16_t)c;
    if (!ev) return;
    uint32_t& raw = g_pcnt[PC_RAW / 4];
    if (!(raw & (1u << u))) U.status = 0;             // interrupt was cleared: a new event set
    U.status |= ev;
    if (ev & (1u << 6)) U.status = (U.status & ~3u) | (before > 0 ? 0u : 1u);   // +N -> 0 / -N -> 0
    raw |= 1u << u;
    pcntUpdateIrq();
}

// a filtered input of unit u changes to 'level'
static void pcntApply(int u, int k, int level)
{
    PcntUnit& U = g_pcntU[u];
    U.lvl[k] = (uint8_t)level;
    if (k & 1) return;                                 // control inputs only change the mode
    int ch = k / 2;
    uint32_t m = g_pcnt[3 * u] >> (16 + 8 * ch);
    int edge = level ? (m >> 2) & 3 : m & 3;            // pos / neg mode
    int dir = edge == 1 ? 1 : edge == 2 ? -1 : 0;
    int ctrl = U.lvl[k + 1] ? (m >> 4) & 3 : (m >> 6) & 3;   // hctrl / lctrl mode
    if (ctrl == 1) dir = -dir;
    else if (ctrl >= 2) dir = 0;
    uint32_t ctl = g_pcnt[PC_CTRL / 4];
    if (dir && !(ctl & (3u << (2 * u)))) pcntStep(u, dir);   // not reset, not paused
}

static int64_t pcntFilterNs(int u)
{
    uint32_t conf0 = g_pcnt[3 * u];
    return (conf0 & (1u << 10)) ? (int64_t)(conf0 & 0x3FF) * g_apbNs80 / 80 : 0;   // APB cycles (80 MHz: 12.5 ns)
}

// changes that passed the filter before 'ns', in time order
static void pcntCommit(int u, int64_t ns)
{
    PcntUnit& U = g_pcntU[u];
    int64_t w = pcntFilterNs(u);
    for (;;)
    {
        int best = -1;
        for (int k = 0; k < 4; k++)
            if (U.pendOn[k] && U.pendNs[k] + w <= ns && (best < 0 || U.pendNs[k] < U.pendNs[best])) best = k;
        if (best < 0) return;
        U.pendOn[best] = false;
        if (U.pendLvl[best] != U.lvl[best]) pcntApply(u, best, U.pendLvl[best]);
    }
}

// raw input change of unit u at time ns
static void pcntInput(int u, int k, int level, int64_t ns)
{
    PcntUnit& U = g_pcntU[u];
    pcntCommit(u, ns);
    int64_t w = pcntFilterNs(u);
    if (U.pendOn[k] && ns - U.pendNs[k] < w) { U.pendOn[k] = false; return; }   // pulse shorter than the filter
    if (w == 0) { if (level != U.lvl[k]) pcntApply(u, k, level); return; }
    U.pendOn[k] = true;
    U.pendLvl[k] = (uint8_t)level;
    U.pendNs[k] = ns;
}

static int pcntInLevel(const PcntIn& in)
{
    int v = in.pin ? (g_pcntPinLvl[in.pin] > 0 ? 1 : 0) : in.fixed;
    return in.inv ? !v : v;
}

static void pcntEdge(int pin, int level, int64_t ns)
{
    if (pin > 0 && pin < E32LINK_MAX_PINS) g_pcntEdges.push_back({ pin, level, ns });
}

// follow the GPIO matrix (every slice and at once when the firmware changes it,
// so the model watches a new pin before the first pulse)
static void pcntRoute()
{
    for (int u = 0; u < PCNT_UNITS; u++)
        for (int k = 0; k < 4; k++)
        {
            uint32_t v = g_gpio.inSel[pcntSig(u, k)];
            PcntIn in;
            if (v & 0x80)
            {
                int g = (int)(v & 0x3F);
                if (gpioExists(g)) in.pin = g_gpioToBoard[g];
                else in.fixed = g == 0x38 ? 1 : 0;     // 0x38 constant high, 0x3C constant low
                in.inv = (v & 0x40) != 0;
            }
            PcntIn& old = g_pcntU[u].src[k];
            if (in.pin == old.pin && in.fixed == old.fixed && in.inv == old.inv) continue;
            if (old.pin) watchPin(old.pin, false);
            if (in.pin)
            {
                watchPin(in.pin, true);
                if (g_pcntPinLvl[in.pin] < 0) g_pcntPinLvl[in.pin] = g_inLevel[in.pin] > 0 ? 1 : 0;
                elog("PCNT unit %d %s ch%d: board pin %d%s", u, (k & 1) ? "ctrl" : "signal", k / 2, in.pin, in.inv ? " (inverted)" : "");
            }
            in.sinceNs = now_ns();
            old = in;
            g_pcntU[u].lvl[k] = (uint8_t)pcntInLevel(in);   // new source: no edge counted
            g_pcntU[u].pendOn[k] = false;
        }
}

// every slice: count the edges Proteus has fully reported
static void updatePcnt()
{
    pcntRoute();

    const int64_t safeNs = e32_load64(&g_sh->grantNs) - 2 * g_sliceNs;   // Proteus has reported all edges before this
    std::stable_sort(g_pcntEdges.begin(), g_pcntEdges.end(), [](const PcntEdge& a, const PcntEdge& b) { return a.ns < b.ns; });
    size_t n = 0;
    for (; n < g_pcntEdges.size() && g_pcntEdges[n].ns <= safeNs; n++)
    {
        const PcntEdge& e = g_pcntEdges[n];
        if (g_pcntPinLvl[e.pin] == e.level) continue;
        g_pcntPinLvl[e.pin] = (int8_t)e.level;
        for (int u = 0; u < PCNT_UNITS; u++)
            for (int k = 0; k < 4; k++)
                if (g_pcntU[u].src[k].pin == e.pin && e.ns >= g_pcntU[u].src[k].sinceNs)
                    pcntInput(u, k, pcntInLevel(g_pcntU[u].src[k]), e.ns);
    }
    g_pcntEdges.erase(g_pcntEdges.begin(), g_pcntEdges.begin() + n);
    for (int u = 0; u < PCNT_UNITS; u++) pcntCommit(u, safeNs);
}

static uint64_t pcnt_read(void*, uint64_t addr, unsigned)
{
    const uint32_t a = (uint32_t)addr;
    if (a >= PC_CNT && a < PC_RAW) return (uint16_t)g_pcntU[(a - PC_CNT) / 4].cnt;
    if (a >= PC_STATUS && a < PC_CTRL) return g_pcntU[(a - PC_STATUS) / 4].status;
    if (a == PC_ST) return g_pcnt[PC_RAW / 4] & g_pcnt[PC_ENA / 4];
    if (a == PC_CLR) return 0;
    if (a == PC_DATE) return 0x19072601;
    return a < sizeof(g_pcnt) ? g_pcnt[a / 4] : 0;
}

static void pcnt_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    const uint32_t a = (uint32_t)addr, v = (uint32_t)data;
    if (a < PC_CNT) { g_pcnt[a / 4] = v; return; }
    switch (a)
    {
    case PC_ENA: g_pcnt[PC_ENA / 4] = v & 0xF; pcntUpdateIrq(); return;
    case PC_CLR: g_pcnt[PC_RAW / 4] &= ~v; pcntUpdateIrq(); return;
    case PC_CTRL:
        g_pcnt[PC_CTRL / 4] = v;
        for (int u = 0; u < PCNT_UNITS; u++)
            if (v & (1u << (2 * u))) g_pcntU[u].cnt = 0;    // counter reset
        return;
    default: return;                                        // counts, status, raw: read only
    }
}

// peripheral reset (RST_EN0 bit 10): registers and counters, the pins stay watched
static void pcntPeriphReset()
{
    PcntUnit keep[PCNT_UNITS];
    int8_t lv[E32LINK_MAX_PINS];
    std::vector<PcntEdge> edges = g_pcntEdges;
    memcpy(lv, g_pcntPinLvl, sizeof(lv));
    for (int u = 0; u < PCNT_UNITS; u++) keep[u] = g_pcntU[u];
    pcntReset();
    for (int u = 0; u < PCNT_UNITS; u++) for (int k = 0; k < 4; k++) { g_pcntU[u].src[k] = keep[u].src[k]; g_pcntU[u].lvl[k] = keep[u].lvl[k]; }
    memcpy(g_pcntPinLvl, lv, sizeof(lv));
    g_pcntEdges = edges;
}

// ===========================================================================
//  MCPWM (0x6001E000 / 0x6002C000, sources 31 / 32), from the ESP32 engine: same registers, other signals.
//    0x000 prescale (160 MHz / (p + 1)); 0x004 + 0x10 t timer t (CFG0, CFG1, SYNC, STATUS); 0x038 operator -> timer;
//    0x03C + 0x38 o operator o: +00 cmp update, +04 / +08 compare A / B, +0C gen cfg, +10 force, +14 / +18 actions
//    of generator A / B, +1C dead time, +20 FED, +24 RED, +28 carrier, +2C.. fault; 0x0E8 capture; 0x110 INT.
//  Every output edge is computed and sent with its exact time; capture uses exact input edges.
//  Signals: outputs 160 + 6u, inputs 160 / 169 + n: SYNC0-2, F0-2; capture 166 / 175 + n.
//  Timer sync: timer to timer and software sync are exact; an edge on a SYNC pin is heard 2-3 slices later, the timer
//  gets the phase it has on the chip, the output changes in between come late. A fault input acts 2-3 slices late.
//  Carrier: 200 ns period or longer.
// ===========================================================================
enum {
    MC_TCFG0 = 0x04 / 4, MC_TIMERSEL = 0x38 / 4, MC_OP = 0x3C / 4, MC_OPSZ = 0x38 / 4,
    MC_CAPT = 0xE8 / 4, MC_CAPPHASE = 0xEC / 4, MC_CAPCFG = 0xF0 / 4, MC_CAPVAL = 0xFC / 4, MC_CAPST = 0x108 / 4,
    MC_ENA = 0x110 / 4, MC_RAW = 0x114 / 4, MC_ST = 0x118 / 4, MC_CLR = 0x11C / 4, MC_VER = 0x124 / 4, MC_NREG = 0x128 / 4
};
enum { MC_SIG_OUT = 160, ETS_PWM0_INTR_SOURCE = 31 };
enum { MC_TEZ, MC_TEP, MC_TEA, MC_TEB };            // generator event types (bit pairs 0-3)
struct McTimer
{
    bool run = false;
    bool stopAtEnd = false;
    int period = 255;               // P in use
    int pendPeriod = -1;            // waits for the period end
    int64_t epochNs = 0;            // time of tick 0
    double tick = 0;                // ns per timer tick (at the epoch)
    int64_t anchor = 0;             // tick of the current period start
    int holdValue = 0;              // value while stopped
};
struct McStage { int in = 0, level = 0; bool pend = false; int64_t pendNs = 0; };
struct McOp
{
    int cmp[2] = {};
    bool cmpPend[2] = {};
    int gen[2] = {};
    McStage red, fed;
    int out[2] = { -1, -1 };        // level on the pin
    int pre[2] = { -1, -1 };        // level before carrier and brake
    int64_t chopT0[2] = {}, chopDone[2] = {};   // carrier: rising edge of the input, edges sent up to here
    bool brakeOn[2] = {};           // 0 cycle by cycle, 1 one shot
    int brake[2][2] = { { -1, -1 }, { -1, -1 } };   // [mode][generator] forced level, -1 = none
    int pin[2] = {};
    bool inv[2] = {};               // inverted in the GPIO matrix
};
struct McCap { int pin = 0; bool inv = false; uint32_t count = 0; int64_t sinceNs = 0; };
struct McCapVal { uint32_t value; int falling; };
struct McIn { int pin = 0, lv = 0; bool inv = false; int64_t sinceNs = 0; };   // SYNC0-2, F0-2 from the GPIO matrix
struct McCapSync { int64_t ns; uint32_t base; uint32_t ns80 = g_apbNs80; };   // ns80: APB clock from here on
struct McUnit
{
    uint32_t r[MC_NREG];
    McTimer t[3];
    McOp op[3];
    McCap cap[3];
    std::deque<McCapSync> capSync;  // capture timer: value 'base' at 'ns' (start, sync)
    McIn in[6];                     // 0-2 sync, 3-5 fault
    int64_t doneNs = 0;             // outputs computed up to here
    int64_t clampNs = 0;            // no output change before this (a sync edge heard late)
    void* irq = nullptr;
    std::vector<PcntEdge> edges;    // capture input edges
    std::deque<McCapVal> capQ[3];   // captures waiting for the firmware (one per interrupt)
    uint32_t pend[32] = {};         // interrupt events waiting (several in one slice)
};
static McUnit g_mc[2];

static int mcOpReg(int o, int k) { return MC_OP + o * MC_OPSZ + k; }
static int mcTimerOf(McUnit& M, int o) { int t = (M.r[MC_TIMERSEL] >> (2 * o)) & 3; return t < 3 ? t : 0; }
static double mcTickNs(McUnit& M, int t)
{
    double pwmClk = 160e6 / ((M.r[0] & 0xFF) + 1);
    return ((M.r[MC_TCFG0 + 4 * t] & 0xFF) + 1) * 1e9 / pwmClk;
}
static int64_t mcAt(const McTimer& T, double ticks) { return T.epochNs + (int64_t)llround(ticks * T.tick); }

static void mcUpdateIrq(McUnit& M)
{
    if (M.irq) setSrcIrq(M.irq, (M.r[MC_RAW] & M.r[MC_ENA]) ? 1 : 0);
}

// An interrupt event. Events computed together at a slice boundary are handed to the
// firmware one by one: each INT_CLR of the bit raises it again while more are waiting.
static void mcRaise(McUnit& M, int bit)
{
    if ((M.r[MC_ENA] >> bit) & 1) M.pend[bit]++;
    M.r[MC_RAW] |= 1u << bit;
}

static void mcLoadCapture(McUnit& M, int n)
{
    McCapVal c = M.capQ[n].front();
    M.capQ[n].pop_front();
    M.r[MC_CAPVAL + n] = c.value;
    M.r[MC_CAPST] = (M.r[MC_CAPST] & ~(1u << n)) | ((uint32_t)c.falling << n);
}

static void mcPushCapture(McUnit& M, int n, McCapVal c)
{
    if (!((M.r[MC_ENA] >> (27 + n)) & 1)) { M.capQ[n].clear(); M.capQ[n].push_back(c); mcLoadCapture(M, n); }   // polled: newest
    else if (M.capQ[n].size() < 4096) M.capQ[n].push_back(c);
    mcRaise(M, 27 + n);
}

static void mcClear(McUnit& M, uint32_t mask)
{
    for (int bit = 0; bit < 32; bit++)
    {
        if (!((mask >> bit) & 1)) continue;
        M.r[MC_RAW] &= ~(1u << bit);
        if (bit >= 27 && bit < 30 && !M.capQ[bit - 27].empty()) mcLoadCapture(M, bit - 27);   // the ISR reads it now
        if (M.pend[bit] && --M.pend[bit]) M.r[MC_RAW] |= 1u << bit;
    }
    mcUpdateIrq(M);
}

// ---- output path: generator -> dead time -> pin ----
static int mcGenEff(McUnit& M, int o, int g)          // generator level after a continuous force
{
    int f = (M.r[mcOpReg(o, 4)] >> (6 + 2 * g)) & 3;
    return f == 1 ? 0 : f == 2 ? 1 : M.op[o].gen[g];
}

static void mcEmit(McUnit& M, McOp& O, int g, int lv, int64_t t)
{
    if (lv == O.out[g]) return;
    O.out[g] = lv;
    if (O.pin[g]) toModelAt(t, E32_EV_PIN_OUT, (uint16_t)O.pin[g], (uint32_t)(lv ^ (O.inv[g] ? 1 : 0)));
}

// carrier (+28: en 0, prescale 1-4, duty 5-7 in 1/8, first pulse 8-11, invert out 12 / in 13). Period = 8 carrier clocks.
static double mcCarrierNs(McUnit& M, int o)            // 0 = off
{
    const uint32_t c = M.r[mcOpReg(o, 10)];
    if (!(c & 1)) return 0;
    const double T = 8.0 * (((c >> 1) & 15) + 1) * ((M.r[0] & 0xFF) + 1) * 6.25;
    return T >= 200 ? T : 0;                           // above 5 MHz: too many edges for the simulator, not chopped
}

static bool mcBraked(const McOp& O, int g) { return O.brake[0][g] >= 0 || O.brake[1][g] >= 0; }

// edges of the chopped output up to 'upto': first pulse, then every period low first, high at its end
static void mcChop(McUnit& M, int o, int g, int64_t upto)
{
    McOp& O = M.op[o];
    const uint32_t c = M.r[mcOpReg(o, 10)];
    const double T = mcCarrierNs(M, o);
    if (T <= 0 || O.pre[g] < 0 || !(O.pre[g] ^ (int)((c >> 13) & 1)) || mcBraked(O, g)) { O.chopDone[g] = upto; return; }
    const int inv = (c >> 12) & 1, duty = (c >> 5) & 7;
    const int64_t first = ((c >> 8) & 15) + 1, t0 = O.chopT0[g];
    int64_t k = (int64_t)((O.chopDone[g] - t0) / T);
    if (k < first) k = first;
    for (; ; k++)
    {
        const int64_t lo = t0 + llround(k * T), hi = t0 + llround((k + 1 - duty / 8.0) * T);
        if (lo > upto) break;
        if (lo > O.chopDone[g]) mcEmit(M, O, g, 0 ^ inv, lo);
        if (duty && hi > O.chopDone[g] && hi <= upto) mcEmit(M, O, g, 1 ^ inv, hi);
    }
    O.chopDone[g] = upto;
}

static void mcSetOut(int u, int o, int64_t t)
{
    McUnit& M = g_mc[u];
    McOp& O = M.op[o];
    if (t < M.clampNs) t = M.clampNs;
    uint32_t dt = M.r[mcOpReg(o, 7)], c = M.r[mcOpReg(o, 10)];
    int redOut = O.red.level ^ (int)((dt >> 13) & 1), fedOut = O.fed.level ^ (int)((dt >> 14) & 1);
    int a = (dt >> 15) & 1 ? mcGenEff(M, o, 0) : redOut;
    int b = (dt >> 16) & 1 ? mcGenEff(M, o, 1) : fedOut;
    int lv[2] = { (dt >> 9) & 1 ? b : a, (dt >> 10) & 1 ? a : b };
    for (int g = 0; g < 2; g++)
    {
        const bool chop = mcCarrierNs(M, o) > 0;
        if (chop) mcChop(M, o, g, t);
        const bool changed = lv[g] != O.pre[g];
        O.pre[g] = lv[g];
        if (O.brake[1][g] >= 0) { mcEmit(M, O, g, O.brake[1][g], t); continue; }
        if (O.brake[0][g] >= 0) { mcEmit(M, O, g, O.brake[0][g], t); continue; }
        if (!(c & 1)) { mcEmit(M, O, g, lv[g], t); continue; }
        const int in = lv[g] ^ (int)((c >> 13) & 1), inv = (c >> 12) & 1;
        if (!in) mcEmit(M, O, g, inv, t);
        else if (!chop) mcEmit(M, O, g, 1 ^ inv, t);
        else if (changed) { O.chopT0[g] = O.chopDone[g] = t; mcEmit(M, O, g, 1 ^ inv, t); }
    }
}

static double mcDtTick(McUnit& M, int o)
{
    return (M.r[mcOpReg(o, 7)] >> 17) & 1 ? mcTickNs(M, mcTimerOf(M, o)) : 1e9 / (160e6 / ((M.r[0] & 0xFF) + 1));
}

// delayed changes that are due by 'upto', in time order
static void mcFlush(int u, int o, int64_t upto)
{
    McOp& O = g_mc[u].op[o];
    for (;;)
    {
        McStage* s = nullptr;
        if (O.red.pend && O.red.pendNs <= upto) s = &O.red;
        if (O.fed.pend && O.fed.pendNs <= upto && (!s || O.fed.pendNs < s->pendNs)) s = &O.fed;
        if (!s) return;
        s->pend = false;
        s->level = !s->level;
        mcSetOut(u, o, s->pendNs);
    }
}

// RED delays rising edges, FED delays falling edges; a delayed edge is dropped when the input goes back
static void mcStage(McStage& s, int in, bool rising, int64_t t, int64_t delay)
{
    if (in == s.in) return;
    s.in = in;
    int slow = rising ? 1 : 0;                         // the level that comes late
    if (in == slow)
    {
        if (s.level == slow || s.pend) return;
        if (delay <= 0) s.level = slow;
        else { s.pend = true; s.pendNs = t + delay; }
    }
    else { s.pend = false; s.level = in; }
}

static void mcGenChanged(int u, int o, int64_t t)
{
    McUnit& M = g_mc[u];
    McOp& O = M.op[o];
    mcFlush(u, o, t);
    uint32_t dt = M.r[mcOpReg(o, 7)];
    double dtick = mcDtTick(M, o);
    int a = mcGenEff(M, o, 0), b = mcGenEff(M, o, 1);
    // delay = (register + 1) ticks (the IDF writes ticks - 1)
    mcStage(O.red, (dt >> 11) & 1 ? b : a, true, t, (int64_t)llround(((M.r[mcOpReg(o, 9)] & 0xFFFF) + 1) * dtick));
    mcStage(O.fed, (dt >> 12) & 1 ? b : a, false, t, (int64_t)llround(((M.r[mcOpReg(o, 8)] & 0xFFFF) + 1) * dtick));
    mcSetOut(u, o, t);
}

enum { MC_FAULT = 0xE4 / 4, MC_SYNCI = 0x34 / 4, MC_T0 = 4, MC_T1 = 5 };   // T0 / T1: trigger events (fault, sync)
static void mcGenEvent(int u, int o, int type, int down, int64_t t)
{
    McUnit& M = g_mc[u];
    mcFlush(u, o, t);                                     // delayed edges before this event: with the old levels
    bool changed = false;
    bool upDown = ((M.r[MC_TCFG0 + 4 * mcTimerOf(M, o) + 1] >> 3) & 3) == 3;
    for (int g = 0; g < 2; g++)
    {
        uint32_t act = M.r[mcOpReg(o, 5 + g)];
        int a = (act >> (2 * (type + (down ? 6 : 0)))) & 3;
        if (!a && upDown && (type == MC_TEZ || type == MC_TEP)) a = (act >> (2 * (type + (down ? 0 : 6)))) & 3;   // either direction
        if (!a) continue;
        int lv = a == 1 ? 0 : a == 2 ? 1 : !M.op[o].gen[g];
        if (lv != M.op[o].gen[g]) { M.op[o].gen[g] = lv; changed = true; }
    }
    if (changed) mcGenChanged(u, o, t);
}

// ---- fault handler (+2C cfg0: enables, actions; +30 cfg1: clear one shot 0, refresh 1-2, software 3 / 4; +34 status) ----
static int mcTimerValue(McUnit& M, int t, int64_t now, int* down);

static bool mcFaultHeld(McUnit& M, int o, int mode)    // an enabled fault input is still active
{
    const uint32_t en = M.r[mcOpReg(o, 11)] >> (mode ? 4 : 0), ev = M.r[MC_FAULT] >> 6;
    for (int n = 0; n < 3; n++) if (((en >> (3 - n)) & 1) && ((ev >> n) & 1)) return true;
    return false;
}

static void mcBrake(int u, int o, int mode, int64_t t)  // mode 0 cycle by cycle, 1 one shot
{
    McUnit& M = g_mc[u];
    McOp& O = M.op[o];
    if (O.brakeOn[mode]) return;
    int down = 0;
    mcTimerValue(M, mcTimerOf(M, o), t, &down);
    for (int g = 0; g < 2; g++) mcChop(M, o, g, t);
    O.brakeOn[mode] = true;
    for (int g = 0; g < 2; g++)
    {
        const int act = (M.r[mcOpReg(o, 11)] >> (8 + 8 * g + 4 * mode + (down ? 0 : 2))) & 3;
        O.brake[mode][g] = act == 0 ? -1 : act == 1 ? 0 : act == 2 ? 1 : (O.out[g] > 0 ? 0 : 1);
    }
    mcRaise(M, (mode ? 24 : 21) + o);
    mcSetOut(u, o, t);
}

static void mcBrakeOff(int u, int o, int mode, int64_t t)
{
    McUnit& M = g_mc[u];
    McOp& O = M.op[o];
    if (!O.brakeOn[mode] || mcFaultHeld(M, o, mode)) return;
    for (int g = 0; g < 2; g++) mcChop(M, o, g, t);
    O.brakeOn[mode] = false;
    O.brake[mode][0] = O.brake[mode][1] = -1;
    for (int g = 0; g < 2; g++) O.chopDone[g] = t;
    if (mcCarrierNs(M, o) > 0) O.pre[0] = O.pre[1] = -1;   // the carrier starts again
    mcSetOut(u, o, t);
}

// fault inputs / enables changed at t
static void mcFaults(int u, int64_t t)
{
    McUnit& M = g_mc[u];
    for (int n = 0; n < 3; n++)
    {
        const uint32_t f = M.r[MC_FAULT];
        const bool on = ((f >> n) & 1) && M.in[3 + n].pin && M.in[3 + n].lv == (int)((f >> (3 + n)) & 1);
        if (on == (((f >> (6 + n)) & 1) != 0)) continue;
        M.r[MC_FAULT] ^= 1u << (6 + n);
        mcRaise(M, (on ? 9 : 12) + n);
        if (!on) continue;
        for (int o = 0; o < 3; o++)                    // T0 / T1 trigger of the generators
            for (int k = 0; k < 2; k++)
                if ((int)((M.r[mcOpReg(o, 3)] >> (4 + 3 * k)) & 7) == n)
                {
                    int down = 0;
                    mcTimerValue(M, mcTimerOf(M, o), t, &down);
                    mcGenEvent(u, o, MC_T0 + k, down, t);
                }
    }
    for (int o = 0; o < 3; o++) for (int mode = 0; mode < 2; mode++) if (mcFaultHeld(M, o, mode)) mcBrake(u, o, mode, t);
    mcUpdateIrq(M);
}

// ---- timers ----
struct McEv { int off, prio, op, type, down; };

static void mcPeriodEnd(McUnit& M, int t)
{
    McTimer& T = M.t[t];
    if (T.pendPeriod >= 0) { T.period = T.pendPeriod; T.pendPeriod = -1; }
    for (int o = 0; o < 3; o++)
        if (mcTimerOf(M, o) == t)
            for (int g = 0; g < 2; g++)
                if (M.op[o].cmpPend[g]) { M.op[o].cmp[g] = M.r[mcOpReg(o, 1 + g)] & 0xFFFF; M.op[o].cmpPend[g] = false; }
}

static void mcTimerRun(int u, int t, int64_t from, int64_t to)
{
    McUnit& M = g_mc[u];
    McTimer& T = M.t[t];
    int mode = (M.r[MC_TCFG0 + 4 * t + 1] >> 3) & 3;
    if (!T.run || mode == 0) return;
    for (int guard = 0; guard < 1000000; guard++)
    {
        int P = T.period > 0 ? T.period : 1;
        int L = mode == 3 ? 2 * P : P + 1;
        std::vector<McEv> ev;
        ev.push_back({ mode == 2 ? P : 0, 0, -1, MC_TEZ, mode == 2 });
        ev.push_back({ mode == 2 ? 0 : P, 1, -1, MC_TEP, mode != 1 });
        for (int o = 0; o < 3; o++)
        {
            if (mcTimerOf(M, o) != t) continue;
            ev.push_back({ mode == 2 ? P : 0, 0, o, MC_TEZ, mode == 2 });
            ev.push_back({ mode == 2 ? 0 : P, 1, o, MC_TEP, mode != 1 });
            for (int g = 0; g < 2; g++)
            {
                int c = M.op[o].cmp[g], type = g ? MC_TEB : MC_TEA, prio = g ? 2 : 3;
                if (c > P) continue;
                if (mode == 1) ev.push_back({ c, prio, o, type, 0 });
                else if (mode == 2) ev.push_back({ P - c, prio, o, type, 1 });
                else
                {
                    ev.push_back({ c, prio, o, type, 0 });
                    if (c > 0 && c < P) ev.push_back({ 2 * P - c, prio, o, type, 1 });
                }
            }
        }
        std::sort(ev.begin(), ev.end(), [](const McEv& a, const McEv& b) { return a.off != b.off ? a.off < b.off : a.prio < b.prio; });
        for (const McEv& e : ev)
        {
            int64_t te = mcAt(T, (double)(T.anchor + e.off));
            if (te <= from || te > to) continue;
            if (e.op < 0) { mcRaise(M, (e.type == MC_TEZ ? 3 : 6) + t); continue; }
            if (e.type == MC_TEA || e.type == MC_TEB) mcRaise(M, (e.type == MC_TEA ? 15 : 18) + e.op);
            if (e.type < MC_TEA && M.op[e.op].brakeOn[0] && ((M.r[mcOpReg(e.op, 12)] >> (1 + e.type)) & 1)) mcBrakeOff(u, e.op, 0, te);
            mcGenEvent(u, e.op, e.type, e.down, te);
        }
        int64_t end = mcAt(T, (double)(T.anchor + L));
        if (end > to) return;
        T.anchor += L;
        mcPeriodEnd(M, t);
        if (T.stopAtEnd)
        {
            T.run = false;
            T.stopAtEnd = false;
            T.holdValue = mode == 2 ? T.period : 0;
            mcRaise(M, t);                                   // timer stop
            return;
        }
    }
}

// ---- timer sync (SYNC +8: en 0, software 1, out 2-3, phase 4-19, direction 20; 0x34: source of each timer) ----
static void mcSyncOut(int u, int src, int64_t ts, int depth);

// the sync input of timer t fires at ts (at or before doneNs: a GPIO edge is heard up to 2 slices late)
static void mcSyncIn(int u, int t, int64_t ts, int depth)
{
    McUnit& M = g_mc[u];
    McTimer& T = M.t[t];
    const uint32_t y = M.r[MC_TCFG0 + 4 * t + 2];
    if (y & 1)
    {
        const int mode = (M.r[MC_TCFG0 + 4 * t + 1] >> 3) & 3, ph = (y >> 4) & 0xFFFF;
        if (T.pendPeriod >= 0 && (ph == 0 || ((M.r[MC_TCFG0 + 4 * t] >> 25) & 1))) { T.period = T.pendPeriod; T.pendPeriod = -1; }
        for (int o = 0; o < 3; o++)
            if (mcTimerOf(M, o) == t)
                for (int g = 0; g < 2; g++)
                    if (M.op[o].cmpPend[g] && (ph == 0 || ((M.r[mcOpReg(o, 0)] >> (4 * g + 2)) & 1)))
                    { M.op[o].cmp[g] = M.r[mcOpReg(o, 1 + g)] & 0xFFFF; M.op[o].cmpPend[g] = false; }
        if (!T.run) T.holdValue = ph;
        else
        {
            const int P = T.period > 0 ? T.period : 1, v = ph > P ? P : ph, down = (y >> 20) & 1;
            T.epochNs = ts;
            T.anchor = -(int64_t)(mode == 2 ? P - v : mode == 3 && down ? 2 * P - v : v);
            M.clampNs = M.doneNs;
            for (int o = 0; o < 3; o++)
                if (mcTimerOf(M, o) == t)
                    for (int k = 0; k < 2; k++)
                        if (((M.r[mcOpReg(o, 3)] >> (4 + 3 * k)) & 7) == 3) mcGenEvent(u, o, MC_T0 + k, mode == 2 || (mode == 3 && down), ts);
            mcTimerRun(u, t, ts - 1, M.doneNs);
            M.clampNs = 0;
        }
    }
    if (((y >> 2) & 3) == 0) mcSyncOut(u, t, ts, depth + 1);
}

static void mcCapSync(McUnit& M, int src, int64_t ts)   // src 1-3 timer, 4-6 GPIO
{
    const uint32_t c = M.r[MC_CAPT];
    if ((c & 2) && (int)((c >> 2) & 7) == src) M.capSync.push_back({ ts, M.r[MC_CAPPHASE] });
}

static void mcSyncOut(int u, int src, int64_t ts, int depth)
{
    if (depth > 3) return;                                // a ring of timers
    McUnit& M = g_mc[u];
    for (int t = 0; t < 3; t++) if ((int)((M.r[MC_SYNCI] >> (3 * t)) & 7) == src + 1 && t != src) mcSyncIn(u, t, ts, depth);
    mcCapSync(M, src + 1, ts);
}

// next moment after 'from' at which timer t can give a sync output: its TEZ / TEP, or the period end (sync = false)
static int64_t mcNextSync(McUnit& M, int t, int64_t from, bool& sync)
{
    const McTimer& T = M.t[t];
    const int sel = (M.r[MC_TCFG0 + 4 * t + 2] >> 2) & 3, mode = (M.r[MC_TCFG0 + 4 * t + 1] >> 3) & 3;
    bool used = (M.r[MC_CAPT] & 2) && (int)((M.r[MC_CAPT] >> 2) & 7) == t + 1;
    for (int k = 0; k < 3; k++) used |= (int)((M.r[MC_SYNCI] >> (3 * k)) & 7) == t + 1 && k != t;
    sync = false;
    if (!used || !T.run || !mode || (sel != 1 && sel != 2)) return INT64_MAX;
    const int P = T.period > 0 ? T.period : 1, L = mode == 3 ? 2 * P : P + 1;
    const int off = (sel == 1) == (mode == 2) ? P : 0;    // TEZ is at 0, counting down at P; TEP the other way round
    const int64_t te = mcAt(T, (double)(T.anchor + off)), end = mcAt(T, (double)(T.anchor + L));
    if (te > from) { sync = true; return te; }
    if (end <= from) return from + 1;
    sync = off == 0 && !T.stopAtEnd;                      // the event at the start of the next period
    return end;
}

// all outputs of unit u up to 'to', in pieces from sync event to sync event
static void mcRun(int u, int64_t to)
{
    McUnit& M = g_mc[u];
    if (to <= M.doneNs) return;
    while (M.doneNs < to)
    {
        const int64_t from = M.doneNs;
        int64_t next = INT64_MAX, at[3];
        bool sync[3];
        for (int t = 0; t < 3; t++) { at[t] = mcNextSync(M, t, from, sync[t]); if (at[t] < next) next = at[t]; }
        const int64_t stop = next < to ? next : to;
        bool hit[3] = {};                                 // timers that are loaded at 'stop': their own events there do not happen
        if (next <= to)
            for (int s = 0; s < 3; s++)
                if (at[s] == next && sync[s])
                    for (int t = 0; t < 3; t++) hit[t] |= t != s && (int)((M.r[MC_SYNCI] >> (3 * t)) & 7) == s + 1 && (M.r[MC_TCFG0 + 4 * t + 2] & 1);
        for (int t = 0; t < 3; t++) mcTimerRun(u, t, from, hit[t] ? stop - (int64_t)(M.t[t].tick / 2) - 1 : stop);
        M.doneNs = stop;
        if (next <= to) for (int s = 0; s < 3; s++) if (at[s] == next && sync[s]) mcSyncOut(u, s, next, 0);
        for (int o = 0; o < 3; o++)
        {
            mcFlush(u, o, stop);
            for (int g = 0; g < 2; g++) if (M.r[mcOpReg(o, 10)] & 1) mcChop(M, o, g, stop);
        }
    }
    mcUpdateIrq(M);
}

// new tick length (prescale change): keep the period start, new tick from there
static void mcReEpoch(McUnit& M, int t, int64_t now)
{
    McTimer& T = M.t[t];
    if (T.run) T.epochNs = mcAt(T, (double)T.anchor);
    else T.epochNs = now;
    T.anchor = 0;
    T.tick = mcTickNs(M, t);
}

static int mcTimerValue(McUnit& M, int t, int64_t now, int* down)
{
    McTimer& T = M.t[t];
    int mode = (M.r[MC_TCFG0 + 4 * t + 1] >> 3) & 3;
    *down = mode == 2;
    if (!T.run || mode == 0 || T.tick <= 0) return T.holdValue;
    int P = T.period > 0 ? T.period : 1;
    int64_t off = (int64_t)((now - mcAt(T, (double)T.anchor)) / T.tick);
    if (off < 0) off = 0;
    if (mode == 1) return (int)(off % (P + 1));
    if (mode == 2) return P - (int)(off % (P + 1));
    off %= 2 * P;
    *down = off >= P;
    return off < P ? (int)off : 2 * P - (int)off;
}

// ---- routing (outputs every slice + GPIO matrix sync; capture inputs) ----
static void mcRoute()
{
    int64_t now = now_ns();
    for (int u = 0; u < 2; u++)
    {
        McUnit& M = g_mc[u];
        for (int o = 0; o < 3; o++)
            for (int g = 0; g < 2; g++)
            {
                int gpio = -1, pin = outPinFor(MC_SIG_OUT + 6 * u + 2 * o + g, &gpio);
                bool inv = pin && (g_gpio.outSel[gpio] & 0x200);
                McOp& O = M.op[o];
                if (pin == O.pin[g] && inv == O.inv[g]) continue;
                O.pin[g] = pin;
                O.inv[g] = inv;
                if (pin)
                {
                    elog("MCPWM%d operator %d output %c: board pin %d", u, o, g ? 'B' : 'A', pin);
                    if (O.out[g] < 0) { mcSetOut(u, o, now); }
                    else toModelAt(now, E32_EV_PIN_OUT, (uint16_t)pin, (uint32_t)(O.out[g] ^ (inv ? 1 : 0)));
                }
            }
        for (int n = 0; n < 3; n++)
        {
            uint32_t v = g_gpio.inSel[(u ? 175 : 166) + n];
            int pin = (v & 0x80) && gpioExists((int)(v & 0x3F)) ? g_gpioToBoard[v & 0x3F] : 0;
            McCap& C = M.cap[n];
            C.inv = (v & 0x40) != 0;
            if (pin == C.pin) continue;
            if (C.pin) watchPin(C.pin, false);
            if (pin) { watchPin(pin, true); elog("MCPWM%d capture %d: board pin %d", u, n, pin); }
            C.pin = pin;
            C.sinceNs = now;
        }
        for (int n = 0; n < 6; n++)                       // sync / fault inputs
        {
            uint32_t v = g_gpio.inSel[(u ? 169 : 160) + n];
            int pin = (v & 0x80) && gpioExists((int)(v & 0x3F)) ? g_gpioToBoard[v & 0x3F] : 0;
            McIn& I = M.in[n];
            const bool inv = (v & 0x40) != 0;
            if (pin == I.pin && inv == I.inv) continue;
            if (I.pin != pin)
            {
                if (I.pin) watchPin(I.pin, false);
                if (pin) { watchPin(pin, true); elog("MCPWM%d %s input %d: board pin %d", u, n < 3 ? "sync" : "fault", n % 3, pin); }
            }
            I.pin = pin;
            I.inv = inv;
            I.sinceNs = now;
            I.lv = pin ? padLevel((int)(v & 0x3F)) ^ (inv ? 1 : 0) : 0;
            if (n >= 3) { mcRun(u, now); mcFaults(u, now); }
        }
    }
}

static void mcpwmEdge(int pin, int level, int64_t ns)
{
    for (int u = 0; u < 2; u++)
        for (int n = 0; n < 3; n++)
            if (g_mc[u].cap[n].pin == pin || g_mc[u].in[n].pin == pin || g_mc[u].in[3 + n].pin == pin) { g_mc[u].edges.push_back({ pin, level, ns }); break; }
}

// value of the capture timer (APB clock) at t
static uint32_t mcCapCount(const McUnit& M, int64_t t)
{
    McCapSync s = { t, 0 };
    if (!M.capSync.empty()) s = M.capSync.front();
    for (const McCapSync& c : M.capSync) if (c.ns <= t) s = c;
    return (uint32_t)((t - s.ns) * 80 / (int64_t)s.ns80) + s.base;
}

// ===========================================================================
//  SYSTEM_SYSCLK_CONF (0x600C0060): bits 0-9 PRE_DIV_CNT (XTAL / RC_FAST divider - 1), 10-11 SOC_CLK_SEL (0 XTAL,
//  1 PLL, 2 RC_FAST), read only: 12-18 XTAL MHz, 19 divider on. QEMU reads a fixed value and ignores writes
//  (getCpuFrequencyMhz() said 240 after setCpuFrequencyMhz(40)). Reset value = QEMU's (PLL; the chip's is XTAL).
//  On the XTAL the APB clock goes down with the CPU clock: Arduino then computes its dividers for that clock (SPI).
//  Running counters on APB keep their value: GP timers, LEDC fades, MCPWM capture timers.
// ===========================================================================
enum : uint32_t { SYSCLK_RESET = 1u | (1u << 10) | (40u << 12) | (1u << 19) };
static uint32_t g_sysclk = SYSCLK_RESET;
static uint64_t sysclk_read(void*, uint64_t, unsigned) { return g_sysclk; }
static void sysclk_write(void*, uint64_t, uint64_t data, unsigned)
{
    g_sysclk = (SYSCLK_RESET & ~0xFFFu) | ((uint32_t)data & 0xFFF);
    const uint32_t sel = (g_sysclk >> 10) & 3, div = (g_sysclk & 0x3FF) + 1;
    const uint32_t ns80 = sel == 0 ? 2000 * div : sel == 2 ? (32000 * div + 3) / 7 : 1000;   // 40 MHz / 17.5 MHz / APB 80 MHz
    if (ns80 == g_apbNs80) return;
    const int64_t now = now_ns();
    for (int i = 0; i < 4; i++) { if (g_gpt[i].conf >> 31) gptPlan(i); gptSync(g_gpt[i], now); }
    ledcRun(now);
    uint32_t cap[2] = {};
    for (int u = 0; u < 2; u++) cap[u] = mcCapCount(g_mc[u], now);
    const double k = (double)ns80 / g_apbNs80;
    g_apbNs80 = ns80;
    for (int i = 0; i < 4; i++) gptPlan(i);
    if ((g_ledc[0xD0 / 4] & 3) == 1)
        for (LedcCh& ch : g_lch) if (ch.fading) ch.t0 = now - (int64_t)((double)(now - ch.t0) * k);   // same step, new step time
    for (int u = 0; u < 2; u++) if (g_mc[u].r[MC_CAPT] & 1) g_mc[u].capSync.push_back({ now, cap[u] });
    static int logged;
    if (logged < 20) { logged++; elog("clock source %s: APB %.3f MHz", sel == 0 ? "XTAL" : sel == 2 ? "RC_FAST" : "PLL", apbHz() / 1e6); }
}

static void mcCapture(McUnit& M, int n, int falling, int64_t t)
{
    uint32_t cfg = M.r[MC_CAPCFG + n];
    if (!(cfg & 1) || !(M.r[MC_CAPT] & 1)) return;
    int mode = (cfg >> 1) & 3;                            // bit 0: falling edge, bit 1: rising edge
    if (!(falling ? (mode & 1) : (mode & 2))) return;
    McCap& C = M.cap[n];
    if (++C.count % (((cfg >> 3) & 0xFF) + 1)) return;     // prescale
    mcPushCapture(M, n, { mcCapCount(M, t), falling });
}

static void updateMcpwm()
{
    mcRoute();
    int64_t now = now_ns();
    const int64_t safeNs = e32_load64(&g_sh->grantNs) - 2 * g_sliceNs;
    for (int u = 0; u < 2; u++)
    {
        McUnit& M = g_mc[u];
        std::stable_sort(M.edges.begin(), M.edges.end(), [](const PcntEdge& a, const PcntEdge& b) { return a.ns < b.ns; });
        size_t k = 0;
        mcRun(u, now);
        for (; k < M.edges.size() && M.edges[k].ns <= safeNs; k++)
        {
            for (int n = 0; n < 6; n++)
            {
                McIn& I = M.in[n];
                if (I.pin != M.edges[k].pin || M.edges[k].ns < I.sinceNs) continue;
                const int lv = M.edges[k].level ^ (I.inv ? 1 : 0);
                if (lv == I.lv) continue;
                I.lv = lv;
                if (n >= 3) { mcFaults(u, now); continue; }
                if (!(lv ^ (int)((M.r[MC_SYNCI] >> (9 + n)) & 1))) continue;      // rising edge (or falling: inverted)
                for (int t = 0; t < 3; t++) if ((int)((M.r[MC_SYNCI] >> (3 * t)) & 7) == 4 + n) mcSyncIn(u, t, M.edges[k].ns, 0);
                mcCapSync(M, 4 + n, M.edges[k].ns);
            }
            for (int n = 0; n < 3; n++)
            {
                McCap& C = M.cap[n];
                if (C.pin != M.edges[k].pin || M.edges[k].ns < C.sinceNs) continue;
                int lv = M.edges[k].level ^ (C.inv ? 1 : 0);
                mcCapture(M, n, !lv, M.edges[k].ns);
            }
        }
        while (M.capSync.size() > 1 && M.capSync[1].ns <= safeNs) M.capSync.pop_front();
        M.edges.erase(M.edges.begin(), M.edges.begin() + k);
        mcRun(u, now);
        mcUpdateIrq(M);
    }
}

static void mcpwmResetUnit(int u)
{
    McUnit& M = g_mc[u];
    void* irq = M.irq;
    M = McUnit();
    M.irq = irq;
    memset(M.r, 0, sizeof(M.r));
    for (int t = 0; t < 3; t++) M.r[MC_TCFG0 + 4 * t] = 0xFFu << 8;             // period 255
    for (int o = 0; o < 3; o++) M.r[mcOpReg(o, 7)] = (1u << 15) | (1u << 16);   // dead time bypassed
    M.r[MC_VER] = 34632240;
    M.doneNs = now_ns();
    mcUpdateIrq(M);
}

static void mcpwmReset() { for (int u = 0; u < 2; u++) mcpwmResetUnit(u); }

static uint64_t mcpwm_read(void* opaque, uint64_t addr, unsigned)
{
    McUnit& M = g_mc[(int)(uintptr_t)opaque];
    int i = (int)(addr / 4);
    if (i >= MC_NREG) return 0;
    if (i >= MC_TCFG0 && i < MC_TCFG0 + 12 && (i - MC_TCFG0) % 4 == 3)   // timer status
    {
        int down = 0, v = mcTimerValue(M, (i - MC_TCFG0) / 4, now_ns(), &down);
        return (uint32_t)v | ((uint32_t)down << 16);
    }
    if (i == MC_ST) return M.r[MC_RAW] & M.r[MC_ENA];
    if (i == MC_CLR) return 0;
    if (i >= MC_OP && i < MC_OP + 3 * MC_OPSZ && (i - MC_OP) % MC_OPSZ == 13)
    {
        const int o = (i - MC_OP) / MC_OPSZ;               // follows the fault signal, not the latched brake: the IDF
        return (mcFaultHeld(M, o, 0) ? 1u : 0u) | (mcFaultHeld(M, o, 1) ? 2u : 0u);   // only clears a one shot brake when it reads 0
    }
    return M.r[i];
}

static void mcpwm_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    int u = (int)(uintptr_t)opaque;
    McUnit& M = g_mc[u];
    int i = (int)(addr / 4);
    uint32_t v = (uint32_t)data;
    if (i >= MC_NREG) return;
    int64_t now = now_ns();
    mcRun(u, now);                                        // everything before this write with the old values
    uint32_t old = M.r[i];
    static const bool mcLog = getenv("ETREE_MCLOG") != nullptr;           // debugging: every register write
    if (mcLog && i != MC_CLR) elog("MCPWM%d %.6f reg %03X = %08X (was %08X)", u, now / 1e9, i * 4, v, old);
    if (i == MC_CLR) { mcClear(M, v); return; }
    if (i == MC_RAW || i == MC_ST || i == MC_VER || i == MC_CAPST || (i >= MC_CAPVAL && i < MC_CAPVAL + 3)) return;
    M.r[i] = v;
    if (i == 0)                                           // PWM clock prescale: every timer
    {
        for (int t = 0; t < 3; t++) mcReEpoch(M, t, now);
        return;
    }
    if (i >= MC_TCFG0 && i < MC_TCFG0 + 12)
    {
        int t = (i - MC_TCFG0) / 4, k = (i - MC_TCFG0) % 4;
        McTimer& T = M.t[t];
        if (k == 0)
        {
            if ((v & 0xFF) != (old & 0xFF)) mcReEpoch(M, t, now);
            int P = (v >> 8) & 0xFFFF;
            if (((v >> 24) & 3) == 0 || !T.run) { T.period = P; T.pendPeriod = -1; }
            else T.pendPeriod = P;
        }
        else if (k == 1)
        {
            int start = v & 7;
            if (start == 2 || start == 3 || start == 4)
            {
                if (!T.run)
                {
                    T.run = true;
                    T.epochNs = now;
                    T.anchor = 0;
                    T.tick = mcTickNs(M, t);
                    if (T.pendPeriod >= 0) { T.period = T.pendPeriod; T.pendPeriod = -1; }
                    mcTimerRun(u, t, now - 1, now);       // the start event (TEZ) at 'now'
                }
                T.stopAtEnd = start != 2;
            }
            else if (T.run) T.stopAtEnd = true;           // 0 / 1: stop at the end of this period
        }
        else if (k == 2 && ((v ^ old) & 2))               // software sync: this timer (when enabled) and its sync output
        {
            const uint32_t sel = (v >> 2) & 3;
            mcSyncIn(u, t, now, 0);                       // (output "sync in": passed on there)
            if (sel) mcSyncOut(u, t, now, 0);
            mcUpdateIrq(M);
        }
        return;
    }
    if (i >= MC_OP && i < MC_OP + 3 * MC_OPSZ)
    {
        int o = (i - MC_OP) / MC_OPSZ, k = (i - MC_OP) % MC_OPSZ;
        McOp& O = M.op[o];
        if (k == 1 || k == 2)                             // compare A / B
        {
            int g = k - 1;
            int method = (M.r[mcOpReg(o, 0)] >> (4 * g)) & 0xF;
            if (method == 0 || !M.t[mcTimerOf(M, o)].run) { O.cmp[g] = v & 0xFFFF; O.cmpPend[g] = false; }
            else O.cmpPend[g] = true;
        }
        else if (k == 4)                                  // force
        {
            mcFlush(u, o, now);
            if ((v ^ old) & (1u << 10)) { int m = (v >> 11) & 3; if (m) O.gen[0] = m == 2; }
            if ((v ^ old) & (1u << 13)) { int m = (v >> 14) & 3; if (m) O.gen[1] = m == 2; }
            mcGenChanged(u, o, now);
        }
        else if (k == 5 || k == 6 || k == 7 || k == 8 || k == 9) mcGenChanged(u, o, now);
        else if (k == 10) { O.pre[0] = O.pre[1] = -1; mcSetOut(u, o, now); }                 // carrier on / off
        else if (k == 11) { mcFaults(u, now); }
        else if (k == 12)                                 // brake control
        {
            if ((v & 1) && !(old & 1)) mcBrakeOff(u, o, 1, now);
            if (((v ^ old) & 8) && (M.r[mcOpReg(o, 11)] & 1)) mcBrake(u, o, 0, now);
            if (((v ^ old) & 16) && (M.r[mcOpReg(o, 11)] & 16)) mcBrake(u, o, 1, now);
            mcUpdateIrq(M);
        }
        else if (k == 13) M.r[i] = old;                   // status: read only
        return;
    }
    if (i == MC_TIMERSEL) return;
    if (i == MC_FAULT) { M.r[i] = (v & 0x3F) | (old & 0x1C0); mcFaults(u, now); return; }
    if (i == MC_CAPT)
    {
        if ((v & 1) && !(old & 1)) { M.capSync.clear(); M.capSync.push_back({ now, 0 }); }
        if (v & 0x20) { M.capSync.push_back({ now, M.r[MC_CAPPHASE] }); M.r[i] &= ~0x20u; }   // software sync, clears itself
        return;
    }
    if (i >= MC_CAPCFG && i < MC_CAPCFG + 3)
    {
        int n = i - MC_CAPCFG;
        if (v & (1u << 12))                               // software capture
        {
            mcPushCapture(M, n, { mcCapCount(M, now), (int)((M.r[MC_CAPST] >> n) & 1) });
            M.r[i] &= ~(1u << 12);
        }
        if ((v ^ old) & 1) M.cap[n].count = 0;
        mcUpdateIrq(M);
        return;
    }
    if (i == MC_ENA) mcUpdateIrq(M);
}

// level of a pad routed to MCPWM output signal 'sig' (160..171), before the matrix inversion
static int mcOutLevel(int sig)
{
    const McOp& O = g_mc[(sig - MC_SIG_OUT) / 6].op[((sig - MC_SIG_OUT) % 6) / 2];
    return O.out[(sig - MC_SIG_OUT) & 1] > 0 ? 1 : 0;
}

// peripheral reset (RST_EN0 bits 17 / 20)
static void mcpwmPeriphReset(int u)
{
    for (McCap& C : g_mc[u].cap) if (C.pin) watchPin(C.pin, false);
    for (McIn& I : g_mc[u].in) if (I.pin) watchPin(I.pin, false);
    mcpwmResetUnit(u);
    mcRoute();
}

// light sleep: the timers stand still
static void mcSleep(bool begin)
{
    static int64_t at = 0;
    const int64_t now = now_ns();
    if (begin) { mcRun(0, now); mcRun(1, now); at = now; return; }
    const int64_t d = now - at;
    for (McUnit& M : g_mc)
    {
        for (McTimer& T : M.t) T.epochNs += d;
        for (McOp& O : M.op) { O.red.pendNs += d; O.fed.pendNs += d; }
        for (McOp& O : M.op) for (int g = 0; g < 2; g++) { O.chopT0[g] += d; O.chopDone[g] = now; }
        for (McCapSync& c : M.capSync) c.ns += d;
        M.doneNs = now;
    }
}

static void pulseInstall()
{
    g_pcntIrq = irqOf(ETS_PCNT_INTR_SOURCE);
    pcntReset();
    installBlock("etree.pcnt", PCNT_ADDR, 0x100, pcnt_read, pcnt_write, nullptr);
    static const uint64_t MC_ADDR[2] = { 0x6001E000ull, 0x6002C000ull };
    for (int u = 0; u < 2; u++) g_mc[u].irq = irqOf(ETS_PWM0_INTR_SOURCE + u);
    mcpwmReset();
    for (int u = 0; u < 2; u++) installBlock("etree.mcpwm", MC_ADDR[u], 0x128, mcpwm_read, mcpwm_write, (void*)(intptr_t)u);
}

// ===========================================================================
//  RMT (0x60016000, copy of the C3 engine's, S3 layout: soc/rmt_struct.h). QEMU's S3 machine
//  has only an "unimplemented device" there: the engine is the whole RMT. 4 TX channels
//  (0-3: CONF0 0x20 + 4n) and 4 RX channels (4-7: CONF0 / CONF1 0x30 / 0x34 + 8r), 48 items
//  of RAM each (RAM at +0x800 = RMTMEM 0x60016800; channel n = block n).
//  TX: at tx_start the items are read from RAM and sent to the model (E32_EV_RMT with their
//  exact start time), which plays them on the pin. Wrap mode: half by half with the TX
//  threshold interrupt (the driver refills). A duration 0 ends the frame: TX end interrupt at
//  that exact time (a QEMU timer per channel). Loop mode (rmtWriteLooping) starts again.
//  RX: rx_en -> input pin = GPIO matrix signal 81 + r; the model sends every edge with its
//  time; no edge for idle_thres ticks -> items into RAM, mem_waddr_ex (absolute), RX end.
//  Interrupt bits: TX end n, TX err 4 + n, TX thr 8 + n, TX loop 12 + n, RX end 16 + r.
//  Clock: SYS_CONF.sclk_sel (1 APB 80 MHz, 2 RC_FAST 17.5 MHz, 3 XTAL 40 MHz)
//  / (1 + div_num + div_a / div_b), then / div_cnt of the channel (0 = 256).
//  Carrier (CONF0 bit 21 on, 22 level; 0x80 + 4n: low / high time in sclk ticks): the pulses of this level go to the
//  model as carrier cycles. TX sync (0xC4: channels 0-3, on 4): the channels wait for each other.
//  RX: filter (CONF1 bit 4, width 5-12 in sclk ticks) and carrier removal (CONF0 bit 28, level 29; 0x90 + 4r low / high - 1
//  in channel ticks): a too short pulse is taken out again. Wrap mode (CONF1 bit 13): RX threshold interrupt 24 + r after every
//  rx_lim items; the next half is written only when the firmware has cleared it.
//  DMA (CONF0 TX bit 25 / RX bit 23; the chip has it on channels 3 and 7 only): GDMA peripheral 9 with I2sUnit's descriptor walker.
//  TX takes up to 48 items ahead (the chip's FIFO), so the driver gets the end of a buffer (EOF) early enough to fill it again.
//  RX: items go to the DMA buffers, the frame end closes the last one with EOF.
//  Not simulated: carrier in the idle time, FIFO access, loop mode with DMA, the owner bit (a buffer that is filled too late is sent as it is).
// ===========================================================================
enum { RMT_ADDR = 0x60016000, RMT_RAM_OFS = 0x800, RMT_ITEMS = 48, ETS_RMT_INTR_SOURCE = 40, SIG_RMT0 = 81 };
enum { RMT_TXCONF0 = 0x20, RMT_RXCONF0 = 0x30, RMT_STATUS = 0x50, RMT_INT_RAW = 0x70, RMT_INT_ST = 0x74, RMT_INT_ENA = 0x78,
       RMT_INT_CLR = 0x7C, RMT_TX_LIM = 0xA0, RMT_RX_LIM = 0xB0, RMT_SYS_CONF = 0xC0, RMT_DATE = 0xCC };
static uint32_t g_rmt[0x100 / 4];
static uint32_t g_rmtRam[8 * RMT_ITEMS];
static void*    g_rmtIrq = nullptr;
static int      g_rmtIrqLevel = 0;

struct RmtTx
{
    bool     busy = false;
    int      pos = 0;             // next item (0 .. blocks x 48 - 1, from the channel's own block)
    int64_t  t = 0;               // engine time where the next item starts
    int      sent = 0;
    int      loops = 0;
    int      pin = 0;
    int      next = 0;            // what the timer does: 1 threshold + more items, 2 frame end
    QemuTimerStorage tm;
};
static RmtTx g_rmtTx[4];

struct RmtRx
{
    int      pin = 0;             // board pin the model reports edges for (0 = none)
    bool     on = false;          // rx_en
    int64_t  sinceNs = 0;         // start of the receiver: the model may still report an edge from before it (same slice)
    std::vector<std::pair<int64_t, int>> edge;   // not stored yet: time, new level; the last one may still be a glitch
    int      half = 0;             // pulses stored (2 = one item)
    int      sinceLim = 0;         // items since the last threshold
    bool     ending = false;       // idle time over: store the rest, then RX end
    uint32_t word = 0;
};
static RmtRx g_rmtRx[4];          // channels 4-7
static I2sUnit g_rmtDma;          // only its GDMA part is used: 1 = TX, 0 = RX
enum { GDMA_PERI_RMT = 9 };
static bool rmtUsesDma(int ch);
// finished buffers to the firmware, one after the other (now, and every 10 us while some are left)
static void rmtDmaEof(void* = nullptr)
{
    bool again = false;
    for (int k = 0; k < 2; k++)
    {
        uint8_t* ch = g_rmtDma.g_i2sDma[k].eof.size() == 1 ? g_rmtDma.i2sGdma(k) : nullptr;
        if (ch && !(*(uint32_t*)(ch + 0x38) & GDMA_EOF)) g_rmtDma.g_i2sDma[k].eofCleared = true;    // the last one is long read
        if (g_rmtDma.i2sEofNext(k)) again = true;
    }
    if (again) q_timer_mod_ns(&g_rmtDma.g_i2sTimer, now_ns() + 10000);
}

static uint32_t& rmtR(uint32_t ofs) { return g_rmt[ofs / 4]; }
static uint32_t rmtConf0(int ch) { return ch < 4 ? rmtR(RMT_TXCONF0 + 4 * ch) : rmtR(RMT_RXCONF0 + 8 * (ch - 4)); }
static bool rmtUsesDma(int ch) { return (rmtConf0(ch) >> (ch < 4 ? 25 : 23)) & 1; }
static uint32_t rmtConf1(int ch) { return rmtR(RMT_RXCONF0 + 4 + 8 * (ch - 4)); }   // RX channels only

static void rmtIrqUpdate()
{
    rmtR(RMT_INT_ST) = rmtR(RMT_INT_RAW) & rmtR(RMT_INT_ENA);
    int level = rmtR(RMT_INT_ST) ? 1 : 0;
    if (level != g_rmtIrqLevel && g_rmtIrq) { g_rmtIrqLevel = level; setSrcIrq(g_rmtIrq, level); }
}

static void rmtRaise(int bit)
{
    rmtR(RMT_INT_RAW) |= 1u << bit;
    rmtIrqUpdate();
}

// tick length in ps of channel ch
static double rmtSclkPs();
static uint32_t rmtDiv(int ch)
{
    const uint32_t div = ch < 4 ? (rmtConf0(ch) >> 8) & 0xFF : rmtConf0(ch) & 0xFF;
    return div ? div : 256;
}
static double rmtTickPs(int ch) { return rmtDiv(ch) * rmtSclkPs(); }
static double rmtSclkPs()
{
    uint32_t sys = rmtR(RMT_SYS_CONF);
    uint32_t sel = (sys >> 24) & 3;
    double src = sel == 2 ? 17.5e6 : sel == 3 ? 40e6 : apbHz();
    double divNum = (double)((sys >> 4) & 0xFF), a = (double)((sys >> 12) & 0x3F), b = (double)((sys >> 18) & 0x3F);
    double sclk = src / (1.0 + divNum + (b ? a / b : 0.0));
    return 1e12 / sclk;
}

static int rmtBlocks(int ch)
{
    uint32_t c0 = rmtConf0(ch);
    int n = ch < 4 ? (int)((c0 >> 16) & 0xF) : (int)((c0 >> 24) & 0xF);
    if (n < 1) n = 1;
    if (ch + n > 8) n = 8 - ch;
    return n;
}

// one pulse of 'dur' x tickPs as an item of its own (2 halves of the same level)
static void rmtSendPulse(int ch, uint32_t level, uint32_t dur, double tickPs)
{
    while (dur > 0x7FFF) { dur = (dur + 1) / 2; tickPs *= 2; }
    const uint32_t h = dur | level << 15;
    toModelAt(g_rmtTx[ch].t, E32_EV_RMT, (uint16_t)g_rmtTx[ch].pin, h | h << 16, (uint32_t)(tickPs / 2 + 0.5));
}

// one half of an item with the carrier on
static void rmtSendCarrier(int ch, uint32_t level, uint32_t dur)
{
    if (!dur) return;
    const uint32_t lv = (rmtConf0(ch) >> 22) & 1, duty = rmtR(0x80 + 4 * ch);
    if (level != lv) { rmtSendPulse(ch, level, dur, rmtTickPs(ch)); return; }
    const uint32_t H = (duty >> 16) ? duty >> 16 : 65536, L = (duty & 0xFFFF) ? duty & 0xFFFF : 65536;
    const double s = rmtSclkPs();
    for (uint32_t n = dur * rmtDiv(ch); n; )
    {
        const uint32_t h = std::min(H, n), l = std::min(L, n - h);
        if (l && h <= 0x7FFF && l <= 0x7FFF)
            toModelAt(g_rmtTx[ch].t, E32_EV_RMT, (uint16_t)g_rmtTx[ch].pin, (h | lv << 15) | (l | (lv ^ 1) << 15) << 16, (uint32_t)(s + 0.5));
        else { rmtSendPulse(ch, lv, h, s); if (l) rmtSendPulse(ch, lv ^ 1, l, s); }
        n -= h + l;
    }
}

// read and send items from time R.t on: one half (tx_lim items) in wrap mode, else up to the end marker
static void rmtTxRun(int ch)
{
    RmtTx& R = g_rmtTx[ch];
    const uint32_t c0 = rmtConf0(ch);
    const bool wrap = (c0 & (1u << 4)) != 0;
    const int memItems = rmtBlocks(ch) * RMT_ITEMS;
    const int limit = (int)(rmtR(RMT_TX_LIM + 4 * ch) & 0x1FF);
    const double tick = rmtTickPs(ch);
    const uint32_t idle = (c0 & (1u << 6)) ? ((c0 >> 5) & 1) : 0;
    const bool dma = rmtUsesDma(ch);
    const int chunk = dma ? RMT_ITEMS : (wrap && limit > 0 && limit < memItems) ? limit : memItems;
    if (dma) g_rmtDma.i2sDmaPoll(1);
    for (int k = 0; k < chunk; k++)
    {
        uint32_t it = 0;
        if (dma)
        {
            I2sDma& D = g_rmtDma.g_i2sDma[1];
            const bool more = D.on;
            const size_t eofs = D.eof.size();
            g_rmtDma.i2sTake((uint8_t*)&it, 4);                      // no data left: 0 = the frame ends
            if (!more) { static bool told; if (!told) { told = true; elog("WARNING: RMT ch%d: the DMA has no data (no end marker), the frame ends", ch); } }
            if (D.eof.size() != eofs) { rmtDmaEof(); if (k < chunk - 1 && (it & 0x7FFF) && (it & 0x7FFF0000)) k = chunk - 1; }   // a buffer is empty: look again when its last item is sent
        }
        else
        {
            it = g_rmtRam[ch * RMT_ITEMS + R.pos];
            if (++R.pos >= memItems) R.pos = 0;                      // the end of the RAM: wrap (or an error frame end)
        }
        uint32_t d0 = it & 0x7FFF, d1 = (it >> 16) & 0x7FFF;
        if (R.pin && ((c0 >> 21) & 1))
        {
            rmtSendCarrier(ch, (it >> 15) & 1, d0);
            if (d0) rmtSendCarrier(ch, it >> 31, d1);
            if (!d0 || !d1) toModelAt(R.t, E32_EV_RMT, (uint16_t)R.pin, 0, (uint32_t)(tick + 0.5), idle);
        }
        else if (R.pin) toModelAt(R.t, E32_EV_RMT, (uint16_t)R.pin, it, (uint32_t)(tick + 0.5), idle);
        if (d0) R.t += (int64_t)(d0 * tick / 1000.0 + 0.5);
        if (d0 && d1) R.t += (int64_t)(d1 * tick / 1000.0 + 0.5);
        if (!d0 || !d1) { R.next = 2; q_timer_mod_ns(&R.tm, R.t); return; }
        R.sent++;
        if (!dma && !wrap && R.pos == 0) { R.next = 2; q_timer_mod_ns(&R.tm, R.t); return; }   // RAM ended without an end marker
    }
    R.next = 1;                                                      // threshold (wrap) at the end of this half
    q_timer_mod_ns(&R.tm, R.t);
}

static void rmtTxTimer(void* opaque)
{
    const int ch = (int)(intptr_t)opaque;
    RmtTx& R = g_rmtTx[ch];
    if (!R.busy) return;
    if (R.next == 1)
    {
        if (!rmtUsesDma(ch)) rmtRaise(8 + ch);                       // TX threshold: the driver refills
        rmtTxRun(ch);
        return;
    }
    // frame end
    const uint32_t c0 = rmtConf0(ch), lim = rmtR(RMT_TX_LIM + 4 * ch);
    if (c0 & (1u << 3))                                              // loop mode
    {
        bool count = (lim & (1u << 19)) != 0;
        int num = (int)((lim >> 9) & 0x3FF);
        R.loops++;
        if (count && num && R.loops >= num)
        {
            rmtRaise(12 + ch);                                       // loop count reached
            R.busy = false;
            rmtRaise(ch);
            return;
        }
        R.pos = 0;
        R.sent = 0;
        rmtTxRun(ch);
        return;
    }
    R.busy = false;
    rmtRaise(ch);                                                    // TX end
}

static void rmtTxStart(int ch)
{
    RmtTx& R = g_rmtTx[ch];
    R.busy = true;
    R.t = now_ns();
    R.sent = 0;
    R.loops = 0;
    R.pin = outPinFor(SIG_RMT0 + ch);
    static int logged;
    if (logged < 10) { logged++; elog("RMT TX ch%d start: pin (board pin) %d, tick %.1f ns, %d block(s)%s", ch, R.pin,
                                      rmtTickPs(ch) / 1000.0, rmtBlocks(ch), rmtUsesDma(ch) ? ", DMA" : (rmtConf0(ch) & 16) ? ", wrap" : ""); }
    rmtTxRun(ch);
}

// one finished pulse (0 = end marker) into the RAM
static void rmtRxStore(int r, uint32_t pulse)
{
    RmtRx& R = g_rmtRx[r];
    const int ch = r + 4, max = rmtBlocks(ch) * RMT_ITEMS;
    const bool wrap = (rmtConf1(ch) >> 13) & 1;
    const int item = R.half / 2;
    if (rmtUsesDma(ch))
    {
        if (!(R.half++ & 1)) { R.word = pulse; return; }
        const uint32_t v = R.word | pulse << 16;
        g_rmtDma.i2sDmaPoll(0);
        I2sDma& D = g_rmtDma.g_i2sDma[0];
        if (D.on && D.pos + 4 > D.size) g_rmtDma.i2sFinish(0, false);   // a full buffer closes with the next item: the frame end may close it
        if (!D.on || D.pos + 4 > D.size) return;                     // no buffer: the rest is lost
        q_phys_rw(D.buf + D.pos, (void*)&v, 4, true);
        D.pos += 4;
        return;
    }
    if (!wrap && item >= max) return;                               // memory full: the rest is lost
    uint32_t& w = g_rmtRam[ch * RMT_ITEMS + item % max];
    if (R.half & 1) w |= pulse << 16; else w = pulse;
    R.half++;
    if (R.half & 1) return;
    const int pos = R.half / 2;
    uint32_t& st = rmtR(RMT_STATUS + 4 * ch);
    st = (st & ~0x3FFu) | (uint32_t)(ch * RMT_ITEMS + (wrap ? pos % max : pos));                  // mem_waddr_ex (absolute)
    const int lim = (int)(rmtR(RMT_RX_LIM + 4 * r) & 0x1FF);
    if (lim && ++R.sinceLim >= lim) { R.sinceLim = 0; rmtRaise(24 + r); }
}

// store what is final; stops at a threshold interrupt that the firmware has not cleared yet
static void rmtRxPump(int r)
{
    RmtRx& R = g_rmtRx[r];
    const int ch = r + 4;
    const double tick = rmtTickPs(ch) / 1000.0;
    const bool wrap = (rmtConf1(ch) >> 13) & 1;
    size_t k = 0;
    auto held = [&] { return wrap && ((rmtR(RMT_INT_RAW) >> (24 + r)) & 1); };
    const size_t final = R.edge.empty() ? 0 : R.edge.size() - 1;     // pulses that end before the last edge
    while (!held() && k + (R.ending ? 0 : 1) < final)
    {
        int64_t d = (int64_t)((double)(R.edge[k + 1].first - R.edge[k].first) / tick + 0.5);
        d = std::min<int64_t>(std::max<int64_t>(d, 1), 32767);
        rmtRxStore(r, (uint32_t)d | (R.edge[k].second ? 0x8000u : 0));
        k++;
    }
    R.edge.erase(R.edge.begin(), R.edge.begin() + k);
    if (!R.ending || R.edge.size() != 1 || held()) return;
    rmtRxStore(r, R.edge[0].second ? 0x8000u : 0);                   // end marker: duration 0
    if (R.half & 1) rmtRxStore(r, 0);
    static int logged;
    if (logged < 10) { logged++; elog("RMT RX ch%d frame: %d items%s", ch, R.half / 2, rmtUsesDma(ch) ? ", DMA" : ""); }
    if (rmtUsesDma(ch) && g_rmtDma.g_i2sDma[0].on) { g_rmtDma.i2sFinish(0, true); rmtDmaEof(); }
    R.edge.clear();
    R.ending = false;
    R.half = R.sinceLim = 0;
    rmtRaise(16 + r);                                                // RX end
}

// an edge on a board pin at engine time ns (from the model)
static void rmtRxEdge(int pin, int level, int64_t ns)
{
    for (int r = 0; r < 4; r++)
    {
        RmtRx& R = g_rmtRx[r];
        if (!R.on || R.pin != pin || R.ending || ns < R.sinceNs) continue;
        const int ch = r + 4;
        const uint32_t c0 = rmtConf0(ch), c1 = rmtConf1(ch);
        if (!R.edge.empty())
        {
            const auto last = R.edge.back();
            if (level == last.second) continue;
            const double w = (double)(ns - last.first) * 1000.0;     // the pulse that ends now, ps
            bool drop = ((c1 >> 4) & 1) && w < ((c1 >> 5) & 0xFF) * rmtSclkPs();
            if (((c0 >> 28) & 1) && last.second != (int)((c0 >> 29) & 1)      // carrier: a short gap in the pulse
                && w <= ((rmtR(0x90 + 4 * r) & 0xFFFF) + 1.5) * rmtTickPs(ch)) drop = true;
            if (drop) { R.edge.pop_back(); continue; }               // the level is the one before the short pulse again
        }
        R.edge.push_back({ ns, level });
        rmtRxPump(r);
    }
}

// follow rx_en / routing: at every RX config write, GPIO matrix change and slice (the watch request
// must reach the model before the first edge)
static void rmtRxRoute()
{
    for (int r = 0; r < 4; r++)
    {
        RmtRx& R = g_rmtRx[r];
        const int ch = r + 4;
        bool en = (rmtConf1(ch) & 1u) != 0;
        int pin = en ? inPinFor(SIG_RMT0 + r) : 0;
        if (en == R.on && pin == R.pin) continue;
        if (R.pin && R.pin != pin) watchPin(R.pin, false);
        if (pin && pin != R.pin) watchPin(pin, true);
        if (en && !R.on) rmtR(RMT_STATUS + 4 * ch) = (rmtR(RMT_STATUS + 4 * ch) & ~0x3FFu) | (uint32_t)(ch * RMT_ITEMS);
        elog("RMT RX ch%d %s, pin (board pin) %d", ch, en ? "on" : "off", pin);
        R.on = en;
        R.pin = pin;
        R.sinceNs = now_ns();
        R.edge.clear();
        R.half = R.sinceLim = 0;
        R.ending = false;
    }
}

// every slice: end frames after the idle threshold
static void updateRmtRx()
{
    rmtRxRoute();
    const int64_t safeNs = e32_load64(&g_sh->grantNs) - 2 * g_sliceNs;    // Proteus has reported all edges before this
    for (int r = 0; r < 4; r++)
    {
        RmtRx& R = g_rmtRx[r];
        const int ch = r + 4;
        if (R.ending) { rmtRxPump(r); continue; }                    // it waited for the firmware
        if (R.edge.empty()) continue;
        double idleNs = (double)((rmtConf0(ch) >> 8) & 0x7FFF) * rmtTickPs(ch) / 1000.0;
        if ((double)(safeNs - R.edge.back().first) > idleNs) { R.ending = true; rmtRxPump(r); }
    }
}

static uint64_t rmt_read(void*, uint64_t addr, unsigned)
{
    addr &= 0xFFC;
    if (addr >= RMT_RAM_OFS && addr < RMT_RAM_OFS + sizeof(g_rmtRam)) return g_rmtRam[(addr - RMT_RAM_OFS) / 4];
    if (addr >= 0x100) return 0;
    if (addr == RMT_DATE) return 0x2101181;
    if (addr >= RMT_STATUS && addr < RMT_STATUS + 16)               // TX status: read pointer, state (1 = sending)
    {
        int ch = (int)(addr - RMT_STATUS) / 4;
        return (uint32_t)(ch * RMT_ITEMS + g_rmtTx[ch].pos) | (g_rmtTx[ch].busy ? (1u << 22) : 0);
    }
    return g_rmt[addr / 4];
}

static void rmt_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    addr &= 0xFFC;
    uint32_t v = (uint32_t)data;
    if (addr >= RMT_RAM_OFS && addr < RMT_RAM_OFS + sizeof(g_rmtRam)) { g_rmtRam[(addr - RMT_RAM_OFS) / 4] = v; return; }
    if (addr >= 0x100) return;
    if (addr == RMT_INT_CLR)
    {
        rmtR(RMT_INT_RAW) &= ~v;
        rmtIrqUpdate();
        for (int r = 0; r < 4; r++) if ((v >> (24 + r)) & 1) rmtRxPump(r);      // the next half
        return;
    }
    if (addr == RMT_INT_ENA) { rmtR(RMT_INT_ENA) = v; rmtIrqUpdate(); return; }
    if (addr == RMT_INT_RAW || addr == RMT_INT_ST || (addr >= RMT_STATUS && addr < RMT_STATUS + 32)) return;
    if (addr >= RMT_TXCONF0 && addr < RMT_TXCONF0 + 16)
    {
        int ch = (int)(addr - RMT_TXCONF0) / 4;
        rmtR(addr) = v & ~((1u << 0) | (1u << 1) | (1u << 2) | (1u << 7) | (1u << 23) | (1u << 24));   // self-clearing bits
        if (v & (1u << 1)) g_rmtTx[ch].pos = 0;                      // mem_rd_rst
        if (v & (1u << 7))                                            // tx_stop
        {
            if (g_rmtTx[ch].busy) { g_rmtTx[ch].busy = false; q_timer_mod_ns(&g_rmtTx[ch].tm, INT64_MAX); }
            if (g_rmtTx[ch].pin) toModelAt(now_ns(), E32_EV_RMT, (uint16_t)g_rmtTx[ch].pin, 0, 1, (v >> 5) & 1);   // end the frame on the pin
        }
        if ((v & 1u) && !g_rmtTx[ch].busy)
        {
            static uint32_t waiting = 0;
            const uint32_t sim = rmtR(0xC4), group = (sim >> 4) & 1 ? sim & 0xF : 0;
            if (!((group >> ch) & 1)) { rmtTxStart(ch); return; }
            waiting = (waiting | 1u << ch) & group;                    // TX sync: start when all are there
            if (waiting != group) return;
            waiting = 0;
            for (int k = 0; k < 4; k++) if ((group >> k) & 1) rmtTxStart(k);
        }
        return;
    }
    if (addr >= RMT_RXCONF0 && addr < RMT_RXCONF0 + 32 && (addr & 4))  // RX conf1
    {
        int ch = 4 + (int)(addr - RMT_RXCONF0) / 8;
        rmtR(addr) = v & ~((1u << 1) | (1u << 2) | (1u << 14) | (1u << 15));
        if (v & (1u << 1))                                            // mem_wr_rst: write pointer to the block start
            rmtR(RMT_STATUS + 4 * ch) = (rmtR(RMT_STATUS + 4 * ch) & ~0x3FFu) | (uint32_t)(ch * RMT_ITEMS);
        rmtRxRoute();
        return;
    }
    g_rmt[addr / 4] = v;
}

static void rmtReset()
{
    g_rmtDma.g_i2sDma[0] = g_rmtDma.g_i2sDma[1] = I2sDma();
    for (int ch = 0; ch < 4; ch++)
    {
        if (g_rmtTx[ch].busy) q_timer_mod_ns(&g_rmtTx[ch].tm, INT64_MAX);
        g_rmtTx[ch].busy = false;
        g_rmtTx[ch].pos = 0;
        g_rmtRx[ch] = RmtRx();
    }
    memset(g_rmt, 0, sizeof(g_rmt));
    for (int ch = 0; ch < 4; ch++)
    {
        rmtR(RMT_TXCONF0 + 4 * ch) = 0x00710200;                     // reset values: div 2, 1 block, carrier bits
        rmtR(RMT_RXCONF0 + 8 * ch) = 0x317FFF02;                     // RX: div 2, idle 0x7FFF, 1 block, carrier bits
        rmtR(RMT_RXCONF0 + 4 + 8 * ch) = 0x000001E8;
        rmtR(RMT_TX_LIM + 4 * ch) = 0x80;
        rmtR(RMT_RX_LIM + 4 * ch) = 0x80;
    }
    rmtR(RMT_SYS_CONF) = 0x05000010;
    for (int ch = 0; ch < 8; ch++) rmtR(RMT_STATUS + 4 * ch) = (uint32_t)(ch * RMT_ITEMS);
    rmtR(RMT_INT_RAW) = 0;
    rmtIrqUpdate();
    memset(g_edgeWatch, 0, sizeof(g_edgeWatch));   // the model drops all edge pins at a reset
}

// ===========================================================================
//  CAN (TWAI), copy of the C3 engine's. QEMU's S3 machine creates the TWAI controller
//  (Esp32S3TWAIState = Esp32TWAIState, an SJA1000 core at 0x6002B000, interrupt source 37)
//  but never puts it on a CAN bus. The engine gives QEMU "-object can-bus,id=canbus0", connects the
//  controller to it (can_sja_connect_to_bus) and joins the bus as a second
//  client, like the ESP32 engine:
//   - frame sent by the firmware -> E32_EV_CAN_TX; the model makes the bits on
//     the TX pin (GPIO matrix signal 116 TWAI_TX)
//   - frame the model read from the RX pin (signal 116 TWAI_RX) -> E32_EV_CAN_RX
//     -> can_bus_client_send -> the controller (its acceptance filter applies)
//  Own registers (priority 10), as on the ESP32: BTR0 / BTR1 (QEMU does not
//  store them; S3 as C3: BRP bits 0-12, tq = 2 x (BRP + 1) APB clocks), CMR (self
//  reception, single shot, the remote-frame buffer bug, transmit buffer busy
//  until the model reports the bus result), ALC / ECC / EWL / RXERR / TXERR
//  with error counting, error passive, bus off and recovery.
// ===========================================================================
enum { SOC_TWAI = 0xa130, OFS_TWAI_SJA = 0x490, TWAI_ADDR = 0x6002B000, TWAI_SIG = 116, ETS_TWAI_INTR_SOURCE = 37 };
enum { SJA_MODE = 0x00, SJA_STATUS = 0x01, SJA_INT = 0x02, SJA_INT_EN = 0x03, SJA_RXMSG_CNT = 0x04, SJA_RXBUF_START = 0x05,
       SJA_RX_BUFF = 0x1c, SJA_RX_CNT = 0x60, SJA_IRQ = 0x90 };   // CanSJA1000State (DWARF)

struct QemuCanFrame { uint32_t can_id; uint8_t can_dlc; uint8_t flags; uint8_t pad[2]; uint8_t data[64]; };   // qemu_can_frame (0x48)
struct QemuCanClientInfo { bool (*can_receive)(void*); intptr_t (*receive)(void*, const QemuCanFrame*, size_t); };
typedef int (*can_bus_insert_client_fn)(void* bus, void* client);
typedef int (*can_sja_connect_to_bus_fn)(void* sja, void* bus);
typedef intptr_t (*can_bus_client_send_fn)(void* client, const QemuCanFrame* frames, size_t count);
typedef void (*can_sja_mem_write_fn)(void* sja, uint64_t addr, uint64_t val, unsigned size);

static can_bus_client_send_fn  q_can_send;
static can_sja_mem_write_fn    q_sja_write;
static bool                    g_canOk = false;
alignas(8) static uint8_t      g_canClient[0x50];      // CanBusClientState: info, bus, ...
static QemuCanClientInfo       g_canInfo;
static uint32_t                g_btr[2];               // BTR0, BTR1
static bool                    g_canSelf = false;      // inside a self-reception transmit
static bool                    g_canHaveLast = false;
static QemuCanFrame            g_canLast;              // the self-reception frame, looped back when it is sent
static bool                    g_txPending = false, g_txSingle = false, g_txSelf = false;
static uint8_t                 g_txSeq = 0;
static uint32_t                g_alc, g_ecc, g_ewl = 96, g_rec, g_tec;
static bool                    g_busOff = false, g_recovering = false, g_passive = false;
static int64_t                 g_recoverMidNs, g_recoverEndNs;
struct CanConf { int tx, rx, mode, state; uint32_t bitPs, sp; };
static CanConf                 g_canSent;              // last E32_EV_CAN_CONF (all 0 = TWAI off)

static uint8_t* twaiSja() { return g_soc + SOC_TWAI + OFS_TWAI_SJA; }
static void*    g_twaiSrc = nullptr;      // interrupt matrix input 37 (its level is re-sent when it is mapped)

static void twaiIrq()
{
    uint8_t* s = twaiSja();
    const int level = (s[SJA_INT] & s[SJA_INT_EN]) ? 1 : 0;
    q_set_irq(*(void**)(s + SJA_IRQ), level);
    for (int i = 0; i < g_nSrcIrq; i++) if (g_srcIrq[i].irq == g_twaiSrc) g_srcIrq[i].level = level;
}

static void twaiInt(uint8_t bits)
{
    twaiSja()[SJA_INT] |= bits;
    twaiIrq();
}

// bit time in ps: tq = 2 * (BRP + 1) APB clocks, bit = 1 + (TSEG1 + 1) + (TSEG2 + 1) tq;
// sample point after 1 + TSEG1 + 1 tq
static uint32_t canBitPs(uint32_t* sp)
{
    const double apb = apbHz();
    uint32_t brp = 2 * ((g_btr[0] & 0x1FFF) + 1);
    uint32_t tseg1 = (g_btr[1] & 0xF) + 1, tseg2 = ((g_btr[1] >> 4) & 7) + 1;
    uint32_t tq = 1 + tseg1 + tseg2;
    *sp = 1000 * (1 + tseg1) / tq;
    return (uint32_t)(brp * tq * 1e12 / apb + 0.5);
}

static void canTxFinish(bool sent, bool interrupt)
{
    uint8_t* s = twaiSja();
    g_txPending = false;
    s[SJA_STATUS] = (uint8_t)((s[SJA_STATUS] & ~0x28) | 0x04 | (sent ? 0x08 : 0));
    if (interrupt) twaiInt(0x02);
}

static void canErrorState()
{
    uint8_t* s = twaiSja();
    uint8_t ints = 0;
    if (!g_busOff && g_tec >= 256)
    {
        g_busOff = true;
        g_tec = 127;
        g_rec = 0;
        s[SJA_MODE] |= 0x01;
        if (g_txPending) { canTxFinish(false, false); toModel(E32_EV_CAN_ABORT, 0, 0); }
        elog("TWAI: bus off");
    }
    bool es = g_tec >= g_ewl || g_rec >= g_ewl;
    bool passive = g_busOff ? g_passive : (g_tec >= 128 || g_rec >= 128);
    uint8_t st = (uint8_t)((s[SJA_STATUS] & 0x3F) | (es ? 0x40 : 0) | (g_busOff ? 0x80 : 0));
    if ((st ^ s[SJA_STATUS]) & 0xC0) ints |= 0x04;                 // EI
    if (passive != g_passive) ints |= 0x20;                         // EPI
    g_passive = passive;
    s[SJA_STATUS] = st;
    if (ints) twaiInt(ints);
}

// pins, mode, error state and bit time -> the model when they change; bus-off recovery. Every slice.
static void updateCan()
{
    if (!g_canOk) return;
    uint8_t* s = twaiSja();
    if (g_busOff && !g_recovering && !(s[SJA_MODE] & 0x01))
    {
        uint32_t sp = 0;
        int64_t bitNs = canBitPs(&sp) / 1000;
        g_recovering = true;
        g_tec = 127;
        g_recoverMidNs = now_ns() + 64 * 11 * bitNs;
        g_recoverEndNs = now_ns() + 128 * 11 * bitNs;
        elog("TWAI: bus-off recovery started");
    }
    if (g_recovering && g_tec >= g_ewl && now_ns() >= g_recoverMidNs)
    {
        g_tec = g_ewl ? g_ewl - 1 : 0;
        canErrorState();
    }
    if (g_recovering && now_ns() >= g_recoverEndNs)
    {
        g_recovering = g_busOff = false;
        g_tec = g_rec = 0;
        canErrorState();
        elog("TWAI: bus-off recovery complete");
    }
    if ((s[SJA_MODE] & 0x01) && g_txPending)
    {
        canTxFinish(false, false);
        toModel(E32_EV_CAN_ABORT, 0, 0);
    }

    CanConf now = {};
    now.tx = outPinFor(TWAI_SIG);
    now.rx = inPinFor(TWAI_SIG);
    if (now.tx || now.rx)
    {
        now.mode = s[SJA_MODE] & 0x1F;
        now.state = g_busOff ? 2 : (g_passive ? 1 : 0);
        now.bitPs = canBitPs(&now.sp);
    }
    if (memcmp(&now, &g_canSent, sizeof(now)) == 0) return;
    g_canSent = now;
    toModelAt(now_ns(), E32_EV_CAN_CONF, (uint16_t)now.tx,
              (uint32_t)(now.rx & 0xFF) | ((uint32_t)now.mode << 8) | ((uint32_t)now.state << 16), now.bitPs, now.sp);
    static int logged;
    if (logged < 20) { logged++; elog("TWAI: TX pin %d, RX pin %d, mode 0x%02X, state %d, %.0f bit/s, sample point %u.%u %%",
                                      now.tx, now.rx, now.mode, now.state, now.bitPs ? 1e12 / now.bitPs : 0.0, now.sp / 10, now.sp % 10); }
}

static bool can_client_can_receive(void*) { return true; }

// the controller sent a frame (vCPU thread, inside the CMR write)
static intptr_t can_client_receive(void*, const QemuCanFrame* f, size_t n)
{
    updateCan();
    for (size_t k = 0; k < n; k++)
    {
        uint32_t dlc = f[k].can_dlc > 8 ? 8 : f[k].can_dlc;
        toModelAt(now_ns(), E32_EV_CAN_TX, (uint16_t)(dlc | (g_txSingle ? 0x10 : 0) | ((uint32_t)g_txSeq << 8)),
                  f[k].can_id & 0xDFFFFFFFu, *(const uint32_t*)f[k].data, *(const uint32_t*)(f[k].data + 4));
        static int logged;
        if (logged < 10) { logged++; elog("TWAI TX frame id 0x%X%s%s dlc %u", f[k].can_id & 0x1FFFFFFFu,
                                          (f[k].can_id & 0x80000000u) ? " (ext)" : "", (f[k].can_id & 0x40000000u) ? " RTR" : "", dlc); }
        if (g_canSelf) { g_canLast = f[k]; g_canHaveLast = true; }
    }
    return (intptr_t)n;
}

static void canReceive(const E32Event& e)
{
    if (!g_canOk) return;
    QemuCanFrame f;
    memset(&f, 0, sizeof(f));
    f.can_id = e.b & 0xDFFFFFFFu;
    f.can_dlc = (uint8_t)((e.a & 0x0F) > 8 ? 8 : (e.a & 0x0F));
    memcpy(f.data, &e.c, 4);
    memcpy(f.data + 4, &e.reserved, 4);
    q_can_send(g_canClient, &f, 1);
    if (g_rec > 127) g_rec = 120;
    else if (g_rec) g_rec--;
    canErrorState();
    static int logged;
    if (logged < 10) { logged++; elog("TWAI RX frame id 0x%X%s%s dlc %u -> controller", f.can_id & 0x1FFFFFFFu,
                                      (f.can_id & 0x80000000u) ? " (ext)" : "", (f.can_id & 0x40000000u) ? " RTR" : "", f.can_dlc); }
}

static void canDone(const E32Event& e)
{
    if (!g_canOk) return;
    const uint32_t kind = e.a, seq = e.b & 0xFF, info = (e.b >> 8) & 0xFF;
    const bool mine = g_txPending && seq == g_txSeq;
    static int logged;
    if (kind && logged < 20) { logged++; elog("TWAI bus: %s (code 0x%02X), TEC %u, REC %u", kind == 1 ? "arbitration lost" :
                                              kind == 2 ? "send error" : kind == 3 ? "receive error" : "frame given up", info, g_tec, g_rec); }
    if (g_busOff && (kind == 2 || kind == 3)) return;    // reported before the model knew of the bus off: the counters stand still
    switch (kind)
    {
    case 0:
        if (!mine) break;
        canTxFinish(true, true);
        if (g_tec) g_tec--;
        canErrorState();
        if (g_txSelf && g_canHaveLast) q_can_send(g_canClient, &g_canLast, 1);
        g_txSelf = g_canHaveLast = false;
        break;
    case 1:
        if (!mine) break;
        g_alc = info;
        twaiInt(0x40);
        break;
    case 2:
        g_ecc = info;
        twaiInt(0x80);
        if (!((info & 0x1F) == 0x19 && g_passive)) g_tec += 8;
        canErrorState();
        break;
    case 3:
        g_ecc = info;
        twaiInt(0x80);
        g_rec += 1;
        canErrorState();
        break;
    case 4:
        if (mine) canTxFinish(false, true);
        break;
    }
}

// own registers (opaque): 0 CMR 0x04, 1 BTR0 / BTR1 0x18 / 0x1C, 2 ALC ECC EWL RXERR TXERR 0x2C..0x3C
static uint64_t twai_read(void* opaque, uint64_t addr, unsigned)
{
    switch ((intptr_t)opaque)
    {
    case 1: return g_btr[(addr >> 2) & 1];
    case 2:
        switch (addr >> 2)
        {
        case 0: return g_alc;
        case 1: return g_ecc;
        case 2: return g_ewl;
        case 3: return g_rec > 255 ? 255 : g_rec;
        default: return g_tec > 255 ? 255 : g_tec;
        }
    default: return 0;
    }
}

static void twai_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    if ((intptr_t)opaque == 1) { g_btr[(addr >> 2) & 1] = (uint32_t)data & 0xFFFF; return; }
    const uint32_t d = (uint32_t)data & 0xFF;
    if ((intptr_t)opaque == 2)
    {
        switch (addr >> 2)
        {
        case 2: g_ewl = d; break;
        case 3: g_rec = d; break;
        case 4: g_tec = d; break;
        default: break;
        }
        return;
    }
    // CMR: bit 0 transmit, 1 abort, 2 release receive buffer, 3 clear overrun, 4 self reception
    uint8_t* sja = twaiSja();
    uint32_t v = d;
    const bool self = (v & 0x10) != 0;
    const bool tr = (v & 0x01) || self;
    if (tr && (g_txPending || (sja[SJA_MODE] & 0x01))) v &= ~0x13u;
    else if (tr)
    {
        g_txSeq++;
        g_txSingle = (v & 0x02) != 0;
        g_txSelf = self;
        g_canSelf = self;
        g_canHaveLast = false;
        v = (v & ~0x12u) | 0x01u;
    }
    else if ((v & 0x02) && g_txPending)
    {
        canTxFinish(false, true);
        toModel(E32_EV_CAN_ABORT, 0, 0);
    }
    v &= ~0x02u;
    // QEMU bug: a received remote frame is stored with DLC data bytes, but "release receive buffer"
    // skips only 3 / 5 bytes for it; skip the rest (same as the ESP32 engine)
    uint32_t extra = 0;
    if ((v & 0x04) && sja[SJA_RXMSG_CNT])
    {
        uint8_t info = sja[SJA_RX_BUFF + sja[SJA_RXBUF_START]];
        if (info & 0x40) extra = (info & 0x0F) > 8 ? 8 : (info & 0x0F);
    }
    q_sja_write(sja, 1, v, 1);
    if (extra)
    {
        sja[SJA_RXBUF_START] = (uint8_t)((sja[SJA_RXBUF_START] + extra) % 64);
        *(uint32_t*)(sja + SJA_RX_CNT) -= extra;
    }
    g_canSelf = false;
    if (v & 0x01)
    {
        g_txPending = true;
        sja[SJA_STATUS] = (uint8_t)((sja[SJA_STATUS] & ~0x0C) | 0x20);
        sja[SJA_INT] &= ~0x02;
        twaiIrq();
    }
}

static void canReset()
{
    g_btr[0] = g_btr[1] = 0;
    memset(&g_canSent, 0, sizeof(g_canSent));
    g_canSelf = g_canHaveLast = false;
    g_txPending = g_txSingle = g_txSelf = false;
    g_alc = g_ecc = g_rec = g_tec = 0;
    g_ewl = 96;
    g_busOff = g_recovering = g_passive = false;
}

static void installCan(HMODULE q)
{
    can_bus_insert_client_fn insert = (can_bus_insert_client_fn)GetProcAddress(q, "can_bus_insert_client");
    can_sja_connect_to_bus_fn connect = (can_sja_connect_to_bus_fn)GetProcAddress(q, "can_sja_connect_to_bus");
    object_resolve_path_fn resolve = (object_resolve_path_fn)GetProcAddress(q, "object_resolve_path");
    q_can_send = (can_bus_client_send_fn)GetProcAddress(q, "can_bus_client_send");
    q_sja_write = (can_sja_mem_write_fn)GetProcAddress(q, "can_sja_mem_write");
    if (!insert || !connect || !resolve || !q_can_send || !q_sja_write || !g_soc)
    {
        elog("TWAI: QEMU functions missing - CAN off");
        return;
    }
    bool amb = false;
    void* bus = resolve("/objects/canbus0", &amb);
    if (!bus) { elog("TWAI: canbus0 not found - CAN off"); return; }
    if (!*(void**)(twaiSja() + SJA_IRQ)) { elog("TWAI: controller has no interrupt (other QEMU build) - CAN off"); return; }
    if (connect(twaiSja(), bus) < 0) { elog("TWAI: cannot connect the controller to canbus0 - CAN off"); return; }
    g_canInfo.can_receive = can_client_can_receive;
    g_canInfo.receive = can_client_receive;
    memset(g_canClient, 0, sizeof(g_canClient));
    *(QemuCanClientInfo**)g_canClient = &g_canInfo;
    if (insert(bus, g_canClient) < 0) { elog("TWAI: cannot join canbus0 - CAN off"); return; }
    g_twaiSrc = irqOf(ETS_TWAI_INTR_SOURCE);
    installBlock("etree.twai.cmr", TWAI_ADDR + 0x04, 4, twai_read, twai_write, (void*)0);
    installBlock("etree.twai.btr", TWAI_ADDR + 0x18, 8, twai_read, twai_write, (void*)1);
    installBlock("etree.twai.err", TWAI_ADDR + 0x2C, 0x14, twai_read, twai_write, (void*)2);
    canReset();
    g_canOk = true;
    elog("TWAI (CAN) connected: controller + engine on canbus0");
}

// ===========================================================================
//  SPI1 command register (0x60002000): flash mode QIO / QOUT (copied from the C3 engine).
//  The "quad enable" bit of the flash is bit 1 of status register 2; QEMU's flash does not have
//  that register (read 0x35 gives 0, write 0x31 is ignored). The IDF bootloader then says
//  "qio_mode: Failed to set QIE bit" and the app stops with an assert (boot loop). Arduino's
//  "ESP32S3 Dev Module" uses QIO by default. Here: the register, and a QIO read (0xEB) is done
//  as a normal read (0x03): QEMU moves whole bytes, the number of data lines makes no difference.
//  ESP32S3SpiState (soc + 0xaeb0): mem_addr +0x464, mem_user +0x478, user1 +0x47c, user2 +0x480,
//  mosi_len +0x488, misc +0x490, data_reg (W0) +0x49c.
//  Chip selects: MISC bit 0 = CS0 (flash) off, bit 1 = CS1 (PSRAM) off. With both on, QEMU would give the bytes
//  to both chips and mix their answers. Only one gets them here: the flash, unless its CS is off. (A precaution:
//  the IDF 5.5 firmware tested switches CS1 off itself.)
// ===========================================================================
enum { SPI1_ADDR = 0x60002000, SOC_SPI1 = 0xaeb0, OFS_SPI1_IOMEM = 0x330, OFS_SPI1_ADDR = 0x464, OFS_SPI1_USER = 0x478,
       OFS_SPI1_USER1 = 0x47c, OFS_SPI1_USER2 = 0x480, OFS_SPI1_MOSILEN = 0x488, OFS_SPI1_MISC = 0x490, OFS_SPI1_W0 = 0x49c };
static const QemuMemoryRegionOps* g_spi1Orig = nullptr;
static void* g_spi1Opaque = nullptr;
static bool  g_flashQE = true;                       // the flash keeps it without power, so no reset here

static uint64_t spi1cmd_read(void*, uint64_t, unsigned size) { return g_spi1Orig->read(g_spi1Opaque, 0, size); }

static void spi1Command(uint64_t data, unsigned size)
{
    auto reg = [](int ofs) -> uint32_t& { return *(uint32_t*)(g_soc + SOC_SPI1 + ofs); };
    const uint32_t USR = 1u << 18, WRDI = 1u << 29, DUMMY = 1u << 29, MOSI = 1u << 27;
    if (!(data & USR) || (reg(OFS_SPI1_MISC) & 1)) { g_spi1Orig->write(g_spi1Opaque, 0, data, size); return; }   // (CS0 off: PSRAM)
    const uint32_t user = reg(OFS_SPI1_USER), user1 = reg(OFS_SPI1_USER1), user2 = reg(OFS_SPI1_USER2);
    const uint32_t addr = reg(OFS_SPI1_ADDR), mosi = reg(OFS_SPI1_MOSILEN);
    uint32_t& w0 = reg(OFS_SPI1_W0);
    switch (user2 & 0xFF)
    {
    case 0x35:                                       // read status register 2
        w0 = (w0 & ~0xFFu) | (g_flashQE ? 2u : 0u);
        return;
    case 0x31:                                       // write status register 2
        if (user & MOSI) g_flashQE = (w0 & 2) != 0;
        g_spi1Orig->write(g_spi1Opaque, 0, WRDI, size);   // a finished write clears "write enabled"
        return;
    case 0x01:                                       // write status register 1, with 2 bytes also 2
        if ((user & MOSI) && (mosi & 0x3FF) >= 15)
        {
            g_flashQE = (w0 & 0x200) != 0;
            reg(OFS_SPI1_MOSILEN) = (mosi & ~0x3FFu) | 7;
            g_spi1Orig->write(g_spi1Opaque, 0, data, size);
            reg(OFS_SPI1_MOSILEN) = mosi;
            return;
        }
        break;
    case 0xEB:                                       // QIO read: 24 address bits (+ 8 mode bits), dummy cycles
        reg(OFS_SPI1_USER2) = (user2 & ~0xFFu) | 0x03;
        reg(OFS_SPI1_USER) = user & ~DUMMY;
        if ((user1 >> 26) > 23)
        {
            reg(OFS_SPI1_ADDR) = addr >> 8;
            reg(OFS_SPI1_USER1) = (user1 & 0x03FFFFFFu) | (23u << 26);
        }
        g_spi1Orig->write(g_spi1Opaque, 0, data, size);
        reg(OFS_SPI1_USER2) = user2;
        reg(OFS_SPI1_USER) = user;
        reg(OFS_SPI1_USER1) = user1;
        reg(OFS_SPI1_ADDR) = addr;
        return;
    }
    g_spi1Orig->write(g_spi1Opaque, 0, data, size);
}

static void spi1cmd_write(void*, uint64_t, uint64_t data, unsigned size)
{
    uint32_t& misc = *(uint32_t*)(g_soc + SOC_SPI1 + OFS_SPI1_MISC);
    const uint32_t old = misc;
    if (!(misc & 1)) misc |= 2;
    spi1Command(data, size);
    misc = old;
}

static bool spi1Install()
{
    const uint8_t* mr = g_soc + SOC_SPI1 + OFS_SPI1_IOMEM;
    const QemuMemoryRegionOps* ops = *(const QemuMemoryRegionOps* const*)(mr + 0x50);
    void* opaque = *(void* const*)(mr + 0x58);
    if (!ops || !ops->read || !ops->write || opaque != (void*)(g_soc + SOC_SPI1))
    { elog("WARNING: QEMU's flash controller looks different - only firmware with Flash Mode DIO starts"); return false; }
    g_spi1Orig = ops;
    g_spi1Opaque = opaque;
    installBlock("etree.spi1cmd", SPI1_ADDR, 4, spi1cmd_read, spi1cmd_write, nullptr);
    return true;
}

// ===========================================================================
//  PSRAM (--psram <MB>; soc_caps: up to 32 MB, behind the cache with the flash at 0x3C000000 / 0x42000000).
//  The memory is QEMU's ssi_psram on SPI1 (CS1), switched on with "-m"; its MMU maps it. 2 / 4 MB = QSPI
//  ("QSPI PSRAM" in the Arduino IDE, modules ...R2), 8 / 16 MB = octal ("OPI PSRAM", ...R8 / R16V).
//  Around it, three things of QEMU did not work:
//  - Cache control 0x600C4000 / 04 (data) and 0x60 / 0x64 (instructions): QEMU kept "enable" (CTRL bit 0) and
//    "bus off for core 0" (CTRL1 bit 0) in one variable, so CTRL said "off" after the buses were opened and
//    spi_flash_cache_enabled() was false (the SPI driver refused PSRAM buffers).
//  - GDMA could only reach the internal RAM: gdmaAllMemory() gives its address space the whole memory.
//  - GDMA memory to memory (esp_async_memcpy): QEMU's loop forgets what is already copied when the descriptors
//    of both lists have different sizes: it never ended. Own copy (m2mStart), QEMU never sees MEM_TRANS_EN.
//  (SPI1 with flash and PSRAM selected together: see spi1cmd_write.)
//  Simplified: PSRAM is as fast as the internal RAM; the memory copy takes about 10 ns per byte (25 with QSPI PSRAM).
// ===========================================================================
static int g_psramMb = 0;

// ---- cache control ----
static uint32_t g_cacheCtrl[2][2];                       // [0 data, 1 instructions][CTRL, CTRL1]
static void cacheReset() { for (auto& c : g_cacheCtrl) { c[0] = 0; c[1] = 3; } }
static uint64_t cachectrl_read(void* o, uint64_t addr, unsigned) { return g_cacheCtrl[(intptr_t)o][(addr >> 2) & 1]; }
static void cachectrl_write(void* o, uint64_t addr, uint64_t data, unsigned) { g_cacheCtrl[(intptr_t)o][(addr >> 2) & 1] = (uint32_t)data; }

// ---- GDMA: address space ----
// ESPGdmaState: ch_conf[2] +0x330, misc +0x340, soc_mr +0x348, dma_as +0x350 (AddressSpace: name +0x10, root +0x18), registers +0x3e0.
// The new root is used from the next change of the memory map on: call this before the first installBlock().
enum { OFS_GDMA_SOCMR = 0x348, OFS_GDMA_AS = 0x350, OFS_GDMA_IOMEM = 0x3e0 };
static void gdmaAllMemory()
{
    uint8_t* s = g_soc + SOC_GDMA;
    const char* name = *(const char* const*)(s + OFS_GDMA_AS + 0x10);
    void** root = (void**)(s + OFS_GDMA_AS + 0x18);
    if (!*root || *root != *(void**)(s + OFS_GDMA_SOCMR) || !name || strcmp(name, "esp.gdma") != 0)
    { elog("WARNING: QEMU's GDMA looks different - no DMA from / to PSRAM"); return; }
    *root = q_get_system_memory();
}

// ---- GDMA: memory to memory ----
enum { M2M_EN = 1 << 4, GDMA_IN_RESTART = 1 << 23, GDMA_OUT_RESTART = 1 << 22, GDMA_CHECK_OWNER = 1 << 12, GDMA_IN_ERR = 8, GDMA_OUT_ERR = 4 };
struct M2m
{
    bool on = false, busy = false;                       // on = MEM_TRANS_EN
    std::vector<std::pair<uint32_t, uint32_t>> back;     // descriptors to write back at the end: address, first word
    uint32_t inBits = 0, outBits = 0, inLast = 0, outLast = 0;
};
static M2m g_m2m[GDMA_NCH];
static QemuTimerStorage g_m2mTimer[GDMA_NCH];
static const QemuMemoryRegionOps* g_gdmaOrig = nullptr;

static uint8_t* gdmaConf(int ch, int dir) { return *(uint8_t**)(g_soc + SOC_GDMA + OFS_GDMA_CH + 8 * dir) + GDMA_CH_SIZE * ch; }

static void m2mDone(void* o)
{
    const int ch = (int)(intptr_t)o;
    M2m& M = g_m2m[ch];
    if (!M.busy) return;
    M.busy = false;
    for (auto& b : M.back) q_phys_rw(b.first, &b.second, 4, true);
    uint8_t* in = gdmaConf(ch, 0), * out = gdmaConf(ch, 1);
    if (M.inBits & GDMA_EOF) *(uint32_t*)(in + 0x18) = M.inLast;      // IN_SUC_EOF_DES_ADDR
    if (M.outBits & GDMA_EOF) *(uint32_t*)(out + 0x18) = M.outLast;    // OUT_EOF_DES_ADDR
    gdmaRaise(out, M.outBits);
    gdmaRaise(in, M.inBits);
}

static void m2mStart(int ch)                             // copies when both lists are started
{
    M2m& M = g_m2m[ch];
    uint8_t* in = gdmaConf(ch, 0), * out = gdmaConf(ch, 1);
    uint32_t& il = *(uint32_t*)(in + 0x10), & ol = *(uint32_t*)(out + 0x10);
    if (!M.on || M.busy || !(il & (GDMA_IN_START | GDMA_IN_RESTART)) || !(ol & (GDMA_OUT_START | GDMA_OUT_RESTART))) return;
    auto first = [](uint32_t link, bool start, uint32_t last)        // restart = go on after the last descriptor
    {
        uint32_t d = 0x3FC00000u | (link & 0xFFFFF);
        if (!start) { d = 0; if (last) q_phys_rw(last + 8, &d, 4, false); }
        return d;
    };
    uint32_t od = first(ol, (ol & GDMA_OUT_START) != 0, M.outLast), id = first(il, (il & GDMA_IN_START) != 0, M.inLast);
    il &= 0xFFFFF | (1u << 20);                          // keep the address and AUTO_RET
    ol &= 0xFFFFF;
    M.back.clear();
    M.inBits = M.outBits = 0;
    const bool ownOut = (*(uint32_t*)(out + 4) & GDMA_CHECK_OWNER) != 0, ownIn = (*(uint32_t*)(in + 4) & GDMA_CHECK_OWNER) != 0;
    const bool wrBack = (*(uint32_t*)out & 4) != 0;
    std::vector<uint8_t> data;
    bool ext = false;
    auto isExt = [](uint32_t a) { return a >= 0x3C000000u && a < 0x3E000000u; };
    while (od && data.size() < (32u << 20))
    {
        uint32_t w[3] = {};
        q_phys_rw(od, w, sizeof(w), false);
        if (ownOut && !(w[0] >> 31)) { M.outBits |= GDMA_OUT_ERR; break; }
        const uint32_t n = (w[0] >> 12) & 0xFFF;
        const size_t at = data.size();
        data.resize(at + n);
        if (n) q_phys_rw(w[1], data.data() + at, n, false);
        ext |= isExt(w[1]);
        if (wrBack) M.back.push_back({ od, w[0] & 0x7FFFFFFFu });
        M.outLast = od;
        M.outBits |= GDMA_DONE;
        if ((w[0] >> 30) & 1) { M.outBits |= GDMA_EOF; if (!w[2]) M.outBits |= GDMA_OUT_TOTAL_EOF; break; }
        if (!w[2]) { M.outBits |= GDMA_OUT_TOTAL_EOF; break; }
        od = w[2];
    }
    size_t pos = 0;
    for (int guard = 0; !(M.outBits & GDMA_OUT_ERR) && guard < 65536; guard++)
    {
        if (!id) { M.inBits |= GDMA_IN_EMPTY; break; }
        uint32_t w[3] = {};
        q_phys_rw(id, w, sizeof(w), false);
        if (ownIn && !(w[0] >> 31)) { M.inBits |= GDMA_IN_ERR; break; }
        const uint32_t n = (uint32_t)std::min<size_t>(w[0] & 0xFFF, data.size() - pos);
        if (n) q_phys_rw(w[1], data.data() + pos, n, true);
        ext |= isExt(w[1]);
        pos += n;
        const bool end = pos >= data.size() && (M.outBits & GDMA_EOF);
        M.back.push_back({ id, (w[0] & 0xFFFu) | (n << 12) | (end ? 1u << 30 : 0u) });
        M.inLast = id;
        M.inBits |= GDMA_DONE;
        if (end) M.inBits |= GDMA_EOF;
        if (pos >= data.size()) break;
        id = w[2];
    }
    M.busy = true;
    q_timer_mod_ns(&g_m2mTimer[ch], q_clock_get_ns(QEMU_CLOCK_VIRTUAL_) + 500 + (int64_t)data.size() * (ext && g_psramMb < 8 ? 25 : 10));
}

static uint64_t gdma_read(void*, uint64_t addr, unsigned size)
{
    uint64_t v = g_gdmaOrig->read(g_soc + SOC_GDMA, addr, size);
    if (addr % 0xC0 == 0 && g_m2m[addr / 0xC0].on) v |= M2M_EN;
    return v;
}

static void gdma_write(void*, uint64_t addr, uint64_t data, unsigned size)
{
    const int ch = (int)(addr / 0xC0), r = (int)(addr % 0xC0);
    if (r == 0)                                          // IN_CONF0
    {
        g_m2m[ch].on = (data & M2M_EN) != 0;
        if (data & 1) g_m2m[ch].busy = false;            // channel reset
        data &= ~(uint64_t)M2M_EN;
    }
    g_gdmaOrig->write(g_soc + SOC_GDMA, addr, data, size);
    if (g_m2m[ch].on && (r == 0 || r == 0x20 || r == 0x80)) m2mStart(ch);   // MEM_TRANS_EN, IN_LINK, OUT_LINK
}

static void psramReset() { cacheReset(); for (M2m& M : g_m2m) M = M2m(); }

// MMU table 0x600C5000 (512 entries: bits 0-13 page of 64 kB, 14 invalid, 15 PSRAM): forwarded to QEMU, but QEMU fills the
// flash page of an entry that becomes invalid with 0xDEADBEEF, also when another entry (the running program) uses the same
// page: esp_image_verify() (OTA update, FirmwareMSC) crashed. An entry goes through "PSRAM page 0" first: then it does not.
enum { MMU_ADDR = 0x600C5000, MMU_SIZE = 0x800, SOC_CACHE = 0xb3a0, OFS_CACHE_IOMEM = 0x340 };
static const QemuMemoryRegionOps* g_mmuOrig = nullptr;
static uint64_t mmu_read(void*, uint64_t addr, unsigned size) { return g_mmuOrig->read(g_soc + SOC_CACHE, 0x1000 + addr, size); }
static void mmu_write(void*, uint64_t addr, uint64_t data, unsigned size)
{
    void* const o = g_soc + SOC_CACHE;
    if ((data & 1u << 14) && !(g_mmuOrig->read(o, 0x1000 + addr, size) & 3u << 14)) g_mmuOrig->write(o, 0x1000 + addr, 1u << 15, size);
    g_mmuOrig->write(o, 0x1000 + addr, data, size);
}

static void psramInstall()
{
    cacheReset();
    uint8_t* const c = g_soc + SOC_CACHE;
    if (*(void**)(c + OFS_CACHE_IOMEM + 0x58) == c)
    {
        g_mmuOrig = *(const QemuMemoryRegionOps**)(c + OFS_CACHE_IOMEM + 0x50);
        installBlock("etree.mmu", MMU_ADDR, MMU_SIZE, mmu_read, mmu_write, nullptr);
    }
    else elog("WARNING: QEMU's cache registers not found - OTA updates may crash");
    installBlock("etree.dcache", 0x600C4000ull, 8, cachectrl_read, cachectrl_write, (void*)0);
    installBlock("etree.icache", 0x600C4060ull, 8, cachectrl_read, cachectrl_write, (void*)1);
    uint8_t* s = g_soc + SOC_GDMA;                       // its register block: a MemoryRegion with ops +0x50, opaque +0x58
    if (*(void**)(s + OFS_GDMA_IOMEM + 0x58) != s) { elog("WARNING: QEMU's GDMA registers not found - no DMA memory copy"); return; }
    g_gdmaOrig = *(const QemuMemoryRegionOps**)(s + OFS_GDMA_IOMEM + 0x50);
    for (int ch = 0; ch < GDMA_NCH; ch++)
    {
        memset(&g_m2mTimer[ch], 0, sizeof(g_m2mTimer[ch]));
        q_timer_init_full(&g_m2mTimer[ch], nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, m2mDone, (void*)(intptr_t)ch);
    }
    installBlock("etree.gdma", GDMA_ADDR, 0xC0 * GDMA_NCH, gdma_read, gdma_write, nullptr);
}

// ===========================================================================
//  Radio stubs (Wi-Fi / BLE start). QEMU's S3 machine has no radio: the PHY library's wait loops
//  read 0 for ever. Same blocks as PICSimLab's C3 machine (the S3 radio is the C3's design, the
//  addresses are the same): analog I2C master 0x6000E000 (esp32c3_ana), FE 0x60006000 (esp32_fe),
//  PHYA 0x60034000 (RAM), power manager 0x60035000 (0x7C = random number: the S3's RNG_DATA_REG).
// ===========================================================================
enum { RADIO_ANA, RADIO_FE, RADIO_PHYA, RADIO_PWR, RADIO_N };
static const uint64_t RADIO_ADDR[RADIO_N] = { 0x6000E000ull, 0x60006000ull, 0x60034000ull, 0x60035000ull };
static const char* const RADIO_NAME[RADIO_N] = { "ana", "fe", "phya", "pwr" };
static uint32_t g_radio[RADIO_N][1024];
static int g_radioLog = -1;                       // ETREE_RADIOLOG=n: log the first n accesses
static uint8_t g_mac[6];                          // station MAC (eFuse), also given to QEMU's Wi-Fi device
static int* g_wifiChannel = nullptr;              // QEMU's esp32_wifi_channel (AP emulation), from the PLL setting (ana 0x150)

// TSF clocks (Wi-Fi time in us, 64 bits) in the power manager block, as the Wi-Fi library uses them:
// 0x0C bits 0-3 copy clock n to 0x18 (low) / 0x1C (high), bits 4-7 load clock n from 0x10 / 0x14
// (0 = station, 1 = soft-AP). They must run: wDev_Get_Next_TBTT() adds the beacon interval until the
// beacon time is after the soft-AP's clock. With a clock that read 0 it went round the whole 32 bits
// (42000 passes, 250000 register accesses) for every beacon: soft-AP ran 4 times slower.
enum { PWR_TSF_CTRL = 0x0C, PWR_TSF_LOAD_LO = 0x10, PWR_TSF_LOAD_HI = 0x14, PWR_TSF_LO = 0x18, PWR_TSF_HI = 0x1C };
static uint64_t g_tsfBase[4];                     // clock n = now (us) + base (unsigned, wraps)

static void tsfReset()
{
    for (uint64_t& b : g_tsfBase) b = 0 - (uint64_t)(now_ns() / 1000);
}

static uint32_t tsfControl(uint32_t v)            // returns the value to keep: the load bits clear themselves
{
    uint32_t* pwr = g_radio[RADIO_PWR];
    const uint64_t us = (uint64_t)(now_ns() / 1000);
    for (int n = 0; n < 4; n++)
        if (v & (0x10u << n))
            g_tsfBase[n] = (((uint64_t)pwr[PWR_TSF_LOAD_HI / 4] << 32) | pwr[PWR_TSF_LOAD_LO / 4]) - us;
    const uint32_t rise = v & ~pwr[PWR_TSF_CTRL / 4];
    for (int n = 0; n < 4; n++)
        if (rise & (1u << n))
        {
            const uint64_t t = us + g_tsfBase[n];
            pwr[PWR_TSF_LO / 4] = (uint32_t)t;
            pwr[PWR_TSF_HI / 4] = (uint32_t)(t >> 32);
        }
    return v & ~0xF0u;
}

static uint64_t radio_read(void* opaque, uint64_t addr, unsigned)
{
    int b = (int)(intptr_t)opaque;
    uint32_t r = g_radio[b][(addr & 0xFFF) / 4];
    switch (b)
    {
    case RADIO_ANA:
        switch (addr)
        {
        case 0x00: case 0x48: r = 0x00FFFFFF; break;
        case 0x50: r |= 0x07000000; break;            // regi2c master done bits
        case 0x40: r |= 1u << 24; break;              // ANA_CONF0: BBPLL calibration done (IDF 6 sets the PLL again at the start of the sketch and waits)
        case 0x04: r = 0xFDFFFFFF; break;
        case 0x44: case 0x4C: case 0xC4: r = 0xFFFFFFFF; break;
        }
        break;
    case RADIO_FE:
        if (addr == 0x174 || addr == 0x7C) r = 0xFFFFFFFF;
        break;
    case RADIO_PWR:
        if (addr == 0x7C) r = ((uint32_t)rand() << 17) ^ ((uint32_t)rand() << 6) ^ (uint32_t)rand();
        else if (addr == 0x118 || addr == 0x128) r = 0;
        break;
    }
    if (g_radioLog > 0) { g_radioLog--; elog("radio %s rd 0x%03X = 0x%08X", RADIO_NAME[b], (unsigned)addr, r); }
    return r;
}

static void radio_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    int b = (int)(intptr_t)opaque;
    if (g_radioLog > 0) { g_radioLog--; elog("radio %s wr 0x%03X = 0x%08X", RADIO_NAME[b], (unsigned)addr, (uint32_t)data); }
    if (b == RADIO_ANA && addr == 0x150)
    {
        int v = (int)((data & 0x0FF00000) >> 20);
        int ch = (v - 7) / 5;
        if (ch > 14) ch = 14;
        if (g_wifiChannel) *g_wifiChannel = ch;
    }
    // regi2c write (bit 24): slave bits 0-7, register 8-15, data 16-23. SAR ADC block 0x69, register 6 = temperature sensor range
    if (b == RADIO_ANA && addr == 0 && (data & 0x0100FFFFu) == 0x01000669u) g_tsensDac = (uint8_t)((data >> 16) & 15);
    if (b == RADIO_PWR && addr == PWR_TSF_CTRL) data = tsfControl((uint32_t)data);
    g_radio[b][(addr & 0xFFF) / 4] = (uint32_t)data;
}

static void radioInstall()
{
    const char* v = getenv("ETREE_RADIOLOG");
    g_radioLog = v ? atoi(v) : 0;
    srand((unsigned)GetTickCount());
    for (int b = 0; b < RADIO_N; b++) installBlock("etree.radio", RADIO_ADDR[b], 0x1000, radio_read, radio_write, (void*)(intptr_t)b);
}

// ===========================================================================
//  Wi-Fi MAC (0x60033000). QEMU's S3 machine has no Wi-Fi. The S3 MAC is the C3's design, so this
//  is the register logic of PICSimLab's esp32c3_wifi.c (DMA_INLINK 0x88, INT_STATUS 0xC3C,
//  INT_CLR 0xC40, STATUS 0xCB0, TX_CONFIG 0xD04, OUTLINK 0xD08, OUT_STATUS 0xD14). The rest of
//  Wi-Fi is QEMU's esp32_wifi device (virtual access points, DHCP, slirp / hub / ESP-NOW socket):
//  the engine creates it (qdev_new "esp32_wifi" + the -nic), does NOT map its ESP32 registers, and
//  works on its state (Esp32WifiState, DWARF of this DLL): raw_interrupt +0x440, irq +0x448,
//  mem[1024] +0x450, dma_inlink_address +0x1450, dma_inlink_ptr +0x1454, nic +0x34A0,
//  macaddr +0x34C4, mode +0x34E0.
//  Esp32_sendFrame (frame from the AP to the chip) writes the ESP32's RX header: it is redirected
//  (jump at its entry) to wifiSendFrame, which writes the C3 / S3 header (wifi_pkt_rx_ctrl_t of the
//  S3 = the C3's, 48 bytes) and raises the C3 RX bits 0x1004000.
// ===========================================================================
enum { WIFI_ADDR = 0x60033000, ETS_WIFI_MAC_INTR_SOURCE = 0,
       WS_RAW = 0x440, WS_IRQ = 0x448, WS_MEM = 0x450, WS_INLINK = 0x1450, WS_INPTR = 0x1454, WS_AP_STATE = 0x1458,
       WS_NIC = 0x34A0, WS_MACADDR = 0x34C4, WS_MODE = 0x34E0,
       FRAME_SIZE = 0x938, FRAME_DATA_MAX = 0x924, FRAME_LENGTH = 0x924, FRAME_NEXT = 0x930,
       C3W_DMA_IN_STATUS = 0x84, C3W_DMA_INLINK = 0x88, C3W_NEXT_RX_DSCR = 0x8C, C3W_LAST_RX_DSCR = 0x90,
       C3W_INT_STATUS = 0xC3C, C3W_INT_CLR = 0xC40, C3W_STATUS = 0xCB0, C3W_OUTLINK = 0xD08, C3W_OUT_STATUS = 0xD14 };
static uint8_t* g_wifi = nullptr;                 // Esp32WifiState of QEMU's esp32_wifi device
static void*    g_wifiSrc = nullptr;              // interrupt matrix input 0
typedef void (*wlan_handle_frame_fn)(void* s, void* frame);
typedef void (*wlan_reset_ap_fn)(void* s);
static wlan_handle_frame_fn q_wlan_handle_frame = nullptr;
static wlan_reset_ap_fn     q_wlan_reset_ap = nullptr;

// Result of the last frame the chip sent, where the Wi-Fi library reads it (PHYA + 0x320: 0 = ACK, 0x2300 = no ACK).
// QEMU's Esp32_WLAN_Set_Packet_Status writes it into its PHYA device, which the S3 machine does not have (every
// ESP-NOW unicast was "DELIVERED", also to a board that was gone): it is redirected to this function. For an
// ESP-NOW frame to one board QEMU sets "no ACK" and calls Esp32_WLAN_frame_delivered when the ACK is there or after
// 10 ms: only then the frame is sent (wifi_write must not raise the TX interrupt at once).
enum { PHYA_TX_STATUS = 0x320 };
static void wifiPacketStatus(uint32_t state) { g_radio[RADIO_PHYA][PHYA_TX_STATUS / 4] = state; }

static uint32_t& wsMem(uint64_t addr) { return *(uint32_t*)(g_wifi + WS_MEM + (addr & 0xFFC)); }
static int32_t&  wsRaw() { return *(int32_t*)(g_wifi + WS_RAW); }
static uint32_t& wsU32(int ofs) { return *(uint32_t*)(g_wifi + ofs); }

// the device's irq output: QEMU's code (Esp32_WLAN_frame_delivered) sets it too, so it is ours:
// the level is kept for the matrix map re-send
static void wifiIrqHandler(void*, int, int level) { setSrcIrq(g_wifiSrc, level ? 1 : 0); }

static void wifiRaise(uint32_t bits)
{
    wsRaw() |= (int32_t)bits;
    setSrcIrq(g_wifiSrc, 1);
}

static uint64_t wifi_read(void*, uint64_t addr, unsigned)
{
    addr &= 0xFFC;
    uint32_t r = wsMem(addr);
    switch (addr)
    {
    case C3W_DMA_INLINK: r = wsU32(WS_INLINK); break;
    case C3W_DMA_IN_STATUS: r &= ~1u; break;
    case C3W_INT_STATUS: case C3W_INT_CLR: r = (uint32_t)wsRaw(); break;
    case C3W_STATUS: case C3W_OUT_STATUS: r = 1; break;
    }
    return r;
}

static void wifi_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    addr &= 0xFFC;
    const uint32_t v = (uint32_t)data;
    switch (addr)
    {
    case C3W_DMA_INLINK:
        wsU32(WS_INLINK) = wsU32(WS_INPTR) = v;
        wsMem(C3W_NEXT_RX_DSCR) = wsMem(C3W_LAST_RX_DSCR) = v;
        break;
    case C3W_INT_CLR:
        wsRaw() &= ~(int32_t)v;
        if (!wsRaw()) setSrcIrq(g_wifiSrc, 0);
        break;
    case C3W_OUTLINK:
        if (v & 0xC0000000u)
        {
            // frame from the chip to the air: descriptor { size:12 length:12 ... ; buffer; next }
            static uint8_t frame[FRAME_SIZE];
            uint32_t item[3];
            q_phys_rw(0x3FC00000u | (v & 0xFFFFFu), item, 12, false);
            uint32_t len = (item[0] >> 12) & 0xFFF;
            if (len > FRAME_DATA_MAX) len = FRAME_DATA_MAX;
            memset(frame, 0, sizeof(frame));
            q_phys_rw(item[1], frame, len, false);
            *(uint32_t*)(frame + FRAME_LENGTH) = len;
            *(void**)(frame + FRAME_NEXT) = nullptr;
            if (!wpaFromChip(frame, &len, now_ns()))       // WPA2 handshake message (or thrown away): not for QEMU
            {
                wifiPacketStatus(0);
                wifiRaise(0x80);
                break;
            }
            *(uint32_t*)(frame + FRAME_LENGTH) = len;
            q_wlan_handle_frame(g_wifi, frame);
            if (!g_radio[RADIO_PHYA][PHYA_TX_STATUS / 4]) wifiRaise(0x80);   // else: waits for the ACK
        }
        break;
    }
    wsMem(addr) = v;
}

static bool macMatch(const uint8_t* a, const uint8_t* own)
{
    static const uint8_t bc[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    return !memcmp(a, own, 6) || !memcmp(a, bc, 6);
}

// a frame into the chip's receive DMA
static void wifiFrameToChip(const uint8_t* frame, int length, int signal)
{
    if (!g_wifi || !wsU32(WS_INLINK) || length <= 0 || length > FRAME_DATA_MAX) return;
    static uint8_t buf[48 + FRAME_DATA_MAX];
    uint32_t h[12] = {};
    const int rssi = signal + rand() % 10;                    // QEMU's sigstrength + noise (no "+ 96": that is the ESP32 header)
    const int chan = g_wifiChannel ? (*g_wifiChannel & 15) : 1;
    h[0] = (uint32_t)(rssi & 0xFF) | (11u << 8) | ((uint32_t)(length & 0xFFF) << 16);   // rssi, rate 11, legacy_length
    const uint8_t* own0 = (const uint8_t*)&wsMem(0x40);
    const uint8_t* own1 = (const uint8_t*)&wsMem(0x48);
    if (macMatch(frame + 4, own0)) h[0] |= 1u << 28;          // damatch0
    if (macMatch(frame + 4, own1)) h[0] |= 1u << 29;          // damatch1
    if (macMatch(frame + 16, own0)) h[0] |= 1u << 30;         // bssidmatch0
    if (macMatch(frame + 16, own1)) h[0] |= 1u << 31;         // bssidmatch1
    h[2] = (uint32_t)chan << 16;                              // channel
    h[3] = (uint32_t)(now_ns() / 1000);                       // timestamp (us)
    h[5] = (uint32_t)(uint8_t)(int8_t)-97;                    // noise floor
    h[11] = (uint32_t)(length & 0xFFF) | ((uint32_t)(length & 0xFFF) << 12);   // sig_len, sig_len_copy
    memcpy(buf, h, 48);
    memcpy(buf + 48, frame, length);
    const uint32_t total = 48 + (uint32_t)length;
    uint32_t ptr = wsU32(WS_INPTR);
    uint32_t item[3];
    q_phys_rw(ptr, item, 12, false);
    const uint32_t size = item[0] & 0xFFF;
    if (!(item[0] >> 31) || !item[1] || size < total)
    {
        static int shown;
        if (shown < 20) { shown++; elog("Wi-Fi: frame dropped - descriptor %08X owner %u size %u, frame %u bytes", ptr, item[0] >> 31, size, total); }
        return;
    }
    q_phys_rw(item[1], buf, total, true);
    item[0] = (item[0] & ~(0xFFFu << 12)) | (total << 12) | (1u << 30);   // length, eof
    q_phys_rw(ptr, item, 4, true);
    ptr = item[2] ? item[2] : wsU32(WS_INLINK);
    wsU32(WS_INPTR) = ptr;
    wifiRaise(0x1004000);
}

// replaces QEMU's Esp32_sendFrame (frame from an access point / the network to the chip); WPA2: see wpa.cpp
static void wifiSendFrame(void* s, const uint8_t* frame, int length, int signal)
{
    if (s != g_wifi || length <= 0 || length > FRAME_DATA_MAX) return;
    static uint8_t buf[FRAME_DATA_MAX + WPA_ROOM];
    memcpy(buf, frame, length);
    if (wpaToChip(buf, &length, now_ns())) wifiFrameToChip(buf, length, signal);
}

static std::string g_wifiPass, g_apPass;          // --wifi-pass: password of access point 1; --ap-pass: of the chip's soft-AP
static void wifiForget() { wsU32(WS_AP_STATE) = 0; }   // QEMU's access point: "not authenticated"

// ESP-NOW (--espnow): the engine is the network of the Wi-Fi device (nowlink.cpp). QEMU's qemu_send_packet is
// redirected to nowSendPacket (only this device has a -nic), received frames go into the device's own receive
// function (NetClientState +0 = NetClientInfo, +0x10 = receive).
static bool g_nowOn = false;
typedef void* (*get_queue_fn)(void* nic);
static get_queue_fn q_get_queue = nullptr;

static int64_t nowSendPacket(void*, const uint8_t* buf, int size)
{
    if (size > 0) nowlinkSend(buf, (size_t)size);
    return size;
}

static bool nowSlice(bool deaf)                   // deaf: asleep or EN low, the frames are lost; true = a frame for this board
{
    bool got = false;
    static uint8_t buf[2048];
    void* nc = g_wifi ? q_get_queue(*(void**)(g_wifi + WS_NIC)) : nullptr;
    for (int i = 0; i < 64; i++)
    {
        const size_t n = nowlinkReceive(buf, sizeof(buf));
        if (!n) break;
        if (deaf || !nc || n < 14) continue;
        typedef int64_t (*receive_fn)(void* nc, const uint8_t* buf, size_t size);
        if ((*(receive_fn*)(*(uint8_t**)nc + 0x10))(nc, buf, n) > 0) got = true;   // (-1: another channel or board)
    }
    return got;
}

static void wifiReset()
{
    if (!g_wifi) return;
    memset(g_wifi + WS_MEM, 0, 4096);
    wsU32(WS_INLINK) = wsU32(WS_INPTR) = 0;
    wsRaw() = 0;
    setSrcIrq(g_wifiSrc, 0);
    wpaReset();
    q_wlan_reset_ap(g_wifi);
}

// jump at the entry of a DLL function: mov rax, imm64; jmp rax
static bool hookFunction(void* fn, void* to)
{
    uint8_t code[12] = { 0x48, 0xB8, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xE0 };
    memcpy(code + 2, &to, 8);
    DWORD old = 0;
    if (!VirtualProtect(fn, sizeof(code), PAGE_EXECUTE_READWRITE, &old)) return false;
    memcpy(fn, code, sizeof(code));
    VirtualProtect(fn, sizeof(code), old, &old);
    FlushInstructionCache(GetCurrentProcess(), fn, sizeof(code));
    return true;
}

// FreeRTOS keeps a watchpoint on the end of every task's stack. Hit while PS.INTLEVEL masks the debug interrupt (level 6:
// interrupt entry of a task with a small stack), a chip goes on; QEMU leaves the instruction to raise the exception, does
// not raise it, and runs the same instruction again for ever. So: no watchpoint check at that level.
typedef void (*check_watchpoint_fn)(void* cpu, uint64_t addr, uint64_t len, uint32_t attrs, int flags, uintptr_t ra);
static check_watchpoint_fn g_checkWatchpoint = nullptr;             // QEMU's own function
static void checkWatchpoint(void* cpu, uint64_t addr, uint64_t len, uint32_t attrs, int flags, uintptr_t ra)
{
    const uint32_t* sr = (const uint32_t*)((const uint8_t*)cpu + CPU_ENV_PC + 4);                // sregs: PS 230, DBREAKA 144, DBREAKC 160
    if ((sr[230] & 15) < 6) { g_checkWatchpoint(cpu, addr, len, attrs, flags, ra); return; }
    static int told = 0;                                               // (no now_ns() here: QEMU stops with "Bad icount read")
    const uint32_t end = sr[145] & ~31u;
    if (told < 3 && (sr[161] >> 31) && addr + len > end && addr < (uint64_t)end + 32)
    {
        told++;
        elog("WARNING: an interrupt came while a task had its stack nearly full (stack end 0x%08X): registers are saved outside the stack, the sketch may crash, also on a chip", end);
    }
}
static void patchWatchpoint(HMODULE q)
{
    static const uint8_t want[12] = { 0x55, 0x48, 0x89, 0xE5, 0x48, 0x83, 0xEC, 0x60, 0x48, 0x89, 0x4D, 0x10 };   // no relative address in it
    uint8_t* p = (uint8_t*)GetProcAddress(q, "cpu_check_watchpoint");
    uint8_t* t = (uint8_t*)VirtualAlloc(nullptr, 4096, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!p || !t || memcmp(p, want, sizeof(want))) { elog("watchpoint patch: code differs - not patched"); return; }
    uint8_t* back = p + sizeof(want);
    memcpy(t, want, sizeof(want));
    t[12] = 0x48; t[13] = 0xB8; memcpy(t + 14, &back, 8); t[22] = 0xFF; t[23] = 0xE0;     // mov rax, back; jmp rax
    g_checkWatchpoint = (check_watchpoint_fn)t;
    hookFunction(p, (void*)checkWatchpoint);
}

// ---- copied from the ESP32 engine (same libqemu-xtensa.dll build, same RVAs) ----
// Wi-Fi soft-AP (WiFi.softAP): when the chip sends beacons, QEMU's esp32_wifi_ap.c plays a station
// that joins it (probe request -> probe response -> authentication -> association -> DHCP).
// Its probe request carries a DS Parameter element with QEMU's "current channel" variable, which
// is not the AP channel (it follows PHY calibration writes: 0..24 at start-up; 3 when the first
// beacon came), so the chip AP ignored it ("stations: 0"). The element is optional: leave it out
// (the call that adds it, RVA 0xC3307, becomes a 5-byte NOP).
static void patchSoftApProbe(HMODULE q)
{
    static const uint8_t want[13] = { 0xBA,0x03,0x00,0x00,0x00, 0x48,0x89,0xC1, 0xE8,0xAD,0xF5,0xFF,0xFF };   // mov edx,3; mov rcx,rax; call add_ie
    uint8_t* p = (uint8_t*)q + 0xC32FF;
    if (memcmp(p, want, sizeof(want)) != 0) { elog("soft-AP patch: code differs (other QEMU build) - not patched"); return; }
    DWORD old = 0;
    if (!VirtualProtect(p + 8, 5, PAGE_EXECUTE_READWRITE, &old)) { elog("soft-AP patch: VirtualProtect failed"); return; }
    static const uint8_t nop5[5] = { 0x0F,0x1F,0x44,0x00,0x00 };
    memcpy(p + 8, nop5, sizeof(nop5));
    VirtualProtect(p + 8, 5, old, &old);
    FlushInstructionCache(GetCurrentProcess(), p + 8, 5);
    elog("soft-AP patch applied (probe request without the wrong channel)");

    // The station's DHCP messages (builder at RVA 0xC2DE3) had two bugs, so the chip's DHCP
    // server ignored them and the station never got an IP:
    //  - BOOTP op = 0: QEMU writes htype = 1 at [rbp-43h] and hlen = 6 at [rbp-42h] but never op.
    //    One store now writes op 1, htype 1, hlen 6, hops 0 at [rbp-44h].
    //  - chaddr = the chip's own MAC (macaddr +0x34C4) instead of the station's (ap_macaddr +0x34CE).
    static const uint8_t want2[8] = { 0xC6,0x45,0xBD,0x01, 0xC6,0x45,0xBE,0x06 };   // mov byte [rbp-43h],1; mov byte [rbp-42h],6
    static const uint8_t want3[7] = { 0x48,0x8D,0x90, 0xC4,0x34,0x00,0x00 };        // lea rdx,[rax+34C4h]
    uint8_t* p2 = (uint8_t*)q + 0xC2EB2;
    uint8_t* p3 = (uint8_t*)q + 0xC2ED2;
    if (memcmp(p2, want2, sizeof(want2)) != 0 || memcmp(p3, want3, sizeof(want3)) != 0)
    {
        elog("soft-AP DHCP patch: code differs - not patched");
        return;
    }
    if (!VirtualProtect(p2, 0x30, PAGE_EXECUTE_READWRITE, &old)) { elog("soft-AP DHCP patch: VirtualProtect failed"); return; }
    static const uint8_t fix2[8] = { 0xC7,0x45,0xBC, 0x01,0x01,0x06,0x00, 0x90 };   // mov dword [rbp-44h],00060101h; nop
    memcpy(p2, fix2, sizeof(fix2));
    p3[3] = 0xCE;                                                                   // lea rdx,[rax+34CEh]
    VirtualProtect(p2, 0x30, old, &old);
    FlushInstructionCache(GetCurrentProcess(), p2, 0x30);
    elog("soft-AP DHCP patch applied (BOOTP op = request, chaddr = the station)");
}

// WIFIPORT forward: 127.0.0.1:N on the PC -> port 80 of the chip. In station mode the chip is
// slirp's guest 192.168.4.15; as soft-AP it is 192.168.4.1 (QEMU's station got 192.168.4.2 by
// DHCP, which is also slirp's own address, so the answers come back). Every slice: follow QEMU's
// Wi-Fi mode (Esp32WifiState +0x34E0: 1 = joined to an chip soft-AP) and move the forward.
// Slirp*: Esp32WifiState.nic (+0x34A0) -> NICState.ncs -> NetClientState.peer (+0x20) = SlirpState,
// slirp at +0x188. libslirp: slirp_add_hostfwd / slirp_remove_hostfwd (in_addr = network order).
static int g_wifiPort = 0;
static int (*q_slirp_add_fwd)(void* slirp, int udp, uint32_t haddr, int hport, uint32_t gaddr, int gport) = nullptr;
static int (*q_slirp_remove_fwd)(void* slirp, int udp, uint32_t haddr, int hport) = nullptr;

static void updateWifiForward()
{
    static int fwdMode = 0;                               // 0: to 192.168.4.15 (as started), 1: to 192.168.4.1
    if (!g_wifiPort || !g_wifi || !q_slirp_add_fwd || !q_slirp_remove_fwd) return;
    const uint8_t* w = g_wifi;
    int mode = w[WS_MODE] == 1 ? 1 : 0;
    if (mode == fwdMode) return;
    const uint8_t* nic = *(const uint8_t* const*)(w + WS_NIC);
    const uint8_t* nc = nic ? *(const uint8_t* const*)nic : nullptr;
    const uint8_t* peer = nc ? *(const uint8_t* const*)(nc + 0x20) : nullptr;
    void* slirp = peer ? *(void* const*)(peer + 0x188) : nullptr;
    if (!slirp) return;
    const uint32_t local = 0x0100007Fu, guest = mode ? 0x0104A8C0u : 0x0F04A8C0u;   // 127.0.0.1, 192.168.4.1 / .15
    q_slirp_remove_fwd(slirp, 0, local, g_wifiPort);
    int r = q_slirp_add_fwd(slirp, 0, local, g_wifiPort, guest, 80);
    fwdMode = mode;
    elog("WIFIPORT: http://127.0.0.1:%d -> chip %s port 80%s", g_wifiPort, mode ? "soft-AP 192.168.4.1" : "station 192.168.4.15",
         r < 0 ? " (FAILED)" : "");
}

// QEMU's virtual access points are a table in esp32_wifi_ap.c (RVA 0x7775E0 of this DLL build):
// 3 records of 24 bytes { const char* ssid; int channel; int rssi; uint8_t mac[6]; }, then the count.
// --wifi-ssid gives the first one ("PICSimLabWifi") the user's name, so a sketch can use its real SSID.
static std::string g_wifiSsid;

static void renameAccessPoint(HMODULE q)
{
    if (g_wifiSsid.empty()) return;
    uint8_t* tab = (uint8_t*)q + 0x7775E0;
    const char* const* names = (const char* const*)tab;
    if (*(const int32_t*)(tab + 3 * 24) != 3 || !names[0] || strcmp(names[0], "PICSimLabWifi") != 0
        || strcmp(*(const char* const*)(tab + 24), "Espressif") != 0)
    {
        elog("WIFISSID: access point table not found (other QEMU build) - name not changed");
        return;
    }
    static char ssid[33];
    strncpy_s(ssid, g_wifiSsid.c_str(), 32);
    DWORD old = 0;
    if (!VirtualProtect(tab, sizeof(char*), PAGE_READWRITE, &old)) { elog("WIFISSID: VirtualProtect failed"); return; }
    *(const char**)tab = ssid;
    VirtualProtect(tab, sizeof(char*), old, &old);
    elog("Wi-Fi access point 1 renamed: \"PICSimLabWifi\" -> \"%s\"", ssid);
}

// WIFI=NO: no access points. QEMU uses an AP only when its channel equals the radio's channel
// (beacons, answers to the station), so channel -1 hides all three: a scan is empty and WiFi.begin
// never connects. (The count nb_aps must stay: the beacon timer does "% nb_aps".)
static bool g_hideAps = false;

static void hideAccessPoints(HMODULE q)
{
    if (!g_hideAps) return;
    uint8_t* tab = (uint8_t*)q + 0x7775E0;
    if (*(const int32_t*)(tab + 3 * 24) != 3 || strcmp(*(const char* const*)(tab + 24), "Espressif") != 0)
    {
        elog("WIFI=NO: access point table not found (other QEMU build) - access points stay visible");
        return;
    }
    DWORD old = 0;
    if (!VirtualProtect(tab, 3 * 24, PAGE_READWRITE, &old)) { elog("WIFI=NO: VirtualProtect failed"); return; }
    for (int i = 0; i < 3; i++) *(int32_t*)(tab + i * 24 + 8) = -1;
    VirtualProtect(tab, 3 * 24, old, &old);
    elog("Wi-Fi: no network (WIFI=NO), access points hidden");
}


static void installWifi(HMODULE q)
{
    typedef void* (*qdev_new_fn)(const char*);
    typedef void* (*find_nic_fn)(const char*, bool, const char*);
    typedef void  (*set_nic_fn)(void*, void*);
    typedef bool  (*realize_fn)(void*, void**);
    typedef void* (*alloc_irq_fn)(void (*)(void*, int, int), void*, int);
    qdev_new_fn qdevNew = (qdev_new_fn)GetProcAddress(q, "qdev_new");
    find_nic_fn findNic = (find_nic_fn)GetProcAddress(q, "qemu_find_nic_info");
    set_nic_fn setNic = (set_nic_fn)GetProcAddress(q, "qdev_set_nic_properties");
    realize_fn realize = (realize_fn)GetProcAddress(q, "sysbus_realize_and_unref");
    alloc_irq_fn allocIrq = (alloc_irq_fn)GetProcAddress(q, "qemu_allocate_irq");
    void* sendFrame = (void*)GetProcAddress(q, "Esp32_sendFrame");
    q_wlan_handle_frame = (wlan_handle_frame_fn)GetProcAddress(q, "Esp32_WLAN_handle_frame");
    q_wlan_reset_ap = (wlan_reset_ap_fn)GetProcAddress(q, "Esp32_WLAN_reset_ap");
    g_wifiChannel = (int*)GetProcAddress(q, "esp32_wifi_channel");
    if (!qdevNew || !findNic || !setNic || !realize || !allocIrq || !sendFrame || !q_wlan_handle_frame || !q_wlan_reset_ap || !g_wifiChannel)
    {
        elog("Wi-Fi: QEMU functions missing - no Wi-Fi");
        return;
    }
    void* nd = findNic("esp32_wifi", false, nullptr);
    if (!nd) { elog("Wi-Fi: no -nic for esp32_wifi - no Wi-Fi"); return; }
    uint8_t* dev = (uint8_t*)qdevNew("esp32_wifi");
    if (!dev) { elog("Wi-Fi: cannot create esp32_wifi - no Wi-Fi"); return; }
    memcpy(dev + WS_MACADDR, g_mac, 6);
    setNic(dev, nd);
    if (!realize(dev, nullptr)) { elog("Wi-Fi: esp32_wifi realize failed - no Wi-Fi"); return; }
    void* setStatus = (void*)GetProcAddress(q, "Esp32_WLAN_Set_Packet_Status");
    if (!setStatus || !hookFunction(setStatus, (void*)wifiPacketStatus)) elog("Wi-Fi: no ACK status (ESP-NOW reports DELIVERED always)");
    if (!hookFunction(sendFrame, (void*)wifiSendFrame)) { elog("Wi-Fi: cannot redirect Esp32_sendFrame - no Wi-Fi"); return; }
    if (g_nowOn)
    {
        q_get_queue = (get_queue_fn)GetProcAddress(q, "qemu_get_queue");
        void* sendPacket = (void*)GetProcAddress(q, "qemu_send_packet");
        if (!q_get_queue || !sendPacket || !hookFunction(sendPacket, (void*)nowSendPacket)) { g_nowOn = false; elog("ESP-NOW: QEMU functions missing - no link"); }
    }
    g_wifi = dev;
    g_wifiSrc = irqOf(ETS_WIFI_MAC_INTR_SOURCE);
    *(void**)(g_wifi + WS_IRQ) = allocIrq(wifiIrqHandler, nullptr, 0);
    installBlock("etree.wifi", WIFI_ADDR, 0x1000, wifi_read, wifi_write, nullptr);
    const WpaHost wh = { wifiFrameToChip, wifiForget, elog };
    if (!wpaInit(wh, g_wifiPass.c_str(), g_apPass.c_str())) elog("Wi-Fi: Windows' crypto functions failed - no WPA2");
    if (!g_wifiPass.empty()) elog("Wi-Fi: access point 1 has a password (WPA2-PSK)");
    elog("Wi-Fi: QEMU's esp32_wifi with the C3 / S3 MAC registers at 0x%X", WIFI_ADDR);
}

// ===========================================================================
//  Reset. QEMU's S3 machine resets the whole system for a system reset
//  request: GPIO / IO MUX are ours, so clear them here.
// ===========================================================================

// EN low: both CPUs stopped with the Xtensa RunStall input (QEMU's S3 machine does not use it).
// Resetting at every slice instead (C3 way) made a held chip about 15 x slower than a running one.
// The other reason: esp_cpu_stall(), one core stops the other one (crash message, restart); QEMU's S3 machine ignores it.
static bool g_stallEn = false, g_stallSw[2] = {};
static void stallUpdate()
{
    static bool stalled[2] = {};                 // touch RunStall only on a change (it also clears a WAITI halt)
    for (int i = 0; i < 2; i++)
    {
        const bool on = g_stallEn || g_stallSw[i];
        if (on == stalled[i]) continue;
        stalled[i] = on;
        q_set_irq(*(void**)(g_soc + SOC_CPU + i * CPU_SIZE + CPU_RUNSTALL_IRQ), on ? 1 : 0);
    }
}
static void stallCpus(bool on) { g_stallEn = on; stallUpdate(); }

// QEMU does not reset the system timer: millis() went on from the time before the reset.
// Load 0 into both counters (UNITn_LOAD_HI / LO, then UNITn_LOAD), as the chip's reset does.
static const bool g_rtcLog = getenv("ETREE_RTCLOG") != nullptr;   // debug: RTC period changes, time reads, sleep timer writes
struct StAnchor { bool on; int64_t value, ns; };
static StAnchor g_stAnchor[2];
static void systimerZero()
{
    const uint8_t* mr = g_soc + SOC_SYSTIMER + 0x330;
    const QemuMemoryRegionOps* ops = *(const QemuMemoryRegionOps* const*)(mr + 0x50);
    void* opaque = *(void* const*)(mr + 0x58);
    if (!ops || !ops->write || opaque != (void*)(g_soc + SOC_SYSTIMER)) { elog("WARNING: system timer not found"); return; }
    for (int u = 0; u < 2; u++)
    {
        ops->write(opaque, 0x0C + 8 * u, 0, 4);
        ops->write(opaque, 0x10 + 8 * u, 0, 4);
        ops->write(opaque, 0x5C + 4 * u, 1, 4);
        g_stAnchor[u].on = false;
    }
}

// ---------------------------------------------------------------------------
//  System timer CONF (0x60023000): counter 0 = esp_timer / millis(), 1 = FreeRTOS tick.
//  Both stand still in light sleep (the IDF switches them off and on again). After the
//  sleep the IDF corrects esp_timer only, not the tick.
//  QEMU BUG (as on the C3): a counter switched on again also gets the time it was off, so
//  the tick jumped by the whole sleep and the next delay() ended at once. Here it goes on
//  from where it stopped. ESPSysTimerState: conf +0x440, counter[2] +0x448 (0x28 each, base +0x20).
// ---------------------------------------------------------------------------
enum { SYSTIMER_ADDR = 0x60023000, OFS_ST_CONF = 0x440, OFS_ST_COUNTER = 0x448, ST_COUNTER_SIZE = 0x28, OFS_ST_BASE = 0x20 };
static const QemuMemoryRegionOps* g_stOrig = nullptr;
static void*    g_stOpaque = nullptr;
static uint32_t g_stStopped = 0;                     // counters (CONF bits) switched off since the last reset

// QEMU BUG 2: every update of a counter drops the part of a tick (62.5 ns) since the last one. A loop that polls
// micros() made it 15 % slow (a 10 ms wait took 11.7 ms). Here each running counter has a fixed start point
// (g_stAnchor) and gets its exact value before every access. Counter: value +8, base +0x20.
static int64_t* stCounter(int i) { return (int64_t*)(g_soc + SOC_SYSTIMER + OFS_ST_COUNTER + i * ST_COUNTER_SIZE); }

static void systimerExact()                                     // before an access
{
    const uint32_t conf = *(const uint32_t*)(g_soc + SOC_SYSTIMER + OFS_ST_CONF);
    const int64_t now = now_ns();
    for (int i = 0; i < 2; i++)
    {
        StAnchor& A = g_stAnchor[i];
        int64_t* c = stCounter(i);
        if (!(conf & (1u << (30 - i)))) { A.on = false; c[OFS_ST_BASE / 8] = now; continue; }   // off: stands still (QEMU BUG 3 below)
        if (!A.on) A = { true, c[1], c[OFS_ST_BASE / 8] };
        c[1] = (A.value + (now - A.ns) * 16 / 1000) & 0xFFFFFFFFFFFFFll;
        c[OFS_ST_BASE / 8] = now;
    }
}

static uint64_t systimer_conf_read(void*, uint64_t addr, unsigned size) { return g_stOrig->read(g_stOpaque, addr, size); }
static void systimer_conf_write(void*, uint64_t, uint64_t data, unsigned size);
enum { OFS_ST_COMP = 0x498, ST_COMP_SIZE = 0x70, OFS_COMP_TIMER = 0x20, OFS_COMP_NEXT = 0x50 };
static bool    g_stCompOk = false;
static QemuTimerStorage* stCompTimer(int c) { return (QemuTimerStorage*)(g_soc + SOC_SYSTIMER + OFS_ST_COMP + ST_COMP_SIZE * c + OFS_COMP_TIMER); }
static uint32_t g_stTarget[2] = { 0, 0 };             // TARGETn_CONF as written: period, bit 30 period mode, bit 31 counter 1
// QEMU BUG 3: (a) a counter that was never on got the whole time since the reset at the next CONF write (the tick
// counter waits at 0 on the chip); (b) nearly every write armed the two tick alarms again to "now + 1 ms". So the tick
// ran 0.09 to 0.8 ms after the counter's 1 ms step, different for every boot, and the tick handler (it counts the
// steps) counted a tick early after a light sleep: delay(30) took up to 30.7 ms. On the chip a period alarm stays at
// start value + n x period of its counter; the start value is taken at COMPn_LOAD (0x50 + 4 n).
// The alarm fires up to 200 ns after the counter's step (rounding). A write in between (micros() and delayMicroseconds() write
// here all the time) saw the step as done and moved the alarm to the next one: the tick got lost, FreeRTOS counted two at the
// next one and a delay(2) took 0.5 ms (24 Dec 2026). stDue() notes alarms that are due now, stAlignAlarms() keeps them.
static int64_t g_stStart[2] = { -1, -1 };             // start values of the tick alarms, -1 = not loaded
static int64_t g_stDue[2] = { -1, -1 };
static void stDue()
{
    const int64_t now = now_ns();
    for (int n = 0; n < 2; n++)
    {
        const int64_t exp = g_stCompOk ? *(const int64_t*)stCompTimer(n) : -1;
        g_stDue[n] = exp != -1 && exp <= now + 200 && g_stStart[n] >= 0 ? exp : -1;
    }
}
static void stAlignAlarms()                           // after a write; the counters are exact (systimerExact)
{
    const uint8_t* st = g_soc + SOC_SYSTIMER;
    const uint32_t conf = *(const uint32_t*)(st + OFS_ST_CONF);
    if (!g_stCompOk || !(conf & (1u << 29))) return;
    systimerExact();
    const int64_t now = now_ns(), v = stCounter(1)[1];
    for (int n = 0; n < 2; n++)
    {
        const uint32_t t = g_stTarget[n];
        const int64_t period = t & 0x3FFFFFF, start = g_stStart[n];
        if (start < 0 || !(t & (1u << 30)) || !(t & (1u << 31)) || !period || v < start) continue;   // period mode on counter 1 only
        const int64_t exp = *(const int64_t*)stCompTimer(n);
        if (exp == -1) continue;                                                                     // not armed
        if (g_stDue[n] >= 0)                                                                         // due: it fires now
        {
            if (exp != g_stDue[n]) q_timer_mod_ns(stCompTimer(n), g_stDue[n]);
            *(int64_t*)(g_soc + SOC_SYSTIMER + OFS_ST_COMP + ST_COMP_SIZE * n + OFS_COMP_NEXT) = g_stDue[n];
            continue;
        }
        const int64_t next = start + ((v - start) / period + 1) * period;
        const int64_t ns = now + ((next - v) * 1000 + 15) / 16;
        if (exp >= ns && exp - ns < 200) continue;                                                   // never before the step
        q_timer_mod_ns(stCompTimer(n), ns);
        *(int64_t*)(g_soc + SOC_SYSTIMER + OFS_ST_COMP + ST_COMP_SIZE * n + OFS_COMP_NEXT) = ns;
    }
}

static void stTrace(uint64_t addr, uint32_t v)                   // ETREE_RTCLOG: the tick timer's set-up
{
    static int n = 0;
    static const char* w = getenv("ETREE_STWIN");              // "from:to" in ms: log every write in this window (also the interrupt clears)
    static const double w0 = w ? atof(w) : 0, w1 = w && strchr(w, ':') ? atof(strchr(w, ':') + 1) : 0;
    const double ms = now_ns() / 1e6;
    if (w ? ms < w0 || ms > w1 : addr == 0x04 || addr == 0x08 || addr == 0x6C || n >= 80) return;
    n++;
    const int64_t* k = stCounter(1);
    elog("systimer +0x%02x = 0x%08x at %lld ns: tick counter %lld, alarms %lld %lld raw %x due %lld %lld", (unsigned)addr, v, (long long)now_ns(), (long long)k[1],
         (long long)*(const int64_t*)(g_soc + SOC_SYSTIMER + 0x498 + 0x20), (long long)*(const int64_t*)(g_soc + SOC_SYSTIMER + 0x498 + 0x70 + 0x20), (unsigned)g_stOrig->read(g_stOpaque, 0x68, 4), (long long)g_stDue[0], (long long)g_stDue[1]);
}
static void systimer_write(void*, uint64_t addr, uint64_t data, unsigned size)
{
    systimerExact();
    stDue();
    if (addr == 0x50 || addr == 0x54) g_stDue[(addr - 0x50) / 4] = -1;                // loaded: a new start
    if (addr == 0 || addr == 0x60) g_stDue[0] = g_stDue[1] = -1;                      // switched on / off, counter 1 loaded
    if (addr == 0) { systimer_conf_write(nullptr, 0, data, size); stAlignAlarms(); if (g_rtcLog) stTrace(0, (uint32_t)data); return; }
    g_stOrig->write(g_stOpaque, addr, data, size);
    if (addr == 0x34 || addr == 0x38) g_stTarget[(addr - 0x34) / 4] = (uint32_t)data;
    if ((addr == 0x50 || addr == 0x54) && (data & 1)) g_stStart[(addr - 0x50) / 4] = stCounter(1)[1];
    if (addr == 0x5C || addr == 0x60) g_stAnchor[(addr - 0x5C) / 4].on = false;      // loaded: new start point
    stAlignAlarms();
    if (g_rtcLog) stTrace(addr, (uint32_t)data);
    g_stDue[0] = g_stDue[1] = -1;
}

static void systimer_conf_write(void*, uint64_t, uint64_t data, unsigned size)
{
    uint8_t* st = g_soc + SOC_SYSTIMER;
    const uint32_t old = *(const uint32_t*)(st + OFS_ST_CONF), v = (uint32_t)data;
    for (int i = 0; i < 2; i++)
    {
        const uint32_t on = 1u << (30 - i);
        if ((old & on) && !(v & on))
        {
            systimerExact();
            g_stOrig->write(g_stOpaque, 4 + 4 * i, 1u << 30, 4);           // UNITn_OP update: count up to now
            g_stStopped |= on;
        }
        else if (!(old & on) && (v & on) && (g_stStopped & on))
        {
            *(int64_t*)(st + OFS_ST_COUNTER + i * ST_COUNTER_SIZE + OFS_ST_BASE) = now_ns();
            g_stStopped &= ~on;
        }
        if ((old ^ v) & on) g_stAnchor[i].on = false;
    }
    g_stOrig->write(g_stOpaque, 0, data, size);
}

// The comparators' QEMU timers (alarm 0 / 1 = the two CPUs' OS tick, 2 = esp_timer) run on the virtual clock
// even with the counter stopped: during the sleep they fired and moved on, so after it the tick had another
// phase (2 ticks counted around the sleep, then one tick 2 ms late: delay(30) took 31 ms). On the chip the
// alarm target is absolute and the counter stands still. So: park the timers at the stop, and at the
// resume give each its old expiry + the slept time. ESPSysTimerState: comparator n at +0x498 + 0x70 n,
// its QEMUTimer at +0x20 (expire_time first), opaque = the comparator (checked in systimerInstall); +0x50 = QEMU's
// own copy of the next alarm time (ns), from which it computes the following period: restored too.
static int64_t g_stCompExp[3], g_stStopNs = 0;

// light sleep: stop the counters that still run; returns the CONF value for systimerResume()
static uint32_t systimerStop()
{
    if (!g_stOrig) return 0;
    const uint32_t conf = *(const uint32_t*)(g_soc + SOC_SYSTIMER + OFS_ST_CONF);
    if (g_stCompOk)                                                  // before the CONF write: QEMU changes them there
    {
        g_stStopNs = now_ns();
        for (int c = 0; c < 3; c++) g_stCompExp[c] = *(const int64_t*)stCompTimer(c);   // expire_time, -1 = not active
    }
    systimer_conf_write(nullptr, 0, conf & ~(3u << 29), 4);
    if (g_stCompOk)
        for (int c = 0; c < 3; c++)
            if (*(const int64_t*)stCompTimer(c) != -1) q_timer_mod_ns(stCompTimer(c), INT64_MAX / 2);
    return conf;
}
static void systimerResume(uint32_t conf)
{
    if (!g_stOrig) return;
    systimer_conf_write(nullptr, 0, conf, 4);
    if (!g_stCompOk) return;
    const int64_t slept = now_ns() - g_stStopNs;
    if (g_rtcLog)
        for (int c = 0; c < 2; c++)                                  // the tick alarm against the counter's 1 ms steps
        {
            const int64_t* k = stCounter(1);
            elog("tick %d: counter %lld (+%lld in this ms), alarm in %lld ns = %lld after a step", c, (long long)k[1], (long long)(k[1] % 16000),
                 (long long)(g_stCompExp[c] - g_stStopNs), (long long)((k[1] + (g_stCompExp[c] - g_stStopNs) * 16 / 1000) % 16000));
        }
    for (int c = 0; c < 3; c++)
        if (g_stCompExp[c] != -1)
        {
            q_timer_mod_ns(stCompTimer(c), g_stCompExp[c] + slept);
            *(int64_t*)(g_soc + SOC_SYSTIMER + OFS_ST_COMP + ST_COMP_SIZE * c + OFS_COMP_NEXT) = g_stCompExp[c] + slept;
        }
    stAlignAlarms();
}

static void systimerInstall()
{
    const uint8_t* mr = g_soc + SOC_SYSTIMER + 0x330;
    const QemuMemoryRegionOps* ops = *(const QemuMemoryRegionOps* const*)(mr + 0x50);
    void* opaque = *(void* const*)(mr + 0x58);
    if (!ops || !ops->read || !ops->write || opaque != (void*)(g_soc + SOC_SYSTIMER))
    { elog("WARNING: QEMU's system timer looks different - the tick is wrong after a light sleep"); return; }
    g_stOrig = ops;
    g_stOpaque = opaque;
    g_stCompOk = true;
    for (int c = 0; c < 3; c++)
        if (*(void* const*)((const uint8_t*)stCompTimer(c) + 0x18) != (void*)(g_soc + SOC_SYSTIMER + OFS_ST_COMP + ST_COMP_SIZE * c)) g_stCompOk = false;
    if (!g_stCompOk) elog("WARNING: QEMU's system timer alarms look different - the tick may shift after a light sleep");
    installBlock("etree.systimer", SYSTIMER_ADDR, 0x100, systimer_conf_read, systimer_write, nullptr);
}

// ===========================================================================
//  RTC controller: RTC clock and sleep (C3 engine's code, S3 register offsets).
//  QEMU's S3 RTC_CNTL (Esp32s3RtcCntlState at soc + 0xa6c0: iomem +0x330, scratch_reg[8]
//  +0x4b4, reset_cause[2] +0x4d4) has OPTIONS0, RESET_STATE, CLK_CONF, SW_CPU_STALL, STORE0-7
//  and a 150 kHz RTC time; no sleep (esp_light_sleep_start never came back). The engine
//  answers these registers itself and passes the others on to QEMU:
//    0x04 / 0x08 SLP_TIMER0 / 1   wake-up time in RTC ticks, bit 16 = alarm on
//    0x0C TIME_UPDATE, 0x10 / 0x14 RTC time (latched by TIME_UPDATE bit 31)
//    0x18 STATE0                  bit 31 SLEEP_EN starts the sleep
//    0x3C WAKEUP_STATE            bits 15-31 enabled wake-up sources
//    0x40-0x4C INT_ENA / RAW / ST / CLR (+ 0x138 / 0x13C ENA W1TS / W1TC)   RAW bit 0 SLP_WAKEUP
//    0x64 EXT_WAKEUP_CONF         bit 30 ext0 level, bit 31 ext1 level (1 any high, 0 any low)
//    0x90 DIG_PWC                 bit 31 DG_WRAP_PD_EN = deep sleep
//    0xE0 EXT_WAKEUP1             bits 0-21 ext1 pins, bit 22 clears the status; 0xE4 its status
//    0x128 SLP_REJECT_CAUSE, 0x130 SLP_WAKEUP_CAUSE
//  RTC IO (0x60008400, not in QEMU): plain registers; RTC_GPIO_IN (0x24) = pad levels << 10,
//  pads of GPIO0-21 at 0x84 + 4 n (MUX_SEL 19 = RTC mode, RUE 27, RDE 28: the pulls then),
//  EXT_WAKEUP0 (0xDC) bits 27-31 = the ext0 pin.
//  The RTC clock has the period the firmware measured (STORE1 = microseconds per tick x 2^19).
//  The whole sleep runs inside the SLEEP_EN register write: with icount QEMU runs both CPUs
//  in one thread, so the other CPU stands still too (the IDF has stalled it anyway). The
//  loop below does the lockstep itself and moves the virtual clock on.
//  Light sleep: the write returns at the wake-up. Deep sleep: the model gets a "held in
//  reset" (pins float), the wake-up is a chip reset with reason 5; the registers here and
//  the RTC memory are kept.
//  Wake-up sources (bits): 8 touch, 0 ext0, 1 ext1, 2 GPIO (light), 3 timer, 6 / 7 UART0 / UART1 (light).
//  5 Wi-Fi (light): the beacon time (102.4 ms) while the station is connected, or an ESP-NOW frame for this board;
//  10 BT (light): the radio goes on, something for the host wakes. The S3 has no USB wake-up (the IDF says "not supported").
//  Sleep reject (0x68: bit 31 deep, 30 light, 12-29 sources; same bits as WAKEUP_STATE): a source that is active already
//  = no sleep, INT_RAW bit 1, the source in SLP_REJECT_CAUSE (cleared by STATE0 bit 1).
//  Wake stubs work without help: the S3's ROM checks the stub (STORE5 length, STORE6 address, STORE7 CRC) in software.
// ===========================================================================
enum { RTC_ADDR = 0x60008000, RTC_SIZE = 0x158, RTCIO_ADDR = 0x60008400, SOC_RTCCNTL = 0xa6c0, OFS_RTC_IOMEM = 0x330,
       OFS_RTC_STORE1 = 0x4b8, OFS_RTC_REASON = 0x4d4 };
enum { RTC_SLP_TIMER0 = 0x04, RTC_SLP_TIMER1 = 0x08, RTC_TIME_UPDATE = 0x0C, RTC_TIME_LOW = 0x10, RTC_TIME_HIGH = 0x14, RTC_STATE0 = 0x18,
       RTC_WAKEUP_STATE = 0x3C, RTC_INT_ENA = 0x40, RTC_INT_RAW = 0x44, RTC_INT_ST = 0x48, RTC_INT_CLR = 0x4C, RTC_EXT_WAKEUP_CONF = 0x64,
       RTC_REJECT_CONF = 0x68, RTC_DIG_PWC = 0x90, RTC_EXT_WAKEUP1 = 0xE0, RTC_EXT_WAKEUP1_STATUS = 0xE4, RTC_REJECT_CAUSE = 0x128,
       RTC_WAKEUP_CAUSE = 0x130, RTC_INT_ENA_W1TS = 0x138, RTC_INT_ENA_W1TC = 0x13C };
enum { WAKE_EXT0 = 1, WAKE_EXT1 = 2, WAKE_GPIO = 4, WAKE_TIMER = 8, WAKE_WIFI = 0x20, WAKE_UART0 = 0x40, WAKE_UART1 = 0x80, WAKE_BT = 0x400 };
static uint32_t g_rtc[RTC_SIZE / 4];
static bool     g_deepWake = false;          // the next reset is a deep-sleep wake-up: keep the RTC registers
static int      g_asleep = 0;                // 0 awake, 1 light sleep, 2 deep sleep
static int      g_uartWakeEdges[2];          // rising edges on RXD since the sleep start
static void applyInputs();

static uint32_t& rtcR(uint32_t ofs) { return g_rtc[ofs / 4]; }

// RTC ticks. The period changes when the firmware stores a new calibration: the count goes on from there.
static double  g_rtcTickNs = 1e9 / 136000.0;
static double  g_rtcBaseTicks = 0;
static int64_t g_rtcBaseNs = 0;

static double rtcTicks()
{
    const int64_t now = now_ns();
    const uint32_t cal = *(const uint32_t*)(g_soc + SOC_RTCCNTL + OFS_RTC_STORE1);
    const double period = cal ? cal * 1000.0 / 524288.0 : 1e9 / 136000.0;
    if (period != g_rtcTickNs)
    {
        g_rtcBaseTicks += (double)(now - g_rtcBaseNs) / g_rtcTickNs;
        g_rtcBaseNs = now;
        g_rtcTickNs = period;
        static int dbg; if (g_rtcLog && dbg++ < 40) elog("RTC period %.2f ns (STORE1 %u) at %.6f s, ticks %.0f", period, cal, now / 1e9, g_rtcBaseTicks);
    }
    return g_rtcBaseTicks + (double)(now - g_rtcBaseNs) / g_rtcTickNs;
}

// GPIO wake-up (light sleep): GPIO_PINn bit 10 wakeup_enable, bits 7-9 type (4 low, 5 high level).
static bool gpioWake()
{
    for (int g = 0; g < S3_GPIOS; g++)
    {
        if (!gpioExists(g)) continue;
        const uint32_t pin = g_gpio.pin[g];
        const int type = (int)((pin >> 7) & 7);
        if ((pin & (1u << 10)) && (type == 4 || type == 5) && padLevel(g) == (type == 5 ? 1 : 0)) return true;
    }
    return false;
}

// ext0: one RTC pin (RTC IO EXT_WAKEUP0 bits 27-31), level EXT_WAKEUP_CONF bit 30.
static bool ext0Wake()
{
    const int g = (int)(g_rtcio[0xDC / 4] >> 27);
    return g < 22 && padLevel(g) == (int)((rtcR(RTC_EXT_WAKEUP_CONF) >> 30) & 1);
}

// ext1: RTC pins in EXT_WAKEUP1 bits 0-21; bit 31 of EXT_WAKEUP_CONF: 1 any pin high, 0 any pin low.
// The pins that wake are put into the status register.
static bool ext1Wake()
{
    const uint32_t mask = rtcR(RTC_EXT_WAKEUP1) & 0x3FFFFF;
    const int lv = (int)(rtcR(RTC_EXT_WAKEUP_CONF) >> 31);
    uint32_t st = 0;
    for (int g = 0; g < 22; g++)
        if ((mask & (1u << g)) && padLevel(g) == lv) st |= 1u << g;
    rtcR(RTC_EXT_WAKEUP1_STATUS) |= st;
    return st != 0;
}

// UART wake-up: SLEEP_CONF (0x38) active_threshold + 3 - 1 rising edges. The model sends decoded bytes:
// an 8N1 character is 0, d0..d7, 1, so its rising edges follow from the byte.
static void uartSleepByte(int u, uint8_t b)
{
    int prev = 0;
    for (int k = 0; k < 9; k++)
    {
        int bit = k < 8 ? (b >> k) & 1 : 1;
        if (bit && !prev) g_uartWakeEdges[u]++;
        prev = bit;
    }
    static int logged;
    if (logged < 20) { logged++; elog("UART%d RX byte 0x%02X lost (received in light sleep)", u, b); }
}

static bool uartWake(int u)
{
    const uint32_t conf = *(const uint32_t*)(g_soc + SOC_UART + UART_SIZE * u + UART_REGS + 0x38);
    return g_uartWakeEdges[u] >= (int)(conf & 0x3FF) + 2;
}

// ===========================================================================
//  Touch sensor (GPIO1-14 = pads 1-14; not in QEMU). RTC_CNTL 0x108-0x124 control, SENS 0x5C-0xE0 data.
//    CTRL1 0x108 pause 0-15 (RTC ticks), charge count 16-31; CTRL2 0x10C: 13 timer mode, 15 start (software), 16 software
//    mode, 27-28 force done, 29 reset; SCAN 0x110 pads 10-24; SLP_THRES 0x114 threshold 0-21, pad 27-31; FILTER 0x11C:
//    smooth 9-10, debounce 25-27, on 31.
//    SENS 0x5C: pads on 0-14, clear state 15, data select 16-17 (0 raw, 2 benchmark, 3 smooth); 0x64 + 4 (n-1) thresholds;
//    0x9C active pads 0-14, benchmark reset 15-29, done 31; 0xA0 current pad 22-25; 0xA4 + 4 (n-1) data.
//  One pad after the other; the time of a pad is its count at 17.5 MHz, as on the chip. The model holds the pin at 3V3/2
//  through 1 Mohm and reports the voltage (E32_EV_TOUCH_V, 1000 = untouched, 0 = at GND). On the S3 a touch makes the
//  value BIGGER: 50 counts per charge untouched (25000 with Arduino's 500), 200 at GND (100000).
//  Interrupts: RTC_CNTL INT bits 4 scan done, 6 pad done, 7 active, 8 inactive (source 39). The driver reads the pad number
//  from "current pad" in the interrupt: the next pad starts 100 us later.
//  Not simulated: denoise channel, water proof, proximity, timeout.
// ===========================================================================
enum { ETS_RTC_CORE_INTR_SOURCE = 39, T_CTRL1 = 0x108, T_CTRL2 = 0x10C, T_SCAN = 0x110, T_SLP = 0x114, T_FILTER = 0x11C, WAKE_TOUCH = 0x100 };
struct TouchPad { int ratio = 1000; uint32_t raw = 0, bm = 0, smooth = 0; int deb = 0, past = 0; bool active = false, on = false; int off = 0; };
static TouchPad g_touch[15];
static int      g_touchCur = 0;
static bool     g_touchBusy = false, g_touchDone = false;
static QemuTimerStorage g_touchTimer;
static void*    g_rtcIrq = nullptr;

static void rtcIrqUpdate() { if (g_rtcIrq) setSrcIrq(g_rtcIrq, (rtcR(RTC_INT_RAW) & rtcR(RTC_INT_ENA)) ? 1 : 0); }

static uint32_t touchRaw(int k)
{
    uint32_t n = rtcR(T_CTRL1) >> 16;
    double c = (n ? n : 0x1000) * (50.0 + 150.0 * (1000 - g_touch[k].ratio) / 1000.0);
    return c > 0x3FFFFF ? 0x3FFFFFu : (uint32_t)c;
}

// tell the model which pins are touch pads now (the IDF driver does not set the pad to RTC mode)
static void touchPins(bool slice = false)                 // off only after 2 slices: the driver switches them off for microseconds
{
    for (int k = 1; k < 15; k++)
    {
        const bool on = ((g_sens[0x5C / 4] >> k) & 1) != 0;
        TouchPad& T = g_touch[k];
        if (on) T.off = 0;
        if (on == T.on || !g_gpioToBoard[k] || (!on && !(slice && ++T.off >= 2))) continue;
        T.on = on;
        T.ratio = 1000;
        toModel(E32_EV_TOUCH, (uint16_t)g_gpioToBoard[k], on ? 1u : 0u);
        static int logged;
        if (logged < 40) { logged++; elog("touch pad %d (GPIO%d) %s", k, k, on ? "on" : "off"); }
    }
}

static int touchNext()                                 // next pad of the scan list, 0 = none
{
    const uint32_t map = (rtcR(T_SCAN) >> 10) & 0x7FFE;
    for (int i = 1; i <= 15; i++) { const int k = (g_touchCur + i) % 15; if (k && ((map >> k) & 1)) return k; }
    return 0;
}

static bool touchTimed() { return (rtcR(T_CTRL2) & (1u << 13)) != 0; }

static void touchBegin()                               // measure the next pad
{
    const int k = touchNext();
    if (!k) { g_touchDone = true; g_touchBusy = false; return; }
    g_touchCur = k;
    g_touchBusy = true;
    q_timer_mod_ns(&g_touchTimer, now_ns() + (int64_t)(touchRaw(k) * (1e9 / 17.5e6)));
}

static void touchSample(int k)
{
    TouchPad& T = g_touch[k];
    const uint32_t f = rtcR(T_FILTER), thr = g_sens[0x64 / 4 + k - 1] & 0x3FFFFF;
    const int lvl = (f >> 31) ? (int)((f >> 9) & 3) : 0;
    T.raw = touchRaw(k);
    if (!T.bm) T.bm = T.smooth = T.raw;
    T.smooth = (uint32_t)((int)T.smooth + ((int)T.raw - (int)T.smooth) / (1 << lvl));
    const int diff = (int)T.smooth - (int)T.bm;
    const bool want = T.active ? diff > (int)(thr - thr / 8) : diff > (int)thr;
    if (want == T.active) T.deb = 0;
    else if (++T.deb > (int)((f >> 25) & 7))
    {
        T.deb = 0;
        T.active = want;
        rtcR(RTC_INT_RAW) |= want ? 1u << 7 : 1u << 8;
    }
    if (!T.active && !want) T.bm = (uint32_t)((int)T.bm + diff / 16);      // the benchmark follows slow changes
}

static void touchTimerCb(void*)
{
    if (!g_touchBusy) { if (touchTimed()) touchBegin(); return; }          // the pause is over
    const int k = g_touchCur;
    g_touchBusy = false;
    g_touchDone = true;
    touchSample(k);
    rtcR(RTC_INT_RAW) |= 1u << 6;
    const bool last = touchNext() <= k;
    if (last) rtcR(RTC_INT_RAW) |= 1u << 4;
    rtcIrqUpdate();
    if (touchTimed()) q_timer_mod_ns(&g_touchTimer, now_ns() + 100000 + (last ? (int64_t)((rtcR(T_CTRL1) & 0xFFFF) * g_rtcTickNs) : 0));
}

static void touchReset()
{
    for (TouchPad& T : g_touch) T = TouchPad();
    g_touchCur = 0;
    g_touchBusy = g_touchDone = false;
}

static void touchControl(uint32_t old, uint32_t v)     // CTRL2 written
{
    const uint32_t up = v & ~old;
    if (up & (1u << 29))
        for (TouchPad& T : g_touch) { T.raw = T.bm = T.smooth = 0; T.deb = 0; T.active = false; }
    if ((up & (1u << 29)) || ((v >> 27) & 3) == 3) { g_touchBusy = false; g_touchCur = 0; }
    if (v & (1u << 16)) { if (up & (1u << 15)) { g_touchDone = false; touchBegin(); } }
    else if (up & (1u << 13)) { g_touchDone = false; g_touchBusy = false; q_timer_mod_ns(&g_touchTimer, now_ns() + 100000); }
    if (!(v & (1u << 13)) && (old & (1u << 13))) g_touchBusy = false;
}

static bool touchSensRead(uint32_t a, uint32_t& v)
{
    if (a == 0x9C)
    {
        v = g_touchDone ? 0x80000000u : 0;
        for (int k = 1; k < 15; k++) if (g_touch[k].active) v |= 1u << k;
        return true;
    }
    if (a == 0xA0) { v = (uint32_t)g_touchCur << 22; return true; }
    if (a == 0xDC) { const uint32_t p = rtcR(T_SLP) >> 27; v = p < 15 ? g_touch[p].bm : 0; return true; }
    if (a < 0xA4 || a > 0xD8) return false;
    const TouchPad& T = g_touch[(a - 0xA4) / 4 + 1];
    const int sel = (int)((g_sens[0x5C / 4] >> 16) & 3);
    v = (sel == 2 ? T.bm : sel == 3 ? T.smooth : T.raw) | (uint32_t)T.deb << 29;
    return true;
}

static void touchSensWritten(uint32_t a, uint32_t v)
{
    if (a == 0x5C)
    {
        if (v & (1u << 15)) for (TouchPad& T : g_touch) T.active = false;
        g_sens[a / 4] = v & ~(1u << 15);
        touchPins();
    }
    if (a == 0x9C) for (int k = 1; k < 15; k++) if ((v >> (15 + k)) & 1) g_touch[k].bm = 0;     // set again by the next sample
}

// every slice of a sleep: any pad of the scan list past its threshold; deep sleep with a sleep pad set (the driver does
// that when it lets RTC_PERIPH power down): only this pad, with the sleep threshold
static bool touchWake(bool deep)
{
    if (!touchTimed()) return false;
    if (!(rtcR(T_SLP) >> 27)) deep = false;
    const uint32_t map = (rtcR(T_SCAN) >> 10) & 0x7FFE, slp = rtcR(T_SLP);
    bool wake = false;
    for (int k = 1; k < 15; k++)
    {
        TouchPad& T = g_touch[k];
        if (deep ? (uint32_t)k != slp >> 27 : !((map >> k) & 1)) continue;
        const uint32_t thr = deep ? slp & 0x3FFFFF : g_sens[0x64 / 4 + k - 1] & 0x3FFFFF;
        if (!T.bm) T.bm = T.smooth = T.raw = touchRaw(k);  // the driver has just reset it: first sample
        T.past = touchRaw(k) > T.bm + thr ? T.past + 1 : 0;
        if (T.past >= 3) { if (!wake) g_touchCur = k; wake = true; }
    }
    return wake;
}

// a hold register was written
static void holdUpdate()
{
    bool changed = false;
    int fresh[S3_GPIOS], nFresh = 0;
    for (int g = 0; g < S3_GPIOS; g++)
    {
        if (!gpioExists(g)) continue;
        const bool want = g < 22 ? ((g_holdRtc >> g) & 1) || (g_holdPwc & (1u << 21)) : ((g_holdDig >> (g - 21)) & 1) || (g_holdIso & (1u << 15));
        PadHold& H = g_hold[g];
        if (want == H.on) continue;
        changed = true;
        const int b = g_gpioToBoard[g];
        const int sig = muxFn(g) == 1 ? (int)(g_gpio.outSel[g] & 0x1FF) : nativeOutSig(g);
        const bool plain = rtcMode(g) || sig == SIG_GPIO || sig < 0;
        if (want)
        {
            PadHold n = { true, padEn(g), padOut(g), gpioPull(g) };
            if (!plain)                                            // a peripheral drives the pad: its level now
            {
                if (muxFn(g) != 1) n.en = true;
                if (sig >= SIG_LEDC0 && sig < SIG_LEDC0 + LEDC_NCH) n.lv = b && g_pwm[b].duty1000 >= 50000 ? 1 : 0;
                else if (sig >= SIG_I2C0_SCL && sig <= SIG_I2C1_SDA) { n.en = false; n.pull = 1; }
                else if (sig == SIG_U0 || sig == SIG_U1 || sig == SIG_U2 || (sig >= SIG_FSPICS0 && sig <= SIG_FSPICS2) || sig == SIG_SPI3CS0 || sig == SIG_SPI3CS1
                         || sig == SIG_SPI3CS2) n.lv = 1;          // idle level
                fresh[nFresh++] = g;
                if (b && sig >= 81 && sig <= 84) pushModel(now_ns(), E32_EV_RMT, (uint16_t)b, 0, 0);
            }
            H = n;
        }
        else
        {
            const bool same = plain && H.en == (rtcMode(g) ? ((g_rtcio[0x0C / 4] >> (10 + g)) & 1) != 0 : bitOf(g_gpio.en, g));
            const int lv = H.lv;
            H.on = false;
            if (!same || (H.en && lv != padOut(g))) fresh[nFresh++] = g;
        }
        static int logged;
        if (logged < 60) { logged++; elog("GPIO%d hold %s (%s%s)", g, want ? "on" : "off", padEn(g) ? (padOut(g) ? "output 1" : "output 0") : "input",
                                          gpioPull(g) == 1 ? ", pull-up" : gpioPull(g) == 2 ? ", pull-down" : ""); }
    }
    if (!changed) return;
    for (int i = 0; i < nFresh; i++) if (!g_hold[fresh[i]].on) padSend(fresh[i]);   // released: the plain level first, then the peripherals
    onSync();
    for (int i = 0; i < nFresh; i++) if (g_hold[fresh[i]].on) padSend(fresh[i]);    // held: the peripherals let the pin go first
    gpioCheckInts();
}

// deep sleep starts: digital pads keep their hold only with gpio_deep_sleep_hold_en()
static void holdDeepSleep()
{
    const bool keepDig = ((g_holdIso >> 11) & 1) && !((g_holdIso >> 14) & 1);
    for (int g = 22; g < S3_GPIOS; g++) if (g_hold[g].on && !keepDig && !(g_holdIso & (1u << 15))) { g_hold[g].en = false; g_hold[g].pull = 0; }
    if (g_holdPwc & (1u << 20)) g_rtcio[0x0C / 4] = 0;             // PD_EN: the RTC IO part is off, its outputs too
}

#include "ulp.inc"

// sleep sources that are active now (levels and flags; UART: only edges in the sleep count)
static uint32_t sleepActive(uint32_t ena, bool deep, bool timerDue)
{
    uint32_t c = timerDue ? ena & WAKE_TIMER : 0;
    if ((ena & WAKE_EXT0) && ext0Wake()) c |= WAKE_EXT0;
    if ((ena & WAKE_EXT1) && ext1Wake()) c |= WAKE_EXT1;
    if ((ena & WAKE_TOUCH) && touchWake(deep)) c |= WAKE_TOUCH;
    if (deep) return c;
    if ((ena & WAKE_GPIO) && gpioWake()) c |= WAKE_GPIO;
    if ((ena & WAKE_BT) && g_btOn && btPending()) c |= WAKE_BT;
    return c;
}

static void runSleep()
{
    const bool deep = (rtcR(RTC_DIG_PWC) & 0x80000000u) != 0;
    uint32_t ena = rtcR(RTC_WAKEUP_STATE) >> 15;
    const int64_t start = now_ns();
    int64_t wakeNs = INT64_MAX;
    if ((ena & WAKE_TIMER) && (rtcR(RTC_SLP_TIMER1) & (1u << 16)))
    {
        const double target = (double)(((uint64_t)(rtcR(RTC_SLP_TIMER1) & 0xFFFF) << 32) | rtcR(RTC_SLP_TIMER0));
        const double left = (target - rtcTicks()) * g_rtcTickNs;
        wakeNs = start + (left > 0 ? (int64_t)left : 0);
    }
    const uint32_t rej = rtcR(RTC_REJECT_CONF);
    if (rej & (deep ? 0x80000000u : 0x40000000u))
        if (const uint32_t c = sleepActive((rej >> 12) & ena & 0x3FFFF, deep, wakeNs <= start))
        {
            rtcR(RTC_REJECT_CAUSE) = c;
            rtcR(RTC_INT_RAW) |= 2u;
            rtcIrqUpdate();
            static int shown;
            if (shown < 20) { shown++; elog("%s sleep rejected: wake-up source 0x%X is active already", deep ? "deep" : "light", c); }
            return;
        }
    const bool radioBt = !deep && (ena & WAKE_BT) && g_btOn, radioWifi = !deep && (ena & WAKE_WIFI) && g_wifi;
    int64_t beaconNs = INT64_MAX;                                  // the access point's next beacon
    if (radioWifi && wsU32(WS_AP_STATE) == 2) beaconNs = (start / 102400000 + 1) * 102400000;
    const uint32_t known = WAKE_ALL_ULP | (deep ? (WAKE_EXT0 | WAKE_EXT1 | WAKE_TIMER | WAKE_TOUCH) : (WAKE_TOUCH | WAKE_EXT0 | WAKE_EXT1 | WAKE_GPIO | WAKE_TIMER | WAKE_UART0 | WAKE_UART1 | WAKE_WIFI | WAKE_BT));
    static int logged;
    if (logged < 50)
    {
        logged++;
        elog("%s sleep: wake-up on%s%s%s%s%s%s%s%s%s%s", deep ? "deep" : "light", (ena & WAKE_WIFI & known) ? " Wi-Fi" : "", (ena & WAKE_BT & known) ? " Bluetooth" : "", (ena & WAKE_TIMER) ? " timer" : "", (ena & WAKE_EXT0) ? " ext0" : "",
             (ena & WAKE_EXT1) ? " ext1" : "", (ena & WAKE_GPIO & known) ? " GPIO" : "", (ena & WAKE_UART0 & known) ? " UART0" : "",
             (ena & WAKE_UART1 & known) ? " UART1" : "", (ena & WAKE_TOUCH) ? " touch" : "", (ena & WAKE_ALL_ULP) ? " ULP" : "");
        if ((ena & WAKE_ULP) && !(ena & WAKE_COCPU) && g_ulp.active() && !((rtcR(ULP_COCPU) >> 23) & 1))
            elog("  NOTE: a RISC-V program runs in the ULP, but the wake-up source is the one of the ULP-FSM (Arduino's esp_sleep_enable_ulp_wakeup()): only a program that sets the RISC-V's own bit (11) wakes the chip");
        if (ena & WAKE_TOUCH) elog("  touch: CTRL2 0x%08X, scan 0x%08X, sleep pad 0x%08X, pads on 0x%X", rtcR(T_CTRL2), rtcR(T_SCAN), rtcR(T_SLP), g_sens[0x5C / 4]);
        if ((ena & WAKE_TOUCH) && deep && (rtcR(T_SLP) >> 27)) elog("  touch: pad %u, %u above the benchmark %u", rtcR(T_SLP) >> 27, rtcR(T_SLP) & 0x3FFFFF, g_touch[(rtcR(T_SLP) >> 27) % 15].bm);
        if (wakeNs != INT64_MAX) elog("  timer: %.3f s (RTC tick %.1f ns, STORE1 %u)", (double)(wakeNs - start) / 1e9, g_rtcTickNs,
                                      *(const uint32_t*)(g_soc + SOC_RTCCNTL + OFS_RTC_STORE1));
        if (ena & WAKE_EXT0) elog("  ext0: GPIO%u %s", g_rtcio[0xDC / 4] >> 27, (rtcR(RTC_EXT_WAKEUP_CONF) >> 30) & 1 ? "high" : "low");
        if (ena & WAKE_EXT1) elog("  ext1: pins 0x%X, any %s", rtcR(RTC_EXT_WAKEUP1) & 0x3FFFFF, rtcR(RTC_EXT_WAKEUP_CONF) >> 31 ? "high" : "low");
        if (ena & ~known) elog("WARNING: wake-up source(s) 0x%X are not simulated%s", ena & ~known, deep ? " in deep sleep" : "");
        if (!(ena & known)) elog("WARNING: no simulated wake-up source - the chip sleeps until EN goes low or the simulation stops");
    }
    g_asleep = deep ? 2 : 1;
    g_ulp.trig = 0;
    g_uartWakeEdges[0] = g_uartWakeEdges[1] = 0;
    if (deep)
    {
        holdDeepSleep();
        resetToModel(0);                                           // the digital part is off: pins float (not the held ones) ...
        memset(g_lastPull, 0, sizeof(g_lastPull));                 // ... but the pulls stay: send them again
        memset(g_pwm, 0, sizeof(g_pwm));
        memset(g_busPinsSent, 0, sizeof(g_busPinsSent));
        memset(g_inLevel, -1, sizeof(g_inLevel));
        for (TouchPad& T : g_touch) T.on = false;                  // ... and touch pads stay on
        touchPins();
        if (g_btOn) btReset();                                     // the radio is off now: peers see a connection timeout
    }
    uint32_t cause = 0;
    HANDLE h[2] = { g_grantEvt, g_parent };
    const uint32_t stConf = deep ? 0 : systimerStop();
    if (!deep) { gptSleep(true); mcSleep(true); }
    for (int slices = 0; ; slices++)
    {
        const int64_t now = now_ns();
        e32_store64(&g_sh->reachedNs, now);
        SetEvent(g_reachedEvt);
        int64_t grant;
        for (;;)
        {
            if (g_sh->quit) quitNow();
            grant = e32_load64(&g_sh->grantNs);
            if (grant > now) break;
            if (WaitForMultipleObjects(2, h, FALSE, 200) == WAIT_OBJECT_0 + 1) quitNow();
        }
        applyInputs();
        if (g_btOn) btSlice(now, !radioBt);
        if (g_nowOn && nowSlice(!radioWifi)) cause |= WAKE_WIFI;
        if (g_enHeld) break;                                       // EN low ends the sleep: a normal reset follows
        updatePulls();
        if (now >= wakeNs) cause |= WAKE_TIMER;
        if (now >= beaconNs) cause |= WAKE_WIFI;
        if (radioBt && btPending()) cause |= WAKE_BT;
        const bool settled = !deep || slices >= 6;                 // deep: the pins settle first
        if ((ena & WAKE_EXT0) && settled && ext0Wake()) cause |= WAKE_EXT0;
        if ((ena & WAKE_EXT1) && settled && ext1Wake()) cause |= WAKE_EXT1;
        if ((ena & WAKE_TOUCH) && settled && touchWake(deep)) cause |= WAKE_TOUCH;
        if (!deep && (ena & WAKE_GPIO) && gpioWake()) cause |= WAKE_GPIO;
        if (!deep && (ena & WAKE_UART0) && uartWake(0)) cause |= WAKE_UART0;
        if (!deep && (ena & WAKE_UART1) && uartWake(1)) cause |= WAKE_UART1;
        ena = rtcR(RTC_WAKEUP_STATE) >> 15;                         // (the ULP may change it during the sleep)
        cause |= g_ulp.trig & ena;
        if (cause) break;
        int64_t next = now + g_sliceNs;
        if (next > grant) next = grant;
        if (next > wakeNs) next = wakeNs;
        if (next > beaconNs) next = beaconNs;
        g_ulp.pins();
        ulpSleepUntil(next, ena);
    }
    g_asleep = 0;
    g_ulp.arm();
    if (!deep) { systimerResume(stConf); gptSleep(false); mcSleep(false); }
    if (g_enHeld) return;                                          // the reset is already requested
    rtcR(RTC_WAKEUP_CAUSE) = cause;
    static int wakes;
    if (wakes < 50)
    {
        wakes++;
        elog("%s sleep over after %.3f s:%s%s%s%s%s%s%s%s%s%s", deep ? "deep" : "light", (double)(now_ns() - start) / 1e9, (cause & WAKE_WIFI) ? " Wi-Fi" : "", (cause & WAKE_BT) ? " Bluetooth" : "", (cause & WAKE_TIMER) ? " timer" : "",
             (cause & WAKE_EXT0) ? " ext0" : "", (cause & WAKE_EXT1) ? " ext1" : "", (cause & WAKE_GPIO) ? " GPIO" : "",
             (cause & WAKE_UART0) ? " UART0" : "", (cause & WAKE_UART1) ? " UART1" : "", (cause & WAKE_TOUCH) ? " touch" : "", (cause & WAKE_ALL_ULP) ? " ULP" : "");
    }
    if (!deep) { rtcR(RTC_INT_RAW) |= 1u; rtcIrqUpdate(); g_adcDigi.skip(); return; }
    g_deepWake = true;
    uint32_t* reason = (uint32_t*)(g_soc + SOC_RTCCNTL + OFS_RTC_REASON);
    reason[0] = reason[1] = 5;                                     // DEEPSLEEP_RESET
    q_reset_request(SHUTDOWN_CAUSE_GUEST_RESET_);
}

static const QemuMemoryRegionOps* rtcQemuOps(void** opaque)
{
    const uint8_t* mr = g_soc + SOC_RTCCNTL + OFS_RTC_IOMEM;
    *opaque = *(void* const*)(mr + 0x58);
    return *(const QemuMemoryRegionOps* const*)(mr + 0x50);
}

static uint32_t* holdReg(uint32_t a)
{
    return a == RTC_PWC ? &g_holdPwc : a == RTC_DIG_ISO ? &g_holdIso : a == RTC_PAD_HOLD ? &g_holdRtc : a == RTC_DIG_PAD_HOLD ? &g_holdDig : nullptr;
}

static bool rtcOwn(uint32_t a)
{
    return (a >= RTC_SLP_TIMER0 && a <= RTC_STATE0) || (a >= RTC_WAKEUP_STATE && a <= RTC_INT_CLR) || a == RTC_EXT_WAKEUP_CONF
        || a == RTC_REJECT_CONF || a == RTC_DIG_PWC || a == RTC_EXT_WAKEUP1 || a == RTC_EXT_WAKEUP1_STATUS || a == RTC_REJECT_CAUSE
        || a == RTC_WAKEUP_CAUSE || holdReg(a) || a == RTC_INT_ENA_W1TS || a == RTC_INT_ENA_W1TC
        || ulpOwn(a) || (a >= 0x108 && a <= 0x124 && a != 0x120) || a == 0x14C || a == 0x150;                    // touch
}

// SW stall: OPTIONS0 0x00 (C0: PRO bits 2-3, APP 0-1) and SW_CPU_STALL 0xBC (C1: PRO 26-31, APP 20-25) together 0x86
static void swStall()
{
    void* op; const QemuMemoryRegionOps* ops = rtcQemuOps(&op);
    const uint32_t c0 = (uint32_t)ops->read(op, 0x00, 4), c1 = (uint32_t)ops->read(op, 0xBC, 4);
    g_stallSw[0] = ((((c1 >> 26) & 0x3F) << 2) | ((c0 >> 2) & 3)) == 0x86;
    g_stallSw[1] = ((((c1 >> 20) & 0x3F) << 2) | (c0 & 3)) == 0x86;
    stallUpdate();
}

static uint64_t rtc_read(void*, uint64_t addr, unsigned)
{
    const uint32_t a = (uint32_t)addr & ~3u;
    if (a == 0x120) return g_otg.phyConf;                             // USB_CONF: who owns the USB PHY
    if (a == ULP_LPST) return g_ulp.lowPowerState();
    if (!rtcOwn(a)) { void* op; const QemuMemoryRegionOps* ops = rtcQemuOps(&op); return ops->read(op, a, 4); }
    if (const uint32_t* h = holdReg(a)) return *h;
    if (a == RTC_INT_ST) return rtcR(RTC_INT_RAW) & rtcR(RTC_INT_ENA);
    if (a == RTC_STATE0) return rtcR(a) & ~0x80000003u;
    if (a == RTC_INT_ENA_W1TS || a == RTC_INT_ENA_W1TC) return 0;
    return rtcR(a);
}

static void rtc_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    const uint32_t a = (uint32_t)addr & ~3u, v = (uint32_t)data;
    if (a == 0x120) { g_otg.phyConf = v; g_otg.checkAttach(); return; }
    if (!rtcOwn(a)) { void* op; const QemuMemoryRegionOps* ops = rtcQemuOps(&op); ops->write(op, a, v, 4); if (a == 0x00 || a == 0xBC) swStall(); return; }
    if (uint32_t* h = holdReg(a)) { *h = a == RTC_DIG_ISO ? v & ~(1u << 10) : v; holdUpdate(); return; }
    if (g_rtcLog && a >= 0x108 && a <= 0x124) elog("touch RTC 0x%X = 0x%08X (was 0x%08X) at %.6f s, PC %08X", a, v, rtcR(a), now_ns() / 1e9, *(const uint32_t*)(g_soc + SOC_CPU + CPU_ENV_PC));
    if (ulpOwn(a)) { g_ulp.rtcWritten(a, v); return; }
    switch (a)
    {
    case RTC_TIME_UPDATE:
        if (v & 0x80000000u)
        {
            uint64_t t = (uint64_t)rtcTicks();
            rtcR(RTC_TIME_LOW) = (uint32_t)t;
            rtcR(RTC_TIME_HIGH) = (uint32_t)(t >> 32) & 0xFFFF;
            static int dbg; if (g_rtcLog && dbg++ < 40) elog("RTC time read: %llu ticks at %.6f s, PC %08X", t, now_ns() / 1e9, *(const uint32_t*)(g_soc + SOC_CPU + CPU_ENV_PC));
        }
        return;
    case RTC_TIME_LOW: case RTC_TIME_HIGH: case RTC_INT_RAW: case RTC_INT_ST: case RTC_WAKEUP_CAUSE: case RTC_REJECT_CAUSE:
    case RTC_EXT_WAKEUP1_STATUS: return;
    case RTC_INT_CLR: rtcR(RTC_INT_RAW) &= ~v; rtcIrqUpdate(); return;
    case RTC_INT_ENA: rtcR(a) = v; rtcIrqUpdate(); return;
    case RTC_INT_ENA_W1TS: rtcR(RTC_INT_ENA) |= v; rtcIrqUpdate(); return;
    case RTC_INT_ENA_W1TC: rtcR(RTC_INT_ENA) &= ~v; rtcIrqUpdate(); return;
    case T_CTRL2: { const uint32_t old = rtcR(a); rtcR(a) = v; touchControl(old, v); return; }
    case RTC_EXT_WAKEUP1:
        if (v & (1u << 22)) rtcR(RTC_EXT_WAKEUP1_STATUS) = 0;     // STATUS_CLR
        rtcR(a) = v & ~(1u << 22);
        return;
    case RTC_STATE0:
        rtcR(a) = v & ~0x80000003u;
        if (v & 2) rtcR(RTC_REJECT_CAUSE) = 0;                       // SLP_REJECT_CAUSE_CLR
        if (v & 1) g_ulp.toCpu(1u << 13, WAKE_COCPU);                 // SW_CPU_INT: ulp_riscv_wakeup_main_processor()
        if ((v & 0x80000000u) && !g_ulp.exec) runSleep();
        return;
    default:
        if ((a == RTC_SLP_TIMER0 || a == RTC_SLP_TIMER1) && g_rtcLog) elog("RTC 0x%X = 0x%X at %.6f s", a, v, now_ns() / 1e9);
        rtcR(a) = v; return;
    }
}

// RTC IO (0x60008400): stored registers; RTC_GPIO_IN (0x24) gives the pad levels of GPIO0-21 (bits 10-31).
static uint64_t rtcio_read(void*, uint64_t addr, unsigned)
{
    const uint32_t a = (uint32_t)addr & 0x1FC;
    if (a == 0x24)
    {
        uint32_t in = 0;
        for (int g = 0; g < 22; g++) if (padLevel(g)) in |= 1u << (10 + g);
        return in;
    }
    if (a == 0x1FC) return 0x2101150;                                // DATE
    return g_rtcio[a / 4];
}

static void rtcio_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    const uint32_t a = (uint32_t)addr & 0x1FC, v = (uint32_t)data;
    bool en[22], mode[22]; int lv[22];
    for (int g = 0; g < 22; g++) { mode[g] = rtcMode(g); en[g] = padEn(g); lv[g] = padOut(g); }
    switch (a)
    {
    case 0x04: g_rtcio[0] |= v; break;                               // OUT W1TS / W1TC
    case 0x08: g_rtcio[0] &= ~v; break;
    case 0x10: g_rtcio[0x0C / 4] |= v; break;                        // ENABLE W1TS / W1TC
    case 0x14: g_rtcio[0x0C / 4] &= ~v; break;
    case 0x1C: g_rtcio[0x18 / 4] |= v; break;                        // STATUS W1TS / W1TC
    case 0x20: g_rtcio[0x18 / 4] &= ~v; break;
    case 0x24: break;
    default: g_rtcio[a / 4] = v; break;
    }
    bool any = false, sync = false;
    for (int g = 0; g < 22; g++)                                     // outputs of pads in RTC mode
    {
        if (mode[g] != rtcMode(g)) sync = true;
        if (g_hold[g].on || (!mode[g] && !rtcMode(g)) || (en[g] == padEn(g) && (!en[g] || lv[g] == padOut(g)))) continue;
        padSend(g);
        any = true;
    }
    if (sync || a == 0xE4 || (a >= 0x84 && a <= 0x90)) onSync();      // (0xE4, function 3: the pins of RTC I2C)
    if (any) gpioCheckInts();
    g_ulp.pins();
    g_ulp.irqEval();
}

// TIMG0 RTC calibration (RTCCALICFG 0x6001F068, CFG1 0x6C, CFG2 0x80). QEMU's gave a slow clock of 2 MHz at boot
// and 136 kHz in the light sleep's new calibration: the IDF mixed both, the first light sleep was 18 ms short.
// Here the counted XTAL (40 MHz) cycles for "max" cycles of the clock chosen by CLK_SEL (bits 13-14): 0 = the RTC
// slow clock (RC_SLOW 136 kHz, or RC_FAST / 256 when QEMU's RTC_CNTL selects it), 1 = RC_FAST / 256 (68.4 kHz),
// 2 = 32 kHz crystal: none on the board, the calibration times out. Ready at once (bit 15).
enum { TIMG0_ADDR = 0x6001F000, OFS_RTC_SLOWCLK = 0x490 };
static uint32_t g_caliCfg = 0, g_caliCfg2 = 0, g_caliValue = 0;
static uint64_t cali_read(void* opaque, uint64_t addr, unsigned)
{
    if (opaque) return g_caliCfg2;                                   // CFG2: bit 0 timeout
    return addr == 0 ? g_caliCfg : (g_caliValue << 7) | 1;
}
static void cali_write(void* opaque, uint64_t addr, uint64_t data, unsigned)
{
    const uint32_t v = (uint32_t)data;
    if (opaque) { g_caliCfg2 = (g_caliCfg2 & 1) | (v & ~1u); if (v & (0xFu << 3)) g_caliCfg2 &= ~1u; return; }
    if (addr != 0) return;
    const bool start = (v & 0x80000000u) && !(g_caliCfg & 0x80000000u);
    g_caliCfg = v & ~(1u << 15);
    if (!(v & 0x80000000u)) return;
    if (!start) { g_caliCfg |= (g_caliValue || !(g_caliCfg2 & 1)) ? (1u << 15) : 0; return; }
    const int sel = (int)((v >> 13) & 3);
    double hz = 136000.0;
    if (sel == 1 || (sel == 0 && *(const uint32_t*)(g_soc + SOC_RTCCNTL + OFS_RTC_SLOWCLK) == 2)) hz = 17500000.0 / 256;
    if (sel == 2 || (sel == 0 && *(const uint32_t*)(g_soc + SOC_RTCCNTL + OFS_RTC_SLOWCLK) == 1))
    {
        g_caliValue = 0;
        g_caliCfg2 |= 1;                                             // no 32 kHz crystal: timeout
        return;
    }
    g_caliValue = (uint32_t)((double)((v >> 16) & 0x7FFF) * 40e6 / hz + 0.5);
    g_caliCfg2 &= ~1u;
    g_caliCfg |= 1u << 15;
}

// SYSTEM_RTC_FASTMEM_CONFIG / CRC (0x600C0050 / 54): CRC of the RTC memory in hardware. Always "finished" (bit 31), no real
// value: the S3's ROM and IDF check a wake stub with a CRC in software.
static uint32_t g_fastmemConf = 0;
static uint64_t fastmem_read(void*, uint64_t addr, unsigned)
{
    static uint32_t crc = 0x5A000001;
    return (addr & 4) ? ++crc : (g_fastmemConf | 0x80000000u);
}
static void fastmem_write(void*, uint64_t addr, uint64_t data, unsigned) { if (!(addr & 4)) g_fastmemConf = (uint32_t)data; }

// from onSystemReset
static void rtcOnReset()
{
    g_stStopped = 0;
    g_stStart[0] = g_stStart[1] = -1; g_stTarget[0] = g_stTarget[1] = 0;
    if (g_deepWake) g_deepWake = false;                            // RTC registers and RTC IO stay over a deep sleep
    else
    {
        // only EN stops the ULP: over esp_restart() it runs on with its registers and pins
        const uint32_t ulp[4] = { rtcR(ULP_TIMER), rtcR(ULP_CTRL), rtcR(ULP_COCPU), rtcR(ULP_TIMER1) };
        memset(g_rtc, 0, sizeof(g_rtc));
        rtcR(ULP_TIMER) = ulp[0]; rtcR(ULP_CTRL) = ulp[1]; rtcR(ULP_COCPU) = ulp[2]; rtcR(ULP_TIMER1) = ulp[3];
        if (g_enHeld) g_ulp.reset();
        if (!g_ulp.active()) memset(g_rtcio, 0, sizeof(g_rtcio));
        if (g_enHeld)                                              // EN: POWERON, like a real chip
        {
            uint32_t* reason = (uint32_t*)(g_soc + SOC_RTCCNTL + OFS_RTC_REASON);
            reason[0] = reason[1] = 1;
            g_holdPwc = g_holdRtc = g_holdDig = 0;                 // ... and only EN ends the pad holds
            g_holdIso = DIG_ISO_RESET;
            memset(g_hold, 0, sizeof(g_hold));
        }
    }
    rtcR(RTC_INT_RAW) = 0;
    rtcIrqUpdate();
    touchReset();
}

static void sleepInstall()
{
    void* op;
    if (!rtcQemuOps(&op) || op != (void*)(g_soc + SOC_RTCCNTL)) fail("QEMU machine layout differs from this engine's offsets (RTC_CNTL)");
    systimerInstall();
    g_rtcIrq = irqOf(ETS_RTC_CORE_INTR_SOURCE);
    memset(&g_touchTimer, 0, sizeof(g_touchTimer));
    q_timer_init_full(&g_touchTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, touchTimerCb, nullptr);
    installBlock("etree.rtc", RTC_ADDR, RTC_SIZE, rtc_read, rtc_write, nullptr);
    installBlock("etree.rtcio", RTCIO_ADDR, 0x200, rtcio_read, rtcio_write, nullptr);
    installBlock("etree.fastmem", 0x600C0050ull, 8, fastmem_read, fastmem_write, nullptr);
    installBlock("etree.cali", TIMG0_ADDR + 0x68, 8, cali_read, cali_write, nullptr);
    installBlock("etree.cali2", TIMG0_ADDR + 0x80, 4, cali_read, cali_write, (void*)1);
}

// ---------------------------------------------------------------------------
//  USB Serial/JTAG registers (0x60038000, IO19 = D-, IO20 = D+). QEMU's S3 machine has a
//  device here (the C3's); this block covers it. The serial port (endpoint 1) as the
//  firmware sees it (copy of the C3 engine's code, same register layout):
//  - No USB host (default): there are no start-of-frame packets (the IDF's "is connected"
//    = SOF raw bit) and a packet given to the port is never taken: the FIFO stays full.
//    Nothing is sent to the model.
//  - --usb-host (the DevKitC-1's "USB" connector is on IO19 / IO20): a host with an open
//    terminal takes every packet after USB_PACKET_NS. Bytes use the UART events with port 3.
//    --usb-baud <n>: the host takes a packet only when a terminal at n baud has shown it, so a
//    sketch that prints without a pause waits as on a UART (at most USB_WAIT_MAX_NS: the Arduino
//    core gives up after 100 ms).
//  The IDF copies its boot log to this port in every sketch, so bytes do not mean that
//  the sketch uses USB; its interrupt enable does -> E32_EV_USB tells the model once.
//  Not simulated: JTAG, the signals on D+ / D-, the SOF interrupt (only its raw bit).
//  Arduino's "USB Mode: USB-OTG (TinyUSB)": usbotg.inc; while the OTG core owns the PHY this port has no host.
// ---------------------------------------------------------------------------
enum { USBSJ_ADDR = 0x60038000, ETS_USB_SERIAL_JTAG_SOURCE = 96, USB_PACKET_NS = 60000, USB_FIFO = 64 };
enum { USB_INT_SOF = 1 << 1, USB_INT_OUT_RECV = 1 << 2, USB_INT_IN_EMPTY = 1 << 3, USB_INT_IN_TOKEN = 1 << 8 };
// An open terminal polls endpoint 1 all the time: raw bit 8. Arduino core 4 takes that as "the serial monitor is open"
// (at least every 20 ms, for 100 ms). A real PC polls faster; every 2 ms and only when the interrupt is enabled is enough.
enum { USB_TOKEN_NS = 2000000 };
static const uint32_t USB_CONF0_RESET = (1u << 14) | (1u << 9);      // pads on, D+ pull-up
static bool usbSjHost() { return g_usbHost && !g_otg.owns(); }
static const int64_t        USB_WAIT_MAX_NS = 20000000;
static bool                 g_usbUsed = false;       // E32_EV_USB sent since the last reset
static uint32_t             g_usb[0x100 / 4];        // plain read / write registers
static uint32_t             g_usbRaw, g_usbEna;
static std::vector<uint8_t> g_usbTx;                 // bytes written since the last packet
static bool                 g_usbTxBusy = false;     // packet waits for the host
static std::deque<uint8_t>  g_usbRx;                 // from the host, not yet in the FIFO
static std::deque<uint8_t>  g_usbRxFifo;             // packet the firmware reads now
static int64_t              g_usbSofClr = 0;         // frame number (ms) of the last SOF clear
static void*                g_usbIrq = nullptr;
static QemuTimerStorage     g_usbTimer, g_usbTokTimer;
static bool                 g_usbTokOn = false;      // g_usbTokTimer runs

static bool usbPullUp()
{
    uint32_t c = g_usb[0x18 / 4];
    if (!(c & (1u << 14))) return false;             // pads given back to the GPIOs
    return !(c & (1u << 8)) || (c & (1u << 9));      // override off: the hardware pulls D+ up
}

static void usbIrqUpdate() { if (g_usbIrq) setSrcIrq(g_usbIrq, (g_usbRaw & g_usbEna) ? 1 : 0); }

static void usbTokenArm()
{
    if (g_usbTokOn || !(g_usbEna & USB_INT_IN_TOKEN) || (g_usbRaw & USB_INT_IN_TOKEN) || !usbSjHost()) return;
    g_usbTokOn = true;
    q_timer_mod_ns(&g_usbTokTimer, now_ns() + USB_TOKEN_NS);
}

static void usbTokenCb(void*)
{
    g_usbTokOn = false;
    if (!(g_usbEna & USB_INT_IN_TOKEN) || !usbSjHost()) return;
    g_usbRaw |= USB_INT_IN_TOKEN;
    usbIrqUpdate();
}

static void usbSend()                                // WR_DONE or FIFO full: the packet waits for the host
{
    if (g_usbTxBusy) return;
    g_usbTxBusy = true;
    if (!usbSjHost()) return;
    int64_t wait = g_usbBaud > 0 ? (int64_t)g_usbTx.size() * 10 * 1000000000LL / g_usbBaud : 0;
    if (wait > USB_WAIT_MAX_NS) wait = USB_WAIT_MAX_NS;
    q_timer_mod_ns(&g_usbTimer, now_ns() + (wait > USB_PACKET_NS ? wait : USB_PACKET_NS));
}

static void usbTimerCb(void*)                        // the host took the packet
{
    if (!g_usbTxBusy) return;
    for (uint8_t b : g_usbTx) toModel(E32_EV_UART_TX, USB_PORT, b);
    g_usbTx.clear();
    g_usbTxBusy = false;
    g_usbRaw |= USB_INT_IN_EMPTY;
    usbIrqUpdate();
}

static void usbRxNext()                              // next packet from the host when the FIFO is free
{
    if (!g_usbRxFifo.empty() || g_usbRx.empty()) return;
    while (!g_usbRx.empty() && g_usbRxFifo.size() < USB_FIFO) { g_usbRxFifo.push_back(g_usbRx.front()); g_usbRx.pop_front(); }
    g_usbRaw |= USB_INT_OUT_RECV;
    usbIrqUpdate();
}

static void usbReceive(uint8_t b) { if (g_otg.owns()) g_otg.type(b); else if (g_usbHost) g_usbRx.push_back(b); }

static uint64_t usb_read(void*, uint64_t addr, unsigned)
{
    uint32_t a = (uint32_t)addr & 0xFC;
    int64_t ms = now_ns() / 1000000;
    uint32_t sof = usbSjHost() && ms != g_usbSofClr ? USB_INT_SOF : 0;
    switch (a)
    {
    case 0x00:                                       // EP1: next received byte
    {
        if (g_usbRxFifo.empty()) return 0;
        uint8_t b = g_usbRxFifo.front();
        g_usbRxFifo.pop_front();
        usbRxNext();
        return b;
    }
    case 0x04: return (!g_usbTxBusy ? 2u : 0u) | (!g_usbRxFifo.empty() ? 4u : 0u);
    case 0x08: return g_usbRaw | sof;
    case 0x0C: return g_usbRaw & g_usbEna;
    case 0x10: return g_usbEna;
    case 0x14: return 0;
    case 0x20: return 0x44;                          // JTAG FIFOs empty
    case 0x24: return usbSjHost() ? (uint32_t)(ms & 0x7FF) : 0;
    default:   return g_usb[a / 4];
    }
}

static void usb_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    uint32_t a = (uint32_t)addr & 0xFC, v = (uint32_t)data;
    switch (a)
    {
    case 0x00:
        if (g_usbTxBusy) break;                      // FIFO not free: lost, as on the chip
        g_usbTx.push_back((uint8_t)v);
        if (g_usbTx.size() >= USB_FIFO) usbSend();
        break;
    case 0x04: if (v & 1) usbSend(); break;          // WR_DONE (an empty packet too)
    case 0x10:
        g_usbEna = v & 0xFFF;
        if ((g_usbEna & USB_INT_OUT_RECV) && !g_usbUsed)
        {
            g_usbUsed = true;
            toModel(E32_EV_USB, 0, 1);
            elog("the sketch uses USB Serial (IO19 / IO20)%s", g_usbHost ? "" : ", no USB host: the text is lost");
        }
        usbIrqUpdate();
        usbTokenArm();
        break;
    case 0x14:
        g_usbRaw &= ~v;
        if (v & USB_INT_SOF) g_usbSofClr = now_ns() / 1000000;
        usbIrqUpdate();
        usbTokenArm();
        break;
    case 0x08: case 0x0C: case 0x20: case 0x24: break;
    default: g_usb[a / 4] = v; break;
    }
}

static void usbReset()
{
    memset(g_usb, 0, sizeof(g_usb));
    g_usb[0x18 / 4] = USB_CONF0_RESET;
    g_usb[0x48 / 4] = 2;                             // MEM_CONF: clock on
    g_usbRaw = USB_INT_IN_EMPTY;
    g_usbEna = 0;
    g_usbTx.clear();
    g_usbRx.clear();
    g_usbRxFifo.clear();
    g_usbTxBusy = false;
    usbIrqUpdate();
}

static void usbInstall()
{
    memset(&g_usbTimer, 0, sizeof(g_usbTimer));
    q_timer_init_full(&g_usbTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, usbTimerCb, nullptr);
    memset(&g_usbTokTimer, 0, sizeof(g_usbTokTimer));
    q_timer_init_full(&g_usbTokTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, usbTokenCb, nullptr);
    g_usbIrq = irqOf(ETS_USB_SERIAL_JTAG_SOURCE);
    usbReset();
    installBlock("etree.usbserial", USBSJ_ADDR, 0x100, usb_read, usb_write, nullptr);
}

static void onSystemReset(void*)
{
    systimerZero();
    rtcOnReset();
    { void* op; const QemuMemoryRegionOps* ops = rtcQemuOps(&op); ops->write(op, 0xBC, 0, 4); }   // no core stalled after a reset
    g_stallSw[0] = g_stallSw[1] = false;
    stallCpus(g_enHeld);
    gpioReset();
    iomuxReset();
    ledcReset();
    if (!g_ulp.active()) memset(g_sens, 0, sizeof(g_sens));       // (the ULP goes on with its ADC settings)
    gptReset();
    i2cReset();
    spiReset();
    for (I2sUnit& U : g_i2s) U.i2sReset();
    if (g_sdOn) g_sd.reset();
    g_adcDigi.reset();
    g_lcdcam.reset();
    g_periphRst1 = 0;
    psramReset();
    g_periphRst0 = 0;
    pcntReset();
    mcpwmReset();
    rmtReset();                                       // (the model releases RMT pins and edge watches itself)
    usbReset();
    g_otg.chipReset();
    g_usbUsed = false;
    tsfReset();
    wifiReset();
    if (g_canOk) canReset();                          // ... and the CAN pins
    if (g_btOn) btReset();                            // Bluetooth: the peers see a connection timeout
    g_cpuPerConf = g_cpuPerConfReset;
    g_sysclk = SYSCLK_RESET;
    g_apbNs80 = 1000;
    for (uint32_t& c : g_uartClkConf) c = UART_CLK_CONF_RESET;
    memset(g_lastPull, 0, sizeof(g_lastPull));        // the model forgets its pulls on reset too
    memset(g_busPinsSent, 0, sizeof(g_busPinsSent));  // ... and its bus pins
    if (g_enHeld)
    {
        if (g_heldAnnounced) return;            // held (EN low): say it once
        g_heldAnnounced = true;
        resetToModel(0);
    }
    else
    {
        g_heldAnnounced = false;
        resetToModel(1);
        elog("chip reset");
    }
}

// ===========================================================================
//  Lockstep
// ===========================================================================
static void applyInputs()   // main loop thread (holds the big lock)
{
    E32Event e;
    uint8_t rx[3][256];
    int rxn[3] = { 0, 0, 0 };
    bool pins = false;
    while (e32_pop(&g_sh->toEngine, e))
    {
        switch (e.type)
        {
        case E32_EV_PIN_IN:
            if (e.a > 0 && e.a < E32LINK_MAX_PINS) { g_inLevel[e.a] = e.b ? 1 : 0; pins = true; }
            break;
        case E32_EV_UART_RX:
            if (e.a == USB_PORT) { if (!g_asleep) usbReceive((uint8_t)e.b); }
            else if (e.a < 2 && g_asleep) { if (g_asleep == 1) uartSleepByte((int)e.a, (uint8_t)e.b); }
            else if (e.a < 3 && g_asleep) {}
            else if (e.a < 3)
            {
                static int logged[3];
                if (logged[e.a] < 20) { logged[e.a]++; elog("UART%u RX byte 0x%02X -> QEMU", e.a, e.b & 0xFF); }
                rx[e.a][rxn[e.a]++] = (uint8_t)e.b;
                if (rxn[e.a] == 256) { q_uart_receive(g_soc + SOC_UART + UART_SIZE * e.a, rx[e.a], 256); rxn[e.a] = 0; }
            }
            break;
        case E32_EV_ADC:
            if (e.a < ADC_NCH) g_adcRaw[e.a] = (uint16_t)std::min<uint32_t>(e.b, 4095);
            break;
        case E32_EV_CAN_RX:
            canReceive(e);
            break;
        case E32_EV_CAN_DONE:
            canDone(e);
            break;
        case E32_EV_TOUCH_V:
            if (e.a > 0 && e.a < E32LINK_MAX_PINS && g_pinmap[e.a] > 0 && g_pinmap[e.a] < 15) g_touch[g_pinmap[e.a]].ratio = e.b > 1000 ? 1000 : (int)e.b;
            break;
        case E32_EV_LCD_RDPIN:
            for (int k = 0; k < 8; k++) g_lcdRdData[k] = (uint8_t)((k < 4 ? e.b : e.c) >> (8 * (k & 3)));
            g_lcdRdPin = e.a < E32LINK_MAX_PINS ? e.a : 0;
            break;
        case E32_EV_TEMP: g_tempC100 = (int32_t)e.b < -4000 ? -4000 : (int32_t)e.b > 12500 ? 12500 : (int32_t)e.b; break;
        case E32_EV_SD_DONE: if (g_sdOn) g_sd.result(e); break;
        case E32_EV_I2CS: i2csEvent((int)e.a, e.b); break;
        case E32_EV_SPIS: if (e.a < 2) spisEvent((int)e.a, e.b, e.c); break;
        case E32_EV_I2S_RX: if (e.a < 4) g_i2s[e.a >> 1].i2sRxFrame((int)e.a & 1, e.b, e.c); break;
        case E32_EV_CAM_DATA: case E32_EV_CAM_SYNC: g_lcdcam.camEvent(e); break;
        case E32_EV_EDGE:
            if (e.a > 0 && e.a < E32LINK_MAX_PINS) { const int lv = e.b ? 1 : 0; rmtRxEdge((int)e.a, lv, e.ns); pcntEdge((int)e.a, lv, e.ns); mcpwmEdge((int)e.a, lv, e.ns); }
            break;
        case E32_EV_EN:
            // EN low: one reset, then the CPUs stay stopped (RunStall, see onSystemReset).
            // EN high: one last reset, then it boots.
            if (!e.b && !g_enHeld) { g_enHeld = true; q_reset_request(SHUTDOWN_CAUSE_GUEST_RESET_); elog("EN low: held in reset"); }
            else if (e.b && g_enHeld) { g_enHeld = false; q_reset_request(SHUTDOWN_CAUSE_GUEST_RESET_); elog("EN high: booting"); }
            break;
        default:
            break;
        }
    }
    for (int u = 0; u < 3; u++)
        if (rxn[u]) q_uart_receive(g_soc + SOC_UART + UART_SIZE * u, rx[u], rxn[u]);
    usbRxNext();
    g_otg.slice();
    if (pins) gpioCheckInts();
    if (pins && !g_asleep && !g_enHeld) g_ulp.pins();
    if (g_sdOn && g_sd.data) g_sd.progress();                // SD data of this slice
}

static void lockstep_cb(void*)
{
    int64_t now = now_ns();
    if (!g_enHeld) { mcRun(0, now); mcRun(1, now); }
    if (!g_enHeld) for (I2sUnit& U : g_i2s) U.updateI2s();   // the frames up to now, before the model hears how far we are

    if (!g_enHeld) g_lcdcam.slice();

    // tell the model how far we are
    e32_store64(&g_sh->reachedNs, now);
    SetEvent(g_reachedEvt);

    // wait until the model lets us go further
    HANDLE h[2] = { g_grantEvt, g_parent };
    int64_t grant;
    for (;;)
    {
        if (g_sh->quit) quitNow();
        grant = e32_load64(&g_sh->grantNs);
        if (grant > now) break;
        DWORD w = WaitForMultipleObjects(2, h, FALSE, 200);
        if (w == WAIT_OBJECT_0 + 1) quitNow();   // the simulator process is gone
    }

    applyInputs();
    if (!g_enHeld) g_adcDigi.run();                          // samples of this slice: needs the voltages at its end
    static int64_t pcEvery = -1, pcNext = 0;   // debugging: ETREE_PCLOG=<ms> logs both CPUs' PC
    if (pcEvery < 0) { const char* v = getenv("ETREE_PCLOG"); pcEvery = v ? (int64_t)(atof(v) * 1e6) : 0; }
    if (pcEvery > 0 && now >= pcNext)
    {
        pcNext = now + pcEvery;
        elog("PC %08X %08X", *(const uint32_t*)(g_soc + SOC_CPU + CPU_ENV_PC), *(const uint32_t*)(g_soc + SOC_CPU + CPU_SIZE + CPU_ENV_PC));
    }
    if (!g_enHeld) { updatePulls(); updateRouting(); uartBaud(0); ledcRun(now); updatePwm(); updateRmtRx(); touchPins(true); updatePcnt(); updateMcpwm(); updateCan(); updateWifiForward(); if (g_btOn) btSlice(now, false); }
    if (g_nowOn) nowSlice(g_enHeld);
    if (g_wifi && !g_enHeld) wpaTick(now);

    // next stop: the grant, but never more than one slice at a time, so input
    // from the simulator is seen at least once per slice
    int64_t next = now + g_sliceNs;
    if (next > grant) next = grant;
    q_timer_mod_ns(&g_timer, next);
}

// ---------------------------------------------------------------------------
//  flash image: copy to a temp file padded to 2/4/8/16 MB
// ---------------------------------------------------------------------------
// The wrong file is a common mistake: say what it is and what to do. img = the file, padded to >= 2 MB.
// Image header: byte 0 = 0xE9, bytes 12-13 = chip ID. A merged S3 image has the 2nd-stage bootloader at 0x0
// (ESP32 and ESP32-S2: 0x1000, ESP32-P4 and C5: 0x2000) and the partition table (AA 50) at 0x8000.
static const char* chipName(unsigned id)
{
    switch (id)
    {
    case 0: return "ESP32";        case 2: return "ESP32-S2";  case 5: return "ESP32-C3";   case 9: return "ESP32-S3";
    case 12: return "ESP32-C2";    case 13: return "ESP32-C6"; case 16: return "ESP32-H2";  case 18: return "ESP32-P4";
    case 20: return "ESP32-C61";   case 23: return "ESP32-C5";
    }
    return "another chip";
}

static void checkFirmware(const std::vector<uint8_t>& img, size_t len, const std::string& src)
{
    const std::string name = src.substr(src.find_last_of("\\/") + 1);
    static const char EXPORT[] = "In Arduino IDE use Sketch -> Export Compiled Binary and take the *.merged.bin file";
    auto magic = [&](size_t ofs, std::initializer_list<uint8_t> m) { return std::equal(m.begin(), m.end(), img.begin() + ofs); };

    size_t boot = img[0] == 0xE9 ? 0 : magic(0, { 0xFF, 0xFF, 0xFF, 0xFF }) ? (img[0x1000] == 0xE9 ? 0x1000 : img[0x2000] == 0xE9 ? 0x2000 : SIZE_MAX) : SIZE_MAX;
    if (boot == SIZE_MAX)
    {
        const char* what = magic(0, { 0x7F, 'E', 'L', 'F' }) ? "an .elf file" : img[0] == ':' ? "a .hex file"
                         : magic(0, { 0xAA, 0x50 }) ? "only the partition table" : "not ESP32-S3 firmware";
        fail("Wrong file: \"%s\" is %s. %s", name.c_str(), what, EXPORT);
    }
    unsigned chip = img[boot + 12] | (img[boot + 13] << 8);
    if (chip != 9)
        fail("Wrong firmware: \"%s\" is for %s, not for the ESP32-S3. In Arduino IDE choose the board \"ESP32S3 Dev Module\" "
             "and export the sketch again (chip ID %u, must be 9)", name.c_str(), chipName(chip), chip);
    if (magic(boot + 0x20, { 0x32, 0x54, 0xCD, 0xAB }))          // esp_app_desc_t: the application without bootloader
        fail("Wrong file: \"%s\" is only the sketch, without the bootloader. %s", name.c_str(), EXPORT);
    if (boot != 0 || len <= 0x8000)
        fail("Wrong file: \"%s\" is only the bootloader. %s", name.c_str(), EXPORT);
    if (!magic(0x8000, { 0xAA, 0x50 }))
        elog("WARNING: no partition table at 0x8000 - is this a *.merged.bin file?");
}

static std::string prepareFlash(const std::string& src)
{
    FILE* f = nullptr;
    if (fopen_s(&f, src.c_str(), "rb") != 0 || !f) fail("cannot open firmware file '%s'", src.c_str());
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len <= 0 || len > 16L * 1024 * 1024) { fclose(f); fail("firmware '%s' has a bad size (%ld bytes)", src.c_str(), len); }

    size_t size = 2u * 1024 * 1024;
    while (size < (size_t)len) size *= 2;
    std::vector<uint8_t> img(size, 0xFF);
    size_t got = fread(img.data(), 1, (size_t)len, f);
    fclose(f);
    if (got != (size_t)len) fail("cannot read firmware '%s'", src.c_str());

    checkFirmware(img, (size_t)len, src);
    g_btOn = btPatchFirmware(img, src, elog);    // Bluetooth sketch: our controller instead of Espressif's
    // Byte 2 of the image header is the SPI mode: 0 QIO, 1 QOUT, 2 DIO, 3 DOUT.
    if (img[2] != 2)
        elog("WARNING: flash mode byte is %u, not DIO (2). If the firmware does not boot, "
             "set Tools -> Flash Mode -> DIO and export again", img[2]);

    char tmp[MAX_PATH], name[MAX_PATH];
    GetTempPathA(MAX_PATH, tmp);
    sprintf_s(name, "%setree-esp32s3_%lu.bin", tmp, GetCurrentProcessId());
    if (fopen_s(&f, name, "wb") != 0 || !f) fail("cannot write temp flash file '%s'", name);
    fwrite(img.data(), 1, img.size(), f);
    fclose(f);
    elog("flash: %s (%ld bytes) -> %s (%u MB)", src.c_str(), len, name, (unsigned)(size >> 20));
    return name;
}

// ---------------------------------------------------------------------------
//  eFuse file (QEMU's nvram.esp32s3.efuse, drive property). Without one QEMU's eFuse is all
//  zeros: MAC 00:00:00:00:00:00, eFuse block version 0, and the IDF refuses the ADC
//  calibration (analogReadMilliVolts() logged "Calibration required eFuse bits not burnt"
//  and returned 0). File = ESPEfuseBlocks, 0x150 bytes, offset = register address - 0x6000702C
//  (0x18 block 1 = rd_mac_spi_sys_0.., 0x30 block 2 = rd_sys_part1_data0..), writable (QEMU
//  writes burns back). Fields (IDF v5.5 esp_efuse_table.csv, S3):
//    MAC: block 1 bits 0-47, bytes in reverse order.
//    BLK_VERSION_MAJOR = 1 (block 2 bits 128-129): calibration version 1 (curve fitting). The IDF
//      then takes the ADC init codes and OCODE from the eFuse (0 here; the engine's ADC ignores
//      them) instead of running its self-calibration.
//    ADC1_CAL_VOL_ATTEN0..3 (block 2 bits 201 / 209 / 217 / 225, 8 bits) = 88, 116, 143, 117 and
//    ADC2_CAL_VOL_ATTEN0..2 (bits 233 / 241 / 248) = 40, 11, 28, ADC2_CAL_VOL_ATTEN3 (block 1
//      bit 186, 6 bits) = 19: reference codes at 850 mV of 3664 / 2776 / 1960 / 1017 (ADC1) and
//      3664 / 2775 / 1952 / 1013 (ADC2), fitted with the IDF's integer arithmetic and its fixed
//      error curve to the engine's ADC scale (full scale 950 / 1250 / 1750 mV, 12 dB: 3.3 V = 4095).
//      0 / 2.5 / 6 dB: at most 3 / 5 / 15 mV off. 12 dB: at most 33 mV off up to 2.8 V; above it the
//      IDF's curve bends down (raw 4095 reads about 3105 mV on ADC1, 3084 mV on ADC2), as on many
//      real chips. Cannot be better: the curve's maximum is 3230 mV whatever the eFuse holds.
// ---------------------------------------------------------------------------
static std::string prepareEfuse(const std::string& macText)
{
    uint8_t mac[6] = { 0x34, 0x85, 0x18, 0x5E, 0x53, 0x01 };   // default (Espressif OUI)
    if (!macText.empty())
    {
        unsigned m[6];
        if (sscanf_s(macText.c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6)
            fail("bad MAC address '%s' (use 34:85:18:12:34:56)", macText.c_str());
        for (int i = 0; i < 6; i++) mac[i] = (uint8_t)m[i];
        if (mac[0] & 1) fail("MAC address '%s' is a multicast address (first byte must be even)", macText.c_str());
    }
    memcpy(g_mac, mac, 6);
    uint8_t efuse[0x150] = {};
    for (int i = 0; i < 6; i++) efuse[0x18 + i] = mac[5 - i];
    const uint32_t words[][2] = {
        { 0x2C, 0x4C000000u },     // block 1 word 5: ADC2_CAL_VOL_ATTEN3 = 19 (bits 26-31)
        { 0x40, 0x00000001u },     // block 2 word 4: BLK_VERSION_MAJOR = 1
        { 0x48, 0x1EE8B000u },     // block 2 word 6: ADC1 atten0 = 88 << 9, atten1 = 116 << 17, atten2 low 7 bits << 25
        { 0x4C, 0x1C1650EBu },     // block 2 word 7: atten2 bit 7, ADC1 atten3 = 117 << 1, ADC2 40 << 9, 11 << 17, 28 << 24
    };
    for (auto& w : words) memcpy(efuse + w[0], &w[1], 4);
    char tmp[MAX_PATH];
    GetTempPathA(MAX_PATH, tmp);
    std::string path = std::string(tmp) + "etree-esp32s3_efuse_" + std::to_string(GetCurrentProcessId()) + ".bin";
    FILE* f = nullptr;
    if (fopen_s(&f, path.c_str(), "wb") != 0 || !f) fail("cannot create '%s'", path.c_str());
    fwrite(efuse, 1, sizeof(efuse), f);
    fclose(f);
    elog("MAC address %02X:%02X:%02X:%02X:%02X:%02X (efuse file %s)", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], path.c_str());
    return path;
}

// ---------------------------------------------------------------------------
//  main
// ---------------------------------------------------------------------------
template <class T> static void need(HMODULE m, T& fn, const char* name)
{
    fn = (T)GetProcAddress(m, name);
    if (!fn) fail("libqemu-xtensa.dll has no export '%s' (wrong DLL version?)", name);
}

int main(int argc, char** argv)
{
    std::string tag, flash, macText, btMacText, sdcard;
    int btPort = 1235;                           // UDP port of the Bluetooth link between the parts
    DWORD parentPid = 0;
    int shift = 2;                               // 4 ns per instruction (S3 runs at 240 MHz)
    std::vector<std::string> qemuExtra;
    bool wifi = false;
    int wifiPort = 0, espnowPort = 0;
    for (int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        auto next = [&](void) -> std::string { return (i + 1 < argc) ? std::string(argv[++i]) : std::string(); };
        if (a == "--link") tag = next();
        else if (a == "--parent") parentPid = (DWORD)strtoul(next().c_str(), nullptr, 10);
        else if (a == "--flash") flash = next();
        else if (a == "--slice-us") g_sliceNs = (int64_t)(atof(next().c_str()) * 1000.0);
        else if (a == "--shift") shift = atoi(next().c_str());
        else if (a == "--mac") macText = next();                  // Wi-Fi station MAC (default 34:85:18:5E:53:01)
        else if (a == "--wifi") wifi = true;                     // Wi-Fi with slirp (DHCP, DNS, NAT to the PC's network)
        else if (a == "--wifi-port") wifiPort = g_wifiPort = atoi(next().c_str());   // 127.0.0.1:N on the PC -> chip port 80
        else if (a == "--espnow") espnowPort = atoi(next().c_str());   // Wi-Fi frames between all parts on this multicast port
        else if (a == "--wifi-ssid")
        {
            g_wifiSsid = next();                     // no spaces at the ends (typing slips in Proteus)
            while (!g_wifiSsid.empty() && g_wifiSsid.back() == ' ') g_wifiSsid.pop_back();
            while (!g_wifiSsid.empty() && g_wifiSsid.front() == ' ') g_wifiSsid.erase(0, 1);
        }
        else if (a == "--wifi-pass") g_wifiPass = next();        // WPA2 password of the first access point (8-63 characters)
        else if (a == "--ap-pass") g_apPass = next();            // password for joining the chip's soft-AP (default: --wifi-pass)
        else if (a == "--bt-mac") btMacText = next();             // Bluetooth address (default: MAC + 2)
        else if (a == "--usb-host") g_usbHost = true;             // a USB host on the board's USB connector (IO19 / IO20)
        else if (a == "--usb-real") g_usbReal = true;             // USB keyboard / mouse input also goes to the model (E32_EV_USB_HID), which gives it to the real PC
        else if (a == "--usb-baud") g_usbBaud = atoi(next().c_str());   // speed of the terminal behind that USB host
        else if (a == "--usb-dev") g_usbDev = next();             // the sketch is the USB host: keyboard,mouse,gamepad,serial,disk or hub
        else if (a == "--usb-copy") g_usbCopy = next();           // the sketch is a USB drive: the PC copies this file onto it
        else if (a == "--usb-disk") g_usbDisk = next();           // image file of the virtual USB stick
        else if (a == "--bt-port") btPort = atoi(next().c_str());  // Bluetooth link port (multicast 230.0.0.2)
        else if (a == "--sdcard") sdcard = next();           // tests: QEMU's own SD host with a card image, nothing on the pins
        else if (a == "--psram") g_psramMb = atoi(next().c_str());   // MB: 0 none, 2 / 4 QSPI, 8 / 16 octal
        else if (a == "--qemu") qemuExtra.push_back(next());      // debugging: one more QEMU argument (e.g. --qemu -d --qemu int)
    }
    if (tag.empty() || flash.empty() || !parentPid)
    {
        fprintf(stderr, "etree-esp32s3: started by the ESP32-S3 simulation model, not by hand.\n"
                        "usage: etree-esp32s3 --link <tag> --parent <pid> --flash <merged.bin> "
                        "[--slice-us 20] [--shift 2] [--psram 0|2|4|8|16] [--sdcard card.img] [--mac 34:85:18:12:34:56] [--wifi] [--wifi-port 8080] [--wifi-ssid name] [--wifi-pass password] [--ap-pass password] [--espnow 1234] [--bt-port 1235] [--bt-mac m]\n");
        return 1;
    }
    if (!g_wifiPass.empty() && (g_wifiPass.size() < 8 || g_wifiPass.size() > 64))
    {
        elog("WIFIPASS: a Wi-Fi password has 8 to 63 characters - ignored, the network is open");
        g_wifiPass.clear();
    }
    if (g_apPass.empty()) g_apPass = g_wifiPass;
    if (g_sliceNs < 1000) g_sliceNs = 1000;
    if (shift < 0 || shift > 10) shift = 2;
    InitializeCriticalSection(&g_pushLock);
    memset(g_inLevel, -1, sizeof(g_inLevel));

    // ---- link ----
    char mapName[128], grantName[128], reachedName[128];
    e32_names(tag.c_str(), mapName, grantName, reachedName, sizeof(mapName));
    HANDLE hMap = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, mapName);
    if (!hMap) { fprintf(stderr, "etree-esp32s3: link '%s' not found\n", mapName); return 1; }
    g_sh = (E32Shared*)MapViewOfFile(hMap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(E32Shared));
    if (!g_sh) { fprintf(stderr, "etree-esp32s3: cannot map link\n"); return 1; }
    if (g_sh->magic != E32LINK_MAGIC || g_sh->version != E32LINK_VERSION || g_sh->structSize != sizeof(E32Shared))
    {
        fprintf(stderr, "etree-esp32s3: link version mismatch (model and engine are from different releases)\n");
        return 1;
    }
    g_grantEvt = OpenEventA(SYNCHRONIZE | EVENT_MODIFY_STATE, FALSE, grantName);
    g_reachedEvt = OpenEventA(SYNCHRONIZE | EVENT_MODIFY_STATE, FALSE, reachedName);
    g_parent = OpenProcess(SYNCHRONIZE, FALSE, parentPid);
    if (!g_grantEvt || !g_reachedEvt || !g_parent) fail("cannot open link events or parent process");
    g_sh->sliceNs = (uint32_t)g_sliceNs;
    memcpy(g_pinmap, (const void*)g_sh->pinmap, sizeof(g_pinmap));
    if (g_pinmap[0] <= 0 || g_pinmap[0] >= E32LINK_MAX_PINS) fail("bad pinmap from the model");
    for (int i = 1; i <= g_pinmap[0]; i++)
        if (gpioExists(g_pinmap[i])) g_gpioToBoard[g_pinmap[i]] = i;
        else if (g_pinmap[i] >= 0) fail("pinmap: board pin %d is GPIO%d, the ESP32-S3 has GPIO0..21 and GPIO26..48", i, g_pinmap[i]);

    // ---- load QEMU ----
    std::string dir = exeDir();
    SetDllDirectoryA(dir.c_str());   // glib, gcrypt, ... live next to the exe
    std::string dllPath = dir + "\\qemu\\libqemu-xtensa.dll";
    HMODULE q = LoadLibraryExA(dllPath.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    if (!q) fail("cannot load %s (Windows error %lu). Are the 8 support DLLs next to etree-esp32s3.exe?",
                 dllPath.c_str(), GetLastError());
    need(q, q_init, "qemu_init");
    need(q, q_main_loop, "qemu_main_loop");
    need(q, q_cleanup, "qemu_cleanup");
    need(q, q_register_callbacks, "qemu_picsimlab_register_callbacks");
    need(q, q_uart_receive, "uart_receive");
    need(q, q_resolve_path, "object_resolve_path");
    need(q, q_timer_init_full, "timer_init_full");
    need(q, q_timer_mod_ns, "timer_mod_ns");
    need(q, q_clock_get_ns, "qemu_clock_get_ns");
    need(q, q_deadline_ns_all, "qemu_clock_deadline_ns_all");
    need(q, q_cpu_exit, "cpu_exit");
    need(q, q_vm_start, "vm_start");
    need(q, q_reset_request, "qemu_system_reset_request");
    need(q, q_register_reset, "qemu_register_reset");
    need(q, q_get_system_memory, "get_system_memory");
    need(q, q_mr_init_io, "memory_region_init_io");
    need(q, q_mr_add_overlap, "memory_region_add_subregion_overlap");
    need(q, q_set_irq, "qemu_set_irq");
    need(q, q_gpio_in, "qdev_get_gpio_in");
    need(q, q_phys_rw, "cpu_physical_memory_rw");
    need(q, q_phys_map, "cpu_physical_memory_map");
    need(q, q_gdma_read, "esp_gdma_read_channel");
    need(q, q_gdma_write, "esp_gdma_write_channel");
    patchWatchpoint(q);
    patchSoftApProbe(q);
    renameAccessPoint(q);
    q_slirp_add_fwd = (int (*)(void*, int, uint32_t, int, uint32_t, int))GetProcAddress(q, "slirp_add_hostfwd");
    q_slirp_remove_fwd = (int (*)(void*, int, uint32_t, int))GetProcAddress(q, "slirp_remove_hostfwd");
    g_timersState = (uint8_t*)GetProcAddress(q, "timers_state");
    if (!g_timersState) elog("WARNING: timers_state not exported - millis() stops during bus steps");

    // ---- firmware ----
    sweepTempFiles();
    g_flashCopy = prepareFlash(flash);
    g_efuseCopy = prepareEfuse(macText);

    // ---- callbacks (before qemu_init) ----
    static QemuPicsimlabCallbacks cbs;
    cbs.write_pin = cb_write_pin;
    cbs.dir_pin = cb_dir_pin;
    cbs.i2c_event = cb_i2c_event;
    cbs.spi_event = cb_spi_event;
    cbs.uart_tx_event = cb_uart_tx;
    cbs.pinmap = g_pinmap;
    cbs.rmt_event = cb_rmt_event;
    q_register_callbacks(&cbs);

    // ---- QEMU command line ----
    std::string fwDir = dir + "\\qemu\\fw";
    std::string drive = "file=" + g_flashCopy + ",if=mtd,format=raw";
    std::string icount = "shift=" + std::to_string(shift) + ",align=off,sleep=off";
    std::vector<std::string> args = {
        dllPath,
        "-M", "esp32s3",
        "-L", fwDir,
        "-drive", drive,
        "-icount", icount,
        "-S",                                    // start paused; we start it after the timer exists
        "-display", "none",
        "-monitor", "none",
        "-serial", "null",                       // UART0 bytes come to us through uart_tx_event
        "-global", "driver=timer.esp32s3.timg,property=wdt_disable,value=true",
        "-drive", "file=" + g_efuseCopy + ",if=none,format=raw,id=efuse",
        "-global", "driver=nvram.esp32s3.efuse,property=drive,value=efuse",
        "-object", "can-bus,id=canbus0",            // TWAI (CAN): controller + engine on this bus
    };
    if (!sdcard.empty())
    {
        args.push_back("-drive");
        args.push_back("file=" + sdcard + ",if=sd,format=raw");
    }
    if (g_psramMb)
    {
        if (g_psramMb != 2 && g_psramMb != 4 && g_psramMb != 8 && g_psramMb != 16) fail("PSRAM size %d MB is not possible (0, 2, 4, 8 or 16)", g_psramMb);
        args.insert(args.end(), { "-m", std::to_string(g_psramMb) + "M" });
        if (g_psramMb >= 8) args.insert(args.end(), { "-global", "driver=ssi_psram,property=is_octal,value=true" });
        elog("PSRAM: %d MB, %s", g_psramMb, g_psramMb >= 8 ? "octal (Arduino: PSRAM = OPI PSRAM)" : "QSPI (Arduino: PSRAM = QSPI PSRAM)");
    }
    // Wi-Fi: the -nic is for QEMU's esp32_wifi device, which the engine creates after qemu_init
    // (installWifi; QEMU warns "requested NIC ... was not created" before that: harmless).
    if (espnowPort > 0 && espnowPort < 65536)
    {
        // ESP-NOW: every Wi-Fi frame of this chip as a UDP multicast packet to the other parts
        // (same port): no access point, no internet. The engine does it (nowSlice), QEMU's side is
        // a hub port with nothing else on the hub.
        if (wifi) elog("Wi-Fi: ESP-NOW mode, the internet (--wifi) is off");
        args.push_back("-nic");
        args.push_back("hubport,hubid=0,model=esp32_wifi");
        g_nowOn = nowlinkOpen(espnowPort, elog);
    }
    else if (wifi)
    {
        std::string nic = "user,model=esp32_wifi,net=192.168.4.0/24";
        if (wifiPort > 0 && wifiPort < 65536) nic += ",hostfwd=tcp:127.0.0.1:" + std::to_string(wifiPort) + "-:80";
        else g_wifiPort = 0;
        args.push_back("-nic");
        args.push_back(nic);
    }
    else
    {
        // no network: a hub port with nothing else on the hub drops every frame, the access points
        // are hidden (a scan finds nothing, WiFi.begin never connects)
        args.push_back("-nic");
        args.push_back("hubport,hubid=0,model=esp32_wifi");
        g_hideAps = true;
        g_wifiPort = 0;
    }
    for (auto& s : qemuExtra) args.push_back(s);
    std::vector<char*> av;
    std::string cmdline;
    for (auto& s : args) { av.push_back(&s[0]); cmdline += s + " "; }
    av.push_back(nullptr);
    elog("qemu args: %s", cmdline.c_str());

    hideAccessPoints(q);
    q_init((int)args.size(), av.data());       // calls exit() itself on a bad command line
    if (g_timersState && *(const int16_t*)(g_timersState + OFS_TS_SHIFT) != shift)
    {
        elog("WARNING: timers_state layout differs (other QEMU build) - millis() stops during bus steps");
        g_timersState = nullptr;
    }

    // ---- live state ----
    g_soc = (uint8_t*)q_resolve_path("/machine/soc", nullptr);
    if (!g_soc) fail("QEMU machine has no /machine/soc (not the esp32s3 machine?)");
    for (int u = 0; u < 3; u++)
        if (*(const uint32_t*)(g_soc + SOC_UART + UART_SIZE * u + UART_ID) != (uint32_t)u)
            fail("QEMU machine layout differs from this engine's offsets (UART%d id) - other libqemu-xtensa.dll build?", u);
    g_gpio.strap = *(const uint32_t*)(g_soc + SOC_GPIO + GPIO_STRAP);
    elog("strap 0x%X", g_gpio.strap);

    // ---- own register blocks ----
    gdmaAllMemory();                             // before the first block
    psramInstall();
    elog("QEMU CPU clock register 0x%X (ignored: reset value 0x0C)", *(const uint32_t*)(g_soc + SOC_CLOCK + CLOCK_CPUPERCONF));
    g_cpuPerConf = g_cpuPerConfReset = 0x0C;
    installBlock("etree.intmatrix", INTMATRIX_ADDR, 8 * IM_INPUTS, intmatrix_read, intmatrix_write, nullptr);
    installBlock("etree.cpuperconf", 0x600C0010ull, 4, cpuconf_read, cpuconf_write, nullptr);
    installBlock("etree.sysclk", 0x600C0060ull, 4, sysclk_read, sysclk_write, nullptr);
    g_gpioIrq = irqOf(ETS_GPIO_INTR_SOURCE);
    gpioReset();
    iomuxReset();
    installBlock("etree.gpio", GPIO_ADDR, 0x1000, gpio_read, gpio_write, nullptr);
    installBlock("etree.iomux", IOMUX_ADDR, 0x100, iomux_read, iomux_write, nullptr);
    g_ledcIrq = irqOf(ETS_LEDC_INTR_SOURCE);
    ledcReset();
    installBlock("etree.ledc", LEDC_ADDR, 0x100, ledc_read, ledc_write, nullptr);
    installBlock("etree.sens", SENS_ADDR, 0x400, sens_read, sens_write, nullptr);
    gptInstall();
    g_i2c[0].irq = irqOf(ETS_I2C0_INTR_SOURCE);
    g_i2c[1].irq = irqOf(ETS_I2C1_INTR_SOURCE);
    for (int n = 0; n < 2; n++)
    {
        memset(&g_i2csTimer[n], 0, sizeof(g_i2csTimer[n]));
        q_timer_init_full(&g_i2csTimer[n], nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, i2csTimerCb, (void*)(intptr_t)n);
    }
    i2cReset();
    for (int n = 0; n < 2; n++) installBlock("etree.i2c", I2C_ADDR[n], 0x200, i2c_read, i2c_write, (void*)(intptr_t)n);
    g_spi[0].irq = irqOf(ETS_SPI2_INTR_SOURCE);
    g_spi[1].irq = irqOf(ETS_SPI3_INTR_SOURCE);
    for (int h = 0; h < 2; h++)
    {
        memset(&g_spisTimer[h], 0, sizeof(g_spisTimer[h]));
        q_timer_init_full(&g_spisTimer[h], nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, spisTimerCb, (void*)(intptr_t)h);
    }
    spiReset();
    for (int h = 0; h < 2; h++) installBlock("etree.spi", SPI_ADDR_BASE[h], 0x100, spi_read, spi_write, (void*)(intptr_t)h);
    for (int u = 0; u < 3; u++) installBlock("etree.uartclk", UART_ADDR[u] + 0x78, 4, uartclk_read, uartclk_write, (void*)(intptr_t)u);
    i2sInstall();
    if (sdcard.empty()) sdInstall();
    adcDigiInstall();
    lcdcamInstall();
    pulseInstall();
    installBlock("etree.periprst0", 0x600C0020ull, 4, periphrst_read, periphrst_write, nullptr);
    spi1Install();
    installCan(q);
    for (int ch = 0; ch < 4; ch++)
    {
        memset(&g_rmtTx[ch].tm, 0, sizeof(g_rmtTx[ch].tm));
        q_timer_init_full(&g_rmtTx[ch].tm, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, rmtTxTimer, (void*)(intptr_t)ch);
    }
    g_rmtIrq = irqOf(ETS_RMT_INTR_SOURCE);
    rmtReset();
    g_rmtDma.u = GDMA_PERI_RMT - GDMA_PERI_I2S0;
    q_timer_init_full(&g_rmtDma.g_i2sTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, rmtDmaEof, nullptr);
    installBlock("etree.rmt", RMT_ADDR, 0x1000, rmt_read, rmt_write, nullptr);
    usbotgInstall();
    usbInstall();
    sleepInstall();
    ulpInstall();
    radioInstall();
    installWifi(q);
    if (g_btOn)
    {
        uint8_t mac[6] = { 0x34, 0x85, 0x18, 0x5E, 0x53, 0x01 };   // default, as in prepareEfuse
        unsigned m[6];
        const std::string& mt = !btMacText.empty() ? btMacText : macText;
        if (!mt.empty() && sscanf_s(mt.c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6)
            for (int i = 0; i < 6; i++) mac[i] = (uint8_t)m[i];
        const BtEnv env = { elog, [](uint32_t addr, void* buf, uint32_t len) { q_phys_rw(addr, buf, len, false); },
                            q_get_system_memory, q_mr_init_io, q_mr_add_overlap };
        btInstall(env, mac, btPort);
    }
    elog("own blocks: interrupt matrix map, GPIO, IO MUX, CPU clock register, UART clock registers, LEDC, timers, SENS (ADC), I2C0 / I2C1, SPI2 / SPI3, SPI1 command (QIO), I2S0 / I2S1, RMT, TWAI registers");
    q_register_reset(onSystemReset, nullptr);

    // ---- lockstep timer, then run ----
    memset(&g_timer, 0, sizeof(g_timer));
    q_timer_init_full(&g_timer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, lockstep_cb, nullptr);
    int64_t base = now_ns();
    e32_store64(&g_sh->baseNs, base);
    e32_store64(&g_sh->reachedNs, base);
    q_timer_mod_ns(&g_timer, base);            // first stop right away: wait for the first grant
    InterlockedExchange(&g_sh->engineState, E32_STATE_RUNNING);
    SetEvent(g_reachedEvt);
    elog("running, base %lld ns, slice %lld ns, icount shift %d", (long long)base, (long long)g_sliceNs, shift);

    q_vm_start();
    int status = q_main_loop();
    q_cleanup(status);

    InterlockedExchange(&g_sh->engineState, E32_STATE_EXITED);
    SetEvent(g_reachedEvt);
    deleteTempFiles();
    return status;
}
