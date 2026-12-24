#pragma once
// ============================================================================
//  qemu_s3_api.h - the libqemu-xtensa.dll entry points used by etree-esp32s3.exe
//
//  SPDX-License-Identifier: GPL-2.0-or-later
//
//  The DLL is PICSimLab 0.9.3's libqemu-xtensa.dll (lcgamboa/qemu, branch
//  picsimlab-esp32), the same file the ESP32 engine uses. The S3 runs on
//  Espressif's plain machine "esp32s3" (hw/xtensa/esp32s3.c): there is NO
//  PICSimLab S3 machine, so no pinmap, no write_pin / dir_pin / i2c events.
//  The engine owns GPIO, IO MUX and the other pin peripherals (own register
//  blocks). What still works from the PICSimLab API:
//   - uart_tx_event(uart, byte): the ESP32 UART device (parent of the S3 UART)
//     calls it for every byte the firmware writes (uart = 0, 1, 2 in realize
//     order). Register the callbacks BEFORE qemu_init.
//   - RX: call the exported uart_receive(&soc->uart[n], data, len).
//  qemu_picsimlab_set_pin / set_apin / uart_receive / get_internals use the
//  PICSimLab ESP32 machine's global state: do NOT call them here (NULL).
// ============================================================================
#include <stdint.h>

extern "C" {

// ---- callbacks that the DLL calls (vCPU thread or main-loop thread) ----
typedef void    (*qemu_write_pin_fn)(int boardPin, int value);
typedef void    (*qemu_dir_pin_fn)(int boardPin, int isOutput);
typedef int     (*qemu_i2c_event_fn)(uint8_t id, uint8_t addr, uint16_t event);
typedef uint8_t (*qemu_spi_event_fn)(uint8_t id, uint16_t event);
typedef void    (*qemu_uart_tx_fn)(uint8_t uart, uint8_t byte);
typedef void    (*qemu_rmt_event_fn)(uint8_t channel, uint32_t config0, uint32_t value);

// Same layout as callbacks_t in esp32_picsimlab.c. The DLL copies the
// pointers. Keep pinmap alive while QEMU runs.
struct QemuPicsimlabCallbacks
{
    qemu_write_pin_fn   write_pin;      // 0x00
    qemu_dir_pin_fn     dir_pin;        // 0x08
    qemu_i2c_event_fn   i2c_event;      // 0x10
    qemu_spi_event_fn   spi_event;      // 0x18 (never called on the S3 machine)
    qemu_uart_tx_fn     uart_tx_event;  // 0x20
    const short*        pinmap;         // 0x28
    qemu_rmt_event_fn   rmt_event;      // 0x30 (never called on the S3 machine)
};

// ---- picsimlab functions ----
typedef void      (*qemu_init_fn)(int argc, char** argv);
typedef int       (*qemu_main_loop_fn)(void);                 // same thread as qemu_init
typedef void      (*qemu_cleanup_fn)(int status);
typedef void      (*qemu_register_callbacks_fn)(void* callbacks);   // BEFORE qemu_init
typedef void      (*uart_receive_fn)(void* uartState, const uint8_t* data, int len);   // exported uart_receive (esp32_uart.c)
typedef void*     (*object_resolve_path_fn)(const char* path, bool* ambiguous);


// ---- plain QEMU functions (also exported by this build) ----
enum QemuClockType { QEMU_CLOCK_REALTIME_ = 0, QEMU_CLOCK_VIRTUAL_ = 1, QEMU_CLOCK_HOST_ = 2, QEMU_CLOCK_VIRTUAL_RT_ = 3 };
enum { QEMU_SCALE_NS = 1 };
enum { SHUTDOWN_CAUSE_GUEST_RESET_ = 7, SHUTDOWN_CAUSE_HOST_UI_ = 5 };

// struct QEMUTimer, 48 bytes on x64. timer_new_full is NOT exported,
// so the engine owns the storage and calls timer_init_full.
struct QemuTimerStorage
{
    int64_t expire_time;
    void*   timer_list;
    void*   cb;
    void*   opaque;
    void*   next;
    int     attributes;
    int     scale;
};

typedef void    (*qemu_timer_cb)(void* opaque);
typedef void    (*timer_init_full_fn)(QemuTimerStorage* t, void* tlg /*NULL = main loop*/,
                                      int clockType, int scale, int attributes,
                                      qemu_timer_cb cb, void* opaque);
typedef void    (*timer_mod_ns_fn)(QemuTimerStorage* t, int64_t expire);
typedef int64_t (*qemu_clock_get_ns_fn)(int clockType);
typedef void    (*vm_start_fn)(void);
typedef void    (*qemu_system_reset_request_fn)(int cause);

// ---- memory regions (own register blocks over QEMU's, added later) ----
// struct MemoryRegionOps, 80 bytes on x64 (layout from the DWARF info)
struct QemuMemoryRegionOps
{
    uint64_t (*read)(void* opaque, uint64_t addr, unsigned size);                 // 0
    void     (*write)(void* opaque, uint64_t addr, uint64_t data, unsigned size); // 8
    void*    read_with_attrs;                                                     // 16
    void*    write_with_attrs;                                                    // 24
    int      endianness;            // 2 = DEVICE_LITTLE_ENDIAN                    // 32
    int      pad0;
    unsigned valid_min_access_size;                                               // 40
    unsigned valid_max_access_size;                                               // 44
    uint8_t  valid_unaligned;                                                     // 48
    uint8_t  pad1[7];
    void*    valid_accepts;                                                       // 56
    unsigned impl_min_access_size;                                                // 64
    unsigned impl_max_access_size;                                                // 68
    uint8_t  impl_unaligned;                                                      // 72
    uint8_t  pad2[7];
};
static_assert(sizeof(QemuMemoryRegionOps) == 80, "MemoryRegionOps layout");

// struct MemoryRegion is 272 bytes and holds an Int128: 16-byte alignment.
struct alignas(16) QemuMemoryRegionStorage { uint8_t bytes[272]; };

typedef void* (*get_system_memory_fn)(void);
typedef void  (*memory_region_init_io_fn)(QemuMemoryRegionStorage* mr, void* owner,
                                          const QemuMemoryRegionOps* ops, void* opaque,
                                          const char* name, uint64_t size);
typedef void  (*memory_region_add_subregion_overlap_fn)(void* parent, uint64_t offset,
                                                        QemuMemoryRegionStorage* sub, int priority);
typedef void  (*qemu_reset_handler)(void* opaque);
typedef void  (*qemu_register_reset_fn)(qemu_reset_handler fn, void* opaque);

} // extern "C"
