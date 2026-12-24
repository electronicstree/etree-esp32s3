// WPA2-PSK (Wi-Fi with a password) for QEMU's open virtual access point and virtual station (GPL-2.0-or-later, see main.cpp).
// It sits between the chip's Wi-Fi MAC and QEMU's esp32_wifi device: both directions of every 802.11 frame go through it.
#pragma once
#include <stddef.h>
#include <stdint.h>

struct WpaHost
{
    void (*toChip)(const uint8_t* frame, int length, int signal);   // a finished frame into the chip's receive DMA
    void (*forget)();                                               // the access point forgets the chip (QEMU's ap_state)
    void (*log)(const char* fmt, ...);
};
const int WPA_ROOM = 64;                                            // a frame can grow by this many bytes

// apPass: password of the first virtual access point; staPass: the password the virtual station uses to join the
// chip's soft-AP. Empty = none. Returns false when Windows' crypto functions fail.
bool wpaInit(const WpaHost& host, const char* apPass, const char* staPass);
void wpaReset();
bool wpaFromChip(uint8_t* frame, uint32_t* length, int64_t nowNs);  // false = the frame was for this module
bool wpaToChip(uint8_t* frame, int* length, int64_t nowNs);         // false = not sent now (buffer: length + WPA_ROOM)
void wpaTick(int64_t nowNs);                                        // every slice
