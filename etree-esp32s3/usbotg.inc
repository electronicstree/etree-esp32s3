// ===========================================================================
//  USB OTG (0x60080000, Synopsys DWC2 core 4.00a, source 38) in device mode, and the virtual PC at the
//  other end of the cable. Arduino: "USB Mode: USB-OTG (TinyUSB)" (USB.begin(), USBCDC, USBHIDKeyboard, ...).
//  Included by main.cpp after lcdcam.inc.
//
//  Controller: "slave mode" as TinyUSB uses it (the CPU moves the data through the FIFO windows 0x1000 * (n + 1),
//  no DMA), 7 endpoints. The internal PHY is shared with USB Serial/JTAG: RTC_CNTL_USB_CONF bits 20 + 19 give it
//  to the OTG core.
//  Virtual PC (only with --usb-host): sees D+ go up, waits 100 ms, resets the bus, enumerates the device and
//  takes its place as a PC with its normal drivers does:
//   - CDC (first port): opened by a terminal (DTR + RTS), bytes = link port 3 (USBTX / USBRX) at --usb-baud,
//     with a buffer of PC_BUF bytes in the PC;
//   - HID: report descriptor parsed; keyboard (US layout), mouse, media keys, system keys and gamepad are written as
//     text into the engine log, and on port 3 when the device has no CDC port. The engine never types into the
//     real PC. With --usb-real keys, media keys and the relative mouse also go to the model (E32_EV_USB_HID), which can. Num / Caps / Scroll Lock keys come back as LED reports.
//  Time: every transaction takes its bytes at 12 Mbit/s; interrupt endpoints are polled at their interval.
//   - USB drive, MIDI, sound card, vendor, vendor HID, second serial port: usbpc.inc.
//  Host mode (the ESP32-S3 is the USB host, virtual devices are plugged in): usbhost.inc.
//  Not simulated: DMA in device mode, suspend / remote wake-up; DFU, video and network drivers in the PC (such a device
//  enumerates, but nobody talks to it).
//  Debug: ETREE_USBLOG=1, ETREE_USBTRACE=n (register accesses).
// ===========================================================================
enum { USBOTG_ADDR = 0x60080000, USBWRAP_ADDR = 0x60039000, ETS_USB_INTR_SOURCE = 38, USB_PORT = 3, OTG_NEP = 7, PC_BUF = 4096 };
static bool g_usbHost = false;                       // --usb-host
static bool g_usbReal = false;                       // --usb-real
static int  g_usbBaud = 0;                           // --usb-baud, 0 = as fast as USB
static std::string g_usbCopy;                        // --usb-copy: file the virtual PC copies onto a USB drive
static std::string g_usbDev;                         // --usb-dev: devices plugged in when the sketch is the USB host

enum : uint32_t {                                    // registers
    OG_OTGCTL = 0x000, OG_OTGINT = 0x004, OG_AHBCFG = 0x008, OG_USBCFG = 0x00C, OG_RSTCTL = 0x010, OG_INTSTS = 0x014, OG_INTMSK = 0x018,
    OG_RXSTSR = 0x01C, OG_RXSTSP = 0x020, OG_RXFSIZ = 0x024, OG_TXF0 = 0x028, OG_SNPSID = 0x040, OG_HWCFG1 = 0x044, OG_HWCFG2 = 0x048,
    OG_HWCFG3 = 0x04C, OG_HWCFG4 = 0x050, OG_TXF1 = 0x104, OD_CFG = 0x800, OD_CTL = 0x804, OD_STS = 0x808, OD_IEPMSK = 0x810, OD_OEPMSK = 0x814,
    OD_AINT = 0x818, OD_AINTMSK = 0x81C, OD_EMPMSK = 0x834, OD_IN = 0x900, OD_OUT = 0xB00 };
enum : uint32_t {
    GI_SOF = 1u << 3, GI_RXFLVL = 1u << 4, GI_NPTXFE = 1u << 5, GI_INNAK = 1u << 6, GI_OUTNAK = 1u << 7, GI_USBRST = 1u << 12,
    GI_ENUMDNE = 1u << 13, GI_IEPINT = 1u << 18, GI_OEPINT = 1u << 19,
    EC_ACTIVE = 1u << 15, EC_NAKSTS = 1u << 17, EC_STALL = 1u << 21, EC_CNAK = 1u << 26, EC_SNAK = 1u << 27, EC_DIS = 1u << 30, EC_ENA = 1u << 31,
    EI_XFRC = 1, EI_DISD = 2, EI_SETUP = 8, EI_INEPNE = 1u << 6, EI_TXFE = 1u << 7 };

// ---- HID: report descriptor and reports as text -------------------------------------------------------------
struct HidField { int id, ofs, bits, count, lmin; bool var, output, rel; uint32_t app; uint32_t umin, umax; std::vector<uint32_t> usages; };

struct HidPipe
{
    std::vector<HidField> f;
    bool ids = false;
    std::map<uint32_t, std::set<int>> down;          // app usage -> keys / buttons that are down
    std::map<uint32_t, std::string> last;
    std::map<uint32_t, int> mods;                    // app usage -> modifier keys that are down (--usb-real)

    void parse(const std::vector<uint8_t>& d)
    {
        struct G { uint32_t page = 0; int lmin = 0, size = 0, count = 0, id = 0; } g;
        std::vector<G> stack;
        std::vector<uint32_t> us;
        uint32_t umin = 0, umax = 0, app = 0;
        bool range = false;
        int depth = 0;
        std::map<int, int> ofsIn, ofsOut;
        for (size_t i = 0; i < d.size();)
        {
            const uint8_t h = d[i++];
            if (h == 0xFE) { if (i >= d.size()) break; i += 2 + d[i]; continue; }
            const int n = (h & 3) == 3 ? 4 : (h & 3);
            if (i + n > d.size()) break;
            uint32_t v = 0;
            for (int k = 0; k < n; k++) v |= (uint32_t)d[i + k] << (8 * k);
            const int32_t s = n == 1 ? (int8_t)v : n == 2 ? (int16_t)v : (int32_t)v;
            i += n;
            const uint32_t u = n == 4 ? v : (g.page << 16) | v;
            switch (h & 0xFC)
            {
            case 0x04: g.page = v; break;
            case 0x14: g.lmin = s; break;
            case 0x74: g.size = (int)std::min<uint32_t>(v, 32); break;
            case 0x84: g.id = (int)(v & 0xFF); ids = true; break;
            case 0x94: g.count = (int)std::min<uint32_t>(v, 4096); break;
            case 0xA4: stack.push_back(g); break;
            case 0xB4: if (!stack.empty()) { g = stack.back(); stack.pop_back(); } break;
            case 0x08: us.push_back(u); break;
            case 0x18: umin = u; range = true; break;
            case 0x28: umax = u; range = true; break;
            case 0xA0: if (depth++ == 0) app = us.empty() ? 0 : us[0]; us.clear(); range = false; umin = umax = 0; break;
            case 0xC0: if (depth) depth--; us.clear(); range = false; umin = umax = 0; break;
            case 0x80: case 0x90:
            {
                int& o = (h & 0xFC) == 0x80 ? ofsIn[g.id] : ofsOut[g.id];
                if (!(v & 1))                        // not a constant (padding)
                    f.push_back({ g.id, o, g.size, g.count, g.lmin, (v & 2) != 0, (h & 0xFC) == 0x90, (v & 4) != 0, app, range ? umin : 0, range ? umax : 0, us });
                o += g.size * g.count;
            }
            us.clear(); range = false; umin = umax = 0; break;
            case 0xB0: us.clear(); range = false; umin = umax = 0; break;
            }
        }
    }
    static uint32_t bitsAt(const std::vector<uint8_t>& r, int ofs, int n)
    {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) { const size_t b = (size_t)(ofs + i); if (b / 8 < r.size() && (r[b / 8] >> (b % 8) & 1)) v |= 1u << i; }
        return v;
    }
    static uint32_t usageOf(const HidField& F, uint32_t idx)
    {
        if (F.umax) return F.umin + idx <= F.umax ? F.umin + idx : 0;
        if (F.usages.empty()) return 0;
        return F.var ? F.usages[std::min<size_t>(idx, F.usages.size() - 1)] : idx < F.usages.size() ? F.usages[idx] : 0;
    }
};

#include "usbhost.inc"

struct UsbOtg
{
    OtgHost host;                                    // GUSBCFG bit 29: host mode
    struct Ep { uint32_t ctl = 0, intr = 0, tsiz = 0, dma = 0; };
    struct TxF { std::deque<std::vector<uint8_t>> pk; std::vector<uint8_t> part; int words = 0; };   // one IN endpoint's FIFO
    struct RxE { uint32_t sts; std::vector<uint8_t> d; };
    uint32_t reg[0x1000 / 4] = {};
    uint32_t wrap[0x400 / 4] = {};
    Ep in[OTG_NEP], out[OTG_NEP];
    TxF tx[OTG_NEP];
    std::deque<RxE> rx;
    std::vector<uint8_t> rxNow;                      // data of the last popped entry
    size_t rxPos = 0;
    uint32_t phyConf = 0;                            // RTC_CNTL_USB_CONF
    int64_t sofClr = 0;
    void* irq = nullptr;
    int irqLevel = 0;
    bool log = false, told = false;
    QemuTimerStorage busTm, sofTm, termTm;

    uint32_t& R(uint32_t a) { return reg[a / 4]; }
    bool owns() const { return (phyConf >> 19 & 3) == 3; }                // the PHY belongs to the OTG core

    // ---- controller ---------------------------------------------------------------------------------------
    static int mps(int n, uint32_t ctl) { return n == 0 ? 64 >> (ctl & 3) : (int)(ctl & 0x7FF); }
    static uint32_t xfer(const Ep& e) { return e.tsiz & 0x7FFFF; }
    static uint32_t pkts(const Ep& e) { return e.tsiz >> 19 & 0x3FF; }
    static void setTsiz(Ep& e, uint32_t size, uint32_t cnt) { e.tsiz = (e.tsiz & 0xE0000000u) | (cnt & 0x3FF) << 19 | (size & 0x7FFFF); }

    int txDepth(int n) { return (int)(R(n == 0 ? OG_TXF0 : OG_TXF1 + 4 * (n - 1)) >> 16); }
    uint32_t inInt(int n)
    {
        const int d = txDepth(n), used = tx[n].words;
        const bool empty = (R(OG_AHBCFG) >> 7 & 1) ? used == 0 : used * 2 <= d;
        return in[n].intr | (empty ? (uint32_t)EI_TXFE : 0u);
    }
    uint32_t daint()
    {
        uint32_t v = 0;
        for (int n = 0; n < OTG_NEP; n++)
        {
            uint32_t m = R(OD_IEPMSK) & ~(uint32_t)EI_TXFE;
            if (R(OD_EMPMSK) >> n & 1) m |= EI_TXFE;
            if (inInt(n) & m) v |= 1u << n;
            if (out[n].intr & R(OD_OEPMSK)) v |= 1u << (16 + n);
        }
        return v;
    }
    uint32_t intsts()
    {
        if (host.active) return R(OG_INTSTS) | host.intBits() | (sofOn() && now_ns() / 1000000 != sofClr ? (uint32_t)GI_SOF : 0u);
        uint32_t s = R(OG_INTSTS) | GI_NPTXFE;
        const uint32_t d = daint() & R(OD_AINTMSK);
        if (!rx.empty()) s |= GI_RXFLVL;
        if (d & 0xFFFF) s |= GI_IEPINT;
        if (d >> 16) s |= GI_OEPINT;
        if (hs == H_RUN && now_ns() / 1000000 != sofClr) s |= GI_SOF;
        return s;
    }
    void irqUpdate()
    {
        const int lv = (R(OG_AHBCFG) & 1) && (intsts() & R(OG_INTMSK)) ? 1 : 0;
        if (lv != irqLevel && irq) { irqLevel = lv; setSrcIrq(irq, lv); }
    }
    bool sofOn() const { return host.active ? host.enabled() : hs == H_RUN; }
    void sofArm() { if (sofOn() && (R(OG_INTMSK) & GI_SOF)) q_timer_mod_ns(&sofTm, (now_ns() / 1000000 + 1) * 1000000); }
    void sofTick() { irqUpdate(); sofArm(); }

    int rxWords() const { int w = 0; for (const RxE& e : rx) w += 1 + (int)(e.d.size() + 3) / 4; return w; }
    void rxPush(int ep, int kind, const std::vector<uint8_t>& d)
    {
        rx.push_back({ (uint32_t)ep | (uint32_t)d.size() << 4 | (uint32_t)kind << 17 | ((uint32_t)(now_ns() / 1000000) & 15) << 21, d });
    }
    void rxPopped(uint32_t sts)                      // the interrupt bits come when the entry leaves the FIFO
    {
        const int ep = (int)(sts & 15), kind = (int)(sts >> 17 & 15);
        if (ep >= OTG_NEP) return;
        if (kind == 3) out[ep].intr |= EI_XFRC;
        if (kind == 4) out[ep].intr |= EI_SETUP;
    }
    void flushTx(int n) { tx[n] = TxF(); }

    void fifoWrite(int n, uint32_t v)
    {
        if (n >= OTG_NEP) return;
        TxF& T = tx[n];
        const int size = (int)std::min<uint32_t>((uint32_t)std::max(1, mps(n, in[n].ctl)), xfer(in[n]));
        if (size == 0) return;                       // nothing asked for
        for (int i = 0; i < 4 && (int)T.part.size() < size; i++) T.part.push_back((uint8_t)(v >> (8 * i)));
        T.words++;
        if ((int)T.part.size() < size) return;
        T.pk.push_back(T.part);
        T.part.clear();
        setTsiz(in[n], xfer(in[n]) - size, pkts(in[n]));
        irqUpdate();
        kick();
    }
    uint32_t fifoRead()
    {
        uint32_t v = 0;
        for (int i = 0; i < 4; i++) if (rxPos < rxNow.size()) v |= (uint32_t)rxNow[rxPos++] << (8 * i);
        return v;
    }
    void epCtl(int n, bool isIn, uint32_t v)
    {
        Ep& e = isIn ? in[n] : out[n];
        const uint32_t keep = EC_ENA | EC_NAKSTS;
        uint32_t c = (e.ctl & keep) | (v & ~(keep | EC_DIS | EC_CNAK | EC_SNAK | 3u << 28));
        if (v & 3u << 28) c = (c & ~(1u << 16)) | (v >> 29 & 1) << 16;                    // set even / odd frame (or DATA0 / DATA1)
        if (n == 0) c |= EC_ACTIVE | (e.ctl & EC_STALL);           // endpoint 0: STALL goes away with the next SETUP
        if (v & EC_CNAK) c &= ~EC_NAKSTS;
        if (v & EC_SNAK) { c |= EC_NAKSTS; if (isIn) e.intr |= EI_INEPNE; }
        if (v & EC_DIS) { if (e.ctl & EC_ENA) { e.intr |= EI_DISD; c &= ~EC_ENA; } }
        else if (v & EC_ENA) c |= EC_ENA;
        e.ctl = c;
        irqUpdate();
        kick();
    }
    void coreReset()
    {
        const uint32_t cfg = R(OG_USBCFG);
        memset(reg, 0, sizeof(reg));
        R(OG_USBCFG) = cfg & (1u << 6 | 3u << 29);   // PHYSEL and the forced mode stay
        R(OG_RXFSIZ) = 256;
        R(OG_TXF0) = 256u << 16;
        R(OD_CTL) = 2;                               // soft disconnect
        for (int n = 0; n < OTG_NEP; n++) { in[n] = Ep(); out[n] = Ep(); flushTx(n); }
        in[0].ctl = out[0].ctl = EC_ACTIVE;
        rx.clear(); rxNow.clear(); rxPos = 0;
        host.hostReset();
        checkAttach();
        irqUpdate();
    }
    uint32_t rd(uint32_t a)
    {
        if (host.active && OtgHost::own(a)) return host.rd(a);
        if (a >= 0x1000) return fifoRead();
        if (a >= OD_IN && a < OD_OUT + 0x20 * OTG_NEP)
        {
            const bool isIn = a < OD_OUT;
            const int n = (int)(a - (isIn ? OD_IN : OD_OUT)) / 0x20;
            if (n >= OTG_NEP) return 0;
            const Ep& e = isIn ? in[n] : out[n];
            switch (a & 0x1F)
            {
            case 0x00: return e.ctl;
            case 0x08: return isIn ? inInt(n) : e.intr;
            case 0x10: return e.tsiz;
            case 0x14: return e.dma;
            case 0x18: return isIn ? (uint32_t)std::max(0, txDepth(n) - tx[n].words) : 0;
            }
            return 0;
        }
        switch (a)
        {
        case OG_OTGCTL: if (host.active) return R(a) | 1u << 18;                     // A device, session valid
            return R(a) | 1u << 16 | (g_usbHost ? 1u << 19 : 0u);       // B device, session valid
        case OG_RSTCTL: return 0x80000000u;                                         // idle, every reset / flush done
        case OG_INTSTS: return intsts();
        case OG_RXSTSR: return rx.empty() ? 0 : rx.front().sts;
        case OG_RXSTSP:
        {
            if (rx.empty()) return 0;
            const uint32_t s = rx.front().sts;
            rxNow = std::move(rx.front().d);
            rxPos = 0;
            rx.pop_front();
            rxPopped(s);
            irqUpdate();
            kick();                                                                 // room for the next packet
            return s;
        }
        case OG_SNPSID: return 0x4F54400A;                                          // the S3's values (TinyUSB dwc2_info.md)
        case OG_HWCFG1: return 0;
        case OG_HWCFG2: return 0x224DD930;
        case OG_HWCFG3: return 0x00C804B5;
        case OG_HWCFG4: return 0xD3F0A030;
        case OD_STS: return 3u << 1 | ((uint32_t)(now_ns() / 1000000) & 0x3FFF) << 8;   // full speed, frame number
        case OD_AINT: return daint();
        }
        return R(a);
    }
    void wr(uint32_t a, uint32_t v)
    {
        if (host.active && OtgHost::own(a)) { host.wr(a, v); return; }
        if (a >= 0x1000) { fifoWrite((int)(a >> 12) - 1, v); return; }
        if (a >= OD_IN && a < OD_OUT + 0x20 * OTG_NEP)
        {
            const bool isIn = a < OD_OUT;
            const int n = (int)(a - (isIn ? OD_IN : OD_OUT)) / 0x20;
            if (n >= OTG_NEP) return;
            Ep& e = isIn ? in[n] : out[n];
            switch (a & 0x1F)
            {
            case 0x00: epCtl(n, isIn, v); break;
            case 0x08: e.intr &= ~v; irqUpdate(); break;
            case 0x10: e.tsiz = v; if (isIn) tx[n].part.clear(); break;
            case 0x14: e.dma = v; break;
            }
            return;
        }
        switch (a)
        {
        case OG_OTGINT: R(a) &= ~v; irqUpdate(); return;
        case OG_RSTCTL:
            if (v & 1) { coreReset(); return; }
            if (host.active) { host.flush(v & 1u << 5 ? (int)(v >> 6 & 31) : -1, (v & 1u << 4) != 0); return; }
            if (v & 1u << 4) { rx.clear(); rxNow.clear(); rxPos = 0; }
            if (v & 1u << 5) { const uint32_t f = v >> 6 & 31; for (int n = 0; n < OTG_NEP; n++) if (f == 16 || (int)f == n) flushTx(n); }
            irqUpdate();
            return;
        case OG_INTSTS:
            R(a) &= ~(v & ~(uint32_t)(GI_INNAK | GI_OUTNAK));
            if (v & GI_SOF) sofClr = now_ns() / 1000000;
            irqUpdate();
            return;
        case OG_INTMSK: { const bool sof = (v & ~R(a) & GI_SOF) != 0; R(a) = v; irqUpdate(); if (sof) sofArm(); return; }
        case OG_USBCFG:
            R(a) = v; checkAttach(); return;
        case OD_CTL:
            if (v & 1u << 7) R(OG_INTSTS) |= GI_INNAK;
            if (v & 1u << 8) R(OG_INTSTS) &= ~(uint32_t)GI_INNAK;
            if (v & 1u << 9) R(OG_INTSTS) |= GI_OUTNAK;
            if (v & 1u << 10) R(OG_INTSTS) &= ~(uint32_t)GI_OUTNAK;
            R(a) = v & ~0x780u;
            checkAttach();
            irqUpdate();
            kick();
            return;
        case OG_AHBCFG: case OD_IEPMSK: case OD_OEPMSK: case OD_AINTMSK: case OD_EMPMSK: R(a) = v; irqUpdate(); return;
        case OG_RXSTSR: case OG_RXSTSP: case OD_STS: case OD_AINT: case OG_SNPSID: return;
        }
        R(a) = v;
    }

    // ---- the bus: what the endpoints answer -----------------------------------------------------------------
    bool inReady(int n)
    {
        const Ep& e = in[n];
        if (!(e.ctl & EC_ENA) || (e.ctl & EC_NAKSTS) || (R(OG_INTSTS) & GI_INNAK) || !pkts(e)) return false;
        return !tx[n].pk.empty() || (xfer(e) == 0 && tx[n].part.empty());          // a packet, or one of length 0
    }
    std::vector<uint8_t> inTake(int n)
    {
        std::vector<uint8_t> d;
        TxF& T = tx[n];
        if (!T.pk.empty()) { d = std::move(T.pk.front()); T.pk.pop_front(); T.words -= (int)(d.size() + 3) / 4; }
        Ep& e = in[n];
        setTsiz(e, xfer(e), pkts(e) - 1);
        if (!pkts(e)) { e.ctl &= ~(uint32_t)EC_ENA; e.intr |= EI_XFRC; }
        irqUpdate();
        return d;
    }
    bool outReady(int n, size_t len)
    {
        const Ep& e = out[n];
        return (e.ctl & EC_ENA) && !(e.ctl & EC_NAKSTS) && !(R(OG_INTSTS) & GI_OUTNAK) && pkts(e) && rxWords() + (int)(len + 3) / 4 + 2 <= (int)(R(OG_RXFSIZ) & 0xFFFF);
    }
    void outGive(int n, const std::vector<uint8_t>& d)
    {
        Ep& e = out[n];
        rxPush(n, 2, d);
        setTsiz(e, xfer(e) - std::min<uint32_t>(xfer(e), (uint32_t)d.size()), pkts(e) - 1);
        if (!pkts(e) || (int)d.size() < mps(n, e.ctl)) { e.ctl = (e.ctl & ~(uint32_t)EC_ENA) | EC_NAKSTS; rxPush(n, 3, {}); }
        irqUpdate();
    }
    void setupGive(const uint8_t* s)
    {
        in[0].ctl = (in[0].ctl & ~(uint32_t)EC_STALL) | EC_NAKSTS;
        out[0].ctl = (out[0].ctl & ~(uint32_t)EC_STALL) | EC_NAKSTS;
        rxPush(0, 6, std::vector<uint8_t>(s, s + 8));
        rxPush(0, 4, {});
        irqUpdate();
    }

    // ---- virtual PC -----------------------------------------------------------------------------------------
    enum HState { H_OFF, H_ATTACH, H_RESET, H_RUN, H_FAIL };
    HState hs = H_OFF;
    int64_t hAt = 0;                                 // end of the state's wait
    typedef std::function<void(bool, const std::vector<uint8_t>&)> CtlDone;
    struct Ctl { uint8_t s[8]; std::vector<uint8_t> data; CtlDone done; int64_t wait; };
    std::deque<Ctl> ctl;
    int stage = 0;                                   // 0 SETUP, 1 data in, 2 data out, 3 status in, 4 status out
    size_t ctlPos = 0;
    int64_t ctlAt = 0, ctlEnd = 0;                   // not before / no answer after
    bool busy = false;
    int64_t busAt = 0;
    struct Pipe { int ep; bool in; int size; int64_t every, next; int kind; int hid; std::deque<std::vector<uint8_t>> q; };
    enum { PK_CDC, PK_HID, PK_MSC, PK_MIDI, PK_VENDOR, PK_CDC2, PK_SPK, PK_MIC };          // Pipe::kind
    std::vector<Pipe> pipes;
    size_t turn = 0;
    std::vector<HidPipe> hid;
    bool haveCdc = false, configured = false;
    std::deque<uint8_t> term;                        // the PC's buffer: bytes the terminal has not shown yet
    bool termBusy = false;
    std::deque<uint8_t> typed;                       // from the terminal
    uint8_t leds = 1;                                // Num Lock on
    std::string line;                                // keyboard text for the log
    int64_t lineAt = 0;
    bool midLine = false;                            // the terminal's cursor is not at the start of a line
    int mx = 0, my = 0, mw = 0, mp = 0;              // mouse movement not yet shown
    int64_t mAt = 0;

    #include "usbpc.inc"

    void checkAttach()
    {
        const bool hostMode = (R(OG_USBCFG) >> 29 & 1) != 0;
        if (hostMode && owns() && !told)
        {
            told = true;
            host.build(g_usbDev);
            toModel(E32_EV_USB, 0, 3, (uint32_t)host.devs.size());
            std::string l;
            for (VUsb* d : host.devs) l += (l.empty() ? "" : ", ") + d->name;
            elog("the sketch is a USB host (IO19 / IO20); plugged in: %s", l.empty() ? "nothing (--usb-dev)" : l.c_str());
        }
        host.setMode(hostMode, owns());
        const bool want = owns() && !(R(OD_CTL) & 2) && !(R(OG_USBCFG) & 1u << 29) && (R(OG_AHBCFG) & 1);
        if (want && !told)
        {
            told = true;
            toModel(E32_EV_USB, 0, 2);
            elog("the sketch uses USB OTG (IO19 / IO20)%s", g_usbHost ? "" : ", no USB host: nobody sees this device");
        }
        if (want && g_usbHost && hs == H_OFF) { hs = H_ATTACH; hAt = now_ns() + 100000000; arm(hAt); }
        else if (!want && hs != H_OFF) detach();
    }
    void detach()
    {
        if (hs == H_RUN) elog("USB: device disconnected");
        flushText();
        hs = H_OFF;
        realOff();
        ctl.clear(); pipes.clear(); hid.clear(); typed.clear();
        stage = 0; busy = false; haveCdc = configured = false;
        mx = my = mw = mp = 0;
        pcClear();
    }
    void arm(int64_t t) { q_timer_mod_ns(&busTm, t); }
    static int64_t busNs(size_t bytes) { return (int64_t)(bytes + 13) * 8 * 1000 / 12; }

    // next transaction that can be done now: -1 control, 0.. pipe, -2 none ('at' = when to look again)
    int pick(int64_t now, int64_t& at, size_t& len)
    {
        at = INT64_MAX;
        len = 0;
        if (!ctl.empty())
        {
            const bool st = stage && ((in[0].ctl | out[0].ctl) & EC_STALL);
            if (now < ctlAt) at = ctlAt;
            else if (st || (stage == 0 && rx.empty()) || ((stage == 1 || stage == 3) && inReady(0)) || ((stage == 2 || stage == 4) && outReady(0, 64)))
            {
                len = stage == 0 ? 8 : stage == 1 && !tx[0].pk.empty() ? tx[0].pk.front().size() : stage == 2 ? 64 : 0;
                return -1;
            }
            else at = stage ? std::max(ctlEnd, now + 1000) : now + 1000000;
        }
        for (size_t k = 0; k < pipes.size(); k++)
        {
            const size_t i = (turn + 1 + k) % pipes.size();
            Pipe& P = pipes[i];
            size_t n = 0;
            if (P.kind >= PK_SPK)                    // isochronous: every ms, ready or not
            {
                if (P.next > now) { at = std::min(at, P.next); continue; }
                len = P.in ? (tx[P.ep].pk.empty() ? 0 : tx[P.ep].pk.front().size()) : (size_t)P.size;
                return (int)i;
            }
            if (P.in)
            {
                if (!inReady(P.ep) || (P.kind == PK_CDC && term.size() >= PC_BUF)) continue;
                n = tx[P.ep].pk.empty() ? 0 : tx[P.ep].pk.front().size();
            }
            else
            {
                n = P.kind == PK_CDC ? std::min(typed.size(), (size_t)P.size) : P.q.empty() ? 0 : P.q.front().size();
                if (!n || !outReady(P.ep, n)) continue;
            }
            if (P.next > now) { at = std::min(at, P.next); continue; }
            len = n;
            return (int)i;
        }
        return -2;
    }
    void kick()                                      // something changed: start a transaction if the bus is free
    {
        if (hs != H_RUN || busy) return;
        mscStall();
        const int64_t now = now_ns();
        int64_t at; size_t len;
        if (pick(now, at, len) != -2) { busy = true; busAt = now + busNs(len); arm(busAt); }
        else if (at != INT64_MAX) arm(at);
    }
    void tick()
    {
        if (host.active) { host.tick(); return; }
        const int64_t now = now_ns();
        switch (hs)
        {
        case H_ATTACH:
            if (now < hAt) { arm(hAt); return; }
            for (int n = 0; n < OTG_NEP; n++) { in[n].ctl &= ~(uint32_t)EC_ENA; out[n].ctl &= ~(uint32_t)EC_ENA; flushTx(n); }
            rx.clear();
            hs = H_RESET; hAt = now + 10000000; arm(hAt);
            R(OG_INTSTS) |= GI_USBRST;
            irqUpdate();
            return;
        case H_RESET:
            if (now < hAt) { arm(hAt); return; }
            hs = H_RUN;
            sofClr = now / 1000000;
            R(OG_INTSTS) |= GI_ENUMDNE;
            irqUpdate();
            sofArm();
            enumerate();
            return;
        case H_RUN: break;
        default: return;
        }
        if (busy && now < busAt) { arm(busAt); return; }
        busy = false;
        if (!ctl.empty() && stage && now >= ctlEnd && now >= ctlAt)
        {
            elog("USB: the device does not answer a control request (%02X %02X): the PC gives up", ctl.front().s[0], ctl.front().s[1]);
            realOff(); hs = H_FAIL; ctl.clear(); pipes.clear();
            return;
        }
        int64_t at; size_t len;
        const int w = pick(now, at, len);
        if (w == -1) ctlStep(now);
        else if (w >= 0) pipeStep(w, now);
        kick();
    }

    void request(uint8_t type, uint8_t req, uint16_t val, uint16_t idx, uint16_t len, CtlDone done, std::vector<uint8_t> data = {}, int64_t wait = 0)
    {
        Ctl c = { { type, req, (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)idx, (uint8_t)(idx >> 8), (uint8_t)len, (uint8_t)(len >> 8) }, std::move(data), std::move(done), wait };
        ctl.push_back(std::move(c));
        if (ctl.size() == 1) { stage = 0; ctlAt = now_ns() + wait; }
    }
    void ctlFinish(bool ok)
    {
        Ctl c = std::move(ctl.front());
        ctl.pop_front();
        stage = 0;
        if (log) elog("USB control %02X %02X %02X%02X %02X%02X len %u: %s, %u bytes at %.6f s", c.s[0], c.s[1], c.s[3], c.s[2], c.s[5], c.s[4], c.s[6] | c.s[7] << 8, ok ? "ok" : "STALL", (unsigned)c.data.size(), now_ns() / 1e9);
        if (!ctl.empty()) ctlAt = now_ns() + ctl.front().wait;
        if (c.done) c.done(ok, c.data);
    }
    void ctlStep(int64_t now)
    {
        Ctl& c = ctl.front();
        const size_t want = c.s[6] | (size_t)c.s[7] << 8;
        const bool dirIn = (c.s[0] & 0x80) != 0;
        if (stage && ((in[0].ctl | out[0].ctl) & EC_STALL)) { ctlFinish(false); return; }
        switch (stage)
        {
        case 0:
            ctlEnd = now + 5000000000LL;
            ctlPos = 0;
            if (dirIn) c.data.clear();
            stage = want == 0 ? 3 : dirIn ? 1 : 2;
            setupGive(c.s);
            return;
        case 1:
        {
            const std::vector<uint8_t> d = inTake(0);
            c.data.insert(c.data.end(), d.begin(), d.end());
            if ((int)d.size() < mps(0, in[0].ctl) || c.data.size() >= want) stage = 4;
            return;
        }
        case 2:
        {
            const size_t n = std::min<size_t>(mps(0, out[0].ctl), c.data.size() - ctlPos);
            outGive(0, std::vector<uint8_t>(c.data.begin() + ctlPos, c.data.begin() + ctlPos + n));
            ctlPos += n;
            if (ctlPos >= c.data.size()) stage = 3;
            return;
        }
        case 3: inTake(0); ctlFinish(true); return;
        case 4: outGive(0, {}); ctlFinish(true); return;
        }
    }
    void pipeStep(int i, int64_t now)
    {
        turn = (size_t)i;
        Pipe& P = pipes[i];
        if (P.every) P.next = (now / 1000000 + P.every) * 1000000;
        if (P.kind >= PK_SPK) { isoStep(P, now); return; }
        if (P.in)
        {
            const int kind = P.kind, h = P.hid;      // (P may move: a driver can add pipes)
            const std::vector<uint8_t> d = inTake(P.ep);
            switch (kind)
            {
            case PK_CDC: term.insert(term.end(), d.begin(), d.end()); termKick(); break;
            case PK_HID: if (!d.empty()) hidReport(hid[h], h, d); break;
            case PK_MSC: mscIn(d); break;
            case PK_MIDI: midiIn(d); break;
            case PK_VENDOR: if (!d.empty()) vendorText("vendor", d.data(), d.size()); break;
            case PK_CDC2: cdc2Text(d); break;
            }
        }
        else if (P.kind == PK_CDC)
        {
            const size_t n = std::min(typed.size(), (size_t)P.size);
            const std::vector<uint8_t> d(typed.begin(), typed.begin() + n);
            typed.erase(typed.begin(), typed.begin() + n);
            outGive(P.ep, d);
        }
        else { const std::vector<uint8_t> d = P.q.front(); P.q.pop_front(); outGive(P.ep, d); }
    }

    // isochronous: DIEPCTL / DOEPCTL bit 16 = the frame (even / odd) the endpoint is armed for
    void isoStep(Pipe& P, int64_t now)
    {
        const uint32_t odd = (uint32_t)(now / 1000000) & 1;
        const Ep& e = P.in ? in[P.ep] : out[P.ep];
        const bool mine = (e.ctl & EC_ENA) && (e.ctl >> 16 & 1) == odd;
        if (!P.in)
        {
            const std::vector<uint8_t> d = tone();   // a packet nobody waits for is lost
            if (mine && outReady(P.ep, d.size())) outGive(P.ep, d); else spk.lost++;
        }
        else if (mine && inReady(P.ep)) micIn(inTake(P.ep));
        else if (mine) { R(OG_INTSTS) |= 1u << 20; irqUpdate(); }                      // incomplete isochronous IN transfer
    }

    // ---- enumeration ----------------------------------------------------------------------------------------
    static std::string text16(const std::vector<uint8_t>& d)
    {
        std::string s;
        for (size_t i = 2; i + 1 < d.size(); i += 2) s += d[i + 1] == 0 && d[i] >= 32 && d[i] < 127 ? (char)d[i] : '?';
        return s;
    }
    void enumerate()
    {
        elog("USB: device connected, the PC enumerates it (%.3f s)", now_ns() / 1e9);
        request(0x80, 6, 0x0100, 0, 64, [this](bool ok, const std::vector<uint8_t>& d)
        {
            if (!ok || d.size() < 18) { elog("USB: no device descriptor"); hs = H_FAIL; return; }
            const std::vector<uint8_t> dev = d;
            request(0x00, 5, 5, 0, 0, nullptr);
            request(0x80, 6, 0x0200, 0, 9, [this, dev](bool ok2, const std::vector<uint8_t>& c)
            {
                if (!ok2 || c.size() < 9) { elog("USB: no configuration descriptor"); hs = H_FAIL; return; }
                request(0x80, 6, 0x0200, 0, (uint16_t)(c[2] | c[3] << 8), [this, dev](bool ok3, const std::vector<uint8_t>& cfg)
                {
                    if (!ok3 || cfg.size() < 9) { elog("USB: no configuration descriptor"); hs = H_FAIL; return; }
                    request(0x80, 6, 0x0300, 0, 255, nullptr);
                    for (int k = 14; k <= 15; k++)
                        if (dev[k]) request(0x80, 6, (uint16_t)(0x0300 | dev[k]), 0x0409, 255, [this, dev, k](bool ok4, const std::vector<uint8_t>& s)
                        { if (ok4) elog("USB: %s \"%s\"", k == 14 ? "maker" : "product", text16(s).c_str()); });
                    elog("USB: VID %04X PID %04X", dev[8] | dev[9] << 8, dev[10] | dev[11] << 8);
                    request(0x00, 9, cfg[5], 0, 0, [this, cfg](bool ok5, const std::vector<uint8_t>&) 
                    {
                        if (ok5) { drivers(cfg); return; }
                        int in = 0; for (size_t i = 0; i + 6 < cfg.size() && cfg[i] >= 2; i += cfg[i]) if (cfg[i + 1] == 5 && cfg[i + 2] & 0x80) in |= 1 << (cfg[i + 2] & 15);
                        int n = 0; for (int b = 1; b < 16; b++) n += in >> b & 1;
                        elog("USB: WARNING: the device refused its configuration, so the PC cannot use it%s", n > 4 ? " (too many USB devices in one sketch: the ESP32-S3 has only 4 IN endpoints besides endpoint 0; also on a chip)" : "");
                    });
                });
            }, {}, 3000000);                         // 2 ms recovery time after SET_ADDRESS
        }, {}, 10000000);                            // 10 ms recovery time after the reset (TinyUSB needs it)
        kick();
    }
    void drivers(const std::vector<uint8_t>& c)      // the PC loads a driver per interface
    {
        configured = true;
        int cls = -1, sub = 0, itf = 0, cdcItf = -1, cdcItf2 = -1, alt = 0, hidIdx = -1, nCdc = 0, eps[8] = {};
        Stream as;                                   // the audio streaming interface that is read now
        std::string names;
        for (size_t i = 0; i + 1 < c.size() && c[i] >= 2 && i + c[i] <= c.size(); i += c[i])
        {
            const uint8_t* p = &c[i];
            if (p[1] == 4 && p[0] >= 9)
            {
                itf = p[2]; alt = p[3]; cls = p[5]; sub = p[6]; hidIdx = -1;
                if (cls == 1 && sub == 2) { as = Stream(); as.itf = itf; as.alt = alt; if (p[7] == 0x20) cls = -2; }
                if (alt) continue;
                const char* nm = cls == 2 ? "serial port (CDC)" : cls == 3 ? "HID" : cls == 8 ? (sub == 6 && p[7] == 0x50 ? "USB drive (MSC)" : "drive of an old type (not simulated)")
                               : cls == 1 && sub == 1 ? (p[7] == 0x20 ? "sound card of audio class 2 (not simulated)" : !midiAt(c, i) ? "sound card" : "MIDI") : cls == 0xFE ? "DFU (not simulated)" : cls == 0xFF ? "vendor"
                               : cls == 0x0E ? "video (not simulated)" : cls == 0xE0 ? "wireless / network (not simulated)" : nullptr;
                if (nm) { if (!names.empty()) names += ", "; names += nm; }
                if (cls == 2)
                {
                    nCdc++;
                    if (nCdc == 1) cdcItf = itf; else if (nCdc == 2) { cdcItf2 = itf; names += " no. 2 (its text: in the log)"; } else names += " (not opened)";
                }
                if (cls == 3) { hidIdx = (int)hid.size(); hid.emplace_back(); }
                if (cls == 8 && sub == 6 && p[7] == 0x50 && mscItf < 0) mscItf = itf;
            }
            else if (p[1] == 0x24 && cls == 1 && sub == 1 && p[0] >= 7 && p[2] == 6 && !fuId) { fuId = p[3]; fuItf = itf; }        // feature unit
            else if (p[1] == 0x24 && cls == 1 && sub == 2 && p[0] >= 8 && p[2] == 2)                                                // format type I
            {
                as.ch = p[4]; as.sub = p[5]; as.bits = p[6];
                for (int k = 0; k < std::max<int>(p[7], p[7] ? 0 : 2) && 8 + 3 * k + 2 < p[0]; k++) as.freq.push_back(le(p + 8 + 3 * k, 3));
            }
            else if (p[1] == 0x21 && cls == 3 && !alt && hidIdx >= 0 && p[0] >= 9)       // HID descriptor: size of the report descriptor
            {
                const int h = hidIdx;
                request(0x21, 0x0A, 0, (uint16_t)itf, 0, nullptr);                         // SET_IDLE
                request(0x81, 6, 0x2200, (uint16_t)itf, (uint16_t)(p[7] | p[8] << 8), [this, h](bool ok, const std::vector<uint8_t>& d)
                {
                    if (!ok) return;
                    hid[h].parse(d);
                    std::set<uint32_t> apps;
                    for (const HidField& F : hid[h].f) if (apps.insert(F.app).second) elog("USB HID: %s", appName(F.app));
                    sendLeds(h);
                });
            }
            else if (p[1] == 5 && p[0] >= 7)
            {
                const int ep = p[2] & 15, size = (p[4] | p[5] << 8) & 0x7FF, type = p[3] & 3;
                const bool epIn = (p[2] & 0x80) != 0;
                if (ep == 0 || ep >= OTG_NEP || !size) continue;
                if (cls == 1 && sub == 2 && type == 1 && (p[3] >> 4 & 3) == 0)             // sound data
                {
                    Stream& S = epIn ? mic : spk;
                    if (S.itf < 0 && as.ch && as.sub && as.sub <= 4) { S = as; S.ep = ep; S.size = size; }
                    continue;
                }
                if (alt) continue;
                int kind = -1;
                if (cls == 0x0A && type == 2 && nCdc >= 1 && nCdc <= 2) kind = nCdc == 1 ? PK_CDC : PK_CDC2;
                else if (cls == 8 && type == 2 && itf == mscItf) kind = PK_MSC;
                else if (cls == 1 && sub == 3) kind = PK_MIDI;
                else if (cls == 0xFF && type != 1) kind = PK_VENDOR;
                else if (cls == 3 && type == 3) kind = PK_HID;
                if (kind < 0 || (eps[kind] >> (epIn ? 1 : 0) & 1 && kind != PK_HID)) continue;                                    // one pair per driver
                eps[kind] |= epIn ? 2 : 1;
                pipes.push_back({ ep, epIn, size, type == 3 ? std::max<int64_t>(1, p[6]) : 0, 0, kind, hidIdx, {} });
            }
        }
        elog("USB: ready: %s (%.3f s)", names.empty() ? "no known interface" : names.c_str(), now_ns() / 1e9);
        const uint32_t b = g_usbBaud > 0 ? (uint32_t)g_usbBaud : 115200u;
        const std::vector<uint8_t> coding = { (uint8_t)b, (uint8_t)(b >> 8), (uint8_t)(b >> 16), (uint8_t)(b >> 24), 0, 0, 8 };
        if (cdcItf >= 0)
        {
            haveCdc = true;
            request(0x21, 0x20, 0, (uint16_t)cdcItf, 7, nullptr, coding);
            request(0x21, 0x22, 3, (uint16_t)cdcItf, 0, [this](bool, const std::vector<uint8_t>&) { elog("USB: serial port opened (%.3f s)", now_ns() / 1e9); });
        }
        if (cdcItf2 >= 0)
        {
            request(0x21, 0x20, 0, (uint16_t)cdcItf2, 7, nullptr, coding);
            request(0x21, 0x22, 3, (uint16_t)cdcItf2, 0, nullptr);
        }
        if (mscItf >= 0) mscBegin = now_ns() + 30000000;    // a PC starts its drivers one after the other
        if (spk.itf >= 0 || mic.itf >= 0) audioStart();
        request(0x80, 0, 0, 0, 2, [this](bool, const std::vector<uint8_t>&) { typeHelp(); });      // (after all of the requests above)
    }
    // the audio control interface at c[i]: does a MIDI streaming interface follow it?
    static bool midiAt(const std::vector<uint8_t>& c, size_t i)
    {
        for (i += c[i]; i + 8 < c.size() && c[i] >= 2; i += c[i]) if (c[i + 1] == 4) return c[i + 5] == 1 && c[i + 6] == 3;
        return false;
    }

    // ---- terminal (port 3) ----------------------------------------------------------------------------------
    void termKick()
    {
        if (termBusy || term.empty()) return;
        const size_t n = g_usbBaud > 0 ? std::min<size_t>(term.size(), 16) : term.size();
        for (size_t i = 0; i < n; i++) { toModel(E32_EV_UART_TX, USB_PORT, term.front()); term.pop_front(); }
        if (g_usbBaud > 0) { termBusy = true; q_timer_mod_ns(&termTm, now_ns() + (int64_t)n * 10 * 1000000000LL / g_usbBaud); }
    }
    void termTick() { termBusy = false; termKick(); kick(); }
    void type(uint8_t b) { if (host.active) host.type(b); else if (haveCdc && hs == H_RUN) { typed.push_back(b); kick(); } else pcType(b); }

    // ---- HID reports as text --------------------------------------------------------------------------------
    static const char* appName(uint32_t a)
    {
        switch (a)
        {
        case 0x10006: return "keyboard";
        case 0x10002: return "mouse";
        case 0x10004: case 0x10005: return "gamepad";
        case 0x10080: return "system keys";
        case 0xC0001: return "media keys";
        }
        if (a >> 16 >= 0xFF00) return "vendor data";
        return "other report (not shown)";
    }
    void termText(const std::string& s) { if (term.size() < 65536) term.insert(term.end(), s.begin(), s.end()); termKick(); }
    void show(const std::string& s)                  // no serial port on this device: the terminal shows what the PC gets
    {
        if (haveCdc || s.empty()) return;
        midLine = s.back() != '\n';
        termText(s);
    }
    void flushText() { if (!line.empty()) { elog("USB keyboard: \"%s\"", line.c_str()); line.clear(); } }
    void note(const std::string& s) { flushText(); elog("USB %s", s.c_str()); show((midLine ? "\r\n[" : "[") + s + "]\r\n"); }
    void sendLeds(int h)
    {
        for (const HidField& F : hid[h].f)
        {
            if (!F.output || F.app != 0x10006) continue;
            std::vector<uint8_t> d;
            if (hid[h].ids) d.push_back((uint8_t)F.id);
            d.push_back(leds);
            for (Pipe& P : pipes) if (!P.in && P.kind == 1 && P.hid == h) { P.q.push_back(d); kick(); return; }
            return;                                  // (no OUT endpoint: LEDs not sent)
        }
    }
    void key(int h, int u, int mod)
    {
        static const char lo[] = "abcdefghijklmnopqrstuvwxyz1234567890\n\x1b\b\t -=[]\\#;'`,./", up[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*()\n\x1b\b\t _+{}|~:\"~<>?";
        static const char pad[] = "/*-+\n1234567890.";
        static const char* const nav[] = { "PrtSc", "ScrollLock", "Pause", "Insert", "Home", "PageUp", "Delete", "End", "PageDown", "Right", "Left", "Down", "Up", "NumLock" };
        if (u == 0x39 || u == 0x53 || u == 0x47) { leds ^= u == 0x39 ? 2 : u == 0x53 ? 1 : 4; sendLeds(h); }
        const bool shift = (mod & 0x22) != 0;
        char c = 0;
        std::string nm;
        if (u >= 4 && u <= 0x38) { c = (shift ? up : lo)[u - 4]; if (u <= 0x1D && (leds & 2)) c ^= 0x20; }
        else if (u >= 0x54 && u <= 0x63) c = pad[u - 0x54];
        else if (u == 0x39) nm = "CapsLock";
        else if (u >= 0x3A && u <= 0x45) nm = "F" + std::to_string(u - 0x39);
        else if (u >= 0x46 && u <= 0x53) nm = nav[u - 0x46];
        else if (u == 0x65) nm = "Menu";
        else if (u >= 0x68 && u <= 0x73) nm = "F" + std::to_string(u - 0x68 + 13);
        else { char b[16]; sprintf_s(b, "key 0x%02X", u); nm = b; }
        if (c == 0x1B) { c = 0; nm = "Esc"; }
        if (mod & ~0x22)                             // Ctrl / Alt / Win: a shortcut
        {
            if (c) nm = c == '\n' ? "Enter" : c == '\b' ? "Backspace" : c == '\t' ? "Tab" : c == ' ' ? "Space" : std::string(1, u <= 0x1D && u >= 4 ? up[u - 4] : lo[std::min(u - 4, 0x34)]);
            nm = std::string(mod & 0x11 ? "Ctrl+" : "") + (mod & 0x44 ? "Alt+" : "") + (mod & 0x88 ? "Win+" : "") + (shift ? "Shift+" : "") + nm;
            c = 0;
        }
        lineAt = now_ns();
        if (c == '\n') { show("\r\n"); flushText(); }
        else if (c)
        {
            show(std::string(1, c));
            line += c == '\b' ? "<Backspace>" : c == '\t' ? "<Tab>" : std::string(1, c);
            if (line.size() > 200) flushText();
        }
        else { show("[" + nm + "]"); line += "[" + nm + "]"; }
    }
    // ---- the same input for the real PC (--usb-real) ----
    bool realUsed = false;
    int rpKey = 0;                                   // held key: repeated after 500 ms, 30 times a second, as a PC does
    int64_t rpAt = 0;
    void realIn(int kind, int b, int c) { realUsed = true; toModel(E32_EV_USB_HID, (uint16_t)kind, (uint32_t)b, (uint32_t)c); }
    void realOff() { rpKey = 0; if (realUsed) { realUsed = false; toModel(E32_EV_USB_HID, 5, 0, 0); } }
    void realReport(HidPipe& H, uint32_t app, const std::set<int>& old, const std::set<int>& now, int mod, std::map<uint32_t, int>& axis, bool rel)
    {
        const int kind = app == 0x10006 ? 0 : app == 0xC0001 ? 1 : app == 0x10002 && rel ? 3 : -1;
        if (kind < 0) return;                        // gamepad, power / sleep keys, touch screen like pointers: only text
        if (kind == 3 && (axis[0x10030] || axis[0x10031])) realIn(2, axis[0x10030], axis[0x10031]);
        if (kind == 0)
        {
            int& m = H.mods[app];
            for (int i = 0; i < 8; i++) if ((m ^ mod) >> i & 1) realIn(0, 0xE0 + i, mod >> i & 1);
            m = mod;
        }
        for (int u : old) if (!now.count(u) && (kind || u > 3)) { realIn(kind, u, 0); if (!kind && u == rpKey) rpKey = 0; }
        for (int u : now) if (!old.count(u) && (kind || u > 3)) { realIn(kind, u, 1); if (!kind) { rpKey = u; rpAt = now_ns() + 500000000; } }
        if (kind == 3 && (axis[0x10038] || axis[0xC0238])) realIn(4, axis[0x10038], axis[0xC0238]);
    }
    void hidReport(HidPipe& H, int h, const std::vector<uint8_t>& pkt)
    {
        const int id = H.ids ? pkt[0] : 0;
        const std::vector<uint8_t> r(pkt.begin() + (H.ids ? 1 : 0), pkt.end());
        if (log) { std::string s; char b[8]; for (uint8_t x : pkt) { sprintf_s(b, " %02X", x); s += b; } elog("USB HID report:%s at %.6f s", s.c_str(), now_ns() / 1e9); }
        for (const HidField& F : H.f) if (!F.output && F.id == id && F.app >> 16 >= 0xFF00) { vendorReport(r); return; }
        uint32_t app = 0;
        std::set<int> now;                           // keys / buttons that are down in this report
        int mod = 0;
        std::map<uint32_t, int> axis;
        bool rel = false;
        for (const HidField& F : H.f)
        {
            if (F.output || F.id != id) continue;
            app = F.app;
            for (int i = 0; i < F.count; i++)
            {
                const uint32_t raw = HidPipe::bitsAt(r, F.ofs + i * F.bits, F.bits);
                if (!F.var)
                {
                    const uint32_t u = (int)raw >= F.lmin ? HidPipe::usageOf(F, raw - (uint32_t)F.lmin) : 0;
                    if (u & 0xFFFF) now.insert((int)(u & 0xFFFF));
                    continue;
                }
                const uint32_t u = HidPipe::usageOf(F, (uint32_t)i);
                if (u >> 16 == 7 && (u & 0xFFFF) >= 0xE0 && (u & 0xFFFF) <= 0xE7) { if (raw) mod |= 1 << ((u & 0xFFFF) - 0xE0); }
                else if (F.bits == 1) { if (raw) now.insert((int)(u & 0xFFFF)); }
                else { if (u == 0x10030) rel = F.rel; axis[u] = F.lmin < 0 && F.bits < 32 && (raw >> (F.bits - 1) & 1) ? (int)(raw | ~0u << F.bits) : (int)raw; }
            }
        }
        std::set<int>& old = H.down[app];
        if (g_usbReal) realReport(H, app, old, now, mod, axis, rel);
        char b[120];
        switch (app)
        {
        case 0x10006: for (int u : now) if (u > 3 && !old.count(u)) key(h, u, mod); break;
        case 0x10002:
        {
            static const char* const bn[] = { "left", "right", "middle", "back", "forward" };
            if (now != old) showMouse();
            for (int u = 1; u <= 5; u++) if (now.count(u) != old.count(u)) note(std::string("mouse ") + bn[u - 1] + (now.count(u) ? " down" : " up"));
            if (mx == 0 && my == 0 && mw == 0 && mp == 0) mAt = now_ns();
            mx += axis[0x10030]; my += axis[0x10031]; mw += axis[0x10038]; mp += axis[0xC0238];
            break;
        }
        case 0xC0001:
            for (int u : now) if (!old.count(u))
            {
                const char* n = u == 0xE9 ? "volume up" : u == 0xEA ? "volume down" : u == 0xE2 ? "mute" : u == 0xCD ? "play / pause" : u == 0xB5 ? "next track" : u == 0xB6 ? "previous track" : u == 0xB7 ? "stop" : "";
                sprintf_s(b, "media key 0x%03X %s", u, n);
                note(b);
            }
            break;
        case 0x10080: for (int u : now) if (!old.count(u)) note(std::string("system key ") + (u == 0x81 ? "power off" : u == 0x82 ? "sleep" : u == 0x83 ? "wake up" : "?")); break;
        case 0x10004: case 0x10005:
        {
            std::string s = "gamepad";
            for (const auto& a : axis) { sprintf_s(b, " %s %d", a.first == 0x10030 ? "X" : a.first == 0x10031 ? "Y" : a.first == 0x10032 ? "Z" : a.first == 0x10033 ? "Rx" : a.first == 0x10034 ? "Ry" : a.first == 0x10035 ? "Rz" : a.first == 0x10039 ? "hat" : "?", a.second); s += b; }
            s += " buttons";
            for (int u : now) s += " " + std::to_string(u);
            if (now.empty()) s += " none";
            if (s != H.last[app]) { H.last[app] = s; note(s); }
            break;
        }
        }
        old = now;
    }
    void showMouse()
    {
        if (!mx && !my && !mw && !mp) return;
        char b[120];
        std::string s = "mouse";
        if (mx || my) { sprintf_s(b, " move %d, %d", mx, my); s += b; }
        if (mw) { sprintf_s(b, " wheel %d", mw); s += b; }
        if (mp) { sprintf_s(b, " pan %d", mp); s += b; }
        mx = my = mw = mp = 0;
        note(s);
    }
    void slice()                                     // every lockstep slice: text and movements that stopped
    {
        host.slice();
        if (hs != H_RUN) return;
        const int64_t now = now_ns();
        pcSlice(now);
        if (rpKey && now >= rpAt) { rpAt = now + 33000000; realIn(0, rpKey, 1); }
        if (!line.empty() && now - lineAt > 200000000) flushText();
        if ((mx || my || mw || mp) && now - mAt > 50000000) showMouse();
    }

    // ---- resets -----------------------------------------------------------------------------------------------
    void periphReset() { R(OG_USBCFG) = 0; coreReset(); }              // SYSTEM_USB_RST
    void chipReset()
    {
        phyConf = 0;
        told = false;
        memset(wrap, 0, sizeof(wrap));
        wrap[0] = 7u << 18;                          // pads and clocks on
        term.clear();
        midLine = false;
        R(OG_USBCFG) = 0;
        coreReset();
    }
};
static UsbOtg g_otg;
static int g_otgTrace = 0;                           // ETREE_USBTRACE=n: log n register accesses
static uint64_t usbotg_read(void*, uint64_t addr, unsigned)
{
    const uint32_t v = g_otg.rd((uint32_t)addr & 0xFFFC);
    if (g_otgTrace > 0) { g_otgTrace--; elog("USB rd %04X = %08X at %.6f", (uint32_t)addr, v, now_ns() / 1e9); }
    return v;
}
static void usbotg_write(void*, uint64_t addr, uint64_t data, unsigned)
{
    if (g_otgTrace > 0) { g_otgTrace--; elog("USB wr %04X = %08X at %.6f", (uint32_t)addr, (uint32_t)data, now_ns() / 1e9); }
    g_otg.wr((uint32_t)addr & 0xFFFC, (uint32_t)data);
}
static uint64_t usbwrap_read(void*, uint64_t addr, unsigned) { return g_otg.wrap[(addr & 0x3FC) / 4]; }
static void usbwrap_write(void*, uint64_t addr, uint64_t data, unsigned) { g_otg.wrap[(addr & 0x3FC) / 4] = (uint32_t)data; }
static void usbotgInstall()
{
    g_otg.log = getenv("ETREE_USBLOG") != nullptr;
    if (const char* n = getenv("ETREE_USBTRACE")) g_otgTrace = atoi(n);
    g_otg.irq = irqOf(ETS_USB_INTR_SOURCE);
    q_timer_init_full(&g_otg.busTm, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_otg.tick(); }, nullptr);
    q_timer_init_full(&g_otg.sofTm, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_otg.sofTick(); }, nullptr);
    q_timer_init_full(&g_otg.termTm, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_otg.termTick(); }, nullptr);
    g_otg.host.reg = g_otg.reg;
    g_otg.host.changed = [] { g_otg.irqUpdate(); g_otg.sofArm(); };
    g_otg.host.armTimer = [](int64_t t) { g_otg.arm(t); };
    g_otg.host.say = [](const std::string& t) { if (g_usbHost) g_otg.termText(t); };
    g_otg.chipReset();
    installBlock("etree.usbotg", USBOTG_ADDR, 0x10000, usbotg_read, usbotg_write, nullptr);
    installBlock("etree.usbwrap", USBWRAP_ADDR, 0x400, usbwrap_read, usbwrap_write, nullptr);
}
