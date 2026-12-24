// ===========================================================================
//  USB OTG in HOST mode: the ESP32-S3 is the host, virtual USB devices are plugged into the board's USB connector.
//  Included by usbotg.inc (UsbOtg owns the registers and passes the host ones to OtgHost).
//
//  Host stacks: TinyUSB (Arduino's USBHost, USBHostKeyboard, USBHostMSC, ...) in slave mode (data through the FIFO
//  windows), and Espressif's usb_host library with scatter / gather DMA (descriptor lists, frame list).
//  Devices (--usb-dev, a list: more than one = behind a virtual 4-port hub; nothing = nothing plugged in):
//    keyboard, mouse, gamepad, serial (CDC ACM), disk (mass storage, FAT image file --usb-disk)
//  Control: what is typed on USBRX goes to one of them ("~" commands, see HELP); messages come out of USBTX.
//  Time: every transaction takes its bytes at 12 Mbit/s. A device that has nothing answers a bulk endpoint's NAK only
//  every ms (a real one at once, thousands of times per second: the same for the sketch, but much slower to simulate).
//  Not simulated: low speed, isochronous channels (camera, sound), buffer DMA without descriptors, data toggle errors, remote
//  wake-up, VBUS power / over-current.
// ===========================================================================
enum : uint32_t {
    OH_NPTXSTS = 0x02C, OH_PTXFSIZ = 0x100, OH_CFG = 0x400, OH_FNUM = 0x408, OH_PTXSTS = 0x410, OH_AINT = 0x414, OH_AINTMSK = 0x418,
    OH_FLBADDR = 0x41C, OH_PRT = 0x440, OH_CH = 0x500 };
enum : uint32_t {
    HP_CONN = 1, HP_CDET = 2, HP_ENA = 4, HP_ENCHG = 8, HP_OCCHG = 0x20, HP_RES = 0x40, HP_SUSP = 0x80, HP_RST = 0x100, HP_PWR = 0x1000,
    HC_DIR = 1u << 15, HC_ODD = 1u << 29, HC_DIS = 1u << 30, HC_ENA = 1u << 31,
    HI_XFRC = 1, HI_HALT = 2, HI_STALL = 8, HI_NAK = 0x10, HI_ACK = 0x20, HI_XACT = 0x80, HI_BNA = 0x800, HI_XCS = 0x1000 };
enum { OTG_NCH = 8 };

// ---- virtual device: endpoint 0 and the standard requests ------------------------------------------------------
struct VUsb
{
    enum { NAK = -1, STALL = -2, DEAD = -3 };
    std::string name;                                // "keyboard", ...
    int addr = 0, newAddr = -1, cfg = 0;
    std::vector<uint8_t> devd, confd;
    std::vector<std::string> str;
    std::function<void(const std::string&)> note;    // message: log + terminal
    std::function<void(const std::string&)> raw;     // text for the terminal only

    virtual ~VUsb() {}
    virtual int  epIn(int, uint8_t*, int) { return NAK; }
    virtual int  epOut(int, const uint8_t*, int) { return STALL; }
    virtual bool classReq(const uint8_t*, std::vector<uint8_t>&) { return false; }   // IN: fill it; OUT: the data
    virtual bool descriptor(int, int, std::vector<uint8_t>&) { return false; }
    virtual void typed(uint8_t) {}
    virtual void tick(int64_t) {}
    virtual void cleared(int) {}                     // CLEAR_FEATURE(ENDPOINT_HALT)
    virtual void devReset() {}
    virtual void ready() {}                          // configured

    void busReset() { addr = 0; newAddr = -1; cfg = 0; data.clear(); pos = 0; bad = false; devReset(); }
    void make(uint8_t cls, uint8_t sub, uint8_t proto, uint16_t pid, const char* product, const std::vector<uint8_t>& itfs, int nItf)
    {
        // VID 1209 (pid.codes), test PIDs
        devd = { 18, 1, 0x00, 0x02, cls, sub, proto, 64, 0x09, 0x12, (uint8_t)pid, (uint8_t)(pid >> 8), 0x00, 0x01, 1, 2, 3, 1 };
        const int n = 9 + (int)itfs.size();
        confd = { 9, 2, (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)nItf, 1, 0, 0x80, 50 };
        confd.insert(confd.end(), itfs.begin(), itfs.end());
        str = { "electronicstree.com", product, "0001" };
    }
    void setup(const uint8_t* p)
    {
        memcpy(s, p, 8);
        data.clear(); pos = 0; bad = false; newAddr = -1;
        if (s[0] & 0x80) { bad = !request(); if (data.size() > want()) data.resize(want()); }
        else if (!want()) bad = !request();
    }
    int in(int ep, uint8_t* d, int max)
    {
        if (ep) return cfg ? epIn(ep, d, max) : (int)DEAD;
        if (bad) return STALL;
        if (!(s[0] & 0x80))                          // status stage
        {
            if (newAddr >= 0) { addr = newAddr; newAddr = -1; }
            return 0;
        }
        const int n = (int)std::min<size_t>(data.size() - pos, (size_t)std::min(max, 64));
        if (n) memcpy(d, &data[pos], n);
        pos += n;
        return n;
    }
    int out(int ep, const uint8_t* d, int n)
    {
        if (ep) return cfg ? epOut(ep, d, n) : (int)DEAD;
        if (bad) return STALL;
        if (s[0] & 0x80) return n;                   // status stage
        data.insert(data.end(), d, d + n);
        if (data.size() >= want()) bad = !request();
        return bad ? (int)STALL : n;
    }

protected:
    uint8_t s[8] = {};                               // the running control request
    std::vector<uint8_t> data;
    size_t pos = 0;
    bool bad = false;
    size_t want() const { return s[6] | (size_t)s[7] << 8; }
    bool request()
    {
        if ((s[0] & 0x60) == 0x20) return classReq(s, data);
        if (s[0] & 0x60) return false;
        switch (s[1])
        {
        case 0: data = { 0, 0 }; return true;                                          // GET_STATUS
        case 1: if ((s[0] & 31) == 2) cleared(s[4]); return true;                      // CLEAR_FEATURE
        case 3: return true;
        case 5: newAddr = s[2] & 0x7F; return true;
        case 6:
            if (s[3] == 1) { data = devd; return true; }
            if (s[3] == 2) { data = confd; return s[2] == 0; }
            if (s[3] == 3)
            {
                if (s[2] == 0) { data = { 4, 3, 0x09, 0x04 }; return true; }
                if (s[2] > str.size()) return false;
                const std::string& t = str[s[2] - 1];
                data = { (uint8_t)(2 + 2 * t.size()), 3 };
                for (char c : t) { data.push_back((uint8_t)c); data.push_back(0); }
                return true;
            }
            return descriptor(s[3], s[4], data);
        case 8: data = { (uint8_t)cfg }; return true;
        case 9: cfg = s[2]; if (cfg) ready(); return true;
        case 10: data = { 0 }; return true;
        case 11: return s[2] == 0;
        }
        return false;
    }
};

// ---- HID devices ------------------------------------------------------------------------------------------------
struct VHid : VUsb
{
    std::vector<uint8_t> rep, last;
    std::deque<std::pair<int64_t, std::vector<uint8_t>>> q;      // report, not before
    int64_t freeAt = 0;
    void makeHid(uint8_t proto, uint16_t pid, const char* product, const std::vector<uint8_t>& report, int size, int interval)
    {
        rep = report;
        last.assign(size, 0);
        const uint8_t boot = proto ? 1 : 0;
        make(0, 0, 0, pid, product, { 9, 4, 0, 0, 1, 3, boot, proto, 0,
             9, 0x21, 0x11, 0x01, 0, 1, 0x22, (uint8_t)rep.size(), (uint8_t)(rep.size() >> 8),
             7, 5, 0x81, 3, (uint8_t)size, 0, (uint8_t)interval }, 1);
    }
    void devReset() override { q.clear(); freeAt = 0; }
    bool descriptor(int type, int, std::vector<uint8_t>& d) override
    {
        if (type == 0x22) d = rep;
        else if (type == 0x21) d.assign(confd.begin() + 18, confd.begin() + 27);
        else return false;
        return true;
    }
    bool classReq(const uint8_t* r, std::vector<uint8_t>& d) override
    {
        switch (r[1])
        {
        case 0x01: d = last; return true;            // GET_REPORT
        case 0x02: d = { 0 }; return true;
        case 0x03: d = { proto }; return true;
        case 0x09: outReport(d); return true;
        case 0x0A: return true;
        case 0x0B: proto = r[2]; return true;
        }
        return false;
    }
    virtual void outReport(const std::vector<uint8_t>&) {}
    // holdNs: how long this state stays before the next report
    void send(const std::vector<uint8_t>& r, int64_t holdNs = 0)
    {
        if (!cfg || q.size() > 2000) return;
        const int64_t t = std::max(freeAt, now_ns());
        q.push_back({ t, r });
        freeAt = t + holdNs;
    }
    int epIn(int, uint8_t* d, int max) override
    {
        if (q.empty() || q.front().first > now_ns()) return NAK;
        last = q.front().second;
        q.pop_front();
        const int n = std::min(max, (int)last.size());
        memcpy(d, last.data(), n);
        return n;
    }
    uint8_t proto = 1;
};

struct VKeyboard : VHid
{
    int esc = 0;
    int64_t escAt = 0;
    int leds = 0;
    VKeyboard()
    {
        name = "keyboard";
        makeHid(1, 1, "Virtual Keyboard", {
            0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
            0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
            0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0 }, 8, 10);
    }
    void devReset() override { VHid::devReset(); esc = 0; leds = 0; }
    void outReport(const std::vector<uint8_t>& d) override
    {
        if (d.empty() || d[0] == leds) return;
        leds = d[0];
        note(std::string("keyboard LEDs: Num ") + (leds & 1 ? "on" : "off") + ", Caps " + (leds & 2 ? "on" : "off") + ", Scroll " + (leds & 4 ? "on" : "off"));
    }
    void press(uint8_t usage, uint8_t mod = 0)
    {
        send({ mod, 0, usage, 0, 0, 0, 0, 0 });
        send({ 0, 0, 0, 0, 0, 0, 0, 0 });
    }
    void typed(uint8_t b) override
    {
        static const char lo[] = "abcdefghijklmnopqrstuvwxyz1234567890\r\x1b\b\t -=[]\\#;'`,./", up[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ!@#$%^&*()\r\x1b\b\t _+{}|~:\"~<>?";
        if (esc == 1 && b == '[') { esc = 2; return; }                   // cursor keys of a terminal: ESC [ A..D
        if (esc == 1) press(0x29);
        if (esc == 2) { esc = 0; if (b >= 'A' && b <= 'D') { static const uint8_t k[] = { 0x52, 0x51, 0x4F, 0x50 }; press(k[b - 'A']); } return; }
        esc = 0;
        if (b == 0x1B) { esc = 1; escAt = now_ns(); return; }
        if (b == '\n') b = '\r';
        if (b == 0x7F) { press(0x4C); return; }
        if (b && b < 27 && b != '\r' && b != '\b' && b != '\t') { press((uint8_t)(3 + b), 1); return; }     // Ctrl + letter
        if (!b) return;
        if (const char* p = strchr(lo, b)) press((uint8_t)(4 + (p - lo)));
        else if (const char* p2 = strchr(up, b)) press((uint8_t)(4 + (p2 - up)), 2);
    }
    void tick(int64_t now) override { if (esc == 1 && now - escAt > 5000000) { esc = 0; press(0x29); } }
};

struct VMouse : VHid
{
    uint8_t held = 0;
    VMouse()
    {
        name = "mouse";
        makeHid(2, 2, "Virtual Mouse", {
            0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00, 0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01,
            0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03,
            0x81, 0x06, 0xC0, 0xC0 }, 4, 10);
    }
    void devReset() override { VHid::devReset(); held = 0; }
    void rel(int x, int y, int w) { send({ held, (uint8_t)x, (uint8_t)y, (uint8_t)w }); }
    void typed(uint8_t b) override
    {
        const int n = b >= 'A' && b <= 'Z' ? 50 : 10;
        switch (b | 0x20)
        {
        case 'w': rel(0, -n, 0); break;
        case 's': rel(0, n, 0); break;
        case 'a': rel(-n, 0, 0); break;
        case 'd': rel(n, 0, 0); break;
        case 'r': rel(0, 0, 1); break;
        case 'f': rel(0, 0, -1); break;
        case 'q': case 'e': case 'x':
        {
            const uint8_t k = (b | 0x20) == 'q' ? 1 : (b | 0x20) == 'e' ? 2 : 4;
            send({ (uint8_t)(held | k), 0, 0, 0 }, 50000000);
            rel(0, 0, 0);
            break;
        }
        case 'z': held ^= 1; rel(0, 0, 0); break;
        }
    }
};

struct VGamepad : VHid
{
    VGamepad()
    {
        name = "gamepad";
        makeHid(0, 3, "Virtual Gamepad", {
            0x05, 0x01, 0x09, 0x05, 0xA1, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35, 0x09, 0x33, 0x09, 0x34, 0x15, 0x81, 0x25, 0x7F,
            0x95, 0x06, 0x75, 0x08, 0x81, 0x02, 0x05, 0x01, 0x09, 0x39, 0x15, 0x01, 0x25, 0x08, 0x35, 0x00, 0x46, 0x3B, 0x01, 0x95, 0x01, 0x75, 0x08, 0x81, 0x02,
            0x05, 0x09, 0x19, 0x01, 0x29, 0x20, 0x15, 0x00, 0x25, 0x01, 0x95, 0x20, 0x75, 0x01, 0x81, 0x02, 0xC0 }, 11, 4);
    }
    void typed(uint8_t b) override
    {
        std::vector<uint8_t> r(11, 0);
        if (b >= '0' && b <= '9') { const int n = b == '0' ? 9 : b - '1'; r[7 + n / 8] = (uint8_t)(1 << (n % 8)); }
        switch (b)
        {
        case 'a': r[0] = 0x81; break;
        case 'd': r[0] = 0x7F; break;
        case 'w': r[1] = 0x81; break;
        case 's': r[1] = 0x7F; break;
        case 'j': r[2] = 0x81; break;
        case 'l': r[2] = 0x7F; break;
        case 'i': r[3] = 0x81; break;
        case 'k': r[3] = 0x7F; break;
        case 't': r[6] = 1; break;
        case 'h': r[6] = 3; break;
        case 'g': r[6] = 5; break;
        case 'f': r[6] = 7; break;
        default: if (b < '0' || b > '9') return;
        }
        send(r, 100000000);
        send(std::vector<uint8_t>(11, 0));
    }
};

// ---- USB serial adapter (CDC ACM) ---------------------------------------------------------------------------------
struct VSerial : VUsb
{
    std::deque<uint8_t> tx;
    uint8_t coding[7] = { 0x00, 0xC2, 0x01, 0, 0, 0, 8 };
    int64_t txAt = 0;
    VSerial()
    {
        name = "serial";
        make(2, 0, 0, 4, "Virtual Serial Port", {
            9, 4, 0, 0, 1, 2, 2, 0, 0, 5, 0x24, 0, 0x10, 0x01, 5, 0x24, 1, 0, 1, 4, 0x24, 2, 2, 5, 0x24, 6, 0, 1, 7, 5, 0x83, 3, 8, 0, 16,
            9, 4, 1, 0, 2, 0x0A, 0, 0, 0, 7, 5, 0x02, 2, 64, 0, 0, 7, 5, 0x81, 2, 64, 0, 0 }, 2);
    }
    void devReset() override { tx.clear(); }
    bool classReq(const uint8_t* r, std::vector<uint8_t>& d) override
    {
        if (r[1] == 0x20 && d.size() >= 7) { memcpy(coding, d.data(), 7); note("serial adapter: " + std::to_string(d[0] | d[1] << 8 | d[2] << 16 | d[3] << 24) + " baud"); return true; }
        if (r[1] == 0x21) { d.assign(coding, coding + 7); return true; }
        return r[1] == 0x22;
    }
    void typed(uint8_t b) override { if (cfg) { tx.push_back(b); txAt = now_ns(); } }
    int epIn(int ep, uint8_t* d, int max) override
    {
        if (ep != 1 || tx.empty()) return NAK;
        int n = 0;
        while (n < max && n < 64 && !tx.empty()) { d[n++] = tx.front(); tx.pop_front(); }
        return n;
    }
    int epOut(int, const uint8_t* d, int n) override { raw(std::string((const char*)d, n)); return n; }
};

// ---- USB stick (mass storage, bulk only) ----------------------------------------------------------------------------
static std::string g_usbDisk;                        // --usb-disk: image file, empty = a small disk in memory

struct FatFormat                                     // an empty FAT16 volume with one text file
{
    static std::vector<uint8_t> make(uint32_t sectors, const std::string& readme)      // the first sectors only: boot, FATs, root, file
    {
        uint32_t spc = 1;
        while (sectors / spc > 65000) spc *= 2;
        const uint32_t root = 32, fat = (sectors / spc + 2) / 256 + 1, dataAt = 1 + 2 * fat + root;
        std::vector<uint8_t> v((dataAt + spc) * 512, 0);
        uint8_t* b = v.data();
        memcpy(b, "\xEB\x3C\x90" "MSDOS5.0", 11);
        auto w16 = [](uint8_t* p, uint32_t x) { p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8); };
        w16(b + 11, 512); b[13] = (uint8_t)spc; w16(b + 14, 1); b[16] = 2; w16(b + 17, root * 16);
        if (sectors < 65536) w16(b + 19, sectors); else { w16(b + 32, sectors); w16(b + 34, sectors >> 16); }
        b[21] = 0xF8; w16(b + 22, fat); w16(b + 24, 63); w16(b + 26, 255);
        b[36] = 0x80; b[38] = 0x29; memcpy(b + 39, "\x34\x12\x26\x20" "USB STICK  FAT16   ", 23);
        b[510] = 0x55; b[511] = 0xAA;
        for (int k = 0; k < 2; k++) memcpy(b + (1 + k * fat) * 512, "\xF8\xFF\xFF\xFF\xFF\xFF", 6);
        uint8_t* r = b + (1 + 2 * fat) * 512;
        memcpy(r, "USB STICK  \x08", 12); w16(r + 24, 0x5C21);
        memcpy(r + 32, "README  TXT\x20", 12); w16(r + 32 + 24, 0x5C21); w16(r + 32 + 26, 2); w16(r + 32 + 28, (uint32_t)readme.size());
        memcpy(b + dataAt * 512, readme.data(), std::min<size_t>(readme.size(), spc * 512));
        return v;
    }
};

struct VDisk : VUsb
{
    FILE* f = nullptr;
    std::vector<uint8_t> mem;                        // no file: everything here
    uint32_t sectors = 0;
    bool ro = false;
    int stage = 0;                                   // 0 command, 1 data to the host, 2 data from the host, 3 status
    std::vector<uint8_t> buf;
    size_t at = 0;
    uint32_t tag = 0, hostLen = 0, lba = 0;
    uint8_t st = 0, sense[3] = { 0, 0, 0 };
    uint64_t rdBytes = 0, wrBytes = 0;
    VDisk()
    {
        name = "disk";
        make(0, 0, 0, 5, "Virtual USB Stick", { 9, 4, 0, 0, 2, 8, 6, 0x50, 0, 7, 5, 0x81, 2, 64, 0, 0, 7, 5, 0x02, 2, 64, 0, 0 }, 1);
        open();
    }
    ~VDisk() override { if (f) fclose(f); }
    void open()
    {
        const std::string readme = "This is the virtual USB stick of the ESP32-S3 simulation model.\r\nelectronicstree.com\r\n";
        if (g_usbDisk.empty())
        {
            sectors = 32768;                         // 16 MB
            mem = FatFormat::make(sectors, readme);
            mem.resize((size_t)sectors * 512, 0);
            elog("USB stick: 16 MB in memory (no image file given: files written to it are lost at the end)");
            return;
        }
        if (GetFileAttributesA(g_usbDisk.c_str()) == INVALID_FILE_ATTRIBUTES)
        {
            FILE* n = nullptr;
            if (fopen_s(&n, g_usbDisk.c_str(), "wb") == 0 && n)
            {
                const std::vector<uint8_t> v = FatFormat::make(131072, readme);        // 64 MB
                fwrite(v.data(), 1, v.size(), n);
                _fseeki64(n, 131072LL * 512 - 1, SEEK_SET);
                fputc(0, n);
                fclose(n);
                elog("USB stick: new image %s (64 MB, FAT16)", g_usbDisk.c_str());
            }
        }
        f = _fsopen(g_usbDisk.c_str(), "r+b", _SH_DENYNO);
        if (!f) { f = _fsopen(g_usbDisk.c_str(), "rb", _SH_DENYNO); ro = true; }
        if (!f) { elog("USB stick: cannot open %s - no disk", g_usbDisk.c_str()); return; }
        _fseeki64(f, 0, SEEK_END);
        sectors = (uint32_t)std::min<int64_t>(_ftelli64(f) / 512, 0xFFFFFFFFLL);
        elog("USB stick: %s, %u MB%s", g_usbDisk.c_str(), sectors / 2048, ro ? ", read-only" : "");
    }
    void devReset() override { stage = 0; buf.clear(); }
    bool classReq(const uint8_t* r, std::vector<uint8_t>& d) override
    {
        if (r[1] == 0xFE) { d = { 0 }; return true; }
        if (r[1] == 0xFF) { devReset(); return true; }
        return false;
    }
    void rdSec(uint32_t l, uint32_t n)
    {
        buf.assign((size_t)n * 512, 0);
        if (f) { _fseeki64(f, (int64_t)l * 512, SEEK_SET); (void)!fread(buf.data(), 1, buf.size(), f); }
        else memcpy(buf.data(), &mem[(size_t)l * 512], buf.size());
        rdBytes += buf.size();
    }
    void wrSec()
    {
        if (f) { _fseeki64(f, (int64_t)lba * 512, SEEK_SET); if (fwrite(buf.data(), 1, buf.size(), f) != buf.size()) fail3(3, 0x0C); fflush(f); }
        else memcpy(&mem[(size_t)lba * 512], buf.data(), buf.size());
        wrBytes += buf.size();
    }
    void fail3(uint8_t key, uint8_t asc) { st = 1; sense[0] = key; sense[1] = asc; sense[2] = 0; }
    void command(const uint8_t* c)                   // CBW
    {
        tag = c[4] | c[5] << 8 | c[6] << 16 | (uint32_t)c[7] << 24;
        hostLen = c[8] | c[9] << 8 | c[10] << 16 | (uint32_t)c[11] << 24;
        const bool toHost = (c[12] & 0x80) != 0;
        const uint8_t* b = c + 15;
        const uint32_t l = (uint32_t)b[2] << 24 | b[3] << 16 | b[4] << 8 | b[5], n = b[7] << 8 | b[8];
        st = 0; buf.clear(); at = 0;
        uint32_t need = 0;                           // bytes the host sends
        switch (b[0])
        {
        case 0x00: if (!sectors) fail3(2, 0x3A); break;
        case 0x03: buf.assign(18, 0); buf[0] = 0x70; buf[2] = sense[0]; buf[7] = 10; buf[12] = sense[1]; buf[13] = sense[2]; memset(sense, 0, 3); break;
        case 0x12: buf = { 0, 0x80, 4, 2, 31, 0, 0, 0 }; for (char ch : std::string("ETREE   Virtual USB Disk1.00")) buf.push_back((uint8_t)ch); buf.resize(36, ' '); break;
        case 0x1A: buf = { 3, 0, (uint8_t)(ro ? 0x80 : 0), 0 }; break;
        case 0x5A: buf = { 0, 6, 0, (uint8_t)(ro ? 0x80 : 0), 0, 0, 0, 0 }; break;
        case 0x1B: case 0x1E: case 0x2F: case 0x35: break;
        case 0x23: buf = { 0, 0, 0, 8, (uint8_t)(sectors >> 24), (uint8_t)(sectors >> 16), (uint8_t)(sectors >> 8), (uint8_t)sectors, 2, 0, 2, 0 }; break;
        case 0x25:
            if (!sectors) { fail3(2, 0x3A); break; }
            buf = { (uint8_t)((sectors - 1) >> 24), (uint8_t)((sectors - 1) >> 16), (uint8_t)((sectors - 1) >> 8), (uint8_t)(sectors - 1), 0, 0, 2, 0 };
            break;
        case 0x28: if ((uint64_t)l + n > sectors) fail3(5, 0x21); else rdSec(l, n); break;
        case 0x2A: if (ro) fail3(7, 0x27); else if ((uint64_t)l + n > sectors) fail3(5, 0x21); else lba = l; need = hostLen; break;
        default: fail3(5, 0x20); if (!toHost) need = hostLen; break;
        }
        if (buf.size() > hostLen) buf.resize(hostLen);
        write = b[0] == 0x2A && st == 0;
        stage = need ? 2 : hostLen && toHost ? 1 : 3;
        residue = hostLen - (stage == 1 ? (uint32_t)buf.size() : need);
        if (stage == 2) buf.clear();
    }
    int epOut(int, const uint8_t* d, int n) override
    {
        if (stage == 0)
        {
            if (n != 31 || memcmp(d, "USBC", 4)) return STALL;
            command(d);
            return n;
        }
        if (stage != 2) return STALL;
        buf.insert(buf.end(), d, d + n);
        if (buf.size() >= hostLen) { buf.resize(hostLen); if (write) wrSec(); stage = 3; }
        return n;
    }
    int epIn(int, uint8_t* d, int max) override
    {
        if (stage == 1)
        {
            const int n = (int)std::min<size_t>(buf.size() - at, (size_t)std::min(max, 64));
            if (n) memcpy(d, &buf[at], n);
            at += n;
            if (n < 64 || at >= hostLen) stage = 3;                                       // all sent, or a short packet
            return n;
        }
        if (stage != 3) return NAK;
        const uint8_t c[13] = { 'U', 'S', 'B', 'S', (uint8_t)tag, (uint8_t)(tag >> 8), (uint8_t)(tag >> 16), (uint8_t)(tag >> 24),
                                (uint8_t)residue, (uint8_t)(residue >> 8), (uint8_t)(residue >> 16), (uint8_t)(residue >> 24), st };
        memcpy(d, c, 13);
        stage = 0;
        return 13;
    }
    bool write = false;
    uint32_t residue = 0;
};

// ---- 4-port hub -----------------------------------------------------------------------------------------------------
struct VHub : VUsb
{
    enum { NP = 4 };
    struct Port { std::unique_ptr<VUsb> d; bool plugged = true; uint16_t st = 0, chg = 0; int64_t at = 0; } p[NP];
    VHub()
    {
        name = "hub";
        make(9, 0, 0, 6, "Virtual USB Hub", { 9, 4, 0, 0, 1, 9, 0, 0, 0, 7, 5, 0x81, 3, 1, 0, 12 }, 1);
    }
    void devReset() override { for (Port& P : p) { P.st = P.chg = 0; P.at = 0; if (P.d) P.d->busReset(); } }
    void link(Port& P)                               // connected or not, with the port's power on
    {
        const bool on = (P.st & 0x100) && P.d && P.plugged;
        if (on == ((P.st & 1) != 0)) return;
        P.st = (uint16_t)((P.st & 0x100) | (on ? 1 : 0));
        P.chg |= 1;
        P.at = 0;
        if (P.d) P.d->busReset();
    }
    void tick(int64_t now) override
    {
        for (Port& P : p)
        {
            if ((P.st & 0x10) && now >= P.at)        // end of the port reset
            {
                P.st &= ~0x10;
                if (P.st & 1) P.st |= 2;
                P.chg |= 0x10;
            }
            if (P.d) P.d->tick(now);
        }
    }
    bool descriptor(int type, int, std::vector<uint8_t>& d) override { return type == 0x29 && hubDesc(d); }
    static bool hubDesc(std::vector<uint8_t>& d) { d = { 9, 0x29, NP, 0x09, 0, 25, 100, 0, 0xFF }; return true; }
    bool classReq(const uint8_t* r, std::vector<uint8_t>& d) override
    {
        const int feat = r[2], port = r[4];
        if (r[1] == 6) return hubDesc(d);
        if (r[0] == 0xA0 && r[1] == 0) { d = { 0, 0, 0, 0 }; return true; }
        if (r[0] == 0x20) return true;
        if (port < 1 || port > NP) return false;
        Port& P = p[port - 1];
        if (r[1] == 0) { d = { (uint8_t)P.st, (uint8_t)(P.st >> 8), (uint8_t)P.chg, (uint8_t)(P.chg >> 8) }; return true; }
        if (r[1] == 3)
        {
            if (feat == 8) { P.st |= 0x100; link(P); }
            else if (feat == 4 && (P.st & 1)) { P.st = (uint16_t)((P.st & ~2) | 0x10); P.at = now_ns() + 10000000; P.d->busReset(); }
            else if (feat == 2) P.st |= 4;
            return true;
        }
        if (r[1] == 1)
        {
            if (feat == 1) P.st &= ~2;
            else if (feat == 2) P.st &= ~4;
            else if (feat == 8) { P.st &= ~0x100; link(P); P.st = 0; }
            else if (feat >= 16 && feat <= 20) P.chg &= ~(1 << (feat - 16));
            return true;
        }
        return false;
    }
    int epIn(int, uint8_t* d, int) override
    {
        uint8_t v = 0;
        for (int i = 0; i < NP; i++) if (p[i].chg) v |= (uint8_t)(2 << i);
        if (!v) return NAK;
        d[0] = v;
        return 1;
    }
};

// ---- the controller in host mode ----------------------------------------------------------------------------------
struct OtgHost
{
    struct Ch
    {
        uint32_t chr = 0, splt = 0, intr = 0, msk = 0, tsiz = 0, dma = 0, dmab = 0;
        int reqs = 0;                                // slave IN: tokens asked for
        bool zlp = false;                            // slave OUT: a packet of length 0
        std::deque<std::vector<uint8_t>> pk;         // slave OUT: packets in the FIFO
        std::vector<uint8_t> part;
        int words = 0;
        int64_t notBefore = 0, nakEnd = 0;
        uint32_t frame = ~0u;                        // DMA, periodic: last frame served
        uint32_t ofs = 0;                            // DMA: bytes of the descriptor done
        int errs = 0;
        bool halting = false;
    };
    Ch ch[OTG_NCH];
    uint32_t* reg = nullptr;                         // UsbOtg's registers
    std::function<void()> changed;                   // interrupt state may have changed
    std::function<void(int64_t)> armTimer;
    std::function<void(const std::string&)> say;     // text for the terminal
    uint32_t prt = 0;
    bool active = false, owned = false, plugged = true, isoTold = false;
    int64_t plugAt = 0;                              // connected from this time on, 0 = not
    std::deque<std::pair<uint32_t, std::vector<uint8_t>>> rx;
    std::vector<uint8_t> rxNow;
    size_t rxPos = 0;
    bool busy = false;
    int64_t busAt = 0;
    int cur = -1, res = 0;                           // running transaction
    std::vector<uint8_t> resData;
    int turn = 0;
    std::unique_ptr<VUsb> root;
    std::vector<VUsb*> devs;                         // all but the hub
    size_t sel = 0;                                  // device that gets the typing
    bool tilde = false, built = false;
    bool midLine = false;

    uint32_t& R(uint32_t a) { return reg[a / 4]; }
    bool dma() { return (R(OG_AHBCFG) >> 5 & 1) != 0; }
    bool enabled() const { return active && (prt & HP_ENA) && !(prt & (HP_SUSP | HP_RST)); }
    static bool periodic(const Ch& c) { const int t = c.chr >> 18 & 3; return t == 1 || t == 3; }
    static uint32_t frameNo() { return (uint32_t)(now_ns() / 1000000); }
    static int64_t busNs(size_t bytes) { return (int64_t)(bytes + 15) * 8 * 1000 / 12; }     // at most 19 packets of 64 bytes per ms

    // ---- devices ----
    static constexpr const char* HELP =
        "~? this help, ~k keyboard, ~m mouse, ~g gamepad, ~s serial: who gets the typing, ~u unplug / plug it, ~1 .. ~0 = F1 .. F10, ~~ = ~\r\n"
        "mouse: w a s d move (capitals: 5 x faster), q left, e right, x middle click, z hold left, r f wheel\r\n"
        "gamepad: w a s d and i j k l sticks, t f g h hat, 1 .. 0 buttons\r\n";
    void message(const std::string& s) { elog("USB host: %s", s.c_str()); say((midLine ? "\r\n[" : "[") + s + "]\r\n"); midLine = false; }
    void build(const std::string& list)
    {
        if (built) return;
        built = true;
        std::vector<std::unique_ptr<VUsb>> v;
        std::string w;
        for (char c : list + ",")
        {
            if (c != ',' && c != ' ' && c != '+' && c != ';') { w += (char)tolower((unsigned char)c); continue; }
            if (w == "hub") { v.emplace_back(new VKeyboard); v.emplace_back(new VMouse); v.emplace_back(new VDisk); v.emplace_back(new VSerial); }
            else if (w == "keyboard") v.emplace_back(new VKeyboard);
            else if (w == "mouse") v.emplace_back(new VMouse);
            else if (w == "gamepad") v.emplace_back(new VGamepad);
            else if (w == "serial") v.emplace_back(new VSerial);
            else if (w == "disk") v.emplace_back(new VDisk);
            else if (!w.empty() && w != "no" && w != "none") elog("USB host: unknown device \"%s\" (keyboard, mouse, gamepad, serial, disk, hub)", w.c_str());
            w.clear();
        }
        if (v.size() > VHub::NP) { elog("USB host: only %d devices fit into the hub", (int)VHub::NP); v.resize(VHub::NP); }
        for (auto& d : v) devs.push_back(d.get());
        if (v.size() == 1) root = std::move(v[0]);
        else if (v.size() > 1)
        {
            VHub* h = new VHub;
            for (size_t i = 0; i < v.size(); i++) h->p[i].d = std::move(v[i]);
            root.reset(h);
        }
        for (VUsb* d : devs)
        {
            d->note = [this](const std::string& s) { message(s); };
            d->raw = [this](const std::string& s) { if (s.empty()) return; say(s); midLine = s.back() != '\n'; };
        }
        while (sel + 1 < devs.size() && devs[sel]->name == "disk") sel++;                // a disk takes no typing
    }
    VHub* hub() { return root && root->name == "hub" ? (VHub*)root.get() : nullptr; }
    VUsb* find(int a)
    {
        if (!root) return nullptr;
        if (root->addr == a) return root.get();
        if (VHub* h = hub()) if (h->cfg) for (VHub::Port& P : h->p) if ((P.st & 2) && P.d && P.d->addr == a) return P.d.get();
        return nullptr;
    }
    void type(uint8_t b)
    {
        if (devs.empty()) return;
        if (!tilde && b == '~') { tilde = true; return; }
        if (tilde && b != '~')
        {
            tilde = false;
            const char* n = b == 'k' ? "keyboard" : b == 'm' ? "mouse" : b == 'g' ? "gamepad" : b == 's' ? "serial" : b == 'd' ? "disk" : nullptr;
            if (n)
            {
                for (size_t i = 0; i < devs.size(); i++) if (devs[i]->name == n) { sel = i; message(std::string("the typing goes to the ") + n); return; }
                message(std::string("no ") + n + " is plugged in (part property USBDEV)");
            }
            else if (b == 'u') plug();
            else if (b >= '0' && b <= '9' && devs[sel]->name == "keyboard") { ((VKeyboard*)devs[sel])->press((uint8_t)(b == '0' ? 0x43 : 0x3A + b - '1')); wake(); }
            else if (b == '?') { say(midLine ? "\r\n" : ""); say(HELP); midLine = false; }
            return;
        }
        tilde = false;
        devs[sel]->typed(b);
        wake();
    }
    void plug()                                      // ~u: unplug or plug the selected device
    {
        VUsb* d = devs[sel];
        bool on = false;
        if (VHub* h = hub())
        {
            for (VHub::Port& P : h->p) if (P.d.get() == d) { P.plugged = !P.plugged; on = P.plugged; if (P.st & 0x100) h->link(P); }
        }
        else { on = plugged = !plugged; connect(); }
        message(d->name + (on ? " plugged in" : " unplugged"));
        wake();
    }
    void wake() { for (Ch& c : ch) c.notBefore = 0; kick(); }

    // ---- port ----
    // called when the mode, the PHY owner or the port power changes
    void connect()
    {
        const bool on = active && owned && (prt & HP_PWR) && plugged && root;
        if (on && !(prt & HP_CONN)) { if (!plugAt) { plugAt = now_ns() + 5000000; armTimer(plugAt); } }
        else if (!on)
        {
            plugAt = 0;
            if (prt & HP_CONN)
            {
                if (prt & HP_ENA) prt |= HP_ENCHG;
                prt &= ~(uint32_t)(HP_CONN | HP_ENA | 3u << 17 | 3u << 10);
                R(OG_INTSTS) |= 1u << 29;            // disconnected
                busy = false; cur = -1;
                root->busReset();
                changed();
            }
        }
    }
    void hostReset()
    {
        for (Ch& c : ch) c = Ch();
        prt = 0;
        rx.clear(); rxNow.clear(); rxPos = 0;
        busy = false; cur = -1;
        connect();
    }
    void setMode(bool host, bool phy)
    {
        if (host == active && phy == owned) return;
        active = host; owned = phy;
        if (!host) hostReset();
        else connect();
    }
    void prtWrite(uint32_t v)
    {
        const uint32_t old = prt;
        prt &= ~(v & (HP_CDET | HP_ENCHG | HP_OCCHG));
        if (v & HP_ENA) { if (prt & HP_ENA) prt |= HP_ENCHG; prt &= ~(uint32_t)HP_ENA; }
        prt = (prt & ~(uint32_t)(HP_RES | HP_RST | HP_PWR | 15u << 13)) | (v & (HP_RES | HP_RST | HP_PWR | 15u << 13));
        if (v & HP_SUSP) prt |= HP_SUSP;
        if ((old & HP_RES) && !(v & HP_RES)) prt &= ~(uint32_t)HP_SUSP;
        connect();
        if ((prt & HP_RST) && !(old & HP_RST))
        {
            if (prt & HP_ENA) prt = (prt & ~(uint32_t)HP_ENA) | HP_ENCHG;
            prt &= ~(uint32_t)HP_SUSP;
            busy = false; cur = -1;
            if (root) root->busReset();
        }
        if (!(prt & HP_RST) && (old & HP_RST) && (prt & HP_CONN)) prt = (prt & ~(3u << 17)) | HP_ENA | HP_ENCHG | 1u << 17;   // full speed
        changed();
        kick();
    }

    // ---- registers ----
    int npWords() { int w = 0; for (const Ch& c : ch) if (!periodic(c)) w += c.words; return w; }
    int ptWords() { int w = 0; for (const Ch& c : ch) if (periodic(c)) w += c.words; return w; }
    int queued(bool per) { int n = 0; for (const Ch& c : ch) if (periodic(c) == per) n += (int)c.pk.size() + c.reqs; return std::min(n, 8); }
    int rxWords() const { int w = 0; for (const auto& e : rx) w += 1 + (int)(e.second.size() + 3) / 4; return w; }
    uint32_t haint() const { uint32_t v = 0; for (int i = 0; i < OTG_NCH; i++) if (ch[i].intr & ch[i].msk) v |= 1u << i; return v; }
    uint32_t intBits()
    {
        uint32_t s = 1;                              // host mode
        const int np = (int)(R(OG_TXF0) >> 16), pt = (int)(R(OH_PTXFSIZ) >> 16), a = npWords(), b = ptWords();
        if ((R(OG_AHBCFG) >> 7 & 1) ? a == 0 : a * 2 <= np) s |= 1u << 5;
        if ((R(OG_AHBCFG) >> 8 & 1) ? b == 0 : b * 2 <= pt) s |= 1u << 26;
        if (!rx.empty()) s |= GI_RXFLVL;
        if (prt & (HP_CDET | HP_ENCHG | HP_OCCHG)) s |= 1u << 24;
        if (haint() & R(OH_AINTMSK)) s |= 1u << 25;
        return s;
    }
    uint32_t rd(uint32_t a)
    {
        if (a >= 0x1000)
        {
            uint32_t v = 0;
            for (int i = 0; i < 4; i++) if (rxPos < rxNow.size()) v |= (uint32_t)rxNow[rxPos++] << (8 * i);
            return v;
        }
        if (a >= OH_CH && a < OH_CH + 0x20 * OTG_NCH)
        {
            const Ch& c = ch[(a - OH_CH) / 0x20];
            switch (a & 0x1F)
            {
            case 0x00: return c.chr;
            case 0x04: return c.splt;
            case 0x08: return c.intr;
            case 0x0C: return c.msk;
            case 0x10: return c.tsiz;
            case 0x14: return c.dma;
            case 0x1C: return c.dmab;
            }
            return 0;
        }
        switch (a)
        {
        case OG_RXSTSR: return rx.empty() ? 0 : rx.front().first;
        case OG_RXSTSP:
        {
            if (rx.empty()) return 0;
            const uint32_t s = rx.front().first;
            rxNow = std::move(rx.front().second);
            rxPos = 0;
            rx.pop_front();
            Ch& c = ch[s & 7];                       // the interrupt bits come when the entry leaves the FIFO
            if ((s >> 17 & 15) == 2) c.intr |= HI_ACK;
            if ((s >> 17 & 15) == 3) c.intr |= HI_XFRC;
            changed();
            kick();
            return s;
        }
        case OH_NPTXSTS: return (uint32_t)std::max(0, (int)(R(OG_TXF0) >> 16) - npWords()) | (uint32_t)(8 - queued(false)) << 16;
        case OH_PTXSTS: return (uint32_t)std::max(0, (int)(R(OH_PTXFSIZ) >> 16) - ptWords()) | (uint32_t)(8 - queued(true)) << 16;
        case OH_FNUM: return (frameNo() & 0x3FFF) | (uint32_t)(48000 - now_ns() % 1000000 * 48 / 1000) << 16;
        case OH_AINT: return haint();
        case OH_PRT: return prt;
        }
        return R(a);
    }
    static bool own(uint32_t a) { return a >= 0x1000 || (a >= OH_CFG && a < 0x800) || a == OG_RXSTSR || a == OG_RXSTSP || a == OH_NPTXSTS; }
    void wr(uint32_t a, uint32_t v)
    {
        if (a >= 0x1000) { fifo(ch[((a >> 12) - 1) & 7], v); return; }
        if (a >= OH_CH && a < OH_CH + 0x20 * OTG_NCH)
        {
            const int n = (int)(a - OH_CH) / 0x20;
            Ch& c = ch[n];
            switch (a & 0x1F)
            {
            case 0x00: chrWrite(n, v); return;
            case 0x04: c.splt = v; return;
            case 0x08: c.intr &= ~v; changed(); return;
            case 0x0C: c.msk = v; changed(); return;
            case 0x10: c.tsiz = v; return;
            case 0x14: c.dma = v; return;
            }
            return;
        }
        if (a == OH_PRT) { prtWrite(v); return; }
        if (a == OH_AINT || a == OH_FNUM || a == OH_PTXSTS || a == OH_NPTXSTS || a == OG_RXSTSR || a == OG_RXSTSP) return;
        R(a) = v;
        changed();
        if (a == OH_CFG) kick();
    }
    void flush(int txf, bool rxf)                    // GRSTCTL
    {
        if (rxf) { rx.clear(); rxNow.clear(); rxPos = 0; }
        if (txf >= 0) for (Ch& c : ch) if (txf == 16 || periodic(c) == (txf == 1)) { c.pk.clear(); c.part.clear(); c.words = 0; }
        changed();
    }
    static int mps(const Ch& c) { return std::max(1, (int)(c.chr & 0x7FF)); }
    static uint32_t pktCnt(const Ch& c) { return c.tsiz >> 19 & 0x3FF; }
    static uint32_t size(const Ch& c) { return c.tsiz & 0x7FFFF; }
    void fifo(Ch& c, uint32_t v)
    {
        size_t sent = c.part.size();
        for (const auto& p : c.pk) sent += p.size();
        const uint32_t left = size(c) > sent - c.part.size() ? size(c) - (uint32_t)(sent - c.part.size()) : 0;
        const size_t want = std::min<size_t>((size_t)mps(c), left);
        if (!want) return;
        for (int i = 0; i < 4 && c.part.size() < want; i++) c.part.push_back((uint8_t)(v >> (8 * i)));
        c.words++;
        if (c.part.size() < want) return;
        c.pk.push_back(std::move(c.part));
        c.part.clear();
        changed();
        kick();
    }
    void stopCh(Ch& c) { c.reqs = 0; c.zlp = false; c.pk.clear(); c.part.clear(); c.words = 0; c.notBefore = c.nakEnd = 0; c.chr &= ~(uint32_t)(HC_ENA | HC_DIS); }
    void halted(Ch& c) { stopCh(c); c.halting = false; c.intr |= HI_HALT; changed(); }
    void chrWrite(int n, uint32_t v)
    {
        Ch& c = ch[n];
        const bool was = (c.chr & HC_ENA) != 0;
        c.chr = (v & ~(uint32_t)(HC_ENA | HC_DIS)) | (was ? HC_ENA : 0);
        if (v & HC_DIS)
        {
            if (!(v & HC_ENA)) { stopCh(c); return; }                                    // only a flush of the request queue
            if (busy && cur == n) c.halting = true;                                      // after the transaction on the bus
            else halted(c);
            return;
        }
        if (!(v & HC_ENA)) return;
        c.chr |= HC_ENA;
        if (!was) { c.errs = 0; c.ofs = 0; c.notBefore = c.nakEnd = 0; }
        if (!dma())
        {
            if (c.chr & HC_DIR) c.reqs++;
            else if (!size(c)) c.zlp = true;
        }
        else if (!(R(OH_CFG) >> 23 & 1) && !isoTold) { isoTold = true; elog("USB host: buffer DMA without descriptors is not simulated"); }
        if ((c.chr >> 18 & 3) == 1 && !isoTold) { isoTold = true; elog("USB host: isochronous transfers (camera, sound) are not simulated"); }
        kick();
    }

    // ---- the bus ----
    uint32_t qtdAddr(const Ch& c) const { return c.dma & ~7u; }
    bool due(int n, int64_t now, int64_t& at)
    {
        Ch& c = ch[n];
        if (!(c.chr & HC_ENA) || c.halting || (c.chr >> 18 & 3) == 1) return false;
        const int64_t nextMs = (now / 1000000 + 1) * 1000000;
        if (dma())
        {
            if (!(R(OH_CFG) >> 23 & 1)) return false;
            if (periodic(c))
            {
                const uint32_t fr = frameNo();
                uint32_t mask = 0;
                if (R(OH_CFG) >> 26 & 1) q_phys_rw(R(OH_FLBADDR) + 4 * (fr & ((8u << (R(OH_CFG) >> 24 & 3)) - 1)), &mask, 4, false);
                if (c.frame == fr || !(mask >> n & 1)) { at = std::min(at, nextMs); return false; }
            }
        }
        else
        {
            if ((c.chr & HC_DIR) ? !c.reqs : c.pk.empty() && !c.zlp) return false;
            if ((c.chr & HC_DIR) && rxWords() + (mps(c) + 3) / 4 + 2 > (int)(R(OG_RXFSIZ) & 0xFFFF)) return false;     // no room: when the CPU has read
            if (periodic(c) && ((now / 1000000) & 1) != (c.chr >> 29 & 1)) { at = std::min(at, nextMs); return false; }
        }
        if (c.notBefore > now) { at = std::min(at, c.notBefore); return false; }
        return true;
    }
    void kick()
    {
        if (!enabled() || busy) return;
        const int64_t now = now_ns();
        int64_t at = INT64_MAX;
        int pick = -1;
        for (int k = 1; k <= OTG_NCH; k++)
        {
            const int n = (turn + k) % OTG_NCH;
            if (pick >= 0 && !periodic(ch[n])) continue;
            if (!due(n, now, at)) continue;
            if (periodic(ch[n])) { pick = n; break; }
            pick = n;
        }
        if (pick < 0) { if (at != INT64_MAX) armTimer(at); return; }
        if (!periodic(ch[pick])) turn = pick;
        transact(pick);
        busy = true;
        busAt = now + busNs(resData.size());
        armTimer(busAt);
    }
    void transact(int n)
    {
        Ch& c = ch[n];
        cur = n;
        resData.clear();
        c.frame = frameNo();
        VUsb* d = find((int)(c.chr >> 22 & 0x7F));
        const int ep = (int)(c.chr >> 11 & 15);
        bool isSetup = (c.tsiz >> 29 & 3) == 3 && (c.chr >> 18 & 3) == 0;
        const bool in = (c.chr & HC_DIR) != 0;
        if (dma())
        {
            uint32_t q[2];
            q_phys_rw(qtdAddr(c), q, 8, false);
            if (!(q[0] >> 31)) { res = -100; return; }                                   // descriptor not ready
            isSetup = !in && (q[0] >> 24 & 1);
            if (!in)
            {
                const uint32_t left = (q[0] & 0x1FFFF) - std::min(c.ofs, q[0] & 0x1FFFF);
                resData.resize(std::min<uint32_t>(left, (uint32_t)mps(c)));
                if (!resData.empty()) q_phys_rw(q[1] + c.ofs, resData.data(), resData.size(), false);
            }
        }
        else if (!in && !c.pk.empty()) resData = c.pk.front();
        if (!d) { res = VUsb::DEAD; return; }
        if (in)
        {
            resData.resize((size_t)mps(c));
            res = d->in(ep, resData.data(), mps(c));
            resData.resize((size_t)std::max(res, 0));
        }
        else if (isSetup) { if (resData.size() == 8) { d->setup(resData.data()); res = 8; } else res = VUsb::DEAD; }
        else res = d->out(ep, resData.data(), (int)resData.size());
    }
    void toggle(Ch& c) { c.tsiz ^= 2u << 29; }
    void finish(int64_t now)
    {
        Ch& c = ch[cur];
        const bool in = (c.chr & HC_DIR) != 0;
        cur = -1;
        if (!(c.chr & HC_ENA)) return;
        if (dma()) finishDma(c, in, now);
        else if (res >= 0)
        {
            c.nakEnd = 0;
            const uint32_t left = pktCnt(c) ? pktCnt(c) - 1 : 0;
            if (in)
            {
                const uint32_t n = (uint32_t)resData.size(), id = (uint32_t)(&c - ch);
                rx.push_back({ id | n << 4 | (c.tsiz >> 29 & 3) << 15 | 2u << 17, resData });
                toggle(c);
                c.tsiz = (c.tsiz & 0xE0000000u) | left << 19 | (size(c) - std::min(size(c), n));
                if (c.reqs) c.reqs--;
                if (!left || (int)n < mps(c)) { rx.push_back({ id | 3u << 17, {} }); c.reqs = 0; c.chr &= ~(uint32_t)HC_ENA; }
            }
            else
            {
                if (!c.pk.empty()) { c.words -= (int)(c.pk.front().size() + 3) / 4; c.pk.pop_front(); }
                c.zlp = false;
                if ((c.tsiz >> 29 & 3) == 3) c.tsiz = (c.tsiz & ~(3u << 29)) | 2u << 29; else toggle(c);
                c.tsiz = (c.tsiz & 0xE0000000u) | left << 19 | (size(c) - std::min<uint32_t>(size(c), (uint32_t)resData.size()));
                c.intr |= HI_ACK;
                if (!left) { c.intr |= HI_XFRC; c.chr &= ~(uint32_t)HC_ENA; }
            }
        }
        else if (res == VUsb::NAK && !periodic(c) && (!c.nakEnd || now < c.nakEnd))      // told to the driver once per ms
        {
            if (!c.nakEnd) c.nakEnd = now + 1000000;
            c.notBefore = c.nakEnd;
        }
        else
        {
            c.nakEnd = 0;
            c.reqs = 0;
            c.intr |= res == VUsb::NAK ? HI_NAK : res == VUsb::STALL ? HI_STALL : HI_XACT;
            c.notBefore = INT64_MAX;                 // until the driver has halted the channel
        }
        if (c.halting) halted(c);
        changed();
    }
    void finishDma(Ch& c, bool in, int64_t now)
    {
        if (res == VUsb::NAK) { c.notBefore = periodic(c) ? 0 : now + 1000000; return; }  // the core asks again by itself
        if (res == -100) { c.intr |= HI_BNA; stopCh(c); return; }
        uint32_t q[2];
        q_phys_rw(qtdAddr(c), q, 8, false);
        const uint32_t want = q[0] & 0x1FFFF;
        if (res < 0)
        {
            if (res == VUsb::DEAD && ++c.errs < 3) { c.notBefore = now + 20000; return; }
            q[0] = (q[0] & 0x0FFE0000u) | 1u << 28 | (want - std::min(want, c.ofs));
            q_phys_rw(qtdAddr(c), q, 4, true);
            stopCh(c);
            c.intr |= HI_HALT | (res == VUsb::STALL ? HI_STALL : HI_XCS);
            return;
        }
        c.errs = 0;
        toggle(c);
        uint32_t n = (uint32_t)resData.size();
        if (in) { n = std::min(n, want - std::min(want, c.ofs)); if (n) q_phys_rw(q[1] + c.ofs, resData.data(), n, true); }
        c.ofs += n;
        const bool shortPkt = in && (int)resData.size() < mps(c);
        if (c.ofs < want && !shortPkt) return;
        const bool ioc = q[0] >> 25 & 1, eol = q[0] >> 26 & 1;
        q[0] = (q[0] & 0x0FFE0000u) | (want - c.ofs);                                    // done, bytes left
        q_phys_rw(qtdAddr(c), q, 4, true);
        const uint32_t idx = (c.dma >> 3 & 63) + 1, ntd = (c.tsiz >> 8 & 0xFF) + 1;
        c.dma = (c.dma & ~0x1FFu) | (idx >= ntd ? 0 : idx) << 3;
        c.ofs = 0;
        if (ioc || shortPkt) c.intr |= HI_XFRC;
        if (eol) { stopCh(c); c.intr |= HI_HALT; }
    }
    void tick()                                      // timer
    {
        const int64_t now = now_ns();
        if (!active) return;
        if (plugAt && now >= plugAt)
        {
            plugAt = 0;
            root->busReset();
            prt |= HP_CONN | HP_CDET | 1u << 10;
            elog("USB host: %s connected (%.3f s)", root->name.c_str(), now / 1e9);
            changed();
        }
        else if (plugAt) armTimer(plugAt);
        if (busy)
        {
            if (now < busAt) { armTimer(busAt); return; }
            busy = false;
            if (cur >= 0) finish(now);
        }
        kick();
    }
    void slice() { if (active && root) { root->tick(now_ns()); } }
};
