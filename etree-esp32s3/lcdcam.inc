// ===========================================================================
//  LCD_CAM (0x60041000, source 24, GDMA peripheral 5; link version 16; included by main.cpp). Not in QEMU.
//  LCD, i80 mode (8 / 16-bit parallel bus): front blank, command (1 / 2 cycles), dummy, data (until the DMA list ends, or
//    DOUT_CYCLELEN + 1 cycles), back blank; then the "transaction done" interrupt (bit 1) and LCD_START reads 0.
//  LCD, RGB mode: whole frames (HSYNC, VSYNC, DE, 8 / 16 data lines), VSYNC interrupt (bit 0) at the end of the VSYNC pulse. The chip
//    keeps 17 pixels in its FIFO when the driver restarts the DMA there (the IDF's "restart link" starts 17 pixels later).
//  CAM: the model samples the data lines at PCLK while DE is high; VSYNC (inside: falling) = interrupt bit 2 and, with VS_EOF_EN,
//    the end of the DMA frame, else every REC_DATA_BYTELEN + 1 bytes; lines: interrupt bit 3. The samples come a few slices late:
//    all are used with the same delay (CAM_LAG slices), so the time between two frames is right for the driver.
//    CAM_CLK (the sensor's XCLK): sent to the model as a 50 % PWM.
//  Pins: E32_EV_LCD_*, E32_EV_CAM_*. Matrix signals: data 133-148, PCLK out 154 / in 149, DE 150, HSYNC 151, VSYNC 152, DC 153, CS 132.
//  Not simulated: RGB <-> YUV converter, the delay settings (LCD_DLY_MODE), VSYNC filter.
// ===========================================================================
enum { LCDCAM_ADDR = 0x60041000, ETS_LCD_CAM_INTR_SOURCE = 24, GDMA_PERI_LCDCAM = 5, CAM_LAG = 3, LCD_FIFO_PX = 17,
       LC_CLOCK = 0x00, LC_CAM_CTRL = 0x04, LC_CAM_CTRL1 = 0x08, LC_CAM_YUV = 0x0C, LC_LCD_YUV = 0x10, LC_USER = 0x14, LC_MISC = 0x18,
       LC_CTRL = 0x1C, LC_CTRL1 = 0x20, LC_CTRL2 = 0x24, LC_CMD = 0x28, LC_ENA = 0x64, LC_RAW = 0x68, LC_ST = 0x6C, LC_CLR = 0x70, LC_DATE = 0xFC,
       SIG_LCD_CS = 132, SIG_LCD_D0 = 133, SIG_LCD_DE = 150, SIG_LCD_HS = 151, SIG_LCD_VS = 152, SIG_LCD_DC = 153, SIG_LCD_PCLK = 154, SIG_CAM_CLK = 149 };

struct LcdCam
{
    I2sUnit  dma;                                  // only its GDMA part is used: 1 = LCD data out, 0 = camera data in
    uint32_t reg[0x100 / 4] = {};
    void*    irq = nullptr;
    bool     used = false;                         // the sketch uses the block
    uint32_t warned = 0;
    // LCD
    enum Seg { S_FRONT, S_CMD, S_DUMMY, S_DATA, S_BACK, S_END };
    bool     busy = false, rgb = false, taken = false;
    Seg      seg = S_FRONT;
    double   pNs = 0;                              // PCLK period
    int64_t  t0 = 0, cyc = 0, left = 0;            // time of cycle 0, next cycle, data cycles left
    int      line = 0, px = -1;                    // RGB: line, next pixel of it (-1: the line has not begun)
    int      polls = 0;                            // reads of LCD_USER in a row while busy
    std::deque<uint8_t> fifo;                      // RGB: pixels already read from memory
    uint32_t lcdPins[6] = {}, lcdPs = 0, lcdFlags = 0;   // as sent to the model
    uint32_t ctlSent = 0xFFFFFFFFu;
    // camera
    bool     cam = false, camConfOn = false;
    uint32_t camPins[6] = {};
    std::deque<E32Event> camQ;
    uint32_t camCount = 0, camLines = 0;
    bool     camLost = false;
    int      xclkPin = 0;
    uint32_t xclkHz = 0;

    uint32_t& R(uint32_t a) { return reg[a / 4]; }
    uint32_t F(uint32_t a, int pos, int bits) { return (R(a) >> pos) & ((1u << bits) - 1); }
    void irqUpdate() { if (irq) setSrcIrq(irq, (R(LC_RAW) & R(LC_ENA) & 15) ? 1 : 0); }
    void raise(uint32_t bits) { R(LC_RAW) |= bits; irqUpdate(); }
    void warn(int bit, const char* text)
    {
        if (warned & (1u << bit)) return;
        warned |= 1u << bit;
        elog("WARNING: LCD_CAM: %s", text);
    }
    int64_t tc(int64_t c) { return t0 + (int64_t)llround((double)c * pNs); }

    static double srcHz(uint32_t sel) { return sel == 1 ? 40e6 : sel == 2 ? 240e6 : 160e6; }
    static double divOf(uint32_t c) { const uint32_t n = (c >> 9) & 0xFF, b = (c >> 17) & 0x3F, a = (c >> 23) & 0x3F; return (n ? n : 256) + (a ? (double)b / a : 0.0); }
    void clock()
    {
        const uint32_t c = R(LC_CLOCK);
        pNs = 1e9 / (srcHz((c >> 29) & 3) / divOf(c) / (((c >> 6) & 1) ? 1 : (c & 0x3F) + 1));
    }

    // output pad of a signal as link byte (board pin | 0x80 inverted); a CS that is switched off (two displays) is not it
    static uint32_t outByte(int sig)
    {
        for (int g = 0; g < S3_GPIOS; g++)
        {
            const uint32_t s = g_gpio.outSel[g];
            if ((int)(s & 0x1FF) != sig || !g_gpioToBoard[g] || muxFn(g) != 1 || g_hold[g].on) continue;
            if (((s >> 10) & 1) && !bitOf(g_gpio.en, g)) continue;
            return (uint32_t)g_gpioToBoard[g] | (((s >> 9) & 1) ? 0x80u : 0u);
        }
        return 0;
    }
    // input: board pin | 0x80 inverted; 0x40 = always 0, 0xC0 = always 1
    static uint32_t inByte(int sig, bool inv)
    {
        const uint32_t v = g_gpio.inSel[sig], sel = v & 0x3F;
        if ((v >> 6) & 1) inv = !inv;
        if (!((v >> 7) & 1)) return inv ? 0xC0u : 0x40u;
        if (sel == 0x38) return inv ? 0x40u : 0xC0u;
        const int b = sel != 0x3C && gpioExists((int)sel) ? g_gpioToBoard[sel] : 0;
        return b ? (uint32_t)b | (inv ? 0x80u : 0u) : inv ? 0xC0u : 0x40u;
    }

    void lcdConf(int64_t at)
    {
        uint32_t p[6] = {};
        auto put = [&](int k, uint32_t b) { p[k / 4] |= b << (8 * (k % 4)); };
        const bool two = F(LC_USER, 23, 1);
        for (int k = 0; k < (two ? 16 : 8); k++) put(k, outByte(SIG_LCD_D0 + k));
        put(16, outByte(SIG_LCD_PCLK)); put(17, outByte(SIG_LCD_DC)); put(18, outByte(SIG_LCD_CS));
        put(19, outByte(SIG_LCD_HS)); put(20, outByte(SIG_LCD_VS)); put(21, outByte(SIG_LCD_DE));
        const bool any = p[0] || p[1] || p[2] || p[3] || p[4] || p[5];
        clock();
        const uint32_t ps = any ? (uint32_t)std::min(4e9, pNs * 1000.0 + 0.5) : 0;
        const uint32_t fl = any ? (two ? 1u : 0u) | F(LC_CLOCK, 7, 1) << 1 | F(LC_CLOCK, 8, 1) << 2 | F(LC_CTRL, 31, 1) << 3 : 0u;
        if (!memcmp(p, lcdPins, sizeof(p)) && ps == lcdPs && fl == lcdFlags) return;
        if (busy && any && (ps != lcdPs || fl != lcdFlags)) return;           // the next transaction takes them
        const bool pins = memcmp(p, lcdPins, sizeof(p)) != 0;
        memcpy(lcdPins, p, sizeof(p));
        lcdPs = ps;
        lcdFlags = fl;
        toModelAt(at, E32_EV_LCD_CONF, 0, p[0], p[1], p[2]);
        toModelAt(at, E32_EV_LCD_CONF, 1, p[3], p[4], p[5]);
        toModelAt(at, E32_EV_LCD_CONF, 2, ps, fl);
        ctlSent = 0xFFFFFFFFu;
        if (any && !busy) ctl(at, idleLevels(), false);
        static int shown;
        if (pins && shown < 20) { shown++; elog("LCD: %s, %d data lines, PCLK %.3f MHz, board pins %08X %08X %08X %08X %08X %08X", !any ? "off" : (fl & 8) ? "RGB" : "i80", two ? 16 : 8, 1e3 / pNs, p[0], p[1], p[2], p[3], p[4], p[5]); }
    }
    // levels of CS 0, DC 1, HSYNC 2, VSYNC 3, DE 4
    uint32_t idleLevels() { return 1u | F(LC_MISC, 31, 1) << 1 | F(LC_CTRL2, 23, 1) << 2 | F(LC_CTRL2, 7, 1) << 3 | F(LC_CTRL2, 8, 1) << 4; }
    void ctl(int64_t at, uint32_t lv, bool freeClock)
    {
        const uint32_t c = lv | (freeClock ? 0x100u : 0u);
        if (c == ctlSent) return;
        ctlSent = c;
        if (lcdPs) toModelAt(at, E32_EV_LCD_CTL, 0, lv, freeClock ? 1 : 0);
    }
    void send(int64_t at, const uint8_t* d, int cycles)      // clocked cycles: 1 byte each, or 2 (low, high) with 16 lines
    {
        if (!lcdPs) return;
        uint32_t w[3];
        memcpy(w, d, 12);
        toModelAt(at, E32_EV_LCD_DATA, (uint16_t)cycles, w[0], w[1], w[2]);
    }

    bool more() { return !fifo.empty() || dma.g_i2sDma[1].on; }
    bool dmaTake(uint8_t* d, uint32_t n)           // LCD data: FIFO first, then memory
    {
        uint32_t k = 0;
        for (; k < n && !fifo.empty(); k++) { d[k] = fifo.front(); fifo.pop_front(); }
        const bool ok = k == n || dma.g_i2sDma[1].on;
        if (k < n) memTake(d + k, n - k);
        taken = true;
        return ok;
    }
    void memTake(uint8_t* d, uint32_t n)           // read at this moment, not when the descriptor was loaded: the firmware may
    {                                              // still fill the buffer (RGB bounce buffers)
        I2sDma& D = dma.g_i2sDma[1];
        while (n && D.on)
        {
            const uint32_t t = std::min(n, D.size - D.pos);
            if (t) q_phys_rw(D.buf + D.pos, d, t, false);
            D.pos += t; d += t; n -= t;
            if (D.pos >= D.size) dma.i2sFinish(1, (D.w0 >> 30) & 1);
        }
        if (n) memset(d, 0, n);
    }
    void fill(uint32_t bytes)                      // RGB: the FIFO reads ahead
    {
        uint8_t f[LCD_FIFO_PX * 2];
        if (fifo.size() >= bytes || !dma.g_i2sDma[1].on) return;
        const uint32_t n = bytes - (uint32_t)fifo.size();
        memTake(f, n);
        fifo.insert(fifo.end(), f, f + n);
    }
    void order(uint8_t* d, int cycles)             // byte / bit order settings
    {
        const uint32_t u = R(LC_USER);
        const bool two = (u >> 23) & 1;
        const int n = two ? 2 * cycles : cycles;
        if (two ? (u >> 22) & 1 : (u >> 19) & 1) for (int k = 0; k + 1 < n; k += 2) std::swap(d[k], d[k + 1]);
        if ((u >> 21) & 1)
        {
            for (int k = 0; k < n; k++) d[k] = (uint8_t)(i2sReverse(d[k]) >> 24);
            if (two) for (int k = 0; k < n; k += 2) std::swap(d[k], d[k + 1]);
        }
    }

    void start()
    {
        used = true;
        const int64_t now = now_ns();
        busy = false;
        rgb = F(LC_CTRL, 31, 1);
        lcdConf(now);
        busy = true;
        taken = false;
        seg = S_FRONT;
        t0 = now;
        cyc = 0;
        line = 0;
        px = -1;
        left = (int64_t)F(LC_USER, 0, 13) + 1;
        if (F(LC_LCD_YUV, 31, 1)) warn(0, "the RGB / YUV converter is not simulated, the data goes out unchanged");
        lcdRun(now);
        schedule();
    }
    void stop()
    {
        if (!busy) return;
        busy = false;
        fifo.clear();
        ctl(now_ns(), idleLevels(), false);
    }
    void finish(uint32_t bits)
    {
        busy = false;
        I2sDma& D = dma.g_i2sDma[1];                                          // the FIFO reads ahead: a short buffer that was not
        for (int k = 0; !rgb && k < 8 && D.on && D.size - D.pos <= 64; k++)   // sent goes back to the driver (the IDF's dummy transfer)
        {
            uint8_t b[64];
            const uint32_t n = D.size - D.pos;
            memTake(b, n);
            fifo.insert(fifo.end(), b, b + n);
            if (!n || fifo.size() >= 64) break;
        }
        R(LC_USER) &= ~(1u << 27);
        raise(bits);
    }

    void lcdRun(int64_t to)
    {
        if (!busy) return;
        if (to - tc(cyc) > 50000000) t0 += to - tc(cyc);                      // the chip slept: the clock stood still
        dma.i2sDmaPoll(1);
        if (rgb) rgbRun(to); else i80Run(to);
    }
    void i80Run(int64_t to)
    {
        const uint32_t u = R(LC_USER), m = R(LC_MISC);
        const bool two = (u >> 23) & 1, always = (u >> 13) & 1, blank = (m >> 26) & 1;
        const bool phases = u & (7u << 24);
        const uint32_t idle = (m >> 31) & 1;
        auto dc = [&](int bit) { return (idleLevels() & ~3u) | (idle ^ ((m >> bit) & 1)) << 1; };     // CS low, DC of the phase
        const int per = two ? 2 : 1;
        uint8_t d[12];
        while (busy)
        {
            const int64_t at = tc(cyc);
            if (at > to) return;
            switch (seg)
            {
            case S_FRONT:
                if (phases) { ctl(at, (idleLevels() & ~1u), false); if (blank) cyc += ((m >> 6) & 0x3F) + 1; }
                seg = S_CMD;
                break;
            case S_CMD:
                if ((u >> 26) & 1)
                {
                    const uint32_t c = R(LC_CMD);
                    const int n = (u >> 31) ? 2 : 1;
                    memset(d, 0, 12);
                    if (two) memcpy(d, &c, 4); else { d[0] = (uint8_t)c; d[1] = (uint8_t)(c >> 16); }
                    ctl(at, dc(30), false);
                    send(at, d, n);
                    cyc += n;
                }
                seg = S_DUMMY;
                break;
            case S_DUMMY:
                if ((u >> 25) & 1)
                {
                    const int n = (int)((u >> 29) & 3) + 1;
                    memset(d, 0, 12);
                    ctl(at, dc(29), false);
                    send(at, d, n);
                    cyc += n;
                }
                seg = (u >> 24) & 1 ? S_DATA : S_BACK;
                break;
            case S_DATA:
            {
                if (!taken)
                {
                    if (!more()) { t0 += to + 1 - at; return; }   // no data in the FIFO yet: the LCD waits
                    ctl(at, dc(28), false);
                }
                int n = 0;
                memset(d, 0, 12);
                while (n < 12 / per && (always ? more() : left > 0)) { dmaTake(d + n * per, per); n++; left--; }
                if (!n) { seg = S_BACK; break; }
                order(d, n);
                send(at, d, n);
                cyc += n;
                break;
            }
            case S_BACK:
                if (phases)
                {
                    if (blank) cyc += ((m >> 12) & 0x1FFF) + 1;
                    ctl(tc(cyc), idleLevels(), false);
                }
                seg = S_END;
                break;
            case S_END:
                finish(2);
                return;
            }
        }
    }
    void rgbRun(int64_t to)
    {
        const bool two = F(LC_USER, 23, 1);
        const int per = two ? 2 : 1;
        while (busy)
        {
            const int vt = (int)F(LC_CTRL, 21, 10) + 1, vb = (int)F(LC_CTRL1, 0, 8) + 1, va = (int)F(LC_CTRL, 11, 10) + 1, vsw = (int)F(LC_CTRL2, 0, 7) + 1;
            const int ht = (int)F(LC_CTRL1, 20, 12) + 1, hb = (int)F(LC_CTRL, 0, 11) + 1, ha = (int)F(LC_CTRL1, 8, 12) + 1, hsw = (int)F(LC_CTRL2, 16, 7) + 1;
            const int hpos = (int)F(LC_CTRL2, 24, 8);
            const int64_t at = tc(px < 0 ? cyc : cyc + hb + px);
            if (at > to) return;
            const bool active = line >= vb && line < vb + va;
            uint32_t lv = idleLevels();
            if (line < vsw) lv ^= 8u;
            if (px < 0)                                                       // a line begins
            {
                if (line == 0 && !taken && !more()) { t0 += to + 1 - at; return; }   // no data yet: the LCD waits
                taken = true;
                fill(LCD_FIFO_PX * per);
                const bool hs = active || F(LC_CTRL2, 9, 1);
                ctl(at, hs && !hpos ? lv ^ 4u : lv, true);
                if (hs && hpos) ctl(tc(cyc + hpos), lv ^ 4u, true);
                if (line == vsw) raise(1);
                if (hs && (!active || hpos + hsw <= hb)) ctl(tc(cyc + hpos + hsw), lv, true);
                if (active) { ctl(tc(cyc + hb), lv ^ 16u, true); px = 0; continue; }
            }
            else
            {
                uint8_t d[12] = {};
                const int n = std::min(12 / per, ha - px);
                dmaTake(d, (uint32_t)(n * per));
                fill(LCD_FIFO_PX * per);
                order(d, n);
                send(at, d, n);
                px += n;
                if (px < ha) continue;
                px = -1;
                ctl(tc(cyc + hb + ha), lv, true);
            }
            cyc += ht;
            if (++line < vt) continue;
            line = 0;
            if (F(LC_MISC, 25, 1))                                            // next frame; a new pixel clock starts here
            {
                const double old = pNs;
                clock();
                if (pNs != old) { t0 += (int64_t)llround((double)cyc * old); cyc = 0; lcdPs = (uint32_t)(pNs * 1000.0 + 0.5); toModelAt(t0, E32_EV_LCD_CONF, 2, lcdPs, lcdFlags); }
                continue;
            }
            ctl(tc(cyc), idleLevels(), false);
            finish(2);
        }
    }
    int64_t rgbNext()                              // next time that matters for the firmware: VSYNC interrupt or the end of a buffer
    {
        const int vb = (int)F(LC_CTRL1, 0, 8) + 1, vsw = (int)F(LC_CTRL2, 0, 7) + 1, vt = (int)F(LC_CTRL, 21, 10) + 1;
        const int64_t ht = (int64_t)F(LC_CTRL1, 20, 12) + 1, hb = (int64_t)F(LC_CTRL, 0, 11) + 1, ha = (int64_t)F(LC_CTRL1, 8, 12) + 1;
        int64_t t = tc(cyc + ht * ((line <= vsw ? vsw : vt + vsw) - line));
        const I2sDma& D = dma.g_i2sDma[1];
        if (D.on)
        {
            const int64_t left = (int64_t)(D.size - D.pos) / (F(LC_USER, 23, 1) ? 2 : 1), x = px < 0 ? 0 : px;
            const int64_t c = cyc + (line < vb ? ht * (vb - line) : 0);
            const int64_t w = std::max<int64_t>(left, 1) + x - 1;             // pixel index, counted from the start of this line
            t = std::min(t, tc(c + w / ha * ht + hb + w % ha));
        }
        return t;
    }
    int64_t i80Next()                              // end of the current buffer or phase
    {
        const I2sDma& D = dma.g_i2sDma[1];
        int64_t c = cyc;
        if (seg == S_DATA && taken)
        {
            const int64_t n = D.on ? (D.size - D.pos + 1) / (F(LC_USER, 23, 1) ? 2 : 1) : 0;
            c += F(LC_USER, 13, 1) ? n : std::min(n, left);
        }
        return tc(c);
    }
    void schedule()
    {
        const int64_t now = now_ns();
        int64_t t = INT64_MAX;
        for (int k = 0; k < 2; k++)                                           // the last EOF interrupt is long cleared: no need to wait
        {
            uint8_t* ch = dma.g_i2sDma[k].eof.size() == 1 ? dma.i2sGdma(k) : nullptr;
            if (ch && !(*(uint32_t*)(ch + 0x38) & GDMA_EOF)) dma.g_i2sDma[k].eofCleared = true;
        }
        const bool again0 = dma.i2sEofNext(0), again1 = dma.i2sEofNext(1);
        if (again0 || again1) t = now + 10000;
        if (busy)
        {
            t = std::min(t, std::max(now + 1000, rgb ? rgbNext() : i80Next()));
        }
        if (!camQ.empty()) t = std::min(t, std::max(now + 1000, camQ.front().ns + CAM_LAG * g_sliceNs));
        if (t != INT64_MAX) q_timer_mod_ns(&dma.g_i2sTimer, t);
    }
    void tick() { const int64_t now = now_ns(); lcdRun(now); camRun(now); schedule(); }

    // ---- camera ----
    void camConf(int64_t at)
    {
        uint32_t p[6] = {};
        const bool two = F(LC_CAM_CTRL1, 24, 1);
        if (cam)
        {
            auto put = [&](int k, uint32_t b) { p[k / 4] |= b << (8 * (k % 4)); };
            for (int k = 0; k < (two ? 16 : 8); k++) put(k, inByte(SIG_LCD_D0 + k, false));
            put(16, inByte(SIG_CAM_CLK, F(LC_CAM_CTRL1, 22, 1)));
            put(17, inByte(SIG_LCD_DE, F(LC_CAM_CTRL1, 25, 1)));
            put(18, F(LC_CAM_CTRL1, 28, 1) ? inByte(SIG_LCD_HS, F(LC_CAM_CTRL1, 26, 1)) : 0xC0u);     // only in "VSYNC + HSYNC + DE" mode
            put(19, inByte(SIG_LCD_VS, F(LC_CAM_CTRL1, 27, 1)));
            p[5] = 0x80000000u | (two ? 1u : 0u);
        }
        if (!memcmp(p, camPins, sizeof(p))) return;
        memcpy(camPins, p, sizeof(p));
        toModelAt(at, E32_EV_CAM_CONF, 0, p[0], p[1], p[2]);
        toModelAt(at, E32_EV_CAM_CONF, 1, p[3], p[4], p[5]);
        static int shown;
        if (shown < 12) { shown++; elog("CAM: %s, %d data lines, board pins %08X %08X %08X %08X %08X", cam ? "on" : "off", two ? 16 : 8, p[0], p[1], p[2], p[3], p[4]); }
    }
    void camEvent(const E32Event& e) { if (used && camQ.size() < 2000000) camQ.push_back(e); schedule(); }
    void camRun(int64_t now)
    {
        while (!camQ.empty() && camQ.front().ns + CAM_LAG * g_sliceNs <= now)
        {
            const E32Event e = camQ.front();
            camQ.pop_front();
            if (!cam) continue;
            dma.i2sDmaPoll(0);
            if (e.type == E32_EV_CAM_DATA) { uint8_t d[12]; memcpy(d, &e.b, 4); memcpy(d + 4, &e.c, 4); memcpy(d + 8, &e.reserved, 4); camData(d, std::min<uint32_t>(e.a, 12)); }
            else if (e.a == 0)                                                // VSYNC: the end of a frame
            {
                I2sDma& D = dma.g_i2sDma[0];
                if (F(LC_CAM_CTRL, 8, 1) && camCount && D.on) { camCount = 0; dma.i2sFinish(0, true); }
                camLines = 0;
                raise(4);
            }
            else if (++camLines > F(LC_CAM_CTRL1, 16, 6)) { camLines = 0; if (F(LC_CAM_CTRL, 7, 1)) raise(8); }
        }
    }
    void camData(uint8_t* d, uint32_t n)
    {
        const bool two = F(LC_CAM_CTRL1, 24, 1), vsEof = F(LC_CAM_CTRL, 8, 1);
        const uint32_t len = F(LC_CAM_CTRL1, 0, 16) + 1;
        if (F(LC_CAM_CTRL, 6, 1)) { for (uint32_t k = 0; k < n; k++) d[k] = (uint8_t)(i2sReverse(d[k]) >> 24); if (two) for (uint32_t k = 0; k + 1 < n; k += 2) std::swap(d[k], d[k + 1]); }
        if (F(LC_CAM_CTRL, 5, 1)) for (uint32_t k = 0; k + 1 < n; k += 2) std::swap(d[k], d[k + 1]);
        I2sDma& D = dma.g_i2sDma[0];
        for (uint32_t k = 0; k < n; )
        {
            if (D.on && D.pos >= D.size) dma.i2sFinish(0, false);             // a full buffer closes with the next byte: VSYNC may end it
            if (!D.on) { if (!camLost) { camLost = true; elog("CAM: the DMA has no free buffer, camera data is lost"); } camCount += n - k; return; }
            uint32_t t = std::min(n - k, D.size - D.pos);
            if (!vsEof) t = std::min(t, len - std::min(len - 1, camCount));
            if (t) q_phys_rw(D.buf + D.pos, d + k, t, true);
            D.pos += t;
            camCount += t;
            k += t;
            if (!vsEof && camCount >= len) { camCount = 0; dma.i2sFinish(0, true); }
        }
    }
    void xclk()
    {
        const uint32_t c = R(LC_CAM_CTRL), sel = (c >> 29) & 3;
        const int pin = sel ? (int)(outByte(SIG_CAM_CLK) & 0x7F) : 0;
        const uint32_t hz = pin ? (uint32_t)llround(srcHz(sel) / divOf(c)) : 0;
        if (pin == xclkPin && hz == xclkHz) return;
        if (xclkPin && pin != xclkPin) toModel(E32_EV_PWM, (uint16_t)xclkPin, 0xFFFFFFFFu);
        if (pin) { toModel(E32_EV_PWM, (uint16_t)pin, 50000, hz); elog("CAM: clock output (XCLK) %.3f MHz on board pin %d", hz / 1e6, pin); }
        xclkPin = pin;
        xclkHz = hz;
    }

    // ---- registers ----
    void slice()                                   // every slice, before the model hears how far we are
    {
        if (!used) return;
        const int64_t now = now_ns();
        lcdRun(now);
        lcdConf(now);
        camConf(now);
        xclk();
        camRun(now);
        schedule();
    }
    uint32_t rd(uint32_t a)
    {
        if (busy) lcdRun(now_ns());
        switch (a)
        {
        case LC_ST: return R(LC_RAW) & R(LC_ENA);
        case LC_CLR: return 0;
        case LC_USER:                              // LovyanGFX waits here for the end of every 256 bytes
            if (busy && !rgb && ++polls >= 3) { const uint32_t v = R(a); skipWait(i80Next()); return v; }
            break;
        }
        return R(a);
    }
    void wr(uint32_t a, uint32_t v)
    {
        used = true;
        polls = 0;
        if (busy) lcdRun(now_ns());
        const uint32_t up = v & ~R(a), old = R(a);
        switch (a)
        {
        case LC_RAW: case LC_ST: case LC_DATE: return;
        case LC_CLR: R(LC_RAW) &= ~v; irqUpdate(); return;
        case LC_ENA: R(a) = v & 15; irqUpdate(); return;
        case LC_USER:
            R(a) = v & ~((1u << 20) | (1u << 28));
            if (v & (1u << 28)) stop();
            if (up & (1u << 27)) start();
            else if ((old & ~v) & (1u << 27)) stop();
            return;
        case LC_MISC: if ((v & (1u << 27)) && !(busy && rgb)) fifo.clear(); R(a) = v & ~(1u << 27); return;   // the restart of an RGB frame keeps its pixels
        case LC_CAM_CTRL: R(a) = v & ~(1u << 4); return;
        case LC_CAM_CTRL1:
            R(a) = v & ~(3u << 30);
            if (v & (1u << 30)) { camCount = camLines = 0; }
            if (up & (1u << 29))
            {
                cam = true;
                camCount = camLines = 0;
                camLost = false;
                if (F(LC_CAM_YUV, 31, 1)) warn(1, "the camera's RGB / YUV converter is not simulated, the data is stored unchanged");
                camConf(now_ns());
            }
            else if ((old & ~v) & (1u << 29)) cam = false;                    // the model hears it at the end of the slice
            return;
        }
        R(a) = v;
    }
    void reset()
    {
        const int64_t now = now_ns();
        busy = cam = false;
        fifo.clear();
        camQ.clear();
        dma.g_i2sDma[0] = I2sDma();
        dma.g_i2sDma[1] = I2sDma();
        memset(reg, 0, sizeof(reg));
        R(LC_CLOCK) = 3u | (4u << 9);
        R(LC_CAM_CTRL) = 4u << 9;
        R(LC_MISC) = 11u << 1;
        R(LC_DATE) = 0x2003020;
        irqUpdate();
        if (used) camConf(now);                    // the LCD pins: the matrix reset or the driver releases them (slice)
    }
};
static LcdCam g_lcdcam;
static uint64_t lcdcam_read(void*, uint64_t addr, unsigned) { return g_lcdcam.rd((uint32_t)addr & 0xFC); }
static void lcdcam_write(void*, uint64_t addr, uint64_t data, unsigned) { g_lcdcam.wr((uint32_t)addr & 0xFC, (uint32_t)data); }

// SYSTEM_PERIP_RST_EN1 (0x600C0024): bit 8 = LCD_CAM
static uint32_t g_periphRst1 = 0;
static uint64_t periphrst1_read(void*, uint64_t, unsigned) { return g_periphRst1; }
static void periphrst1_write(void*, uint64_t, uint64_t data, unsigned)
{
    const uint32_t v = (uint32_t)data;
    if (v & ~g_periphRst1 & (1u << 8)) g_lcdcam.reset();
    g_periphRst1 = v;
}
static void lcdcamInstall()
{
    g_lcdcam.dma.u = GDMA_PERI_LCDCAM - GDMA_PERI_I2S0;
    g_lcdcam.irq = irqOf(ETS_LCD_CAM_INTR_SOURCE);
    q_timer_init_full(&g_lcdcam.dma.g_i2sTimer, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_lcdcam.tick(); }, nullptr);
    g_lcdcam.reset();
    installBlock("etree.lcdcam", LCDCAM_ADDR, 0x100, lcdcam_read, lcdcam_write, nullptr);
    installBlock("etree.periprst1", 0x600C0024ull, 4, periphrst1_read, periphrst1_write, nullptr);
}
