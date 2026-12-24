// ===========================================================================
//  ULP coprocessor (ULP-FSM and ULP-RISC-V; included by main.cpp). Not in QEMU: both cores are interpreted here.
//  Program and data: RTC slow memory (0x50000000, 8 kB). They run next to the CPUs and in light / deep sleep.
//  RTC_CNTL: 0xFC ULP_CP_TIMER (31 timer on, 30 clear GPIO start, 29 GPIO start on, 0-10 start word of the FSM), 0x100 ULP_CP_CTRL
//    (31 start, 30 software start, 29 reset), 0x104 COCPU_CTRL (26 software interrupt, 25 DONE, 23 SEL: 1 FSM, 0 RISC-V, 22 reset),
//    0x134 pause between two runs (bits 8-31, RTC slow clock ticks). HALT / DONE: the timer counts, then the program starts again.
//  To the CPUs: INT bits 5 (FSM WAKE), 13 (RISC-V: STATE0 bit 0), 17 (RISC-V trap); wake-up causes 0x200, 0x800, 0x2000.
//  Peripherals, chip address 0x60008000 + n: RTC_CNTL, RTC IO, SENS (ADC, touch), RTC I2C. FSM: word n / 4; RISC-V: 0x8000, 0xA400,
//    0xC800, 0xEC00 (the low 12 bits are n).
//  Time: 17.5 MHz. FSM cycles from the IDF's instruction table. RISC-V (a PicoRV32): multiply / divide from the register manual, the
//    others from PicoRV32's table and measurements (stores 7-9): not exact, but rdcycle (ulp_riscv_delay_cycles) is.
//    The program runs up to ULP_AHEAD ns before the CPUs; a write to a peripheral waits for its exact moment.
//  RISC-V interrupts (PicoRV32's own instructions): entry 0x10, bits 0 timer, 1 illegal instruction / ebreak, 2 bus error, 31 peripherals.
//  RTC I2C (0x60008C00 + SENS 0x58): master on GPIO1 / 3 (SDA) and GPIO0 / 2 (SCL). The model clocks it as I2C1 (or I2C0) when the
//    sketch does not use that controller; commands 0.. write, 2.. read.
//  Not simulated: waiting for the memory when a CPU uses it, RTC I2C slave mode, time-outs.
//  Debug: ETREE_ULPLOG=1.
// ===========================================================================
enum { ULP_TIMER = 0xFC, ULP_CTRL = 0x100, ULP_COCPU = 0x104, ULP_TIMER1 = 0x134, ULP_LPST = 0xD0, ULP_MEM = 0x2000, ULP_AHEAD = 8000 };
enum : uint32_t { WAKE_ULP = 0x200, WAKE_COCPU = 0x800, WAKE_COCPU_TRAP = 0x2000, WAKE_ALL_ULP = 0x2A00 };
enum { CO_START = 1 << 6, CO_SW = 1 << 7, CO_ADC1 = 1 << 3, CO_ADC2 = 1 << 4 };
enum { RI_TRANS = 1 << 3, RI_MASTER = 1 << 2, RI_ACK = 1 << 5, RI_RX = 1 << 6, RI_TX = 1 << 7, RI_START = 1 << 8 };
static uint64_t rtc_read(void*, uint64_t addr, unsigned);
static void     rtc_write(void*, uint64_t addr, uint64_t data, unsigned);
static uint64_t rtcio_read(void*, uint64_t addr, unsigned);
static void     rtcio_write(void*, uint64_t addr, uint64_t data, unsigned);
static const bool g_ulpLog = getenv("ETREE_ULPLOG") != nullptr;
static void* (*q_phys_map)(uint64_t addr, uint64_t* len, bool isWrite) = nullptr;      // cpu_physical_memory_map
static const double ULP_CYCLE = 1e9 / 17.5e6;

struct Ulp
{
    uint8_t* mem = nullptr;
    bool     run = false, rv = false, trapped = false, exec = false;
    bool     counting = false, gpioOn = false;       // the start timer counts; started by a pin
    int64_t  cntStart = 0;
    double   t0 = 0;                                  // time of cycle 0 of this run
    uint64_t cyc = 0;
    uint32_t trig = 0;                                // wake-up causes since the sleep began
    uint32_t coRaw = 0;                               // SENS COCPU_INT_RAW
    bool     irqLine = false;
    uint32_t pinPrev = 0, pinSeen = 0;
    int      logged = 0;
    // FSM
    uint16_t r[4] = {};
    uint8_t  stage = 0;
    bool     zero = false, ovf = false, stHigh = false;
    uint32_t fpc = 0, stOfs = 0;
    // RISC-V
    uint32_t x[32] = {}, pc = 0, q[4] = {}, mask = ~0u, pend = 0, rvTimer = 0;
    bool     inIrq = false, irqDelay = false, lastC = false, waitIrq = false;
    uint64_t instret = 0;
    // RTC I2C
    uint32_t ic[0x100 / 4] = {};
    bool     icOn = false, icWait = false, icAgain = false;
    int      icCmd = 0, icByte = 0;
    int64_t  icDue = INT64_MAX;
    QemuTimerStorage tm = {};

    double   now() const { return t0 + (double)cyc * ULP_CYCLE; }
    bool     timerOn() const { return (rtcR(ULP_TIMER) >> 31) || gpioOn; }
    bool     active() const { return run || timerOn(); }
    int64_t  startAt() const { return cntStart + (int64_t)(((rtcR(ULP_TIMER1) >> 8) + 2) * g_rtcTickNs); }

    // ---- start, halt, timer ----
    void timerUpdate()
    {
        if (!timerOn()) { counting = false; trapped = false; return; }
        if (!counting && !run && !trapped) { counting = true; cntStart = now_ns(); }
    }
    void begin()
    {
        const int64_t n = now_ns();
        counting = false;
        run = true;
        trapped = false;
        rv = !((rtcR(ULP_COCPU) >> 23) & 1);
        t0 = (double)n;
        cyc = 0;
        if (rv)
        {
            memset(x, 0, sizeof(x));
            memset(q, 0, sizeof(q));
            pc = 0; mask = ~0u; pend = 0; rvTimer = 0; inIrq = irqDelay = lastC = waitIrq = false;
            coRaw |= CO_START;
            irqEval();
        }
        else fpc = rtcR(ULP_TIMER) & 0x7FF;
        if (logged < 6 || g_ulpLog)
        {
            logged++;
            elog("ULP %s starts at %.6f s (%s 0x%X), pause %.3f ms", rv ? "RISC-V" : "FSM", n / 1e9, rv ? "address" : "word", rv ? 0 : fpc,
                 (rtcR(ULP_TIMER1) >> 8) * g_rtcTickNs / 1e6);
        }
    }
    void halt()
    {
        if (g_ulpLog) elog("ULP halt at %.6f s after %llu cycles", now() / 1e9, (unsigned long long)cyc);
        run = false;
        counting = timerOn();
        cntStart = (int64_t)now();
    }
    void toCpu(uint32_t intBit, uint32_t cause)
    {
        trig |= cause;
        rtcR(RTC_INT_RAW) |= intBit;
        rtcIrqUpdate();
        if (g_ulpLog) elog("ULP -> CPU: interrupt 0x%X at %.6f s%s", intBit, now_ns() / 1e9, g_asleep ? " (asleep)" : "");
    }
    void trap(const char* why)
    {
        static int n;
        if (n < 10) { n++; elog("WARNING: ULP RISC-V stopped (trap): %s, pc 0x%04X, sp 0x%04X", why, pc, x[2]); }
        run = counting = false;
        trapped = true;
        toCpu(1u << 17, WAKE_COCPU_TRAP);
    }

    // ---- interrupts of the RISC-V ----
    void irqEval()
    {
        uint32_t io = 0;
        for (int n = 0; n < 22; n++) if ((g_rtcio[(0x28 + 4 * n) / 4] >> 7) & 7) io |= 1u << (10 + n);
        irqLine = (coRaw & g_sens[0xEC / 4] & 0xFFF) || (g_rtcio[0x18 / 4] & io) || (ic[0x28 / 4] & ic[0x30 / 4]);
    }
    // RTC GPIO: interrupt types (PINn 0x28 + 4 n, bits 7-9) into STATUS, start by a pin level (bit 10)
    void pins()
    {
        uint32_t used = 0;
        for (int n = 0; n < 22; n++) if (g_rtcio[(0x28 + 4 * n) / 4] & (7u << 7)) used |= 1u << n;
        if (used)
        {
            const uint32_t before = g_rtcio[0x18 / 4];
            for (int n = 0; n < 22; n++)
            {
                if (!((used >> n) & 1)) continue;
                const uint32_t c = g_rtcio[(0x28 + 4 * n) / 4];
                const int type = (int)((c >> 7) & 7), lv = padLevel(n), was = ((pinSeen >> n) & 1) ? (int)((pinPrev >> n) & 1) : lv;
                const bool hit = type == 4 ? !lv : type == 5 ? lv != 0 : lv != was && (type == 3 || (type == 1 && lv) || (type == 2 && !lv));
                if (hit) g_rtcio[0x18 / 4] |= 1u << (10 + n);
                if (type >= 4 && hit && (c & (1u << 10)) && (rtcR(ULP_TIMER) & (1u << 29)) && !gpioOn)
                {
                    gpioOn = true;
                    if (g_ulpLog) elog("ULP: started by GPIO%d at %.6f s", n, now_ns() / 1e9);
                    timerUpdate();
                    arm();
                }
                pinPrev = (pinPrev & ~(1u << n)) | ((uint32_t)lv << n);
            }
            if (g_rtcio[0x18 / 4] != before) irqEval();
        }
        pinSeen = used;
    }

    // ---- registers (chip address 0x60008000 + a) ----
    uint32_t perRead(uint32_t a)
    {
        const uint32_t o = a & 0x3FC;
        switch ((a >> 10) & 3)
        {
        case 0: return (uint32_t)rtc_read(nullptr, o, 4);
        case 1: return (uint32_t)rtcio_read(nullptr, o, 4);
        case 2: return (uint32_t)sens_read(nullptr, o, 4);
        default: return icRead(o);
        }
    }
    void perWrite(uint32_t a, uint32_t v)
    {
        const uint32_t o = a & 0x3FC;
        switch ((a >> 10) & 3)
        {
        case 0: rtc_write(nullptr, o, v, 4); break;
        case 1: rtcio_write(nullptr, o, v, 4); break;
        case 2: sens_write(nullptr, o, v, 4); break;
        default: icWrite(o, v); break;
        }
        irqEval();
    }
    void rtcWritten(uint32_t a, uint32_t v)          // the four ULP registers of RTC_CNTL
    {
        const uint32_t old = rtcR(a), up = v & ~old;
        switch (a)
        {
        case ULP_TIMER:
            if (v & (1u << 30)) gpioOn = false;
            rtcR(a) = v & ~(1u << 30);
            pins();
            timerUpdate();
            break;
        case ULP_CTRL:
            rtcR(a) = v & ~(1u << 22);
            if ((up & (1u << 29)) && run && !rv) { run = false; timerUpdate(); }
            if ((up & (1u << 31)) && (v & (1u << 30)) && !run) begin();
            break;
        case ULP_COCPU:
            rtcR(a) = v & ~(1u << 26);
            if (v & (1u << 26)) { coRaw |= CO_SW; irqEval(); }
            if ((up & (1u << 25)) || (exec && (v & (3u << 24 | 1u << 22)) == (3u << 24 | 1u << 22)))
            {
                trapped = false;
                if (run && rv) halt();
                else timerUpdate();
            }
            break;
        default: rtcR(a) = v; break;
        }
        arm();
    }
    uint32_t lowPowerState() const                   // MAIN_STATE_IN_IDLE awake, RDY_FOR_WAKEUP + IN_SLP asleep
    {
        return (g_asleep ? (1u << 19) | (1u << 26) : 1u << 27) | (run ? 0 : 1u << 16) | (counting ? 1u << 15 : 0);
    }
    bool sensRead(uint32_t a, uint32_t& v) const
    {
        if (a == 0xE8) v = coRaw;
        else if (a == 0xF0) v = coRaw & g_sens[0xEC / 4];
        else if (a == 0xF4 || a == 0x10C || a == 0x110) v = 0;
        else return false;
        return true;
    }
    void sensWritten(uint32_t a, uint32_t v, uint32_t old)
    {
        switch (a)
        {
        case 0x0C: case 0x30: if ((v & ~old) & (1u << 17)) coRaw |= a == 0x0C ? CO_ADC1 : CO_ADC2; break;
        case 0x58: if (((v & ~old) & (1u << 28)) && (v & (1u << 29))) icStart(); break;
        case 0xF4: coRaw &= ~v; break;
        case 0x10C: g_sens[0xEC / 4] |= v; break;
        case 0x110: g_sens[0xEC / 4] &= ~v; break;
        case 0xEC: break;
        default: return;
        }
        irqEval();
    }

    // ---- RTC I2C ----
    uint32_t icHz() const
    {
        const uint32_t c = (ic[0] & 0xFFFFF) + (ic[0x14 / 4] & 0xFFFFF);
        const double f = c ? 17.5e6 / c : 100000.0;
        return f > 1e6 ? 1000000u : f < 1000 ? 1000u : (uint32_t)f;
    }
    uint32_t bus(uint32_t op)                          // one bus step; no pins: nobody answers
    {
        updateRouting();
        if (g_rtcI2cBus >= 0) return busCall(E32_EV_I2C, (uint16_t)g_rtcI2cBus, op, icHz());
        static bool said;
        if (!said) { said = true; elog("WARNING: RTC I2C: %s", rtcI2cPins() ? "I2C0 and I2C1 are both in use: no bus free for it" : "no pins (RTC function 3 of GPIO0-3)"); }
        return 1;
    }
    void icInt(uint32_t b) { ic[0x28 / 4] |= b; irqEval(); }
    void icStart()
    {
        if (icOn) { bus(3); icOn = false; }
        icCmd = (g_sens[0x58 / 4] >> 27) & 1 ? 0 : 2;
        icByte = 0;
        icOn = true; icWait = icAgain = false;
        icInt(RI_START);
        icDue = now_ns();
        arm();
    }
    void icEnd(uint32_t ints)
    {
        bus(3);
        icOn = false;
        icDue = INT64_MAX;
        icInt(ints);
    }
    void icStep()
    {
        const uint32_t ctl = g_sens[0x58 / 4], addr = ctl & 0x7F;
        icDue = INT64_MAX;
        if (!icOn) return;
        if (icCmd > 15) { icEnd(RI_TRANS); return; }
        uint32_t& cmd = ic[(0x38 + 4 * icCmd) / 4];
        const uint32_t op = (cmd >> 11) & 7, num = cmd & 0xFF;
        bool data = false;
        if (op == 0) { icAgain = true; icByte = 0; cmd |= 1u << 31; icCmd++; }
        else if (op == 1 && (uint32_t)icByte < num)
        {
            uint32_t ack;
            if (icByte == 0) ack = bus(((icAgain && !((ctl >> 27) & 1)) ? 0u : 1u) | addr << 8);
            else if (icByte == 1 && !icAgain) ack = bus(5u | ((ctl >> 11) & 0xFF) << 8);
            else { ack = bus(5u | ((ctl >> 19) & 0xFF) << 8); data = true; }
            icByte++;
            ic[0x08 / 4] = (ic[0x08 / 4] & ~1u) | (ack & 1);
            if (((cmd >> 8) & 1) && (ack & 1) != ((cmd >> 9) & 1))
            {
                if (g_ulpLog) elog("RTC I2C: no ACK (address 0x%02X, byte %d)", addr, icByte - 1);
                icEnd(RI_ACK);
                return;
            }
            if (data) icInt(RI_TX);
        }
        else if (op == 2 && (uint32_t)icByte < num)
        {
            ic[0x34 / 4] = bus(6u) & 0xFF;
            icByte++;
            data = true;
            icInt(RI_RX);
        }
        else if (op == 3) { cmd |= 1u << 31; icEnd(RI_TRANS | RI_MASTER); ic[0x34 / 4] |= 1u << 31; return; }
        else if (op == 4) { icOn = false; return; }
        if (icOn && op >= 1 && op <= 2 && (uint32_t)icByte >= num) { cmd |= 1u << 31; icCmd++; icByte = 0; }
        // the next data byte waits until the program has taken / given this one (the interrupt bit is cleared)
        const uint32_t nc = icCmd < 16 ? ic[(0x38 + 4 * icCmd) / 4] : 0, nop = (nc >> 11) & 7;
        icWait = data && (nop == 2 || (nop == 1 && icByte > 0));
        if (!icWait) icDue = now_ns() + 500;
    }
    uint32_t icRead(uint32_t a) const
    {
        if (a >= 0x100) return 0;
        if (a == 0x2C) return ic[0x28 / 4] & ic[0x30 / 4];
        if (a == 0x24) return 0;
        if (a == 0x08) return ic[a / 4] | (icOn ? 1u << 3 : 0);
        return ic[a / 4];
    }
    void icWrite(uint32_t a, uint32_t v)
    {
        if (a >= 0x100 || a == 0x08 || a == 0x28 || a == 0x2C) return;
        if (a == 0x24)
        {
            ic[0x28 / 4] &= ~v;
            if (icOn && icWait && (v & (RI_TX | RI_RX))) { icWait = false; icDue = now_ns() + ((v & RI_TX) && ((g_sens[0x58 / 4] >> 27) & 1) ? 15000 : 500); arm(); }
            return;
        }
        ic[a / 4] = v;
        if (a == 0x04 && (v & (1u << 30))) { icOn = icWait = false; icDue = INT64_MAX; ic[0x28 / 4] = 0; }
    }

    // ---- FSM ----
    uint32_t memWord(uint32_t w) const { uint32_t v; memcpy(&v, mem + ((w * 4) & (ULP_MEM - 4)), 4); return v; }
    void     memSet(uint32_t w, uint32_t v) { memcpy(mem + ((w * 4) & (ULP_MEM - 4)), &v, 4); }
    static uint32_t sext(uint32_t v, int bits) { return (uint32_t)((int32_t)(v << (32 - bits)) >> (32 - bits)); }

    bool fsmStep(double upTo)                          // false: wait (a peripheral write lies in the future)
    {
        const uint32_t i = memWord(fpc), op = i >> 28;
        if ((op == 1 || op == 3 || op == 5 || op == 9 || op == 11) && now() > upTo) return false;
        uint32_t next = (fpc + 1) & 0x7FF;
        int c = 8;
        switch (op)
        {
        case 1: case 2:                                // REG_WR, REG_RD
        {
            const uint32_t a = (i & 0x3FF) * 4, lo = (i >> 18) & 31, hi = (i >> 23) & 31, n = hi >= lo ? hi - lo + 1 : 1;
            const uint32_t m = n >= 32 ? ~0u : (1u << n) - 1;
            const uint32_t v = perRead(a);
            if (op == 2) r[0] = (uint16_t)((v >> lo) & m);
            else { perWrite(a, (v & ~(m << lo)) | ((((i >> 10) & 0xFF) & m) << lo)); c = 12; }
            break;
        }
        case 3: fsmI2c(i); break;
        case 4: c = 6 + (int)(i & 0xFFFF); break;      // WAIT
        case 5:                                        // ADC
        {
            const int unit = (int)((i >> 6) & 1);
            r[i & 3] = (uint16_t)adcConvert(unit, (int)((i >> 2) & 15) - 1);
            coRaw |= unit ? CO_ADC2 : CO_ADC1;
            c = 51;
            break;
        }
        case 6:                                        // ST
        {
            const uint32_t sub = (i >> 25) & 7, ofs = sext((i >> 10) & 0x7FF, 11), label = (i >> 4) & 3, way = (i >> 7) & 3;
            if (sub == 3) { stOfs = ofs; stHigh = false; break; }
            const bool man = sub == 4;                 // the IDF's macros: value and address registers change places
            const uint32_t val = r[man ? i & 3 : (i >> 2) & 3], w = r[man ? (i >> 2) & 3 : i & 3] + (man ? ofs : stOfs);
            const bool up = man ? ((i >> 6) & 1) != 0 : stHigh;
            if (way == 0) memSet(w, fpc << 21 | label << 16 | val);
            else
            {
                const uint32_t h = way == 1 ? label << 14 | (val & 0x3FFF) : val, old = memWord(w);
                memSet(w, up ? (old & 0xFFFF) | h << 16 : (old & 0xFFFF0000u) | h);
            }
            if (!man) { if (way == 0 || stHigh) stOfs++; stHigh = way != 0 && !stHigh; }
            break;
        }
        case 7: fsmAlu(i); c = 6; break;
        case 8:                                        // JUMP, JUMPR, JUMPS
        {
            const uint32_t sub = (i >> 26) & 3;
            c = 4;
            if (sub == 1)
            {
                const uint32_t type = (i >> 22) & 7, to = (i >> 21) & 1 ? r[i & 3] : (i >> 2) & 0x7FF;
                if (type == 0 || (type == 1 && zero) || (type == 2 && ovf)) next = to & 0x7FF;
                break;
            }
            const uint32_t cmp = (i >> 16) & 3, thr = i & 0xFFFF, step = (i >> 18) & 0x7F;
            const uint32_t v = sub == 0 ? r[0] : stage;
            const bool hit = sub == 0 ? (cmp == 0 ? v < thr : cmp == 1 ? v > thr : v == thr)
                                      : (cmp == 0 ? v < (thr & 0xFF) : cmp == 1 ? v >= (thr & 0xFF) : v <= (thr & 0xFF));
            if (hit) next = ((i >> 25) & 1 ? fpc - step : fpc + step) & 0x7FF;
            break;
        }
        case 9: if (((i >> 26) & 3) == 0 && (i & 1)) toCpu(1u << 5, WAKE_ULP); c = 6; break;      // WAKE
        case 10: r[i & 3] = 104; c = 6 + (int)((i >> 2) & 0x3FFF); break;                        // TSENS: 25 C
        case 11: cyc += 2; halt(); return true;
        case 13:                                       // LD
        {
            const uint32_t v = memWord(r[(i >> 2) & 3] + sext((i >> 10) & 0x7FF, 11));
            r[i & 3] = (uint16_t)((i >> 27) & 1 ? v >> 16 : v);
            break;
        }
        default:
        {
            static int n;
            if (n < 10) { n++; elog("WARNING: ULP FSM: unknown instruction 0x%08X at word 0x%X - stopped", i, fpc); }
            run = counting = false;
            trapped = true;
            return true;
        }
        }
        fpc = next;
        cyc += c;
        return true;
    }
    void fsmAlu(uint32_t i)
    {
        const uint32_t sub = (i >> 26) & 3, sel = (i >> 21) & 15;
        if (sub == 2)
        {
            const uint8_t imm = (uint8_t)(i >> 4);
            stage = (uint8_t)(sel == 0 ? stage + imm : sel == 1 ? stage - imm : 0);
            return;
        }
        const uint32_t a = r[(i >> 2) & 3], b = sub == 1 ? (i >> 4) & 0xFFFF : r[(i >> 4) & 3];
        uint32_t v = 0;
        switch (sel)
        {
        case 0: v = a + b; ovf = v > 0xFFFF; break;
        case 1: v = a - b; ovf = b > a; break;
        case 2: v = a & b; break;
        case 3: v = a | b; break;
        case 4: v = sub == 1 ? b : a; break;
        case 5: v = b < 16 ? a << b : 0; break;
        case 6: v = b < 16 ? a >> b : 0; break;
        }
        zero = (v & 0xFFFF) == 0;
        r[i & 3] = (uint16_t)v;
    }
    void fsmI2c(uint32_t i)                            // I2C_RD / I2C_WR (whole transaction)
    {
        const uint32_t sel = (i >> 22) & 7, lo = (i >> 16) & 7, hi = (i >> 19) & 7, m = hi >= lo ? ((2u << (hi - lo)) - 1) : 0xFF;
        const uint32_t w = g_sens[(0x40 + 4 * (sel / 2)) / 4], addr = (sel & 1 ? w : w >> 11) & 0x7F;
        bool ok = !(bus(1u | addr << 8) & 1) && !(bus(5u | (i & 0xFF) << 8) & 1);
        if (ok && ((i >> 27) & 1)) ok = !(bus(5u | ((((i >> 8) & 0xFF) & m) << lo) << 8) & 1);
        else if (ok) { ok = !(bus(0u | addr << 8) & 1); if (ok) r[0] = (uint16_t)((bus(6u) >> lo) & m); }
        bus(3u);
        icInt(ok ? RI_TRANS | RI_MASTER : RI_ACK);
        const double n = (double)now_ns();             // the program waits for the bus
        if (n > now()) t0 += n - now();
    }

    // ---- RISC-V (RV32IMC) ----
    static uint32_t eI(uint32_t imm, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t op) { return imm << 20 | rs1 << 15 | f3 << 12 | rd << 7 | op; }
    static uint32_t eS(uint32_t imm, uint32_t rs2, uint32_t rs1) { return ((imm >> 5) & 0x7F) << 25 | rs2 << 20 | rs1 << 15 | 2u << 12 | (imm & 31) << 7 | 0x23; }
    static uint32_t eR(uint32_t f7, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t rd) { return f7 << 25 | rs2 << 20 | rs1 << 15 | f3 << 12 | rd << 7 | 0x33; }
    static uint32_t eJ(uint32_t o, uint32_t rd) { return ((o >> 20) & 1) << 31 | ((o >> 1) & 0x3FF) << 21 | ((o >> 11) & 1) << 20 | ((o >> 12) & 0xFF) << 12 | rd << 7 | 0x6F; }
    static uint32_t eB(uint32_t o, uint32_t rs1, uint32_t f3) { return ((o >> 12) & 1) << 31 | ((o >> 5) & 0x3F) << 25 | rs1 << 15 | f3 << 12 | ((o >> 1) & 15) << 8 | ((o >> 11) & 1) << 7 | 0x63; }
    static uint32_t expand(uint32_t c)                 // compressed -> 32-bit instruction, 0 = illegal
    {
        auto b = [c](int from, int n, int to) { return ((c >> from) & ((1u << n) - 1)) << to; };
        const uint32_t rd = (c >> 7) & 31, r2 = (c >> 2) & 31, r1s = 8 + ((c >> 7) & 7), r2s = 8 + ((c >> 2) & 7);
        const uint32_t imm6 = sext(b(12, 1, 5) | b(2, 5, 0), 6);
        switch ((c & 3) << 3 | c >> 13)
        {
        case 0x00: { const uint32_t m = b(11, 2, 4) | b(7, 4, 6) | b(6, 1, 2) | b(5, 1, 3); return m ? eI(m, 2, 0, r2s, 0x13) : 0; }
        case 0x02: return eI(b(10, 3, 3) | b(6, 1, 2) | b(5, 1, 6), r1s, 2, r2s, 0x03);
        case 0x06: return eS(b(10, 3, 3) | b(6, 1, 2) | b(5, 1, 6), r2s, r1s);
        case 0x08: return eI(imm6, rd, 0, rd, 0x13);
        case 0x09: case 0x0D:
            return eJ(sext(b(12, 1, 11) | b(11, 1, 4) | b(9, 2, 8) | b(8, 1, 10) | b(7, 1, 6) | b(6, 1, 7) | b(3, 3, 1) | b(2, 1, 5), 12), (c >> 13) == 1 ? 1 : 0);
        case 0x0A: return eI(imm6, 0, 0, rd, 0x13);
        case 0x0B:
            if (rd == 2) { const uint32_t m = sext(b(12, 1, 9) | b(6, 1, 4) | b(5, 1, 6) | b(3, 2, 7) | b(2, 1, 5), 10); return m ? eI(m, 2, 0, 2, 0x13) : 0; }
            return imm6 ? imm6 << 12 | rd << 7 | 0x37 : 0;
        case 0x0C:
            switch ((c >> 10) & 3)
            {
            case 0: return (c >> 12) & 1 ? 0 : eI(r2, r1s, 5, r1s, 0x13);
            case 1: return (c >> 12) & 1 ? 0 : eI(r2 | 0x400, r1s, 5, r1s, 0x13);
            case 2: return eI(imm6, r1s, 7, r1s, 0x13);
            default:
                if ((c >> 12) & 1) return 0;
                switch ((c >> 5) & 3) { case 0: return eR(0x20, r2s, r1s, 0, r1s); case 1: return eR(0, r2s, r1s, 4, r1s);
                                        case 2: return eR(0, r2s, r1s, 6, r1s); default: return eR(0, r2s, r1s, 7, r1s); }
            }
        case 0x0E: case 0x0F: return eB(sext(b(12, 1, 8) | b(10, 2, 3) | b(5, 2, 6) | b(3, 2, 1) | b(2, 1, 5), 9), r1s, (c >> 13) & 1);
        case 0x10: return (c >> 12) & 1 ? 0 : eI(r2, rd, 1, rd, 0x13);
        case 0x12: return rd ? eI(b(12, 1, 5) | b(4, 3, 2) | b(2, 2, 6), 2, 2, rd, 0x03) : 0;
        case 0x14:
            if (!((c >> 12) & 1)) return r2 ? eR(0, r2, 0, 0, rd) : rd ? eI(0, rd, 0, 0, 0x67) : 0;
            return r2 ? eR(0, r2, rd, 0, rd) : rd ? eI(0, rd, 0, 1, 0x67) : 0x00100073;
        case 0x16: return eS(b(9, 4, 2) | b(7, 2, 6), r2, 2);
        }
        return 0;
    }
    bool rvFault(uint32_t bit, const char* why)        // interrupt 1 / 2 when unmasked, else the core stops
    {
        if (inIrq || (mask & bit)) { trap(why); return true; }
        pend |= bit;
        return false;
    }
    bool rvStep(double upTo)
    {
        pend = irqLine ? pend | 1u << 31 : pend & ~(1u << 31);
        if (waitIrq && !(pend & ~0u)) { cyc += 4; return true; }
        const bool delay = irqDelay;                   // one instruction of the program after a retirq before the next interrupt
        irqDelay = inIrq;
        if (!inIrq && !delay && (pend & ~mask))
        {
            q[0] = pc | (lastC ? 1u : 0u);
            q[1] = pend & ~mask;
            pend &= mask;
            inIrq = irqDelay = true;
            waitIrq = false;
            pc = 0x10;
            cyc += 4;
        }
        if (pc & 1 || pc > ULP_MEM - 2) { trap("jump out of the memory"); return true; }
        uint32_t i = 0;
        memcpy(&i, mem + pc, pc <= ULP_MEM - 4 ? 4 : 2);
        const bool cmpr = (i & 3) != 3;
        if (cmpr) i = expand(i & 0xFFFF);
        const uint32_t op = i & 0x7F, rd = (i >> 7) & 31, f3 = (i >> 12) & 7, f7 = i >> 25, s1 = (i >> 15) & 31, s2 = (i >> 20) & 31, a = x[s1], b = x[s2];
        const uint32_t link = pc + (cmpr ? 2 : 4), immI = (uint32_t)((int32_t)i >> 20);
        uint32_t next = link, v = 0;
        bool wr = false, bad = false;
        int c = 3;
        switch (op)
        {
        case 0x37: v = i & 0xFFFFF000u; wr = true; break;
        case 0x17: v = pc + (i & 0xFFFFF000u); wr = true; break;
        case 0x6F:
            v = link; wr = true;
            next = pc + (sext(i >> 31, 1) << 20 | ((i >> 12) & 0xFF) << 12 | ((i >> 20) & 1) << 11 | ((i >> 21) & 0x3FF) << 1);
            break;
        case 0x67: v = link; wr = true; next = (a + immI) & ~1u; c = 6; break;
        case 0x63:
        {
            bool hit = false;
            switch (f3) { case 0: hit = a == b; break; case 1: hit = a != b; break; case 4: hit = (int32_t)a < (int32_t)b; break;
                          case 5: hit = (int32_t)a >= (int32_t)b; break; case 6: hit = a < b; break; case 7: hit = a >= b; break; default: bad = true; }
            if (hit) { next = pc + (sext(i >> 31, 1) << 12 | ((i >> 7) & 1) << 11 | ((i >> 25) & 0x3F) << 5 | ((i >> 8) & 15) << 1); c = 5; }
            break;
        }
        case 0x03: case 0x23:
        {
            const bool store = op == 0x23;
            const uint32_t ad = a + (store ? (uint32_t)((int32_t)i >> 25) << 5 | rd : immI), size = 1u << (f3 & 3);
            if ((f3 & 3) == 3 || (store && f3 > 2) || f3 == 6) { bad = true; break; }
            const bool per = ad >= 0x8000 && ad < 0x10000;
            if ((ad & (size - 1)) || (!per && ad >= ULP_MEM))
            {
                char why[64];
                snprintf(why, sizeof(why), "%s address 0x%08X", (ad & (size - 1)) ? "unaligned" : "wrong", ad);
                if (rvFault(4, why)) return true;
                break;                                 // the interrupt comes with the next instruction
            }
            if (per && store && now() > upTo) { irqDelay = delay; return false; }     // (the same step again later)
            c = per ? 9 : 7;
            const int sh = (int)(ad & 3) * 8;
            const uint32_t m = size == 4 ? ~0u : (1u << (8 * size)) - 1;
            if (store)
            {
                if (!per) { memcpy(mem + ad, &b, size); break; }
                const uint32_t pa = ad & 0xFFC;
                perWrite(pa, size == 4 ? b : (perRead(pa) & ~(m << sh)) | (b & m) << sh);
                if (!run) return true;                 // DONE: halted
                break;
            }
            if (per) v = (perRead(ad & 0xFFC) >> sh) & m;
            else memcpy(&v, mem + ad, size);
            if (f3 < 2) v = sext(v, 8 * (int)size);
            wr = true;
            break;
        }
        case 0x13: case 0x33:
        {
            const bool imm = op == 0x13;
            const uint32_t y = imm ? immI : b;
            wr = true;
            if (!imm && f7 == 1)
            {
                const int64_t sa = (int32_t)a, sb = (int32_t)b;
                c = f3 >= 1 && f3 <= 3 ? 66 : 34;
                switch (f3)
                {
                case 0: v = a * b; break;
                case 1: v = (uint32_t)((sa * sb) >> 32); break;
                case 2: v = (uint32_t)((sa * (int64_t)(uint64_t)b) >> 32); break;
                case 3: v = (uint32_t)(((uint64_t)a * b) >> 32); break;
                case 4: v = !b ? ~0u : (uint32_t)(sa / sb); break;
                case 5: v = !b ? ~0u : a / b; break;
                case 6: v = !b ? a : (uint32_t)(sa % sb); break;
                case 7: v = !b ? a : a % b; break;
                }
                break;
            }
            if (!imm || f3 == 1 || f3 == 5)
                if (f7 != 0 && !(f7 == 0x20 && (f3 == 5 || (f3 == 0 && !imm)))) { bad = true; break; }
            switch (f3)
            {
            case 0: v = !imm && f7 ? a - y : a + y; break;
            case 1: v = a << (y & 31); c = 4; break;
            case 2: v = (int32_t)a < (int32_t)y; break;
            case 3: v = a < y; break;
            case 4: v = a ^ y; break;
            case 5: v = f7 ? (uint32_t)((int32_t)a >> (y & 31)) : a >> (y & 31); c = 4; break;
            case 6: v = a | y; break;
            case 7: v = a & y; break;
            }
            break;
        }
        case 0x0F: break;                              // FENCE
        case 0x73:                                     // rdcycle, rdtime, rdinstret; ECALL / EBREAK
            if (f3 == 2 && !s1)
            {
                const uint32_t csr = i >> 20;
                const uint64_t n = (csr & 0x7F) == 2 ? instret : cyc;
                if ((csr & 0xF00) != 0xC00 || (csr & 0x7F) > 2) { bad = true; break; }
                v = (uint32_t)(csr & 0x80 ? n >> 32 : n);
                wr = true;
                break;
            }
            if (i == 0x00000073 || i == 0x00100073) { if (rvFault(2, i >> 20 ? "ebreak" : "ecall")) return true; break; }
            bad = true;
            break;
        case 0x0B:                                     // PicoRV32's interrupt instructions
            switch (f7)
            {
            case 0: v = q[s1 & 3]; wr = true; break;
            case 1: q[rd & 3] = a; break;
            case 2: next = q[0] & ~1u; inIrq = false; break;
            case 3: v = mask; mask = a; wr = true; break;
            case 4: waitIrq = true; v = pend; wr = true; break;
            case 5: v = rvTimer; rvTimer = a; wr = true; break;
            default: bad = true;
            }
            break;
        default: bad = true;
        }
        if (bad)
        {
            char why[64];
            snprintf(why, sizeof(why), "illegal instruction (0x%08X)", i);
            if (rvFault(2, why)) return true;
        }
        if (wr && rd) x[rd] = v;
        if (rvTimer && op != 0x0B) { if (rvTimer <= (uint32_t)c) { rvTimer = 0; pend |= 1; } else rvTimer -= c; }
        lastC = cmpr;
        pc = next;
        cyc += c;
        instret++;
        return true;
    }

    // ---- time ----
    int64_t nextNs() const
    {
        int64_t n = icDue;
        if (run) n = std::min<int64_t>(n, (int64_t)ceil(now()));
        else if (counting) n = std::min<int64_t>(n, startAt());
        return n;
    }
    void service()                                     // everything up to now
    {
        if (exec) return;
        exec = true;
        for (int guard = 0; guard < 64; guard++)
        {
            int64_t t = now_ns();
            if (icDue <= t) { icStep(); t = now_ns(); }
            if (!run && counting && startAt() <= t) begin();
            if (run)
            {
                const double upTo = (double)t, end = upTo + (double)ULP_AHEAD;
                while (run && icDue > t && now() <= end) if (!(rv ? rvStep(upTo) : fsmStep(upTo))) break;
            }
            if (nextNs() > now_ns()) break;
        }
        exec = false;
    }
    void arm()
    {
        if (exec || !mem) return;
        const int64_t n = nextNs();
        if (n != INT64_MAX) q_timer_mod_ns(&tm, std::max<int64_t>(n, now_ns() + 1));
    }
    void reset()                                       // power on / EN: the registers get their reset values
    {
        run = counting = gpioOn = trapped = icOn = icWait = irqLine = false;
        icDue = INT64_MAX;
        coRaw = trig = pinSeen = 0;
        memset(ic, 0, sizeof(ic));
        logged = 0;
        rtcR(ULP_TIMER) = 0;
        rtcR(ULP_CTRL) = 512u << 11 | 512u;
        rtcR(ULP_COCPU) = 1u << 23 | 40u << 14 | 16u << 7 | 8u << 1;
        rtcR(ULP_TIMER1) = 200u << 8;
    }
};
static Ulp g_ulp;

static bool ulpOwn(uint32_t a) { return a == ULP_TIMER || a == ULP_CTRL || a == ULP_COCPU || a == ULP_TIMER1; }
static bool ulpSensRead(uint32_t a, uint32_t& v) { return g_ulp.sensRead(a, v); }
static void ulpSensWritten(uint32_t a, uint32_t v, uint32_t old) { g_ulp.sensWritten(a, v, old); }
static uint64_t rtci2c_read(void*, uint64_t addr, unsigned) { return g_ulp.icRead((uint32_t)addr & 0x3FC); }
static void rtci2c_write(void*, uint64_t addr, uint64_t data, unsigned) { g_ulp.icWrite((uint32_t)addr & 0x3FC, (uint32_t)data); g_ulp.irqEval(); }

// in runSleep: move the clock to "until", the ULP runs on the way (it may stop earlier: a wake-up)
static void ulpSleepUntil(int64_t until, uint32_t ena)
{
    for (;;)
    {
        const int64_t now = now_ns();
        if (now >= until || (g_ulp.trig & ena)) return;
        const int64_t n = g_ulp.nextNs();
        if (n > now) { advanceVirtualClock(std::min(n, until) - now); if (n > until) return; }
        g_ulp.service();
    }
}

static void ulpInstall()
{
    uint64_t len = ULP_MEM;
    g_ulp.mem = (uint8_t*)q_phys_map(0x50000000ull, &len, true);
    if (!g_ulp.mem || len < ULP_MEM) { g_ulp.mem = nullptr; fail("QEMU machine has no RTC slow memory at 0x50000000"); }
    g_ulp.reset();
    q_timer_init_full(&g_ulp.tm, nullptr, QEMU_CLOCK_VIRTUAL_, QEMU_SCALE_NS, 0, [](void*) { g_ulp.service(); g_ulp.arm(); }, nullptr);
    installBlock("etree.rtci2c", 0x60008C00ull, 0x100, rtci2c_read, rtci2c_write, nullptr);
}
