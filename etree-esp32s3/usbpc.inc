// ===========================================================================
//  More drivers of the virtual PC: USB drive, MIDI, vendor (WinUSB / libusb style), vendor HID, second serial port, sound card.
//  Included INSIDE struct UsbOtg (usbotg.inc): these are its members. What a device sends is written as text into
//  the log and on the terminal (USBTX); on a device without a serial port the typing (USBRX) controls the driver, see typeHelp().
//   - drive (MSC, bulk only): inquiry, capacity, list of all files (FAT12 / 16 / 32), small text files are shown; --usb-copy <file>: the
//     PC copies this file onto the drive once (FAT12 / 16, name 8.3, same order of writes as Windows: Arduino's FirmwareMSC works);
//   - sound card (audio class 1): plays a test tone (440 Hz left, 880 Hz right), records the microphone into a WAV file in %TEMP%;
//  Not simulated: audio class 2, DFU, video, network; sectors other than 512 bytes, exFAT / NTFS.
// ===========================================================================
    // ---- USB drive ------------------------------------------------------------------------------------------
    struct MscCmd { std::vector<uint8_t> cdb; bool in; uint32_t len; std::vector<uint8_t> data; std::function<void(int, const std::vector<uint8_t>&)> done; };
    std::deque<MscCmd> mq;
    int mst = 0;                                     // 0 idle, 1 data from the drive, 2 status, 3 waits for CLEAR_FEATURE
    std::vector<uint8_t> mdata;
    int mscItf = -1, mscNotReady = 0;
    uint32_t mtag = 0, mscSectors = 0;
    int64_t mscRetry = 0, mscBegin = 0;
    std::map<uint32_t, std::vector<uint8_t>> sec;    // sectors read so far
    bool copied = false;                             // --usb-copy done (once per run: the device may restart after it)
    struct Vol { uint32_t base = 0, spc = 0, res = 0, nfat = 0, fatSz = 0, rootEnt = 0, rootAt = 0, dataAt = 0, clusters = 0, rootCl = 0; int bits = 0; } vol;

    Pipe* pipeOf(int kind, bool in) { for (Pipe& P : pipes) if (P.kind == kind && P.in == in) return &P; return nullptr; }
    static void pushOut(Pipe& P, const std::vector<uint8_t>& d)
    {
        for (size_t i = 0; i < d.size(); i += (size_t)P.size) P.q.emplace_back(d.begin() + i, d.begin() + std::min(d.size(), i + (size_t)P.size));
    }
    void mscDo(std::vector<uint8_t> cdb, bool in, uint32_t len, std::function<void(int, const std::vector<uint8_t>&)> done, std::vector<uint8_t> data = {})
    {
        mq.push_back({ std::move(cdb), in, len, std::move(data), std::move(done) });
        mscNext();
    }
    void mscNext()
    {
        Pipe* O = pipeOf(PK_MSC, false);
        if (mst || mq.empty() || !O) return;
        const MscCmd& m = mq.front();
        std::vector<uint8_t> c(31, 0);
        memcpy(c.data(), "USBC", 4);
        mtag++;
        for (int i = 0; i < 4; i++) { c[4 + i] = (uint8_t)(mtag >> (8 * i)); c[8 + i] = (uint8_t)(m.len >> (8 * i)); }
        c[12] = m.in ? 0x80 : 0;
        c[14] = (uint8_t)m.cdb.size();
        std::copy(m.cdb.begin(), m.cdb.end(), c.begin() + 15);
        O->q.push_back(c);
        if (!m.in) pushOut(*O, m.data);
        mdata.clear();
        mst = m.in && m.len ? 1 : 2;
        kick();
    }
    void mscIn(const std::vector<uint8_t>& d)
    {
        if (mq.empty()) return;
        const bool csw = d.size() == 13 && !memcmp(d.data(), "USBS", 4);
        if (mst == 1 && !(csw && mdata.empty() && mq.front().len != 13))
        {
            mdata.insert(mdata.end(), d.begin(), d.end());
            const Pipe* I = pipeOf(PK_MSC, true);
            if (mdata.size() >= mq.front().len || (I && (int)d.size() < I->size)) mst = 2;
            return;
        }
        if (!csw) return;
        MscCmd m = std::move(mq.front());
        mq.pop_front();
        mst = 0;
        if (Pipe* O = pipeOf(PK_MSC, false)) O->q.clear();
        const std::vector<uint8_t> got = std::move(mdata);
        mdata.clear();
        if (m.done) m.done(d[12], got);
        mscNext();
    }
    void mscStall()                                  // the drive halted an endpoint: clear it, then the status follows
    {
        if (mst == 0 || mst == 3) return;
        for (Pipe& P : pipes)
        {
            if (P.kind != PK_MSC || !((P.in ? in[P.ep] : out[P.ep]).ctl & EC_STALL)) continue;
            P.q.clear();
            mst = 3;
            request(0x02, 1, 0, (uint16_t)(P.ep | (P.in ? 0x80 : 0)), 0, [this](bool, const std::vector<uint8_t>&) { mst = 2; });
            return;
        }
    }
    void mscStart()
    {
        request(0xA1, 0xFE, 0, (uint16_t)mscItf, 1, [this](bool, const std::vector<uint8_t>&)          // GET_MAX_LUN (STALL = one drive)
        {
            mscDo({ 0x12, 0, 0, 0, 36, 0 }, true, 36, [this](int st, const std::vector<uint8_t>& d)
            {
                if (st == 0 && d.size() >= 36) elog("USB drive: \"%.8s\" \"%.16s\" rev \"%.4s\"", (const char*)&d[8], (const char*)&d[16], (const char*)&d[32]);
                mscReady();
            });
        });
    }
    void mscReady()
    {
        mscDo({ 0, 0, 0, 0, 0, 0 }, false, 0, [this](int st, const std::vector<uint8_t>&)
        {
            if (st)
            {
                mscDo({ 3, 0, 0, 0, 18, 0 }, true, 18, nullptr);
                if (mscNotReady++ == 3) note("drive: no medium in it");
                mscRetry = now_ns() + (mscNotReady < 4 ? 100000000 : 1000000000);
                return;
            }
            mscNotReady = 0;
            mscDo({ 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 }, true, 8, [this](int st2, const std::vector<uint8_t>& d)
            {
                if (st2 || d.size() < 8) { note("drive: does not tell its size"); return; }
                const uint32_t bs = (uint32_t)d[4] << 24 | d[5] << 16 | d[6] << 8 | d[7];
                mscSectors = ((uint32_t)d[0] << 24 | d[1] << 16 | d[2] << 8 | d[3]) + 1;
                char b[120];
                if (mscSectors < 8192) sprintf_s(b, "drive: %u kB, %u sectors of %u bytes", mscSectors / 2, mscSectors, bs);
                else sprintf_s(b, "drive: %u MB, %u sectors of %u bytes", mscSectors / 2048, mscSectors, bs);
                note(b);
                if (bs != 512) { note("drive: only sectors of 512 bytes can be read here"); return; }
                sec.clear();
                mscList(true);
            });
        });
    }
    static uint32_t le(const uint8_t* p, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) v |= (uint32_t)p[i] << (8 * i); return v; }
    struct NeedSector { uint32_t lba; };
    const std::vector<uint8_t>& sector(uint32_t lba)
    {
        const auto it = sec.find(lba);
        if (it == sec.end()) throw NeedSector{ lba };
        return it->second;
    }
    // run fn; each time it needs a sector that is not here, read it (8 at once) and start fn again
    void withSectors(std::function<void()> fn)
    {
        try { fn(); }
        catch (const NeedSector& n)
        {
            if (n.lba >= mscSectors || sec.size() > 20000) { note("drive: the file system is damaged"); return; }
            const uint32_t l = n.lba, cnt = std::min<uint32_t>(8, mscSectors - l);
            mscDo({ 0x28, 0, (uint8_t)(l >> 24), (uint8_t)(l >> 16), (uint8_t)(l >> 8), (uint8_t)l, 0, 0, (uint8_t)cnt, 0 }, true, cnt * 512, [this, l, cnt, fn](int st, const std::vector<uint8_t>& d)
            {
                if (st || d.size() < cnt * 512) { note("drive: read error at sector " + std::to_string(l)); return; }
                for (uint32_t i = 0; i < cnt; i++) sec[l + i].assign(d.begin() + i * 512, d.begin() + (i + 1) * 512);
                withSectors(fn);
            });
        }
    }
    bool volParse()
    {
        auto isBoot = [](const std::vector<uint8_t>& b) { return (b[0] == 0xEB || b[0] == 0xE9) && le(&b[11], 2) == 512 && b[13] && !(b[13] & (b[13] - 1)) && b[16] && le(&b[14], 2); };
        vol = Vol();
        const std::vector<uint8_t>* b = &sector(0);
        if (!isBoot(*b))
        {
            const uint32_t p = le(&(*b)[454], 4);
            if (le(&(*b)[510], 2) != 0xAA55 || !p || p >= mscSectors) return false;
            vol.base = p;
            b = &sector(p);
            if (!isBoot(*b)) return false;
        }
        const uint8_t* q = b->data();
        vol.spc = q[13]; vol.res = le(q + 14, 2); vol.nfat = q[16]; vol.rootEnt = le(q + 17, 2);
        const uint32_t tot = le(q + 19, 2) ? le(q + 19, 2) : le(q + 32, 4);
        vol.fatSz = le(q + 22, 2) ? le(q + 22, 2) : le(q + 36, 4);
        vol.rootAt = vol.base + vol.res + vol.nfat * vol.fatSz;
        vol.dataAt = vol.rootAt + (vol.rootEnt * 32 + 511) / 512;
        if (!vol.fatSz || vol.base + tot <= vol.dataAt) return false;
        vol.clusters = (vol.base + tot - vol.dataAt) / vol.spc;
        vol.bits = !vol.rootEnt ? 32 : vol.clusters < 4085 ? 12 : 16;
        if (vol.bits == 32) vol.rootCl = le(q + 44, 4);
        return true;
    }
    uint32_t fatGet(uint32_t c)
    {
        const uint32_t o = vol.bits == 12 ? c * 3 / 2 : c * (uint32_t)vol.bits / 8, f = vol.base + vol.res;
        uint32_t v = 0;
        for (uint32_t i = 0; i < (vol.bits == 32 ? 4u : 2u); i++) v |= (uint32_t)sector(f + (o + i) / 512)[(o + i) % 512] << (8 * i);
        if (vol.bits == 12) return (c & 1) ? v >> 4 : v & 0xFFF;
        return vol.bits == 32 ? v & 0x0FFFFFFF : v;
    }
    bool lastCl(uint32_t c) const { return c < 2 || c >= vol.clusters + 2; }
    std::vector<uint32_t> chain(uint32_t c, size_t maxSectors)
    {
        std::vector<uint32_t> s;
        while (!lastCl(c) && s.size() < maxSectors) { for (uint32_t i = 0; i < vol.spc; i++) s.push_back(vol.dataAt + (c - 2) * vol.spc + i); c = fatGet(c); }
        return s;
    }
    std::vector<uint32_t> rootSectors()
    {
        if (vol.bits == 32) return chain(vol.rootCl, 512);
        std::vector<uint32_t> s;
        for (uint32_t l = vol.rootAt; l < vol.dataAt; l++) s.push_back(l);
        return s;
    }
    struct DirEnt { std::string path; uint32_t size, cl; bool dir; };
    void listDir(const std::vector<uint32_t>& secs, const std::string& path, int depth, std::vector<DirEnt>& out)
    {
        std::string lfn;
        for (uint32_t s : secs)
            for (int i = 0; i < 16; i++)
            {
                const uint8_t* e = &sector(s)[(size_t)i * 32];
                if (!e[0]) return;
                if (e[0] == 0xE5) { lfn.clear(); continue; }
                if (e[11] == 0x0F)                   // long name, last part first
                {
                    static const int at[] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
                    std::string t;
                    for (int k : at) { const uint32_t c = le(e + k, 2); if (!c || c == 0xFFFF) break; t += c < 128 ? (char)c : '?'; }
                    lfn = (e[0] & 0x40) ? t : t + lfn;
                    continue;
                }
                std::string n((const char*)e, 8), x((const char*)e + 8, 3);
                while (!n.empty() && n.back() == ' ') n.pop_back();
                while (!x.empty() && x.back() == ' ') x.pop_back();
                if (e[11] & 8) { if (depth == 0) label = std::string((const char*)e, 11); lfn.clear(); continue; }
                if (n == "." || n == "..") continue;
                const std::string name = path + "/" + (!lfn.empty() ? lfn : x.empty() ? n : n + "." + x);
                lfn.clear();
                const uint32_t cl = le(e + 26, 2) | (vol.bits == 32 ? le(e + 20, 2) << 16 : 0);
                out.push_back({ name, le(e + 28, 4), cl, (e[11] & 16) != 0 });
                if (out.size() >= 200) return;
                if ((e[11] & 16) && depth < 5) listDir(chain(cl, 512), name, depth + 1, out);
            }
    }
    std::string label;
    void mscList(bool first)
    {
        withSectors([this, first]
        {
            std::vector<DirEnt> f;
            std::vector<std::pair<std::string, std::string>> texts;
            label.clear();
            if (!volParse()) { note("drive: no FAT file system on it (not formatted?)"); return; }
            listDir(rootSectors(), "", 0, f);
            for (const DirEnt& e : f)
            {
                const std::string x = e.path.size() > 4 ? e.path.substr(e.path.size() - 4) : "";
                if (e.dir || !e.size || e.size > 1024 || _stricmp(x.c_str(), ".txt") || texts.size() >= 3) continue;
                std::string t;
                for (uint32_t s : chain(e.cl, 4)) { const auto& d = sector(s); t.append(d.begin(), d.end()); }
                t.resize(std::min<size_t>(t.size(), e.size));
                texts.push_back({ e.path, t });
            }
            while (!label.empty() && label.back() == ' ') label.pop_back();
            note("drive: FAT" + std::to_string(vol.bits) + (label.empty() ? "" : " \"" + label + "\"") + ", " + std::to_string(f.size()) + " files / folders" + (f.size() >= 200 ? " or more" : ""));
            for (const DirEnt& e : f) note("  " + e.path + (e.dir ? "/" : "  " + std::to_string(e.size) + " bytes"));
            for (const auto& t : texts) { note(t.first + ":"); elog("USB drive: %s: %s", t.first.c_str(), t.second.c_str()); show(t.second); }
            if (first && !g_usbCopy.empty() && !copied) mscCopy();
        });
    }
    void mscCopy()                                   // --usb-copy: this file onto the drive
    {
        copied = true;
        std::vector<uint8_t> file;
        FILE* fp = _fsopen(g_usbCopy.c_str(), "rb", _SH_DENYNO);
        if (!fp) { note("drive: cannot open " + g_usbCopy); return; }
        _fseeki64(fp, 0, SEEK_END);
        const int64_t size = _ftelli64(fp);
        _fseeki64(fp, 0, SEEK_SET);
        if (size > 0 && size <= 64 * 1048576LL) { file.resize((size_t)size); if (fread(file.data(), 1, file.size(), fp) != file.size()) file.clear(); }
        fclose(fp);
        if (file.empty()) { note("drive: " + g_usbCopy + " is empty or bigger than 64 MB"); return; }
        std::string base = g_usbCopy.substr(g_usbCopy.find_last_of("\\/") + 1), n, x;       // the 8.3 name
        const size_t dot = base.find_last_of('.');
        auto put = [](std::string& to, const std::string& from, size_t max) { for (char c : from) if (to.size() < max && (isalnum((unsigned char)c) || c == '_' || c == '-')) to += (char)toupper((unsigned char)c); };
        put(n, base.substr(0, dot), 9);
        if (n.size() > 8) n = n.substr(0, 6) + "~1";
        if (n.empty()) n = "FILE";
        if (dot != std::string::npos) put(x, base.substr(dot + 1), 3);
        const std::string name = n + (x.empty() ? "" : "." + x);
        withSectors([this, file, n, x, name]
        {
            if (vol.bits == 32) { note("drive: copying a file works with FAT12 and FAT16 only"); return; }
            const uint32_t cs = vol.spc * 512, need = (uint32_t)((file.size() + cs - 1) / cs);
            std::vector<uint32_t> cl;
            for (uint32_t c = 2; c < vol.clusters + 2 && cl.size() < need; c++) if (fatGet(c) == 0) cl.push_back(c);
            if (cl.size() < need) { note("drive: not enough free space for " + name); return; }
            uint32_t ds = 0; int di = -1;
            const std::string raw = n + std::string(8 - n.size(), ' ') + x + std::string(3 - x.size(), ' ');
            for (uint32_t s : rootSectors())
            {
                for (int i = 0; i < 16; i++)
                {
                    const uint8_t* e = &sector(s)[(size_t)i * 32];
                    if (e[0] && e[0] != 0xE5 && !memcmp(e, raw.data(), 11)) { note("drive: " + name + " is already there, not copied"); return; }
                    if (di < 0 && (!e[0] || e[0] == 0xE5)) { ds = s; di = i; }
                }
            }
            if (di < 0) { note("drive: the main folder is full"); return; }
            const uint32_t fatAt = vol.base + vol.res;
            for (uint32_t i = 0; i < vol.fatSz; i++) sector(fatAt + i);                      // the whole FAT is needed below
            // everything is here: 1. the name with length 0, 2. the data, 3. the FATs, 4. the name with its length
            uint8_t* e = &sec[ds][(size_t)di * 32];
            memset(e, 0, 32);
            memcpy(e, raw.data(), 11);
            e[11] = 0x20; e[24] = 0x97; e[25] = 0x5D;
            wrSectors(ds, sec[ds]);
            for (uint32_t i = 0; i < need;)          // runs of clusters, at most 32 kB per command
            {
                uint32_t k = 1;
                while (i + k < need && cl[i + k] == cl[i] + k && (k + 1) * cs <= 32768) k++;
                std::vector<uint8_t> d(file.begin() + (size_t)i * cs, file.begin() + std::min(file.size(), (size_t)(i + k) * cs));
                d.resize((d.size() + 511) / 512 * 512, 0);
                wrSectors(vol.dataAt + (cl[i] - 2) * vol.spc, d);
                i += k;
            }
            for (uint32_t i = 0; i < need; i++) fatPut(cl[i], i + 1 < need ? cl[i + 1] : 0xFFFF);
            for (uint32_t k = 0; k < vol.nfat; k++)
                for (uint32_t i = 0; i < vol.fatSz; i++) wrSectors(fatAt + k * vol.fatSz + i, sec[fatAt + i]);
            e[26] = (uint8_t)cl[0]; e[27] = (uint8_t)(cl[0] >> 8);
            for (int i = 0; i < 4; i++) e[28 + i] = (uint8_t)(file.size() >> (8 * i));
            wrSectors(ds, sec[ds], [this, name, size = file.size()](int st, const std::vector<uint8_t>&)
            {
                note("drive: " + name + (st ? ": write error" : " copied, " + std::to_string(size) + " bytes"));
            });
        });
    }
    void fatPut(uint32_t c, uint32_t v)
    {
        const uint32_t f = vol.base + vol.res;
        if (vol.bits == 16) { const uint32_t o = c * 2; sec[f + o / 512][o % 512] = (uint8_t)v; sec[f + o / 512][o % 512 + 1] = (uint8_t)(v >> 8); return; }
        const uint32_t o = c * 3 / 2;
        uint8_t &a = sec[f + o / 512][o % 512], &b = sec[f + (o + 1) / 512][(o + 1) % 512];
        v &= 0xFFF;
        if (c & 1) { a = (uint8_t)((a & 15) | v << 4); b = (uint8_t)(v >> 4); }
        else { a = (uint8_t)v; b = (uint8_t)((b & 0xF0) | v >> 8); }
    }
    void wrSectors(uint32_t l, const std::vector<uint8_t>& d, std::function<void(int, const std::vector<uint8_t>&)> done = nullptr)
    {
        const uint32_t n = (uint32_t)(d.size() / 512);
        mscDo({ 0x2A, 0, (uint8_t)(l >> 24), (uint8_t)(l >> 16), (uint8_t)(l >> 8), (uint8_t)l, 0, (uint8_t)(n >> 8), (uint8_t)n, 0 }, false, (uint32_t)d.size(),
            done ? done : [this, l](int st, const std::vector<uint8_t>&) { if (st) note("drive: write error at sector " + std::to_string(l)); }, d);
    }

    // ---- MIDI -----------------------------------------------------------------------------------------------
    std::string sysex;
    int octave = 5;
    std::deque<std::pair<int64_t, int>> noteOffs;
    void midiIn(const std::vector<uint8_t>& d)
    {
        static const char* const nn[] = { "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B" };
        for (size_t i = 0; i + 3 < d.size(); i += 4)
        {
            const int cin = d[i] & 15, ch = (d[i + 1] & 15) + 1, a = d[i + 2], b = d[i + 3];
            char t[120] = "";
            switch (cin)
            {
            case 8: case 9: sprintf_s(t, "MIDI note %s, channel %d, %s%d (%d), velocity %d", cin == 9 && b ? "on" : "off", ch, nn[a % 12], a / 12 - 1, a, b); break;
            case 10: sprintf_s(t, "MIDI key pressure, channel %d, note %d, %d", ch, a, b); break;
            case 11: sprintf_s(t, "MIDI control %d = %d, channel %d", a, b, ch); break;
            case 12: sprintf_s(t, "MIDI program %d, channel %d", a, ch); break;
            case 13: sprintf_s(t, "MIDI channel pressure %d, channel %d", a, ch); break;
            case 14: sprintf_s(t, "MIDI pitch bend %d, channel %d", (a | b << 7) - 8192, ch); break;
            case 4: case 5: case 6: case 7:
                if (cin == 5 && sysex.empty() && d[i + 1] != 0xF7) { sprintf_s(t, "MIDI message %02X", d[i + 1]); break; }
                for (int k = 1; k <= (cin == 4 ? 3 : cin - 4); k++) if (sysex.size() < 300) { char h[8]; sprintf_s(h, " %02X", d[i + k]); sysex += h; }
                if (cin != 4) { note("MIDI SysEx" + sysex); sysex.clear(); }
                break;
            case 2: case 3: sprintf_s(t, "MIDI message %02X %02X", d[i + 1], a); break;
            case 15: sprintf_s(t, "MIDI message %02X", d[i + 1]); break;
            }
            if (t[0]) note(t);
        }
    }
    void midiSend(int cin, int st, int a, int b)
    {
        if (Pipe* P = pipeOf(PK_MIDI, false)) { P->q.push_back({ (uint8_t)cin, (uint8_t)st, (uint8_t)a, (uint8_t)b }); kick(); }
    }
    void midiKey(uint8_t b)
    {
        static const char keys[] = "awsedftgyhujk";
        if (b == 'z' && octave > 0) octave--;
        else if (b == 'x' && octave < 9) octave++;
        else if (b >= '0' && b <= '9') midiSend(12, 0xC0, b - '0', 0);
        else if (const char* p = b ? strchr(keys, b) : nullptr)
        {
            const int n = octave * 12 + (int)(p - keys);
            midiSend(9, 0x90, n, 100);
            noteOffs.push_back({ now_ns() + 200000000, n });
        }
    }

    // ---- vendor interfaces: text or hex both ways -------------------------------------------------------------
    std::string typedLine;
    void vendorText(const char* who, const uint8_t* d, size_t n)
    {
        bool text = n > 0;
        for (size_t i = 0; i < n; i++) if (!(d[i] >= 32 && d[i] < 127) && d[i] != '\r' && d[i] != '\n' && d[i] != '\t') text = false;
        std::string s;
        if (text) { s.assign((const char*)d, n); while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back(); s = "\"" + s + "\""; }
        else for (size_t i = 0; i < n; i++) { char h[8]; sprintf_s(h, "%s%02X", i ? " " : "", d[i]); s += h; }
        note(std::string(who) + ": " + std::to_string(n) + " bytes: " + s);
    }
    void vendorReport(const std::vector<uint8_t>& r) // vendor HID: Arduino puts the length into the first byte
    {
        size_t n = r.size();
        while (n > 1 && !r[n - 1]) n--;
        if (n > 1 && r[0] == n - 1) vendorText("vendor HID", &r[1], r[0]);
        else vendorText("vendor HID", r.data(), n);
    }
    void vendorKey(uint8_t b)
    {
        if (b != '\r' && b != '\n') { show(std::string(1, (char)b)); typedLine += (char)b; if (typedLine.size() < 200) return; }
        if (typedLine.empty()) return;
        show("\r\n");
        const std::vector<uint8_t> d(typedLine.begin(), typedLine.end());
        typedLine.clear();
        if (Pipe* P = pipeOf(PK_VENDOR, false)) { pushOut(*P, d); kick(); return; }
        for (Pipe& P : pipes)
        {
            if (P.in || P.kind != PK_HID) continue;
            for (const HidField& F : hid[P.hid].f)
            {
                if (!F.output || F.app >> 16 < 0xFF00 || F.bits != 8 || !F.count) continue;
                for (size_t i = 0; i < d.size(); i += (size_t)F.count)
                {
                    std::vector<uint8_t> r;
                    if (hid[P.hid].ids) r.push_back((uint8_t)F.id);
                    for (int k = 0; k < F.count; k++) r.push_back(i + k < d.size() ? d[i + k] : 0);
                    P.q.push_back(r);
                }
                kick();
                return;
            }
        }
    }

    // ---- second serial port -----------------------------------------------------------------------------------
    std::string cdc2;
    void cdc2Text(const std::vector<uint8_t>& d)
    {
        for (uint8_t c : d) { if (c == '\n' || cdc2.size() > 200) { elog("USB serial port 2: %s", cdc2.c_str()); cdc2.clear(); } if (c != '\r' && c != '\n') cdc2 += (char)c; }
    }

    // ---- sound card (audio class 1) ---------------------------------------------------------------------------
    struct Stream { int itf = -1, alt = 0, ep = 0, ch = 0, sub = 0, bits = 0, size = 0; std::vector<uint32_t> freq; uint32_t rate = 0, acc = 0; uint64_t n = 0; uint32_t lost = 0; };
    Stream spk, mic;
    int fuItf = 0, fuId = 0;
    bool playing = true, muted = false;
    int volume = 0, volMin = 0, volMax = 0;          // 1/256 dB
    FILE* wav = nullptr;
    uint32_t wavBytes = 0;
    int micPeak = 0, micCross = 0, micLast = 0, micN = 0, micTold = 0;

    static uint32_t rateOf(const Stream& s)          // 48000 when it is offered, else the highest one
    {
        uint32_t best = 0;
        for (uint32_t f : s.freq) { if (f == 48000) return f; best = std::max(best, f); }
        return best ? best : 48000;
    }
    void audioStart()
    {
        if (fuId)
        {
            const uint16_t ix = (uint16_t)(fuId << 8 | fuItf);
            request(0xA1, 0x82, 0x0200, ix, 2, [this](bool ok, const std::vector<uint8_t>& d) { if (ok && d.size() == 2) volMin = (int16_t)le(d.data(), 2); });
            request(0xA1, 0x83, 0x0200, ix, 2, [this](bool ok, const std::vector<uint8_t>& d) { if (ok && d.size() == 2) volMax = (int16_t)le(d.data(), 2); });
            request(0xA1, 0x81, 0x0200, ix, 2, [this](bool ok, const std::vector<uint8_t>& d) { if (ok && d.size() == 2) { volume = (int16_t)le(d.data(), 2); elog("USB sound: volume %d dB (%d to %d dB)", volume / 256, volMin / 256, volMax / 256); } });
            request(0x21, 0x01, 0x0100, ix, 1, nullptr, { 0 });                                // not muted
        }
        for (int k = 0; k < 2; k++)
        {
            Stream& S = k ? mic : spk;
            if (S.itf < 0) continue;
            S.rate = rateOf(S);
            const uint32_t r = S.rate;
            request(0x01, 11, (uint16_t)S.alt, (uint16_t)S.itf, 0, nullptr);
            request(0x22, 0x01, 0x0100, (uint16_t)(S.ep | (k ? 0x80 : 0)), 3, [this, k](bool, const std::vector<uint8_t>&)
            {
                Stream& T = k ? mic : spk;
                char b[160];
                sprintf_s(b, "sound: %s, %u Hz, %d channel%s, %d bits", k ? "microphone" : "speaker, test tone 440 / 880 Hz", T.rate, T.ch, T.ch > 1 ? "s" : "", T.bits);
                note(b);
                pipes.push_back({ T.ep, k != 0, T.size, 1, (now_ns() / 1000000 + 2) * 1000000, k ? PK_MIC : PK_SPK, 0, {} });
                if (k) wavOpen();
            }, { (uint8_t)r, (uint8_t)(r >> 8), (uint8_t)(r >> 16) });
        }
    }
    std::vector<uint8_t> tone()                      // the samples of one ms
    {
        Stream& S = spk;
        S.acc += S.rate;
        const uint32_t n = S.acc / 1000;
        S.acc %= 1000;
        std::vector<uint8_t> d;
        for (uint32_t i = 0; i < n; i++, S.n++)
            for (int c = 0; c < S.ch; c++)
            {
                const double v = playing ? 0.5 * sin(6.283185307179586 * (c ? 880.0 : 440.0) * (double)(S.n % S.rate) / S.rate) : 0.0;
                const int32_t x = (int32_t)(v * 2147483647.0);
                for (int b = 0; b < S.sub; b++) d.push_back((uint8_t)((uint32_t)x >> (32 - 8 * (S.sub - b))));
            }
        if ((int)d.size() > S.size) d.resize((size_t)S.size);
        return d;
    }
    void wavOpen()
    {
        char tmp[MAX_PATH];
        GetTempPathA(MAX_PATH, tmp);
        const std::string f = std::string(tmp) + "etree-esp32s3_usb_mic.wav";
        if (wav) { wavHead(); fclose(wav); }
        wav = _fsopen(f.c_str(), "wb", _SH_DENYWR);
        wavBytes = 0;
        if (wav) { wavHead(); elog("USB sound: the microphone is recorded into %s (at most 60 s)", f.c_str()); }
    }
    void wavHead()
    {
        const uint32_t r = mic.rate, ba = (uint32_t)(mic.ch * mic.sub), bps = r * ba;
        uint8_t h[44] = { 'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E', 'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, (uint8_t)mic.ch, 0, 0, 0, 0, 0, 0, 0, 0, 0, (uint8_t)ba, 0, (uint8_t)(mic.sub * 8), 0, 'd', 'a', 't', 'a' };
        for (int i = 0; i < 4; i++) { h[4 + i] = (uint8_t)((wavBytes + 36) >> (8 * i)); h[24 + i] = (uint8_t)(r >> (8 * i)); h[28 + i] = (uint8_t)(bps >> (8 * i)); h[40 + i] = (uint8_t)(wavBytes >> (8 * i)); }
        fseek(wav, 0, SEEK_SET);
        fwrite(h, 1, 44, wav);
        fseek(wav, 0, SEEK_END);
        fflush(wav);
    }
    void micIn(const std::vector<uint8_t>& d)
    {
        if (d.empty() || mic.ch < 1 || mic.sub < 1) return;
        const uint32_t before = wavBytes / (mic.rate * mic.ch * mic.sub / 2);
        if (wav && wavBytes < 60 * mic.rate * mic.ch * mic.sub)
        {
            fwrite(d.data(), 1, d.size(), wav);
            wavBytes += (uint32_t)d.size();
            if (wavBytes / (mic.rate * mic.ch * mic.sub / 2) != before) wavHead();
        }
        const size_t step = (size_t)(mic.ch * mic.sub);
        for (size_t i = 0; i + step <= d.size(); i += step, micN++)                            // level and pitch of the first channel
        {
            uint32_t u = 0;
            for (int b = 0; b < mic.sub; b++) u |= (uint32_t)d[i + b] << (32 - 8 * (mic.sub - b));
            const int v = (int32_t)u >> 16;
            micPeak = std::max(micPeak, abs(v));
            if (micLast < 0 && v >= 0) micCross++;
            micLast = v;
        }
        if (micN < (int)mic.rate) return;            // one second
        if (micTold++ < 20) elog("USB sound: microphone level %d %%, about %d Hz", micPeak * 100 / 32768, micCross);
        if (micTold == 1) { char b[80]; sprintf_s(b, "sound: microphone level %d %%, about %d Hz", micPeak * 100 / 32768, micCross); show(std::string("[") + b + "]\r\n"); }
        micN = micPeak = micCross = 0;
    }
    void soundKey(uint8_t b)
    {
        const uint16_t ix = (uint16_t)(fuId << 8 | fuItf);
        if (b == 'p') { playing = !playing; note(playing ? "sound: test tone on" : "sound: test tone off (silence)"); }
        else if ((b == '+' || b == '-') && fuId)
        {
            volume = std::min(volMax, std::max(volMin, volume + (b == '+' ? 1536 : -1536)));
            request(0x21, 0x01, 0x0200, ix, 2, nullptr, { (uint8_t)volume, (uint8_t)(volume >> 8) });
            note("sound: volume " + std::to_string(volume / 256) + " dB");
            kick();
        }
        else if (b == 'm' && fuId)
        {
            muted = !muted;
            request(0x21, 0x01, 0x0100, ix, 1, nullptr, { (uint8_t)(muted ? 1 : 0) });
            note(muted ? "sound: muted" : "sound: not muted");
            kick();
        }
    }

    // ---- all of them --------------------------------------------------------------------------------------------
    int typeKind = -1;                               // who gets the typing on a device without a serial port
    void typeHelp()
    {
        typeKind = -1;
        bool vh = false;
        for (Pipe& P : pipes) if (P.kind == PK_HID && !P.in) for (const HidField& F : hid[P.hid].f) if (F.output && F.app >> 16 >= 0xFF00) vh = true;
        if (pipeOf(PK_MIDI, false)) typeKind = PK_MIDI;
        else if (pipeOf(PK_VENDOR, false)) typeKind = PK_VENDOR;
        else if (vh) typeKind = PK_HID;
        else if (spk.itf >= 0 || mic.itf >= 0) typeKind = PK_SPK;
        else if (pipeOf(PK_MSC, false)) typeKind = PK_MSC;
        if (haveCdc) return;
        switch (typeKind)
        {
        case PK_MIDI: note("type a w s e d f t g y h u j k = play the notes C .. C, z / x = octave down / up, 0 - 9 = program"); break;
        case PK_VENDOR: case PK_HID: note("type a line: it is sent to the device"); break;
        case PK_SPK: note("type p = test tone on / off, + / - = volume, m = mute"); break;
        case PK_MSC: note("type l = list the files again, e = eject"); break;
        }
    }
    void pcType(uint8_t b)
    {
        if (hs != H_RUN) return;
        switch (typeKind)
        {
        case PK_MIDI: midiKey(b); break;
        case PK_VENDOR: case PK_HID: vendorKey(b); break;
        case PK_SPK: soundKey(b); break;
        case PK_MSC:
            if (!mq.empty()) break;
            if (b == 'l') mscReady();
            if (b == 'e') mscDo({ 0x1B, 0, 0, 0, 2, 0 }, false, 0, [this](int st, const std::vector<uint8_t>&) { note(st ? "drive: refuses to be ejected" : "drive: ejected"); });
            break;
        }
    }
    void pcClear()                                   // device gone
    {
        mq.clear(); mst = 0; mdata.clear(); sec.clear(); mscItf = -1; mscRetry = mscBegin = 0; mscNotReady = 0;
        sysex.clear(); noteOffs.clear(); typedLine.clear(); typeKind = -1;
        if (wav) { wavHead(); fclose(wav); wav = nullptr; }
        spk = Stream(); mic = Stream(); fuId = 0;
        playing = true; muted = false;
        micN = micPeak = micCross = micTold = 0;
    }
    void pcSlice(int64_t now)
    {
        if (mscBegin && now >= mscBegin) { mscBegin = 0; mscStart(); kick(); }
        if (mscRetry && now >= mscRetry && mq.empty()) { mscRetry = 0; mscReady(); }
        while (!noteOffs.empty() && now >= noteOffs.front().first) { midiSend(8, 0x80, noteOffs.front().second, 0); noteOffs.pop_front(); }
    }
