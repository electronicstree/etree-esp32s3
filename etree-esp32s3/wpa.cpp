// WPA2-PSK for QEMU's open virtual access point and virtual station (GPL-2.0-or-later, see main.cpp).
//
// QEMU's esp32_wifi device only knows open networks. This file adds what a WPA2 router (or a phone that joins the
// chip's soft-AP) does: the RSN element in beacon / probe response / association request, the real 4-way handshake
// (IEEE 802.11i: PBKDF2, PRF-384, HMAC-SHA1 MIC, AES key wrap for the group key) and the CCMP header of the data
// frames. The password is really checked: a wrong one fails as on a real network.
// The data itself is NOT encrypted: on the chip the Wi-Fi MAC hardware does that (the firmware sends and gets clear
// text with an 8-byte CCMP header) and both ends of this "air" are in this program, so nobody could see it.
// Not simulated: WPA3 / PMF, WPA1 (TKIP), WPA2-Enterprise, group key renewal.
#include "wpa.h"
#include <windows.h>
#include <bcrypt.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#pragma comment(lib, "bcrypt.lib")

namespace {

enum { HDR = 24, FCS = 4, LLC = 8, CCMP_HDR = 8, CCMP_MIC = 8 };
enum { T_MGT = 0, T_DATA = 2, ST_ASSOC_REQ = 0, ST_ASSOC_RESP = 1, ST_PROBE_RESP = 5, ST_BEACON = 8, ST_DISASSOC = 10, ST_AUTH = 11, ST_DEAUTH = 12 };
enum { FC_TODS = 1, FC_FROMDS = 2, FC_PROTECTED = 0x40 };
// key information bits of an EAPOL-Key frame (version 2 = HMAC-SHA1 MIC + AES key wrap)
enum { KI_VER2 = 2, KI_PAIRWISE = 8, KI_INSTALL = 0x40, KI_ACK = 0x80, KI_MIC = 0x100, KI_SECURE = 0x200, KI_ENC = 0x1000 };
enum { KEY_FIXED = 95, EAPOL_HDR = 4 };           // EAPOL-Key: descriptor 95 bytes, then the key data
const int64_t MS = 1000000;

const uint8_t AP_MAC[6] = { 0x10, 0x01, 0x00, 0xC4, 0x0A, 0x56 };      // QEMU's first access point ("PICSimLabWifi" / --wifi-ssid)
const uint8_t RSN_AP[22] = { 0x30, 20, 1, 0, 0, 0x0F, 0xAC, 4, 1, 0, 0, 0x0F, 0xAC, 4, 1, 0, 0, 0x0F, 0xAC, 2, 0, 0 };  // CCMP, CCMP, PSK

WpaHost H;
bool g_log = false;                               // ETREE_WPALOG=1
BCRYPT_ALG_HANDLE g_hmac = nullptr, g_aes = nullptr;

bool hmacSha1(const uint8_t* key, size_t keyLen, const uint8_t* data, size_t len, uint8_t out[20])
{
    return BCryptHash(g_hmac, (PUCHAR)key, (ULONG)keyLen, (PUCHAR)data, (ULONG)len, out, 20) >= 0;
}

void randomBytes(uint8_t* p, size_t n) { BCryptGenRandom(nullptr, p, (ULONG)n, BCRYPT_USE_SYSTEM_PREFERRED_RNG); }

// AES key wrap (RFC 3394), n = multiple of 8; out = n + 8 bytes
bool aesWrap(const uint8_t kek[16], const uint8_t* in, size_t n, uint8_t* out)
{
    BCRYPT_KEY_HANDLE k = nullptr;
    if (BCryptGenerateSymmetricKey(g_aes, &k, nullptr, 0, (PUCHAR)kek, 16, 0) < 0) return false;
    uint8_t b[16];
    memset(b, 0xA6, 8);
    memcpy(out + 8, in, n);
    bool ok = true;
    uint64_t t = 1;
    for (int j = 0; j < 6; j++)
        for (size_t i = 8; i <= n; i += 8, t++)
        {
            ULONG done = 0;
            memcpy(b + 8, out + i, 8);
            if (BCryptEncrypt(k, b, 16, nullptr, nullptr, 0, b, 16, &done, 0) < 0) ok = false;
            for (int s = 0; s < 8; s++) b[7 - s] ^= (uint8_t)(t >> (8 * s));
            memcpy(out + i, b + 8, 8);
        }
    memcpy(out, b, 8);
    BCryptDestroyKey(k);
    return ok;
}

// pairwise master key: 32 bytes from the password and the network name (64 hex digits = the key itself)
bool pmkOf(const std::string& pass, const std::string& ssid, uint8_t pmk[32])
{
    if (pass.size() == 64 && pass.find_first_not_of("0123456789abcdefABCDEF") == std::string::npos)
    {
        for (int i = 0; i < 32; i++) pmk[i] = (uint8_t)strtoul(pass.substr(2 * i, 2).c_str(), nullptr, 16);
        return true;
    }
    return BCryptDeriveKeyPBKDF2(g_hmac, (PUCHAR)pass.data(), (ULONG)pass.size(), (PUCHAR)ssid.data(), (ULONG)ssid.size(), 4096, pmk, 32, 0) >= 0;
}

// pairwise transient key: KCK 0-15 (MIC), KEK 16-31 (key wrap), TK 32-47 (data, not used here)
void ptkOf(const uint8_t pmk[32], const uint8_t* aa, const uint8_t* spa, const uint8_t* anonce, const uint8_t* snonce, uint8_t ptk[60])
{
    uint8_t d[100];
    static const char label[] = "Pairwise key expansion";       // 22 characters + the 0 byte
    memcpy(d, label, 23);
    const bool a = memcmp(aa, spa, 6) < 0, n = memcmp(anonce, snonce, 32) < 0;
    memcpy(d + 23, a ? aa : spa, 6);
    memcpy(d + 29, a ? spa : aa, 6);
    memcpy(d + 35, n ? anonce : snonce, 32);
    memcpy(d + 67, n ? snonce : anonce, 32);
    for (int i = 0; i < 3; i++)
    {
        d[99] = (uint8_t)i;
        hmacSha1(pmk, 32, d, 100, ptk + 20 * i);
    }
}

// one end of a link: addresses, keys and packet numbers
struct Link
{
    std::string pass, ssid;                       // password, network name
    uint8_t aa[6], spa[6];                        // access point, station
    uint8_t pmk[32], ptk[60], anonce[32], snonce[32];
    bool pmkOk = false;
    uint64_t replay = 0;
    uint64_t pn = 0, gpn = 0;                     // packet numbers of the pairwise / group key
    uint16_t seq = 0;
};

// --- the virtual access point (the chip is the station) ---
enum ApState { AP_IDLE, AP_WAIT2, AP_WAIT4, AP_OPEN };
struct { Link l; ApState st = AP_IDLE; int tries = 0; int64_t next = 0; uint8_t gtk[16]; bool wrong = false; } A;

// --- the virtual station (the chip is the soft-AP) ---
enum StaState { STA_IDLE, STA_HANDSHAKE, STA_OPEN };
struct Held { std::vector<uint8_t> f; int signal; };
struct { Link l; StaState st = STA_IDLE; bool rsn = false, usable = false; uint8_t ie[22]; std::vector<Held> held; bool told = false; int msg1 = 0; } S;

struct Pending { std::vector<uint8_t> f; int64_t at; };
std::vector<Pending> g_queue;                     // frames made here, for the chip
int64_t g_lastSend = 0;

int typeOf(const uint8_t* f) { return (f[0] >> 2) & 3; }
int subOf(const uint8_t* f) { return f[0] >> 4; }
void put16(uint8_t* p, unsigned v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
unsigned get16(const uint8_t* p) { return (unsigned)p[0] << 8 | p[1]; }
bool isEapol(const uint8_t* f, int len) { return len >= HDR + LLC + EAPOL_HDR && f[HDR] == 0xAA && f[HDR + 6] == 0x88 && f[HDR + 7] == 0x8E; }

void dump(const char* what, const uint8_t* f, int len)
{
    if (!g_log) return;
    char s[3 * 80 + 1] = "";
    for (int i = 0; i < len && i < 80; i++) sprintf_s(s + 3 * i, 4, "%02X ", f[i]);
    H.log("wpa: %s type %d.%d flags %02X, %d bytes: %s", what, typeOf(f), subOf(f), f[1], len, s);
}

// element id of a management frame (first element at ofs); null = not there. end: behind the last whole element
uint8_t* findIe(uint8_t* f, int len, int ofs, int id, int* end)
{
    uint8_t* r = nullptr;
    int prev = -1;
    while (ofs + 2 <= len && ofs + 2 + f[ofs + 1] <= len)
    {
        if (f[ofs] == 0 && prev >= 0) break;      // a second "SSID" = padding
        prev = f[ofs];
        if (prev == id && !r) r = f + ofs;
        ofs += 2 + f[ofs + 1];
    }
    if (end) *end = ofs;
    return r;
}

void addIe(uint8_t* f, int* len, const uint8_t* ie, int n)      // before the check sum
{
    memmove(f + *len - FCS + n, f + *len - FCS, FCS);
    memcpy(f + *len - FCS, ie, n);
    *len += n;
}

void ccmpHeader(uint8_t h[8], uint64_t pn, int keyId)
{
    h[0] = (uint8_t)pn; h[1] = (uint8_t)(pn >> 8); h[2] = 0; h[3] = (uint8_t)(0x20 | keyId << 6);
    for (int i = 0; i < 4; i++) h[4 + i] = (uint8_t)(pn >> (16 + 8 * i));
}

void protect(Link& l, uint8_t* f, int* len, bool group)
{
    uint8_t h[8];
    ccmpHeader(h, group ? ++l.gpn : ++l.pn, group ? 1 : 0);
    const int body = *len - HDR - FCS;
    memmove(f + HDR + CCMP_HDR, f + HDR, body);
    memcpy(f + HDR, h, CCMP_HDR);
    memset(f + HDR + CCMP_HDR + body, 0, CCMP_MIC + FCS);
    f[1] |= FC_PROTECTED;
    *len += CCMP_HDR + CCMP_MIC;
}

// an EAPOL-Key frame of the link; toAp: the station sends it. mic: with the key check code of the link's PTK
void sendKey(Link& l, bool toAp, unsigned info, uint64_t replay, const uint8_t* nonce, const uint8_t* data, int dataLen, int64_t at)
{
    Pending p;
    const int total = HDR + LLC + EAPOL_HDR + KEY_FIXED + dataLen + FCS;
    p.f.assign(total, 0);
    uint8_t* f = p.f.data();
    f[0] = T_DATA << 2;
    f[1] = toAp ? FC_TODS : FC_FROMDS;
    memcpy(f + 4, toAp ? l.aa : l.spa, 6);
    memcpy(f + 10, toAp ? l.spa : l.aa, 6);
    memcpy(f + 16, l.aa, 6);
    const uint16_t seq = (uint16_t)(l.seq++ << 4);
    f[22] = (uint8_t)seq; f[23] = (uint8_t)(seq >> 8);
    static const uint8_t llc[LLC] = { 0xAA, 0xAA, 0x03, 0, 0, 0, 0x88, 0x8E };
    memcpy(f + HDR, llc, LLC);
    uint8_t* e = f + HDR + LLC;
    e[0] = toAp ? 1 : 2; e[1] = 3;                // 802.1X version, EAPOL-Key
    put16(e + 2, KEY_FIXED + dataLen);
    uint8_t* k = e + EAPOL_HDR;
    k[0] = 2;                                     // RSN key descriptor
    put16(k + 1, info);
    put16(k + 3, toAp ? 0 : 16);
    for (int i = 0; i < 8; i++) k[5 + i] = (uint8_t)(replay >> (56 - 8 * i));
    if (nonce) memcpy(k + 13, nonce, 32);
    if (!toAp && (info & KI_ENC)) for (int i = 0; i < 6; i++) k[61 + i] = (uint8_t)(l.gpn >> (8 * i));   // packet number of the group key
    put16(k + 93, dataLen);
    if (dataLen) memcpy(k + KEY_FIXED, data, dataLen);
    if (info & KI_MIC)
    {
        uint8_t mic[20];
        hmacSha1(l.ptk, 16, e, EAPOL_HDR + KEY_FIXED + dataLen, mic);
        memcpy(k + 77, mic, 16);
    }
    p.at = at;
    g_queue.push_back(std::move(p));
}

bool micOk(const uint8_t* ptk, const uint8_t* e, int len)
{
    std::vector<uint8_t> c(e, e + len);
    memset(&c[EAPOL_HDR + 77], 0, 16);
    uint8_t mic[20];
    return hmacSha1(ptk, 16, c.data(), c.size(), mic) && !memcmp(mic, e + EAPOL_HDR + 77, 16);
}

void sendMsg3(int64_t at)
{
    uint8_t kd[48] = {}, wrapped[56];
    memcpy(kd, RSN_AP, 22);
    static const uint8_t kde[8] = { 0xDD, 22, 0, 0x0F, 0xAC, 1, 1, 0 };          // group key, key id 1
    memcpy(kd + 22, kde, 8);
    memcpy(kd + 30, A.gtk, 16);
    kd[46] = 0xDD;                                                               // padding
    if (!aesWrap(A.l.ptk + 16, kd, 48, wrapped)) return;
    sendKey(A.l, false, KI_VER2 | KI_PAIRWISE | KI_INSTALL | KI_ACK | KI_MIC | KI_SECURE | KI_ENC, ++A.l.replay, A.l.anonce, wrapped, 56, at);
}

void sendMsg1(int64_t at) { sendKey(A.l, false, KI_VER2 | KI_PAIRWISE | KI_ACK, ++A.l.replay, A.l.anonce, nullptr, 0, at); }

void apStart(const uint8_t* station, int64_t now)
{
    memcpy(A.l.aa, AP_MAC, 6);
    memcpy(A.l.spa, station, 6);
    if (!A.l.pmkOk) A.l.pmkOk = pmkOf(A.l.pass, A.l.ssid, A.l.pmk);
    randomBytes(A.l.anonce, 32);
    randomBytes(A.gtk, 16);
    A.l.pn = A.l.gpn = 0;
    A.wrong = false;
    A.st = AP_WAIT2;
    A.tries = 1;
    A.next = now + 1000 * MS;
    sendMsg1(now + 10 * MS);
}

void apGiveUp(int64_t now)                        // no good answer 4 times: as a router, deauthentication with reason 15
{
    Pending p;
    p.f.assign(HDR + 2 + FCS, 0);
    p.f[0] = ST_DEAUTH << 4;
    memcpy(&p.f[4], A.l.spa, 6);
    memcpy(&p.f[10], A.l.aa, 6);
    memcpy(&p.f[16], A.l.aa, 6);
    p.f[HDR] = 15;                                // 4-way handshake timeout
    p.at = now;
    g_queue.push_back(std::move(p));
    A.st = AP_IDLE;
    H.forget();
}

// EAPOL-Key fields of a frame from the chip; null = not a whole one. e: start of the EAPOL frame, len: its length
const uint8_t* keyFrame(const uint8_t* f, int len, const uint8_t** e, int* elen, uint64_t* replay)
{
    const uint8_t* p = f + HDR + LLC;
    const int n = EAPOL_HDR + (int)get16(p + 2);
    if (p[1] != 3 || n < EAPOL_HDR + KEY_FIXED || HDR + LLC + n > len || p[EAPOL_HDR] != 2) return nullptr;
    *e = p;
    *elen = n;
    *replay = 0;
    for (int i = 0; i < 8; i++) *replay = *replay << 8 | p[EAPOL_HDR + 5 + i];
    return p + EAPOL_HDR;
}

void apKey(const uint8_t* f, int len, int64_t now)
{
    const uint8_t* e; int n; uint64_t replay;
    const uint8_t* k = keyFrame(f, len, &e, &n, &replay);
    if (!k || memcmp(f + 10, A.l.spa, 6)) return;
    const unsigned info = get16(k + 1);
    if (!(info & KI_MIC) || (info & KI_ACK) || replay > A.l.replay) return;
    if (A.st == AP_WAIT2 && !(info & KI_SECURE))
    {
        uint8_t ptk[60];
        ptkOf(A.l.pmk, A.l.aa, A.l.spa, A.l.anonce, k + 13, ptk);
        if (!micOk(ptk, e, n))
        {
            if (!A.wrong) H.log("Wi-Fi: \"%s\": the sketch uses a WRONG PASSWORD (not the one of WIFIPASS)", A.l.ssid.c_str());
            A.wrong = true;
            return;                               // a router sends message 1 again, then gives up (wpaTick)
        }
        memcpy(A.l.ptk, ptk, 60);
        memcpy(A.l.snonce, k + 13, 32);
        A.st = AP_WAIT4;
        A.tries = 1;
        A.next = now + 1000 * MS;
        sendMsg3(now + 2 * MS);
    }
    else if (A.st == AP_WAIT4 && (info & KI_SECURE) && micOk(A.l.ptk, e, n))
    {
        A.st = AP_OPEN;
        H.log("Wi-Fi: \"%s\": password OK, WPA2 handshake done", A.l.ssid.c_str());
    }
}

void staKey(const uint8_t* f, int len, int64_t now)
{
    const uint8_t* e; int n; uint64_t replay;
    const uint8_t* k = keyFrame(f, len, &e, &n, &replay);
    if (!k) return;
    const unsigned info = get16(k + 1);
    if (!(info & KI_ACK) || !(info & KI_PAIRWISE)) return;     // group key messages: nothing to do (no real encryption)
    if (!(info & KI_MIC))                         // message 1
    {
        memcpy(S.l.anonce, k + 13, 32);
        randomBytes(S.l.snonce, 32);
        ptkOf(S.l.pmk, S.l.aa, S.l.spa, S.l.anonce, S.l.snonce, S.l.ptk);
        sendKey(S.l, true, KI_VER2 | KI_PAIRWISE | KI_MIC, replay, S.l.snonce, S.ie, sizeof(S.ie), now + 2 * MS);
        if (++S.msg1 == 2) H.log("Wi-Fi: soft-AP \"%s\": the password of the virtual station is WRONG (WIFIPASS is not the one of WiFi.softAP)", S.l.ssid.c_str());
    }
    else if (micOk(S.l.ptk, e, n))                // message 3
    {
        sendKey(S.l, true, KI_VER2 | KI_PAIRWISE | KI_MIC | KI_SECURE, replay, nullptr, nullptr, 0, now + 2 * MS);
        if (S.st != STA_OPEN) H.log("Wi-Fi: soft-AP \"%s\": the virtual station joined with the password (WPA2)", S.l.ssid.c_str());
        S.st = STA_OPEN;
        S.msg1 = 0;
        g_lastSend = now;                         // the held frames go out after message 4 (wpaTick)
    }
}

// the chip's soft-AP: name and security from its beacon
void learnSoftAp(uint8_t* f, int len)
{
    uint8_t* name = findIe(f, len, HDR + 12, 0, nullptr);
    uint8_t* rsn = findIe(f, len, HDR + 12, 0x30, nullptr);
    uint8_t* wpa = findIe(f, len, HDR + 12, 0xDD, nullptr);
    const bool secret = (f[HDR + 10] & 0x10) != 0;
    std::string ssid = name ? std::string((const char*)name + 2, name[1]) : std::string();
    if (ssid != S.l.ssid || memcmp(S.l.aa, f + 10, 6)) { S.l.ssid = ssid; memcpy(S.l.aa, f + 10, 6); S.l.pmkOk = false; S.told = false; S.st = STA_IDLE; }
    S.rsn = secret && (rsn || wpa);
    S.usable = false;
    if (rsn && rsn[1] >= 18)
    {
        // group cipher, list of pairwise ciphers, list of key managements: CCMP and PSK must be there
        const uint8_t* p = rsn + 4; const uint8_t* end = rsn + 2 + rsn[1];
        memcpy(S.ie, RSN_AP, sizeof(S.ie));
        memcpy(S.ie + 4, p, 4);                   // the soft-AP's group cipher
        p += 4;
        bool ccmp = false, psk = false;
        int c = p[0]; p += 2;
        for (; c > 0 && p + 4 <= end; c--, p += 4) if (p[3] == 4) ccmp = true;
        if (p + 2 <= end) { c = p[0]; p += 2; for (; c > 0 && p + 4 <= end; c--, p += 4) if (p[3] == 2) psk = true; }
        const bool pmfRequired = p + 2 <= end && (p[0] & 0x40);
        S.usable = ccmp && psk && !pmfRequired;
    }
    if (S.rsn && !S.told && (S.l.pass.empty() || !S.usable))
    {
        S.told = true;
        if (S.l.pass.empty()) H.log("Wi-Fi: the sketch's soft-AP \"%s\" has a password: set WIFIPASS to the same password, or no station joins", ssid.c_str());
        else H.log("Wi-Fi: the soft-AP \"%s\" uses a security type that is not simulated (only WPA2-PSK with AES): no station joins", ssid.c_str());
    }
}

} // namespace

bool wpaInit(const WpaHost& host, const char* apPass, const char* staPass)
{
    H = host;
    g_log = getenv("ETREE_WPALOG") != nullptr;
    if (BCryptOpenAlgorithmProvider(&g_hmac, BCRYPT_SHA1_ALGORITHM, nullptr, BCRYPT_ALG_HANDLE_HMAC_FLAG) < 0
        || BCryptOpenAlgorithmProvider(&g_aes, BCRYPT_AES_ALGORITHM, nullptr, 0) < 0
        || BCryptSetProperty(g_aes, BCRYPT_CHAINING_MODE, (PUCHAR)BCRYPT_CHAIN_MODE_ECB, sizeof(BCRYPT_CHAIN_MODE_ECB), 0) < 0)
        return false;
    A.l.pass = apPass;
    S.l.pass = staPass;
    return true;
}

void wpaReset()
{
    A.st = AP_IDLE;
    S.st = STA_IDLE;
    S.rsn = S.usable = S.told = false;
    S.msg1 = 0;
    S.l.ssid.clear();
    S.held.clear();
    g_queue.clear();
}

bool wpaFromChip(uint8_t* f, uint32_t* length, int64_t now)
{
    const int len = (int)*length;
    if (!g_hmac || len < HDR) return true;
    const int type = typeOf(f), sub = subOf(f);
    if (type == T_MGT)
    {
        if (sub == ST_BEACON) learnSoftAp(f, len);
        else dump("chip sends", f, len);
        if (!memcmp(f + 4, AP_MAC, 6) && (sub == ST_AUTH || sub == ST_DEAUTH || sub == ST_DISASSOC)) A.st = AP_IDLE;
        if (S.st != STA_IDLE && (sub == ST_DEAUTH || sub == ST_DISASSOC) && !memcmp(f + 10, S.l.aa, 6)) { S.st = STA_IDLE; S.held.clear(); }
        if (sub == ST_ASSOC_RESP && S.rsn && !memcmp(f + 10, S.l.aa, 6) && len >= HDR + 4 && !f[HDR + 2] && !f[HDR + 3]) S.st = STA_HANDSHAKE;
        return true;
    }
    if (type != T_DATA) return true;
    dump("chip sends", f, len);
    const bool toAp = (f[1] & 3) == FC_TODS && !memcmp(f + 4, AP_MAC, 6) && !A.l.pass.empty();
    const bool toSta = (f[1] & 3) == FC_FROMDS && S.rsn && !memcmp(f + 10, S.l.aa, 6);
    if (!toAp && !toSta) return true;
    if (sub & 4) return true;                     // null function: no data
    if (f[1] & FC_PROTECTED)
    {
        if ((toAp ? A.st != AP_OPEN && A.st != AP_WAIT4 : S.st != STA_OPEN) || len < HDR + CCMP_HDR) return false;
        // clear text behind the CCMP header: take the header out
        memmove(f + HDR, f + HDR + CCMP_HDR, len - HDR - CCMP_HDR);
        memset(f + len - CCMP_HDR, 0, CCMP_HDR);
        *length = (uint32_t)(len - CCMP_HDR);
        f[1] &= ~FC_PROTECTED;
    }
    else if (!isEapol(f, len)) return false;      // clear data in a network with a password: thrown away
    if (isEapol(f, (int)*length))
    {
        if (toAp) apKey(f, (int)*length, now); else staKey(f, (int)*length, now);
        return false;
    }
    return true;
}

bool wpaToChip(uint8_t* f, int* length, int64_t now)
{
    if (!g_hmac || *length < HDR + FCS) return true;
    const int type = typeOf(f), sub = subOf(f);
    if (type == T_MGT)
    {
        if (!A.l.pass.empty() && !memcmp(f + 10, AP_MAC, 6))
        {
            if (sub == ST_BEACON || sub == ST_PROBE_RESP)
            {
                int end = 0;
                uint8_t* name = findIe(f, *length - FCS, HDR + 12, 0, &end);
                if (name && A.l.ssid.empty()) A.l.ssid.assign((const char*)name + 2, name[1]);
                f[HDR + 10] |= 0x10;              // capability "privacy"
                addIe(f, length, RSN_AP, sizeof(RSN_AP));
            }
            else if (sub == ST_ASSOC_RESP) { f[HDR] |= 0x10; apStart(f + 4, now); }
        }
        if (sub == ST_ASSOC_REQ && S.rsn && !memcmp(f + 4, S.l.aa, 6))
        {
            if (S.l.pass.empty() || !S.usable) return false;
            memcpy(S.l.spa, f + 10, 6);
            if (!S.l.pmkOk) S.l.pmkOk = pmkOf(S.l.pass, S.l.ssid, S.l.pmk);
            S.l.pn = 0;
            S.msg1 = 0;
            f[HDR] |= 0x10;
            addIe(f, length, S.ie, sizeof(S.ie));
        }
        dump("to the chip", f, *length);
        return true;
    }
    if (type == T_DATA)
    {
        if (!A.l.pass.empty() && !memcmp(f + 10, AP_MAC, 6) && !(f[1] & FC_TODS))
        {
            if (A.st != AP_OPEN) return false;
            protect(A.l, f, length, (f[4] & 1) != 0);
        }
        else if (S.rsn && (S.st != STA_IDLE || !memcmp(f + 4, S.l.aa, 6)))
        {
            if (S.st != STA_OPEN || !S.held.empty())
            {
                if (S.held.size() < 16) S.held.push_back({ std::vector<uint8_t>(f, f + *length), -30 });
                return false;
            }
            protect(S.l, f, length, false);
        }
        dump("to the chip", f, *length);
    }
    return true;
}

void wpaTick(int64_t now)
{
    if (!g_queue.empty() && now >= g_queue.front().at)
    {
        Pending p = std::move(g_queue.front());
        g_queue.erase(g_queue.begin());
        dump("handshake to the chip", p.f.data(), (int)p.f.size());
        H.toChip(p.f.data(), (int)p.f.size(), -25);
        g_lastSend = now;
    }
    else if (S.st == STA_OPEN && g_queue.empty() && !S.held.empty() && now - g_lastSend > 20 * MS)
    {
        std::vector<uint8_t> b = std::move(S.held.front().f);
        const int signal = S.held.front().signal;
        S.held.erase(S.held.begin());
        int len = (int)b.size();
        b.resize(b.size() + WPA_ROOM);
        protect(S.l, b.data(), &len, false);
        dump("held frame to the chip", b.data(), len);
        H.toChip(b.data(), len, signal);
        g_lastSend = now;
    }
    if ((A.st == AP_WAIT2 || A.st == AP_WAIT4) && now >= A.next)
    {
        if (++A.tries > 4) { apGiveUp(now); return; }
        A.next = now + 1000 * MS;
        if (A.st == AP_WAIT2) sendMsg1(now); else sendMsg3(now);
    }
}
