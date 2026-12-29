// Host test for the RDS decoder: a synthetic RDS stream (groups 0A, 2A, 4A with real
// check words, differential coding, biphase) as the FPGA delivers it: complex, 48 kS/s,
// with a carrier offset, a bit-rate error, noise and a strong tone where the stereo
// difference signal would be. make -> out/rdstest
#include "rds.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <random>
#include <vector>

static uint16_t rem26(uint32_t v)
{
    for (int i = 25; i >= 10; i--)
        if (v >> i & 1) v ^= 0x5B9u << (i - 10);
    return v;
}

static const uint16_t OFS[5] = {0x0FC, 0x198, 0x168, 0x350, 0x1B4};
static const uint16_t PI_CODE = 0x7F12;
static const char *PS = "PHEME FM";
static const char *RT = "Radiotext from the host test\r";

static void addGroup(std::vector<int> &bits, uint16_t b, uint16_t c, uint16_t d)
{
    uint16_t blk[4] = {PI_CODE, b, c, d};
    for (int i = 0; i < 4; i++) {
        uint32_t w = (uint32_t)blk[i] << 10;
        w |= rem26(w) ^ OFS[i == 3 ? 4 : i];
        for (int k = 25; k >= 0; k--) bits.push_back(w >> k & 1);
    }
}

static std::vector<int> makeBits(int repeats)
{
    std::vector<int> bits;
    const uint16_t pty = 10 << 5;
    // CT: 2026-12-29 12:34 UTC (MJD 61403)
    const uint32_t mjd = 61403;
    for (int r = 0; r < repeats; r++) {
        for (int s = 0; s < 4; s++)
            addGroup(bits, 0x0000 | pty | s, 0xE0CD, (uint8_t)PS[2 * s] << 8 | (uint8_t)PS[2 * s + 1]);
        int len = strlen(RT);
        for (int a = 0; a < (len + 3) / 4; a++) {
            char ch[4];
            for (int k = 0; k < 4; k++) ch[k] = 4 * a + k < len ? RT[4 * a + k] : ' ';
            addGroup(bits, 0x2000 | pty | a, (uint8_t)ch[0] << 8 | (uint8_t)ch[1], (uint8_t)ch[2] << 8 | (uint8_t)ch[3]);
        }
        addGroup(bits, 0x4000 | pty | (mjd >> 15), (mjd & 0x7FFF) << 1 | (12 >> 4), (12 & 15) << 12 | 34 << 6);
    }
    return bits;
}

static int run(const char *name, float noise, float tone, float foff, double rate_err)
{
    rds::reset();
    std::vector<int> bits = makeBits(12);
    std::mt19937 rng(1);
    std::normal_distribution<float> gn(0, noise);
    const double fs = 48000, br = 1187.5 * (1 + rate_err);
    int e = 0;
    std::vector<int> enc(bits.size());
    for (size_t i = 0; i < bits.size(); i++) enc[i] = e ^= bits[i];    // differential
    size_t nsamp = (size_t)(bits.size() / br * fs);
    std::vector<float> buf(2 * 64);
    int64_t utc = 0;
    bool got_ct = false;
    double ph = 0.7;
    for (size_t n0 = 0; n0 + 64 <= nsamp; n0 += 64) {
        for (int k = 0; k < 64; k++) {
            double t = (n0 + k) / fs, bt = t * br;
            size_t bi = (size_t)bt;
            double fr = bt - bi;
            float s = (enc[bi] ? 1.0f : -1.0f) * (fr < 0.5 ? 1.0f : -1.0f);
            ph += 2 * M_PI * foff / fs;
            double pt = 2 * M_PI * -8000.0 * t;
            buf[2 * k]     = s * cos(ph) + tone * cos(pt) + gn(rng);
            buf[2 * k + 1] = s * sin(ph) + tone * sin(pt) + gn(rng);
        }
        rds::feed(buf.data(), 64);
        int64_t u;
        if (rds::takeTime(u)) { utc = u; got_ct = true; }
    }
    rds::Info in = rds::info();
    bool ok = in.synced && in.pi == PI_CODE && !strcmp(in.ps, PS) && !strcmp(in.rt, "Radiotext from the host test") &&
              in.pty == 10 && got_ct && utc == 1798547640;
    printf("%-28s sync %d PI %04X PTY %s PS '%s' RT '%s' CT %lld blocks %u ok / %u bad  %s\n", name, in.synced, in.pi,
           rds::ptyName(in.pty), in.ps, in.rt, (long long)utc, in.blocks_ok, in.blocks_bad, ok ? "ok" : "FAIL");
    return !ok;
}

int main()
{
    int fails = 0;
    fails += run("clean", 0.0f, 0.0f, 0, 0);
    fails += run("offset 6 Hz, rate +100 ppm", 0.0f, 0.0f, 6, 100e-6);
    fails += run("noise + L-R tone x10", 1.5f, 10.0f, -4, -50e-6);
    fails += run("noise, Eb/N0 ~7 dB", 2.0f, 3.0f, 3, 30e-6);
    printf(fails ? "FAILED: %d\n" : "ALL OK\n", fails);
    return fails != 0;
}
