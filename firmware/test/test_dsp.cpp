// Host test for the demodulator:
//   g++ -O2 -I../src test_dsp.cpp ../src/dsp.cpp ../src/nr.cpp ../src/notch.cpp -o test_dsp
// Input as from the FPGA: the 48 kS/s channel stream, dial frequency at 0 Hz
// (CW: carrier at +700 Hz), filtered here by the same taps (filterSoft).
#include "dsp.h"
#include "config.h"
#include <cmath>
#include <cstdio>
#include <vector>
#include <complex>

static double tone_freq(const std::vector<int16_t> &a, int skip)
{
    // count zero crossings of the left channel after the AGC settled
    int n = 0, first = -1, last = -1;
    for (size_t i = 2 * skip + 2; i < a.size(); i += 2)
        if ((a[i - 2] < 0) != (a[i] < 0)) { if (first < 0) first = i / 2; last = i / 2; n++; }
    return n > 1 ? (n - 1) / 2.0 / ((last - first) / (double)AUDIO_FS) : 0;
}

static double rms(const std::vector<int16_t> &a, int skip)
{
    double s = 0; int n = 0;
    for (size_t i = 2 * skip; i < a.size(); i += 2) { s += (double)a[i] * a[i]; n++; }
    return sqrt(s / n);
}

struct Case { Mode m; float bw; double sig_off; double am_mod; double fm_dev; double expect; };

int main()
{
    const double fs = AUDIO_FS;   // the channel stream from the FPGA
    const int N = (int)fs;        // 1 s
    const int B = 64;             // block, as FPGA_CH_BLOCK
    Case cases[] = {
        {MODE_USB, 2400, 1000, 0, 0, 1000},    // carrier 1 kHz above dial -> 1 kHz tone
        {MODE_LSB, 2400, -1500, 0, 0, 1500},
        {MODE_USB, 2400, -1000, 0, 0, 0},      // opposite sideband: should be silent
        {MODE_CW,  500,  700, 0, 0, 700},      // the FPGA puts the CW carrier at +700 Hz
        {MODE_AM,  6000, 0, 0.5, 0, 800},
        {MODE_NFM, 12000, 0, 0, 3000, 600},
    };
    int fails = 0;
    for (auto &c : cases) {
        Demod d; d.begin();
        d.configure(c.m, c.bw, 700);
        d.prepare();
        std::vector<float> iq(2 * B), filt(2 * B);
        std::vector<int16_t> out, buf(2 * B);
        double ph = 0;
        // interferer 15 kHz away, 20 dB stronger: must be rejected
        double ph2 = 0;
        for (int s0 = 0; s0 + B <= N; s0 += B) {
            for (int k = 0; k < B; k++) {
                double t = (s0 + k) / fs;
                double amp = 0.01;
                if (c.am_mod) amp *= 1 + c.am_mod * sin(2 * M_PI * c.expect * t);
                double inst = c.sig_off;
                if (c.fm_dev) inst += c.fm_dev * sin(2 * M_PI * c.expect * t);
                ph += 2 * M_PI * inst / fs;
                ph2 += 2 * M_PI * 15000 / fs;
                iq[2 * k]     = amp * cos(ph) + 0.1 * cos(ph2);
                iq[2 * k + 1] = amp * sin(ph) + 0.1 * sin(ph2);
            }
            d.filterSoft(iq.data(), filt.data(), B);
            int n = d.process(filt.data(), B, buf.data(), 1.0f);
            out.insert(out.end(), buf.begin(), buf.begin() + 2 * n);
        }
        int skip = AUDIO_FS / 2;
        double f = tone_freq(out, skip), r = rms(out, skip);
        bool ok = c.expect == 0 ? true : fabs(f - c.expect) < c.expect * 0.02 && r > 1000;
        printf("%-4s off=%+7.0f expect=%5.0f Hz got=%7.1f Hz rms=%6.0f sig=%6.1f dBFS frames=%zu %s\n",
               modeName(c.m), c.sig_off, c.expect, f, r, d.signalDb(), out.size() / 2,
               ok ? "ok" : "FAIL");
        if (c.expect == 0) printf("     (opposite sideband, channel power %.1f dBFS, should be far below -40)\n", d.signalDb());
        if (c.expect == 0 && d.signalDb() > -70) { printf("     FAIL\n"); fails++; }
        fails += !ok;
    }
    printf(fails ? "FAILED: %d\n" : "ALL OK\n", fails);
    return fails != 0;
}
