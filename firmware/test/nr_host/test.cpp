// Host test for the noise reduction and the impulse blanker (src/nr.*).
//   make -C firmware/test/nr_host   -> numbers on stdout, WAV files in out/
#include "nr.h"
#include "notch.h"
#include "dsp.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <random>
#include <vector>
#include <complex>

static const double FS = 48000;
typedef std::complex<double> cd;

static void wav(const char *name, const std::vector<float> &x, float gain)
{
    FILE *f = fopen(name, "wb");
    int n = x.size(), bytes = n * 2;
    auto w32 = [&](uint32_t v) { fwrite(&v, 4, 1, f); };
    auto w16 = [&](uint16_t v) { fwrite(&v, 2, 1, f); };
    fwrite("RIFF", 1, 4, f); w32(36 + bytes); fwrite("WAVEfmt ", 1, 8, f);
    w32(16); w16(1); w16(1); w32(48000); w32(96000); w16(2); w16(16);
    fwrite("data", 1, 4, f); w32(bytes);
    for (float v : x) { float s = v * gain * 32767; s = s > 32767 ? 32767 : s < -32767 ? -32767 : s; w16((int16_t)s); }
    fclose(f);
}

// windowed-sinc band-pass, real
static std::vector<double> bandpass(double lo, double hi, int taps)
{
    std::vector<double> h(taps);
    int m = taps / 2;
    for (int i = 0; i < taps; i++) {
        double t = i - m, w = 0.42 - 0.5 * cos(2 * M_PI * i / (taps - 1)) + 0.08 * cos(4 * M_PI * i / (taps - 1));
        auto sinc = [&](double fc) { return t == 0 ? 2 * fc / FS : sin(2 * M_PI * fc / FS * t) / (M_PI * t); };
        h[i] = (sinc(hi) - sinc(lo)) * w;
    }
    return h;
}
static std::vector<float> filt(const std::vector<float> &x, const std::vector<double> &h)
{
    std::vector<float> y(x.size());
    for (size_t n = 0; n < x.size(); n++) {
        double s = 0;
        for (size_t k = 0; k < h.size() && k <= n; k++) s += h[k] * x[n - k];
        y[n] = s;
    }
    return y;
}

// speech-like test signal: voiced syllables (harmonics of a gliding f0, three formants),
// 150-350 ms long with 80-300 ms pauses, band 300-2800 Hz
static std::vector<float> speech(int n, std::mt19937 &rng, std::vector<char> &active)
{
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<float> x(n, 0.0f);
    active.assign(n, 0);
    int pos = 4800;
    double ph[40] = {};
    while (pos < n) {
        int len = (int)((0.15 + 0.2 * u(rng)) * FS), gap = (int)((0.08 + 0.22 * u(rng)) * FS);
        double f0a = 110 + 90 * u(rng), f0b = f0a * (0.8 + 0.4 * u(rng));
        double F1 = 400 + 500 * u(rng), F2 = 1000 + 1200 * u(rng), F3 = 2400 + 400 * u(rng);
        for (int i = 0; i < len && pos + i < n; i++) {
            double t = (double)i / len, f0 = f0a + (f0b - f0a) * t;
            double env = sin(M_PI * t);
            env = pow(env, 0.6);
            double s = 0;
            for (int h = 1; h < 40; h++) {
                double f = h * f0;
                if (f > 3200) break;
                ph[h] += 2 * M_PI * f / FS;
                auto pk = [&](double F, double bw) { return 1.0 / (1 + pow((f - F) / bw, 2)); };
                double a = pk(F1, 120) + 0.6 * pk(F2, 180) + 0.3 * pk(F3, 250) + 0.02;
                s += a * sin(ph[h]);
            }
            x[pos + i] = 0.1 * env * s;
            active[pos + i] = env > 0.3;
        }
        pos += len + gap;
    }
    return filt(x, bandpass(300, 2800, 255));
}

static double power(const std::vector<float> &x, const std::vector<char> *mask, bool want, int from, int delay)
{
    double s = 0;
    long c = 0;
    for (int i = from; i + delay < (int)x.size(); i++) {
        if (mask && (*mask)[i] != want) continue;
        s += (double)x[i + delay] * x[i + delay];
        c++;
    }
    return c ? s / c : 0;
}

static void testNr()
{
    printf("== spectral NR (speech-like signal in SSB-band noise, 20 s)\n");
    printf("   in SNR | level | noise in pauses | speech SNR out (vs clean)\n");
    const int n = 20 * 48000;
    for (double snr_db : {0.0, 6.0, 12.0}) {
        std::mt19937 rng(7);
        std::vector<char> act;
        std::vector<float> clean = speech(n, rng, act);
        std::normal_distribution<float> g(0, 1);
        std::vector<float> wn(n);
        for (auto &v : wn) v = g(rng);
        std::vector<float> noise = filt(wn, bandpass(200, 2900, 255));
        double ps = power(clean, &act, true, 0, 0), pn = power(noise, nullptr, true, 0, 0);
        double k = sqrt(ps / pn / pow(10, snr_db / 10));
        std::vector<float> in(n);
        for (int i = 0; i < n; i++) in[i] = clean[i] + k * noise[i];
        if (snr_db == 6.0) wav("nr_in.wav", in, 2.0f);
        for (int lvl = 0; lvl <= 3; lvl++) {
            static SpectralNR nr;
            nr.begin();
            nr.setLevel(lvl);
            nr.setBandHz(3000);
            std::vector<float> out = in;
            for (int i = 0; i + 64 <= n; i += 64) nr.process(&out[i], 64);
            int d = lvl ? SpectralNR::DELAY : 0;
            // noise attenuation in pauses (after 2 s of settling)
            std::vector<float> nin(n), err(n);
            double pin = 0, pout = 0, es = 0, ss = 0;
            long c = 0, c2 = 0;
            for (int i = 96000; i + d < n; i++) {
                if (!act[i]) { pin += (double)in[i] * in[i]; pout += (double)out[i + d] * out[i + d]; c++; }
                else { double e = out[i + d] - clean[i]; es += e * e; ss += (double)clean[i] * clean[i]; c2++; }
            }
            printf("   %5.0f dB |   %d   |   %+6.1f dB      |  %5.1f dB\n", snr_db, lvl, 10 * log10(pout / pin),
                   10 * log10(ss / es));
            if (snr_db == 6.0 && lvl) {
                char nm[32];
                sprintf(nm, "nr_out%d.wav", lvl);
                wav(nm, out, 2.0f);
            }
        }
    }
}

static void testNb()
{
    printf("== impulse blanker (complex 48 kS/s: noise + strong SSB-like station + carrier)\n");
    const int n = 10 * 48000;
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0, 1);
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<char> act;
    std::vector<float> sp = speech(n, rng, act);
    std::vector<cd> clean(n), imp(n, 0.0);
    double nrms = 1e-4;
    for (int i = 0; i < n; i++) {
        // station 40 dB over the noise, 6 kHz up (as a real SSB signal shifted), carrier at -3 kHz
        cd st = (double)sp[i] * 0.3 * std::polar(1.0, 2 * M_PI * 6000 * i / FS) * (1.0 / 0.05);
        cd car = 0.003 * std::polar(1.0, -2 * M_PI * 3000 * i / FS);
        clean[i] = cd(g(rng), g(rng)) * nrms + st * 0.02 + car;
    }
    // impulses: 100 per second, 60 dB over the noise, CIC-like 5-sample shape
    int nimp = 0;
    for (int i = 2000; i < n - 10; i += 300 + (int)(u(rng) * 300)) {
        cd a = std::polar(nrms * 1000 * (0.3 + u(rng)), 2 * M_PI * u(rng));
        static const double shp[5] = {0.2, 0.7, 1, 0.7, 0.2};
        for (int k = 0; k < 5; k++) imp[i + k] += a * shp[k];
        nimp++;
    }
    double pclean = 0;
    for (auto &v : clean) pclean += std::norm(v);
    printf("   station %.1f dB over noise, %d impulses 60 dB over noise\n",
           10 * log10(pclean / n / (2 * nrms * nrms)), nimp);
    printf("   level | impulses in | error vs clean | clean-only error | false blanks/s\n");
    for (int lvl = 0; lvl <= 3; lvl++) {
        double eimp = 0, eclean = 0;
        uint32_t fb = 0;
        for (int pass = 0; pass < 2; pass++) {
            static ImpulseBlanker nb;
            nb.setLevel(0);
            nb.setLevel(lvl);
            std::vector<float> buf(2 * n);
            for (int i = 0; i < n; i++) {
                cd v = clean[i] + (pass == 0 ? imp[i] : 0.0);
                buf[2 * i] = v.real();
                buf[2 * i + 1] = v.imag();
            }
            for (int i = 0; i + 64 <= n; i += 64) nb.process(&buf[2 * i], 64);
            int d = lvl ? ImpulseBlanker::DELAY : 0;
            double e = 0;
            for (int i = 48000; i + d < n; i++) e += std::norm(cd(buf[2 * (i + d)], buf[2 * (i + d) + 1]) - clean[i]);
            e /= (n - 48000);
            if (pass == 0) { eimp = e; printf("     (pass with impulses: %u repaired, %u cut)\n", nb.blanked(), nb.aborts()); }
            else { eclean = e; fb = nb.blanked(); }
        }
        printf("     %d   |     yes     |  %+6.1f dBc    |   %+6.1f dBc      |  %.0f\n", lvl,
               10 * log10(eimp / (pclean / n)), lvl ? 10 * log10(eclean / (pclean / n) + 1e-30) : -999.0,
               fb / 10.0);
    }
}


// residual of a tone in y over [from, to): least-squares fit of a sinusoid at f
static double toneDb(const std::vector<float> &y, double f, int from, int to)
{
    // short pieces (50 ms) so a slowly drifting tone stays coherent
    double tot = 0;
    int L = 2400, cnt = 0;
    for (int a = from; a + L <= to; a += L) {
        cd acc = 0;
        for (int i = a; i < a + L; i++) acc += (double)y[i] * std::polar(1.0, -2 * M_PI * f * i / FS);
        tot += std::norm(acc * (2.0 / L)) / 2;
        cnt++;
    }
    return 10 * log10(tot / cnt + 1e-30);
}

static void testNotch()
{
    printf("== auto notch (20 s)\n");
    std::mt19937 rng(7);
    std::normal_distribution<float> g(0, 1);
    const int n = 20 * FS;
    std::vector<char> act;
    std::vector<float> sp = speech(n, rng, act);
    std::vector<double> bp = bandpass(300, 2700, 255);
    std::vector<float> nz(n);
    for (auto &v : nz) v = g(rng);
    nz = filt(nz, bp);
    double sp_rms = sqrt(power(sp, nullptr, true, 0, 0));
    // scenario 1: speech + noise only: the notch must stay idle
    {
        std::vector<float> x(n), y;
        for (int i = 0; i < n; i++) x[i] = sp[i] + nz[i] * 0.1f * sp_rms;
        y = x;
        AutoNotch an; an.begin(); an.setEnabled(true); an.setBandHz(2900);
        int on_samples = 0;
        for (int i = 0; i < n; i += 64) { an.process(&y[i], 64); on_samples += an.active() ? 64 : 0; }
        double d = 0, e = 0;
        for (int i = 0; i < n; i++) { d += (y[i] - x[i]) * (y[i] - x[i]); e += x[i] * x[i]; }
        printf("   speech only: notch active %.2f s of 20, change %.1f dB\n", on_samples / FS, 10 * log10(d / e + 1e-30));
    }
    // scenario 2: speech + two tones (one steady, one drifting 3 Hz/s), start at 2 s / 6 s
    {
        std::vector<float> x(n), y;
        std::vector<double> P1(n), P2(n);
        double ph1 = 0, ph2 = 0;
        for (int i = 0; i < n; i++) {
            double t = i / FS;
            double f2 = 1700 + 3 * t;
            ph1 += 2 * M_PI * 840.0 / FS;
            ph2 += 2 * M_PI * f2 / FS;
            P1[i] = ph1; P2[i] = ph2;
            x[i] = sp[i] + nz[i] * 0.1f * sp_rms + (t > 2 ? 1.0 : 0) * sp_rms * sin(ph1) + (t > 6 ? 0.5 : 0) * sp_rms * sin(ph2);
        }
        y = x;
        AutoNotch an; an.begin(); an.setEnabled(true); an.setBandHz(2900);
        double t_on1 = -1, t_on2 = -1;
        for (int i = 0; i < n; i += 64) {
            an.process(&y[i], 64);
            static int prev = 0;
            if (getenv("NDBG") && i % 24000 == 0 && i > 0) { printf("     t=%.1f f: %.1f %.1f %.1f  (drift tone %.1f)\n", i / FS, an.freq(0), an.freq(1), an.freq(2), 1700 + 3 * i / FS); if (getenv("NDBG")[0] == '2') an.dump(); }
            if (getenv("NDBG") && an.active() != prev) {
                printf("     t=%.2f active %d:", i / FS, an.active());
                for (int k = 0; k < 3; k++) printf(" %.1f", an.freq(k));
                printf("\n");
                prev = an.active();
            }
            if (an.active() >= 1 && t_on1 < 0) t_on1 = i / FS;
            if (an.active() >= 2 && t_on2 < 0) t_on2 = i / FS;
        }
        int a = 10 * FS, b = 20 * FS;
        // tone residual: measured on (output - tone-free input), so speech at the same
        // frequency does not count
        std::vector<float> ey(n), ex(n);
        for (int i = 0; i < n; i++) {
            float ref = sp[i] + nz[i] * 0.1f * sp_rms;
            ey[i] = y[i] - ref;
            ex[i] = x[i] - ref;
        }
        // drifting tone: measure in 1 s pieces at its frequency
        double r2in = 0, r2out = 0;
        for (int s = 10; s < 20; s++) {
            double f = 1700 + 3 * (s + 0.5);
            r2in += pow(10, toneDb(ex, f, s * FS, (s + 1) * FS) / 10);
            r2out += pow(10, toneDb(ey, f, s * FS, (s + 1) * FS) / 10);
        }
        // coherent over 10 s with the known phase: speech does not count
        auto coh = [&](const std::vector<float> &v, const std::vector<double> &P) {
            cd acc = 0;
            for (int i = a; i < b; i++) acc += (double)v[i] * std::polar(1.0, -P[i]);
            return std::norm(acc);
        };
        printf("   coherent tone residual: 840 Hz %.1f dB, drifting %.1f dB\n", 10 * log10(coh(ey, P1) / coh(ex, P1)),
               10 * log10(coh(ey, P2) / coh(ex, P2)));
        printf("   tones: notch 1 on at %.2f s (tone at 2 s), notch 2 at %.2f s (tone at 6 s)\n", t_on1, t_on2);
        printf("   840 Hz steady: %.1f dB, 1700 Hz +3 Hz/s: %.1f dB\n",
               toneDb(ey, 840, a, b) - toneDb(ex, 840, a, b), 10 * log10(r2out / r2in));
        // speech kept: error vs the tone-free input over 10..20 s
        double d = 0, e = 0;
        for (int i = a; i < b; i++) {
            double ref = sp[i] + nz[i] * 0.1f * sp_rms;
            d += (y[i] - ref) * (y[i] - ref); e += ref * ref;
        }
        printf("   output vs tone-free input: %.1f dB (residual tones + notch distortion)\n", 10 * log10(d / e));
        wav("notch_in.wav", x, 0.3f / sp_rms);
        wav("notch_out.wav", y, 0.3f / sp_rms);
        for (int i = 0; i < AutoNotch::MAX_NOTCH; i++) printf("   notch %d: %.1f Hz\n", i, an.freq(i));
    }
}

static void testSquelch()
{
    printf("== squelch\n");
    std::mt19937 rng(3);
    std::normal_distribution<float> g(0, 1);
    const int n = 3 * FS;
    std::vector<int16_t> out(2 * 64), rec(64);
    // NFM: metric vs channel SNR (12 kHz)
    printf("   NFM 12 kHz: SNR -> noise metric dB\n   ");
    for (float snr : {-100.f, 0.f, 3.f, 6.f, 8.f, 10.f, 12.f, 15.f, 20.f}) {
        Demod d; d.begin(); d.configure(MODE_NFM, 12000, 700); d.setSquelch(0);
        std::vector<float> iq(2 * n);
        float sig = 0.01f, sigma = sig / sqrtf(powf(10, snr / 10)) * sqrtf(48.0f / 12.0f) / sqrtf(2.f);
        double ph = 0, acc = 0; int cnt = 0;
        for (int i = 0; i < n; i++) {
            ph += 2 * M_PI * 3000 / FS * sin(2 * M_PI * 1000 * i / FS);
            float a = snr < -50 ? 0 : sig;
            iq[2 * i] = a * cos(ph) + sigma * g(rng);
            iq[2 * i + 1] = a * sin(ph) + sigma * g(rng);
            if (snr < -50) { iq[2 * i] = 0.003f * g(rng); iq[2 * i + 1] = 0.003f * g(rng); }
        }
        for (int i = 0; i < n; i += 64) {
            { float f[128]; d.filterSoft(&iq[2 * i], f, 64); d.process(f, 64, out.data(), 1, rec.data()); }
            if (i > FS) { acc += d.squelchMetric(); cnt++; }
        }
        printf(" %s%.0f:%.1f", snr < -50 ? "noise" : "", snr < -50 ? 0 : snr, acc / cnt);
    }
    printf("\n");
    // SSB: noise, then speech at 3 SNRs; open fraction in speech / in noise
    printf("   USB 2.4 kHz, level: open in noise-only | open while speech active (SNR 0 / 6 / 15 dB)\n");
    std::vector<char> act;
    const int m = 16 * FS;
    std::vector<float> sp = speech(m, rng, act);
    double sp_rms = sqrt(power(sp, nullptr, true, 0, 0));
    for (int lv = 1; lv <= 3; lv++) {
        printf("   %d:", lv);
        for (float snr : {0.f, 6.f, 15.f}) {
            Demod d; d.begin(); d.configure(MODE_USB, 2400, 700); d.setSquelch(lv);
            // speech as USB: analytic signal of the audio, via a Hilbert FIR
            static std::vector<float> hil;
            if (hil.empty()) {
                hil.assign(255, 0);
                for (int k = 0; k < 255; k++) { int t = k - 127; if (t % 2) hil[k] = 2 / (M_PI * t) * (0.54 + 0.46 * cos(M_PI * t / 128)); }
            }
            std::vector<float> iq(2 * m);
            float sigma = 0.001f;
            // noise power in 2.4 kHz: 2 sigma^2 * 2.4/48; speech scaled to snr above it
            float k = sqrtf(2 * sigma * sigma * 2400 / 48000 * powf(10, snr / 10)) / sp_rms;
            for (int i = 0; i < m; i++) {
                bool on = i >= 4 * FS;
                float re = on ? sp[i - 127 > 0 ? i - 127 : 0] * k : 0;
                iq[2 * i] = re + sigma * g(rng);
                iq[2 * i + 1] = sigma * g(rng);
            }
            // Hilbert part (Q = H{speech}) separately
            for (int i = 4 * FS; i < m; i++) {
                double q = 0;
                for (int j = 0; j < 255; j++) if (i - j >= 4 * FS) q += hil[j] * sp[i - j] * k;
                iq[2 * i + 1] += q;
            }
            int open_noise = 0, nn = 0, open_sp = 0, ns = 0;
            for (int i = 0; i < m; i += 64) {
                { float f[128]; d.filterSoft(&iq[2 * i], f, 64); d.process(f, 64, out.data(), 1, rec.data()); }
                if (i > FS && i < 4 * FS) { open_noise += d.squelchOpen(); nn++; }
                if (i > 4 * FS + 200 && act[i - 127 > 0 ? i - 127 : 0]) { open_sp += d.squelchOpen(); ns++; }
            }
            if (snr == 0) printf(" noise %.0f%% |", 100.0 * open_noise / nn);
            printf(" %.0f%%", 100.0 * open_sp / ns);
        }
        printf("\n");
    }
}

// SAM vs AM: carrier offset pull-in, distortion under selective fading (carrier fades
// 20 dB, sidebands stay), noise only must not lock.
static void testSam()
{
    printf("SAM\n");
    struct C { double off, fade_db, snr_db; };
    C cs[] = {{0, 0, 40}, {150, 0, 40}, {-600, 0, 40}, {900, 0, 40}, {50, 20, 40}, {50, 20, 15}, {0, 0, -99}};
    std::mt19937 rng(7);
    std::normal_distribution<double> nd(0, 1);
    for (auto &c : cs) {
        for (Mode m : {MODE_AM, MODE_SAM}) {
            Demod d; d.begin(); d.configure(m, 6000, 700); d.setAgc(AGC_MED, 70);
            const int N = (int)FS * 3, B = 64;
            std::vector<float> iq(2 * B), y;
            std::vector<int16_t> out(2 * B), rec(B);
            double ph = 0, nsd = 0.01 * pow(10, -c.snr_db / 20) / sqrt(2.0) * sqrt(FS / 6000);
            int lock_at = -1;
            for (int s0 = 0; s0 < N; s0 += B) {
                for (int k = 0; k < B; k++) {
                    double t = (s0 + k) / FS;
                    ph += 2 * M_PI * c.off / FS;
                    // carrier gain: fades by fade_db with a 0.7 Hz cycle
                    double cg = c.fade_db ? pow(10, -c.fade_db / 20 * 0.5 * (1 - cos(2 * M_PI * 0.7 * t))) : 1;
                    double car = c.snr_db < -90 ? 0 : 0.01;
                    cd z = car * (cg + 0.8 * sin(2 * M_PI * 1000 * t)) * std::polar(1.0, ph);
                    iq[2 * k] = z.real() + nsd * nd(rng);
                    iq[2 * k + 1] = z.imag() + nsd * nd(rng);
                }
                { float f[128]; d.filterSoft(iq.data(), f, B); d.process(f, B, out.data(), 1.0f, rec.data()); }
                for (int k = 0; k < B; k++) y.push_back(rec[k] / 32768.0f);
                if (lock_at < 0 && d.samLocked()) lock_at = s0;
            }
            // tone vs everything else over the last 2 s
            int from = (int)FS, to = N;
            double tot = 0;
            for (int i = from; i < to; i++) tot += (double)y[i] * y[i];
            tot /= (to - from);
            double tone = pow(10, toneDb(y, 1000, from, to) / 10);
            double dist = 10 * log10(fmax(tot - tone, 1e-12) / fmax(tone, 1e-12));
            printf("  %-3s off %+5.0f fade %2.0f snr %3.0f: residual %6.1f dB", modeName(m), c.off, c.fade_db, c.snr_db, dist);
            if (m == MODE_SAM)
                printf("  lock %s at %4.0f ms, offset %+6.1f Hz", d.samLocked() ? "yes" : "NO ", lock_at < 0 ? -1 : lock_at * 1000 / FS, d.samOffsetHz());
            printf("\n");
        }
    }
}

// The FPGA filters the raw stream; the blanker's repairs reach the demodulator as
// filter(cleaned - raw) added one block later (radio.cpp). Must equal filtering the
// cleaned stream, and the correction filter must stay idle away from impulses.
static void testNbCorrection()
{
    printf("== blanker correction of the FPGA-filtered stream\n");
    const int n = 5 * 48000, B = 64;
    std::mt19937 rng(5);
    std::normal_distribution<float> g(0, 1);
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<float> raw(2 * n);
    for (int i = 0; i < n; i++) {
        cd v = cd(g(rng), g(rng)) * 1e-4 + 0.003 * std::polar(1.0, 2 * M_PI * 1200 * i / FS);
        raw[2 * i] = v.real(); raw[2 * i + 1] = v.imag();
    }
    for (int i = 2000; i < n - 10; i += 2000 + (int)(u(rng) * 2000)) {   // ~16 impulses/s
        cd a = std::polar(0.1 * (0.3 + u(rng)), 2 * M_PI * u(rng));
        static const double shp[5] = {0.2, 0.7, 1, 0.7, 0.2};
        for (int k = 0; k < 5; k++) { raw[2 * (i + k)] += (a * shp[k]).real(); raw[2 * (i + k) + 1] += (a * shp[k]).imag(); }
    }
    for (Mode m : {MODE_USB, MODE_AM}) {
        Demod fpga, ref, corr;   // the FPGA's filter, reference, correction
        for (Demod *d : {&fpga, &ref, &corr}) { d->begin(); d->configure(m, m == MODE_AM ? 6000 : 2400, 700); }
        ImpulseBlanker nb; nb.setLevel(2);
        std::vector<float> rp(2 * B, 0), fp(2 * B, 0);
        double emax = 0, pref = 0; long busy = 0, total = 0;
        for (int i = 0; i + B <= n; i += B) {
            float blk[2 * B], f[2 * B], c[2 * B], yr[2 * B], yb[2 * B];
            memcpy(blk, &raw[2 * i], sizeof(blk));
            fpga.filterSoft(blk, f, B);                 // what the FPGA sends
            float rawc[2 * B]; memcpy(rawc, blk, sizeof(rawc));
            nb.process(blk, B);                         // cleaned, one block late
            for (int k = 0; k < 2 * B; k++) c[k] = blk[k] - rp[k];
            corr.filterSoft(c, c, B);
            for (int k = 0; k < 2 * B; k++) yb[k] = fp[k] + c[k];
            for (int k = 0; k < B; k++) busy += (c[2 * k] != 0 || c[2 * k + 1] != 0);
            total += B;
            memcpy(rp.data(), rawc, sizeof(rawc));
            memcpy(fp.data(), f, sizeof(f));
            ref.filterSoft(blk, yr, B);                 // filter of the cleaned stream
            if (i >= 48000)
                for (int k = 0; k < 2 * B; k++) { emax = std::max(emax, (double)fabsf(yb[k] - yr[k])); pref += yr[k] * yr[k]; }
        }
        double rms = sqrt(pref / (2.0 * (n - 48000)));
        printf("   %-3s %u repaired: max error %.1f dB below rms, correction FIR busy %.1f %% of samples\n",
               modeName(m), nb.blanked(), 20 * log10(rms / (emax + 1e-30)), 100.0 * busy / total);
    }
}

int main(int argc, char **argv)
{
    if (argc > 1 && argv[1][0] == 's') { testSquelch(); return 0; }
    if (argc > 1 && argv[1][0] == 'a') { testSam(); return 0; }
    if (argc > 1 && argv[1][0] == 'c') { testNbCorrection(); return 0; }
    testNotch();
    if (argc > 1) return 0;
    testSquelch();
    testNr();
    testNb();
    testNbCorrection();
    return 0;
}
