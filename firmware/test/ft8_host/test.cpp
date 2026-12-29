// Host test of the FT8 receive chain: WAV (12 kHz real) -> analytic signal ->
// 48 kHz complex baseband (plus an optional strong image on the LSB side) ->
// ft8::Decim4 -> ft8::Decoder. Prints the decodes and compares them with the
// reference list (.txt next to the .wav, WSJT-X output).
#include "ft8_rx.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <set>
#include <algorithm>
#include <complex>
extern "C" {
#include <fft/kiss_fft.h>
}
typedef std::complex<float> cf;

static bool load_wav(const char *path, std::vector<float> &x, int &fs)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    std::vector<uint8_t> d;
    uint8_t buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) d.insert(d.end(), buf, buf + n);
    fclose(f);
    size_t p = 12;
    int bits = 16, ch = 1;
    while (p + 8 <= d.size()) {
        uint32_t len = d[p + 4] | d[p + 5] << 8 | d[p + 6] << 16 | d[p + 7] << 24;
        if (!memcmp(&d[p], "fmt ", 4)) {
            ch = d[p + 10] | d[p + 11] << 8;
            fs = d[p + 12] | d[p + 13] << 8 | d[p + 14] << 16 | d[p + 15] << 24;
            bits = d[p + 22] | d[p + 23] << 8;
        } else if (!memcmp(&d[p], "data", 4)) {
            if (bits != 16 || ch != 1) return false;
            for (size_t i = 0; i + 1 < len && p + 8 + i + 1 < d.size(); i += 2)
                x.push_back((int16_t)(d[p + 8 + i] | d[p + 9 + i] << 8) / 32768.0f);
            return true;
        }
        p += 8 + len + (len & 1);
    }
    return false;
}

static void fft(std::vector<cf> &v, bool inv)
{
    kiss_fft_cfg c = kiss_fft_alloc((int)v.size(), inv, nullptr, nullptr);
    std::vector<cf> o(v.size());
    kiss_fft(c, (kiss_fft_cpx *)v.data(), (kiss_fft_cpx *)o.data());
    free(c);
    v.swap(o);
}

int main(int argc, char **argv)
{
    float image_db = argc > 2 ? atof(argv[2]) : 20;   // LSB-side copy level, dB (-200 = off)
    float noise_db = argc > 3 ? atof(argv[3]) : -200; // extra white noise per 12 kHz sample, dBFS
    std::vector<float> x;
    int fs = 0;
    if (!load_wav(argv[1], x, fs) || fs != 12000) { fprintf(stderr, "bad wav %s\n", argv[1]); return 1; }
    x.resize(15 * 12000, 0.0f);   // one slot
    const int N = 15 * 12000, M = 4 * N;
    std::vector<cf> X(N);
    for (int i = 0; i < N; i++) X[i] = x[i];
    fft(X, false);
    // 48 kHz complex: USB copy at +f, mirrored image at -f
    std::vector<cf> Y(M, 0.0f);
    float g = powf(10, image_db / 20);
    for (int k = 1; k < N / 2; k++) {
        Y[k] = 2.0f * X[k];
        Y[M - k] = 2.0f * g * X[k];
    }
    fft(Y, true);
    srand(1);
    float ns = powf(10, noise_db / 20);
    std::vector<float> iq(2 * M);
    for (int i = 0; i < M; i++) {
        cf v = Y[i] / (float)N;
        if (noise_db > -150) {
            float a = (rand() + 1.0f) / RAND_MAX, b = rand() * 6.2831853f / RAND_MAX;
            v += ns * sqrtf(-logf(a)) * cf(cosf(b), sinf(b));
        }
        iq[2 * i] = v.real() * 1e-3f;     // arbitrary scale: the decoder normalizes
        iq[2 * i + 1] = v.imag() * 1e-3f;
    }

    ft8::Decim4 d4;
    d4.begin();
    std::vector<float> bb(2 * N + 64);
    int nb = 0;
    for (int i = 0; i < M; i += 256) nb += d4.process(&iq[2 * i], std::min(256, M - i), &bb[2 * nb]);
    // SHIFT=<s>: our slot starts s seconds late (+) or early (-): the clock error the
    // decoder has to cope with (no UTC, slot phase hunting)
    if (const char *sh = getenv("SHIFT")) {
        int k = (int)lround(atof(sh) * ft8::FS);
        std::vector<float> b2(bb.size(), 0.0f);
        for (int i = 0; i < nb; i++) {
            int j = i - k;
            if (j >= 0 && j < nb) { b2[2 * j] = bb[2 * i]; b2[2 * j + 1] = bb[2 * i + 1]; }
        }
        bb.swap(b2);
    }

    ft8::Decoder dec;
    if (!dec.begin()) return 1;
    // two passes over the same slot: the first one sets the level (as the previous slot would)
    ft8::Msg out[60];
    int n = 0;
    for (int pass = 0; pass < 2; pass++) {
        dec.reset();
        for (int b = 0; b < ft8::SLOT_BLOCKS && (b + 1) * ft8::BLOCK <= nb; b++) dec.process(&bb[2 * b * ft8::BLOCK]);
        if (pass == 1) n = dec.decode(out, 60, 0);
    }

    std::string ref = argv[1];
    ref = ref.substr(0, ref.size() - 4) + ".txt";
    std::set<std::string> want, got;
    if (FILE *f = fopen(ref.c_str(), "r")) {
        char line[256];
        while (fgets(line, sizeof line, f)) {
            char *t = strstr(line, "~  ");
            if (!t) continue;
            std::string s(t + 3);
            while (!s.empty() && (s.back() == '\n' || s.back() == ' ' || s.back() == '\r')) s.pop_back();
            want.insert(s);
        }
        fclose(f);
    }
    int hit = 0;
    for (int i = 0; i < n; i++) {
        got.insert(out[i].text);
        bool ok = want.count(out[i].text);
        hit += ok;
        if (getenv("T")) printf("%s\n", out[i].text);
        if (getenv("V")) printf("  %+3d %+4.1f %4u %c %s\n", out[i].snr, out[i].dt10 / 10.0, out[i].freq, ok ? ' ' : '*', out[i].text);
    }
    float dts[60];
    for (int i = 0; i < n; i++) dts[i] = out[i].dt10 * 0.1f;
    std::sort(dts, dts + n);
    printf("%s: decoded %d, reference %zu, matched %d, median DT %+.1f s\n", argv[1], n, want.size(), hit, n ? dts[n / 2] : 0.0f);
    return 0;
}
