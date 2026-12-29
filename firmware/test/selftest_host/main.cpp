// Host check of the ADC self test: feeds raw captures (uint16 little endian, 4096
// codes each, as saved by firmware/tools/rawcap.py --bin) and prints the result.
// usage: selftest_host <file.bin> [fs_Hz]
#include "selftest.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <vector>

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s file.bin [fs]\n", argv[0]); return 1; }
    double fs = argc > 2 ? atof(argv[2]) : 61.4328e6;
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 1; }
    std::vector<uint16_t> c(4096);
    selftest::reset();
    double t = 0;
    while (fread(c.data(), 2, 4096, f) == 4096) {
        clock_t t0 = clock();
        selftest::feed(c.data(), 4096, fs);
        t += (double)(clock() - t0) / CLOCKS_PER_SEC;
    }
    fclose(f);
    const selftest::Result &r = selftest::result();
    printf("%s: %u captures, %.1f ms each on the host\n  lines D11..D0: ", argv[1], r.captures, 1e3 * t / r.captures);
    for (int b = 11; b >= 0; b--) printf("%c", "RYG"[r.line[b]]);
    if (r.swap_a >= 0) printf("\n  SWAP D%d<->D%d (+%.1f dB)", r.swap_b, r.swap_a, r.swap_gain_db);
    printf("\n  dc %+.1f LSB  peaks +%.1f / -%.1f  asym %+.2f %%  noise %.2f LSB\n", r.dc, r.peak_pos, r.peak_neg, r.asym_pct, r.noise_lsb);
    if (r.tone) printf("  tone %.4f MHz %.1f dBFS  SINAD %.1f dB  H2 %.1f  H3 %.1f dBc\n", r.tone_hz / 1e6, r.tone_dbfs, r.sinad_db, r.h2_dbc, r.h3_dbc);
    else printf("  no tone\n");
    return 0;
}
