#include "radio.h"
#include "config.h"
#include "ft8_rx.h"
#include "recorder.h"
#include "usb_mode.h"
#include "rds.h"
#include "net.h"
#include "frontend.h"
#include <sys/time.h>

#include <Arduino.h>
#include <driver/i2s.h>
#include <string.h>
#include <math.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <hal/cpu_hal.h>

extern uint32_t g_prof[5];   // dsp.cpp: profiling, cycles
#include <algorithm>

namespace radio {

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static RadioSettings s_set;
static volatile uint32_t s_gen = 1;

static Demod s_demod;
static ImpulseBlanker s_nb;                 // the AR blanker (the wideband one is in the FPGA)
static volatile uint32_t s_bl_imp, s_bl_smp, s_bl_ar;   // blanker counts per second
static float s_iq[FPGA_BLOCK * 2];          // panorama block
static float s_ch[FPGA_CH_BLOCK * 2];       // channel block, 48 kS/s (wide: after the CIC)
static float s_chf[FPGA_CH_BLOCK * 2];      // the same through the FPGA's channel FIR
// blanker correction: the blanker delays by one block (DELAY = 64), so the raw wide
// block and the filtered block are kept one block to line up with its output
static_assert(ImpulseBlanker::DELAY == FPGA_CH_BLOCK, "blanker delay must be one channel block");
static float s_raw_prev[FPGA_CH_BLOCK * 2], s_chf_prev[FPGA_CH_BLOCK * 2], s_nbc[FPGA_CH_BLOCK * 2];
static int16_t s_audio[FPGA_CH_BLOCK * 2];

// spectrum hand-over: 0 = UI wants data, 1 = DSP filling, 2 = ready for UI
static volatile int s_spec_state = 0;
static float *s_spec;                  // SPEC_N complex, PSRAM
static int s_spec_fill = 0, s_spec_zoom = 2;
static volatile int s_zoom = 2;
static volatile float s_ppm = 0;
static volatile bool s_mute = false;
static int64_t s_gap_max = 0;   // longest gap between channel reads since the last status read, us   // speaker muted (holding VOL)
static uint16_t *volatile s_raw_req = nullptr;   // debug raw ADC capture: target buffer
static volatile bool s_force_fpga = false;      // rewrite all FPGA registers (ppm changed)
static volatile bool s_park_req = false;        // pauseLink: the DSP task leaves the link alone
static volatile bool s_parked = false;
static volatile float s_carrier_hz = 0, s_carrier_db = -150;
static double s_spec_center = 0;       // NCO frequency the capture was taken at
static double s_cur_center = 0;        // NCO frequency currently programmed
static int s_spec_skip = 0;            // blocks to discard after a retune

static volatile float s_sig_db = -150;
static volatile float s_agc_db = 0;
static FpgaStatus s_status;
static volatile bool s_link_ok = false;
static volatile uint32_t s_dropped = 0;
static int s_ch_skip = 0;   // channel blocks to zero: after a WFM switch the FIFO still holds the old format
static volatile float s_load = 0;
static LinkDiag s_diag;
static volatile uint32_t s_ctrl_xor = 0;   // debug: CTRL bits flipped from the console
static volatile uint32_t s_nb_raw = 0;     // debug: FPGA blanker register override (0 = none)
static volatile bool s_nb_raw_dirty = false;
static volatile double s_f27 = 0, s_fadc = 0;

// ---------------- audio: ring buffer + adaptive resampler ----------------
// The I/Q samples are clocked by the FPGA's 27 MHz crystal, the I2S output by the
// ESP32's. A few tens of ppm apart, a plain hand-over would run the I2S queue dry
// or overflow it every second or so (clicks). Instead the demodulated audio goes
// through a linear-interpolation resampler into a ring buffer, and a PI loop
// trims the resampling ratio so the ring stays half full. A separate task
// drains the ring into I2S with blocking writes.
static const int AR_SIZE = 4096;                 // frames (mono), power of two
static const int AR_TARGET = 1536;               // 32 ms
static const int AR_CHUNK = 256;
static int16_t s_ring[AR_SIZE];
static volatile uint32_t s_ring_wr = 0, s_ring_rd = 0;
static float s_rs_prev = 0, s_rs_t = 0;          // resampler state
static float s_fill_s = AR_TARGET, s_integ = 0;  // control loop state
static volatile float s_corr = 0;                // current correction (ratio - 1)
static volatile uint32_t s_underruns = 0, s_overruns = 0;
static volatile bool s_primed = false;
static volatile uint32_t s_i2s_frames = 0, s_iq_blocks = 0;   // for rate measurement (channel blocks)
// impulse detector (diagnostics): sample-to-sample jumps far above the usual
static float s_imp_mean = 0, s_imp_prev_i = 0, s_imp_prev_q = 0;
static volatile uint32_t s_impulses = 0;
static volatile float s_imp_peak = 0;
static float s_blk_mean = 0;
static volatile uint32_t s_bursts = 0;     // blocks whose broadband (differentiated) energy jumps > 3 dB
static volatile uint32_t s_audio_gap_max = 0;    // longest i2s_write call, us

static void audioPush(const int16_t *stereo, int frames)
{
    // control: smoothed fill error -> PI -> resampling step (input samples per output sample)
    float fill = (float)(uint32_t)(s_ring_wr - s_ring_rd);
    s_fill_s += (fill - s_fill_s) * 0.004f;                     // ~0.27 s
    float e = (s_fill_s - AR_TARGET) / AR_TARGET;
    if (s_primed) {
        s_integ += e * (FPGA_CH_BLOCK / (float)AUDIO_FS) * 5e-4f;
        s_integ = std::max(-1e-2f, std::min(1e-2f, s_integ));
    }
    // the ESP32-S3 has no audio PLL: its "48 kHz" can be a few 0.1 % off
    float corr = std::max(-1.2e-2f, std::min(1.2e-2f, 5e-3f * e + s_integ));
    s_corr = corr;
    float step = 1.0f + corr;   // ring too full -> consume input faster -> fewer output samples

    uint32_t wr = s_ring_wr;
    for (int i = 0; i < frames; i++) {
        float cur = stereo[2 * i];
        while (s_rs_t < 1.0f) {
            if ((uint32_t)(wr - s_ring_rd) >= AR_SIZE) { s_overruns++; break; }
            float v = s_rs_prev + (cur - s_rs_prev) * s_rs_t;
            s_ring[wr & (AR_SIZE - 1)] = (int16_t)v;
            wr++;
            s_rs_t += step;
        }
        if (s_rs_t >= 1.0f) s_rs_t -= 1.0f;
        else s_rs_t = 0;          // overrun: resync
        s_rs_prev = cur;
    }
    __sync_synchronize();
    s_ring_wr = wr;
}

static void audioTask(void *)
{
    static int16_t buf[AR_CHUNK * 2];
    size_t written;
    for (;;) {
        uint32_t avail = s_ring_wr - s_ring_rd;
        if (!s_primed && avail >= AR_TARGET) s_primed = true;
        if (s_primed && avail < AR_CHUNK) {
            s_primed = false;      // ran dry: refill to the target before playing again
            s_underruns++;
        }
        if (s_primed) {
            uint32_t rd = s_ring_rd;
            for (int i = 0; i < AR_CHUNK; i++) buf[2 * i] = buf[2 * i + 1] = s_ring[(rd + i) & (AR_SIZE - 1)];
            __sync_synchronize();
            s_ring_rd = rd + AR_CHUNK;
            s_i2s_frames += AR_CHUNK;
        } else {
            memset(buf, 0, sizeof(buf));
            s_i2s_frames += AR_CHUNK;
        }
        int64_t tw = esp_timer_get_time();
        i2s_write(I2S_NUM_0, buf, sizeof(buf), &written, portMAX_DELAY);   // paced by the I2S clock
        uint32_t dt = (uint32_t)(esp_timer_get_time() - tw);
        if (dt > s_audio_gap_max) s_audio_gap_max = dt;
    }
}

// channel NCO: the tuned frequency goes to 0 Hz; CW: the carrier to +pitch
static const float CW_PITCH = 700.0f;
static const float TWO_PI_F = 6.283185307f;
static uint32_t chWord(const RadioSettings &st)
{
    return fpga::frequencyWord(st.freq - (st.mode == MODE_CW ? CW_PITCH : 0));
}

static void applyFpga(const RadioSettings &st, bool force, RadioSettings &last)
{
    if (force || st.center != last.center)
        fpga::writeReg(FPGA_REG_NCO, fpga::frequencyWord(st.center));
    if (force || chWord(st) != chWord(last))
        fpga::writeReg(FPGA_REG_CH, chWord(st));
    static uint32_t last_xor = 0;
    bool xor_changed = s_ctrl_xor != last_xor;
    last_xor = s_ctrl_xor;
    if (force || st.test_tone != last.test_tone || xor_changed) {
        // test tone: 30 kHz above the span centre
        fpga::writeReg(FPGA_REG_TEST, fpga::frequencyWord(st.center + 30000));
        fpga::writeReg(FPGA_REG_CTRL, (FPGA_CTRL_DEFAULT ^ s_ctrl_xor) | CTRL_CLEAR | (st.test_tone ? CTRL_TESTTONE : 0));
    } else if (st.test_tone && st.center != last.center) {
        fpga::writeReg(FPGA_REG_TEST, fpga::frequencyWord(st.center + 30000));
    }
    if (force || st.nb != last.nb || s_nb_raw_dirty) {
        s_nb_raw_dirty = false;
        if (s_nb_raw) fpga::writeReg(FPGA_REG_NB, s_nb_raw);
        else          fpga::setBlanker(st.nb);
    }
}

// One panorama block in s_iq: spectrum capture, link diagnostics.
static void processPan(const RadioSettings &last)
{
    // spectrum capture (contiguous SPEC_N samples)
    int st = s_spec_state;
    if (s_spec_skip > 0) { s_spec_skip--; st = -1; }
    if (st == 0) {
        s_spec_fill = 0;
        s_spec_zoom = s_zoom;
        s_spec_center = s_cur_center;
        s_spec_state = st = 1;
    }
    if (st == 1) {
        int n = SPEC_N - s_spec_fill;
        if (n > FPGA_BLOCK) n = FPGA_BLOCK;
        memcpy(&s_spec[s_spec_fill * 2], s_iq, n * 2 * sizeof(float));
        s_spec_fill += n;
        if (s_spec_fill >= SPEC_N) {
            __sync_synchronize();
            s_spec_state = 2;
        }
    }

    if (last.test_tone && s_zoom <= 2) {
        // the test tone has constant amplitude: count samples whose |z| is off by
        // >20 % (|z|^2 off by >44 %) from the running mean (no sqrt/sort: cheap)
        static float pw = 0;
        int bad = 0;
        float acc = 0;
        for (int i = 0; i < FPGA_BLOCK; i++) {
            float m = s_iq[2 * i] * s_iq[2 * i] + s_iq[2 * i + 1] * s_iq[2 * i + 1];
            acc += m;
            if (fabsf(m - pw) > 0.44f * pw) bad++;
        }
        pw += (acc / FPGA_BLOCK - pw) * 0.1f;
        s_diag.iq_bad += ((float)bad / FPGA_BLOCK - s_diag.iq_bad) * 0.05f;
        s_diag.iq_mag = sqrtf(pw);
        // phase continuity: the tone sits 30 kHz above centre -> 2pi/8 per sample.
        // A repeated sample gives a step of 0, a lost one 2x.
        static float pi_ = 0, pq_ = 0;
        static uint32_t gn = 0;
        static float rot_c = 0, rot_s = 0;   // learnt per-sample rotation (sign unknown)
        int gb = 0;
        for (int i = 0; i < FPGA_BLOCK; i++) {
            float I = s_iq[2 * i], Q = s_iq[2 * i + 1];
            // z[n] * conj(z[n-1]) = |z|^2 e^{j dphi}
            float c = I * pi_ + Q * pq_, sn = Q * pi_ - I * pq_;
            float m = I * I + Q * Q;      // ~ |z[n]||z[n-1]| (constant amplitude)
            pi_ = I; pq_ = Q;
            float ec = c - rot_c * m, es = sn - rot_s * m;
            if (ec * ec + es * es > 0.04f * m * m) {          // ~0.2 rad
                s_diag.ph_glitch++;
                s_diag.ph_pos[gn & 7] = i;
                if (gb++ < 8) s_diag.ph_step[gn & 7] = atan2f(sn, c) / atan2f(rot_s, rot_c);
                gn++;
            }
            if ((i & 15) == 0 && m > 0) {    // learn the rotation on every 16th sample
                float r = 1.0f / m;
                rot_c += (c * r - rot_c) * 0.016f;
                rot_s += (sn * r - rot_s) * 0.016f;
            }
        }
    }
    // impulse detector: |dz|^2 against a slow average of it
    float blk_e = 0;
    for (int i = 0; i < FPGA_BLOCK; i++) {
        float di = s_iq[2 * i] - s_imp_prev_i, dq = s_iq[2 * i + 1] - s_imp_prev_q;
        s_imp_prev_i = s_iq[2 * i];
        s_imp_prev_q = s_iq[2 * i + 1];
        float d = di * di + dq * dq;
        blk_e += d;
        if (s_imp_mean > 0 && d > 100 * s_imp_mean) {   // 20 dB above the typical step
            s_impulses++;
            float r = d / s_imp_mean;
            if (r > s_imp_peak) s_imp_peak = r;
        }
        // baseline: slow average, outliers clipped so impulses barely move it
        float dc = s_imp_mean > 0 ? std::min(d, 4 * s_imp_mean) : d;
        s_imp_mean += (dc - s_imp_mean) * 0.001f;
    }
    if (s_blk_mean > 0 && blk_e > 2 * s_blk_mean) s_bursts++;
    s_blk_mean += ((s_blk_mean > 0 ? std::min(blk_e, 2 * s_blk_mean) : blk_e) - s_blk_mean) * 0.01f;
}

// One channel block in s_ch (48 kS/s): demodulator, FT8, audio.
static void processChannel(const RadioSettings &last)
{
    // impulse blanker first: everything below (carrier measurement, FT8, audio) gets
    // the cleaned stream. The demodulator's input was filtered in the FPGA from the
    // raw stream; the channel filter is linear, so the blanker's work reaches it as
    // filter(cleaned - raw) added to the filtered block. That difference is zero
    // except at repaired samples: filterSoft only computes near them.
    const float *filt = s_chf;
    if (s_nb.level()) {
        static float raw[FPGA_CH_BLOCK * 2];
        memcpy(raw, s_ch, sizeof(raw));
        uint32_t c0 = cpu_hal_get_cycle_count();
        s_nb.process(s_ch, FPGA_CH_BLOCK);          // s_ch: cleaned, one block late
        g_prof[1] += cpu_hal_get_cycle_count() - c0;
        for (int i = 0; i < 2 * FPGA_CH_BLOCK; i++) s_nbc[i] = s_ch[i] - s_raw_prev[i];
        s_demod.filterSoft(s_nbc, s_nbc, FPGA_CH_BLOCK);
        for (int i = 0; i < 2 * FPGA_CH_BLOCK; i++) {
            float y = s_chf_prev[i] + s_nbc[i];
            s_chf_prev[i] = s_chf[i];
            s_chf[i] = y;
        }
        memcpy(s_raw_prev, raw, sizeof(raw));
    }
    // carrier offset (calibration): 4-sample boxcar -> 12 kS/s (+-6 kHz: 200 ppm at
    // 30 MHz), then the mean phase step between those, power weighted, over 1 s. A
    // retune, a ppm or a mode change restarts the window, and the result is NAN until a full
    // window has been measured with the new settings.
    {
        static float pr = 0, pi = 0, acc_r = 0, acc_i = 0, pw = 0;
        static int n = 0;
        static double last_f = -1;
        static float last_ppm = NAN;
        static Mode last_m = MODE_COUNT;
        if (last.freq != last_f || s_ppm != last_ppm || last.mode != last_m) {
            last_f = last.freq;
            last_ppm = s_ppm;
            last_m = last.mode;
            acc_r = acc_i = pw = 0;
            n = 0;
            s_carrier_hz = NAN;
        }
        if (last.mode == MODE_WFM) {
            // the FPGA's discriminator: its mean is the carrier offset (full scale =
            // 120 kHz), the magnitude gives the level (scale as in Demod)
            for (int i = 0; i < FPGA_CH_BLOCK; i++) {
                float mg = s_ch[2 * i + 1] * WFM_MAG_K;
                acc_r += s_ch[2 * i];
                pw += mg * mg;
            }
            n += FPGA_CH_BLOCK / 4;
            if (n >= 12000) {
                s_carrier_hz = acc_r / (4 * n) * 120000.0f;
                s_carrier_db = 10 * log10f(pw / (4 * n) + 1e-20f);
                acc_r = acc_i = pw = 0;
                n = 0;
            }
        } else {
            float rot = last.mode == MODE_CW ? -CW_PITCH : 0;   // CW: carrier expected at +pitch
            static float ph_r = 1, ph_i = 0;
            float wr = cosf(TWO_PI_F * rot / AUDIO_FS), wi = sinf(TWO_PI_F * rot / AUDIO_FS);
            for (int b = 0; b < FPGA_CH_BLOCK; b += 4) {
                float yr = 0, yi = 0;
                for (int i = b; i < b + 4; i++) {
                    float xr = s_ch[2 * i], xi = s_ch[2 * i + 1];
                    yr += xr * ph_r - xi * ph_i;
                    yi += xr * ph_i + xi * ph_r;
                    float t = ph_r * wr - ph_i * wi;
                    ph_i = ph_r * wi + ph_i * wr;
                    ph_r = t;
                }
                acc_r += yr * pr + yi * pi;
                acc_i += yi * pr - yr * pi;
                pw += yr * yr + yi * yi;
                pr = yr; pi = yi;
                n++;
            }
            float m = sqrtf(ph_r * ph_r + ph_i * ph_i);
            ph_r /= m; ph_i /= m;
            if (n >= 12000) {
                s_carrier_hz = atan2f(acc_i, acc_r) * (AUDIO_FS / 4.0f) / TWO_PI_F;
                s_carrier_db = 10 * log10f(pw / n / 16 + 1e-20f);
                acc_r = acc_i = pw = 0;
                n = 0;
            }
        }
    }
    int64_t t0 = esp_timer_get_time();
    float vol = s_mute ? 0 : last.volume / 30.0f;
    vol = vol * vol;   // roughly logarithmic feel
    if (ft8::active()) ft8::feed48k(s_ch, FPGA_CH_BLOCK);
    bool recording = rec::active();
    usbmode::Mode usb = usbmode::active() ? usbmode::mode() : usbmode::OFF;
    if (recording && last.mode != MODE_WFM) rec::pushIq(s_ch, FPGA_CH_BLOCK, last.freq - (last.mode == MODE_CW ? CW_PITCH : 0));
    static int16_t rec_audio[FPGA_CH_BLOCK], usb_lr[2 * FPGA_CH_BLOCK];
    bool tap = recording || usb == usbmode::AUDIO;
    if (last.mode == MODE_WFM) {
        // WFM: wide = {audio, magnitude} for the demodulator, filtered = the RDS subcarrier
        filt = s_ch;
        rds::feed(s_chf, FPGA_CH_BLOCK);
        int64_t utc;
        if (rds::takeTime(utc) && !net::timeOk()) {   // RDS clock only while nothing better set it
            struct timeval tv = {(time_t)utc, 0};
            settimeofday(&tv, nullptr);
        }
    }
    int frames = s_demod.process(filt, FPGA_CH_BLOCK, s_audio, vol, tap ? rec_audio : nullptr);
    if (recording) rec::pushAudio(rec_audio, frames);
    if (usb == usbmode::AUDIO) {
        for (int i = 0; i < frames; i++) usb_lr[2 * i] = usb_lr[2 * i + 1] = rec_audio[i];
        usbmode::push(usb_lr, frames);
    } else if (usb == usbmode::IQ) {
        for (int i = 0; i < 2 * FPGA_CH_BLOCK; i++) {
            float v = s_ch[i] * 32767.0f;
            int32_t x = (int32_t)(v >= 0 ? v + 0.5f : v - 0.5f);
            usb_lr[i] = x > 32767 ? 32767 : x < -32767 ? -32767 : x;
        }
        usbmode::push(usb_lr, FPGA_CH_BLOCK);
    }
    s_sig_db = s_demod.signalDb();
    s_agc_db = s_demod.agcGainDb();
    // fraction of real time spent in the demodulator (block = 1.333 ms)
    float busy = (esp_timer_get_time() - t0) / (FPGA_CH_BLOCK * 1e6f / AUDIO_FS);
    s_load += (busy - s_load) * 0.01f;

    audioPush(s_audio, frames);
    s_iq_blocks++;
}

static void dspTask(void *)
{
    RadioSettings last = {};
    uint32_t seen_gen = 0;
    uint32_t last_status_ms = 0, last_refresh_ms = 0;
    bool first = true, first_cfg = true, was_ok = false;
    int last_zoom = 0;

    for (;;) {
        if (s_park_req) {
            // nothing is queued on the link here: the panorama reads of the last pass
            // are all finished
            s_parked = true;
            while (s_park_req) vTaskDelay(pdMS_TO_TICKS(5));
            s_parked = false;
            // the FIFOs overflowed meanwhile: clear the flags, rewrite everything
            fpga::writeReg(FPGA_REG_CTRL, (FPGA_CTRL_DEFAULT ^ s_ctrl_xor) | CTRL_CLEAR | (last.test_tone ? CTRL_TESTTONE : 0));
            s_force_fpga = true;
            s_ch_skip = 4;
            continue;
        }
        if (s_raw_req) {
            fpga::readRaw(s_raw_req);
            s_raw_req = nullptr;
        }
        if (s_force_fpga) {
            s_force_fpga = false;
            applyFpga(last, true, last);
        }
        if (seen_gen != s_gen) {
            RadioSettings st;
            portENTER_CRITICAL(&s_mux);
            st = s_set;
            seen_gen = s_gen;
            portEXIT_CRITICAL(&s_mux);
            applyFpga(st, first, last);
            int z = s_zoom;
            if (z != last_zoom) {
                int k = 0;
                while ((1 << k) < z) k++;
                fpga::writeReg(FPGA_REG_ZOOM, k);
            }
            if (first || st.center != last.center || z != last_zoom) {
                // samples already in the FPGA pipeline/FIFO belong to the old centre / rate
                s_cur_center = st.center;
                s_spec_skip = 4;
                if (s_spec_state == 1) s_spec_state = 0;
            }
            last_zoom = z;
            first = false;
            if (first_cfg || st.freq != last.freq || st.mode != last.mode) rds::reset();
            if (first_cfg || (st.mode == MODE_WFM) != (last.mode == MODE_WFM)) {
                fpga::setWfm(st.mode == MODE_WFM);
                s_ch_skip = 4;
            }
            first_cfg = false;
            s_demod.configure(st.mode, st.bw_hz, CW_PITCH, st.shift);
            {
                int16_t re[Demod::CH_TAPS], im[Demod::CH_TAPS];
                int sh;
                if (s_demod.takeFpgaTaps(re, im, sh)) fpga::writeTaps(re, im, Demod::CH_TAPS, sh);
            }
            s_demod.setAgc(st.agc, st.agc_gain);
            s_demod.setNr(st.nr);
            s_demod.setNotch(st.notch);
            s_demod.setSquelch(st.sql);
            rec::setModeName(modeName(st.mode));
            rec::setFrequency(st.freq);
            s_nb.setLevel(st.ar && st.mode != MODE_WFM ? 2 : 0);   // WFM: no I/Q on the ESP32
            last = st;
        }

        uint32_t now = millis();
        if (now - last_status_ms > 250) {
            last_status_ms = now;
            FpgaStatus fs;
            bool ok = fpga::readStatus(fs);
            memcpy(s_diag.raw, fs.raw, 6);
            s_diag.st_reads++;
            if (!ok)   // readStatus checks magic, version and the reserved bits
                s_diag.st_errors++;
            s_link_ok = ok && fs.pll_lock;
            // The FPGA forgets its registers when it is reconfigured: rewrite them
            // as soon as the link comes back, and once a second anyway.
            if ((ok && !was_ok) || now - last_refresh_ms > 1000) {
                last_refresh_ms = now;
                fpga::writeReg(FPGA_REG_NCO, fpga::frequencyWord(last.center));
                fpga::writeReg(FPGA_REG_CH, chWord(last));
                fpga::setWfm(last.mode == MODE_WFM);
                {
                    int k = 0;
                    while ((1 << k) < last_zoom) k++;
                    fpga::writeReg(FPGA_REG_ZOOM, k);
                }
                fpga::writeReg(FPGA_REG_TEST, fpga::frequencyWord(last.center + 30000));
                fpga::writeReg(FPGA_REG_CTRL, (FPGA_CTRL_DEFAULT ^ s_ctrl_xor) | (last.test_tone ? CTRL_TESTTONE : 0));
                if (s_nb_raw) fpga::writeReg(FPGA_REG_NB, s_nb_raw);
                else          fpga::setBlanker(last.nb);
                int16_t re[Demod::CH_TAPS], im[Demod::CH_TAPS];
                int sh;
                s_demod.prepare();
                s_demod.fpgaTaps(re, im, sh);
                fpga::writeTaps(re, im, Demod::CH_TAPS, sh);   // ~0.5 ms on the bus
            }
            was_ok = ok;
            static int good_reads = 0;   // the FIFOs fill up before the first read: not an overflow
            if (ok && good_reads < 4) good_reads++;
            if (ok) {
                s_status = fs;
                if (fs.overflow && good_reads >= 4) {
                    s_dropped++;
                    // which FIFO, and how long the reader was away: points at the culprit
                    Serial.printf("OVF #%lu: %s%s  longest read gap %lld us  pan level %u ch level %u  rec %d ft8 %d  t=%lu ms\n",
                                  (unsigned long)s_dropped, fs.ch_overflow ? "channel " : "", (fs.raw[4] & 0x40) ? "panorama" : "",
                                  (long long)s_gap_max, fs.level, fs.ch_level, rec::active(), ft8::active(), (unsigned long)now);
                }
                s_gap_max = 0;
                if (fs.overflow || fs.overrange)
                    fpga::writeReg(FPGA_REG_CTRL, (FPGA_CTRL_DEFAULT ^ s_ctrl_xor) | CTRL_CLEAR | (last.test_tone ? CTRL_TESTTONE : 0));
            }
        }

        frontend::poll(last.freq);   // RF front-end board relays / attenuator (I2C through the FPGA)

        // blanker counters, per second
        {
            static uint32_t last_ms = 0, pi = 0, ps = 0, pa = 0;
            static bool primed = false;
            if (now - last_ms >= 1000) {
                last_ms = now;
                uint32_t imp, smp, ar = s_nb.blanked();
                fpga::readBlanker(imp, smp);
                if (primed) {
                    s_bl_imp = (imp - pi) & 0xFFFFFF;
                    s_bl_smp = (smp - ps) & 0xFFFFFF;
                    s_bl_ar = ar - pa;
                }
                pi = imp; ps = smp; pa = ar;
                primed = true;
            }
        }

        // FPGA clock measurement: 24-bit counters read every 50 ms, rate over ~2 s
        {
            static uint32_t last_ms = 0, p27 = 0, padc = 0, n = 0;
            static uint64_t acc27 = 0, accadc = 0;
            static int64_t t_start = 0;
            if (now - last_ms >= 50) {
                last_ms = now;
                uint32_t c27, cadc;
                fpga::readClocks(c27, cadc);
                int64_t t = esp_timer_get_time();
                if (n == 0) t_start = t, acc27 = accadc = 0;
                else {
                    acc27 += (c27 - p27) & 0xFFFFFF;
                    accadc += (cadc - padc) & 0xFFFFFF;
                }
                p27 = c27;
                padc = cadc;
                if (++n > 40) {
                    double dt = (t - t_start) * 1e-6;
                    s_f27 = acc27 / dt / 1e6;
                    s_fadc = accadc / dt / 1e6;
                    n = 0;
                }
            }
        }

        // Paced by the channel (DRDY at 64 words = 1.33 ms). The panorama block is
        // read by DMA while the demodulator works on the channel block, and each
        // further one while the previous is processed (2.5 blocks per channel block
        // at 480 kS/s).
        FpgaStatus fs;
        if (!fpga::waitChannel(20, fs)) continue;
        {
            // longest gap between channel reads (us), for the OVF report below
            static int64_t last_rd = 0;
            int64_t t = esp_timer_get_time();
            if (last_rd && t - last_rd > s_gap_max) s_gap_max = t - last_rd;
            last_rd = t;
        }
        fpga::readChannel(s_ch, s_chf);
        if (s_ch_skip > 0) {
            s_ch_skip--;
            memset(s_ch, 0, sizeof(s_ch));
            memset(s_chf, 0, sizeof(s_chf));
        }
        int pan = fs.level / FPGA_BLOCK;
        if (pan > 0) fpga::startPan();
        processChannel(last);
        if (pan > 6) pan = 6;
        for (int k = 0; k < pan; k++) {
            fpga::finishPan(s_iq);
            if (k + 1 < pan) fpga::startPan();   // into the other buffer: s_iq holds this one
            processPan(last);
        }
    }
}

static bool audioBegin()
{
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    cfg.sample_rate = AUDIO_FS;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags = 0;
    cfg.dma_buf_count = 4;
    cfg.dma_buf_len = 256;
    cfg.use_apll = false;
    cfg.tx_desc_auto_clear = true;
    if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) return false;

    i2s_pin_config_t pins = {};
    pins.mck_io_num = I2S_PIN_NO_CHANGE;
    pins.bck_io_num = PIN_I2S_BCLK;
    pins.ws_io_num = PIN_I2S_LRCK;
    pins.data_out_num = PIN_I2S_DOUT;
    pins.data_in_num = I2S_PIN_NO_CHANGE;
    if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) return false;
#if PIN_AMP_EN >= 0
    // the amplifier comes on only now, with I2S already clocking silence: no pop
    delay(20);
    pinMode(PIN_AMP_EN, OUTPUT);
    digitalWrite(PIN_AMP_EN, HIGH);
#endif
    return true;
}

bool begin(const RadioSettings &initial)
{
    s_set = initial;
    s_spec = (float *)heap_caps_malloc(SPEC_N * 2 * sizeof(float), MALLOC_CAP_SPIRAM);
    if (!s_spec) return false;
    s_demod.begin();
    ft8::begin();
    bool ok = audioBegin();
    ok &= fpga::begin();
    // above the Wi-Fi task (configMAX_PRIORITIES - 2, also pinned to core 0): with equal
    // priorities they took turns and Wi-Fi activity stalled the FIFO reads for 10-30 ms
    xTaskCreatePinnedToCore(dspTask, "dsp", 8192, nullptr, configMAX_PRIORITIES - 1, nullptr, 0);
    xTaskCreatePinnedToCore(audioTask, "audio", 3072, nullptr, configMAX_PRIORITIES - 3, nullptr, 1);
    return ok;
}

RadioSettings settings()
{
    portENTER_CRITICAL(&s_mux);
    RadioSettings st = s_set;
    portEXIT_CRITICAL(&s_mux);
    return st;
}

void setFrequency(double hz)
{
    if (hz < FREQ_MIN) hz = FREQ_MIN;
    if (hz > FREQ_MAX) hz = FREQ_MAX;
    portENTER_CRITICAL(&s_mux);
    s_set.freq = hz;
    // Free tune: the channel may sit anywhere within 40 % of the shown span from its
    // centre (+-96 kHz at x1). Past that the span scrolls (in whole pixels) so the
    // channel stays at the edge; a jump that lands off screen recentres instead.
    const double span = PAN_FS / s_zoom, limit = span * 0.4, px = span / 480.0;
    double off = hz - s_set.center;
    if (fabs(off) > span * 0.5)   s_set.center = hz;
    else if (off > limit)         s_set.center = ceil((hz - limit) / px) * px;
    else if (off < -limit)        s_set.center = floor((hz + limit) / px) * px;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setTuning(double freq, double center)
{
    if (freq < FREQ_MIN || freq > FREQ_MAX) return;
    if (center < 0) center = 0;
    if (center > FREQ_MAX) center = FREQ_MAX;
    portENTER_CRITICAL(&s_mux);
    s_set.freq = freq;
    s_set.center = center;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setMode(Mode m)
{
    portENTER_CRITICAL(&s_mux);
    s_set.mode = m;
    s_set.bw_idx = 0;
    s_set.bw_hz = bandwidthPresets(m)[0];
    s_set.shift = 0;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setBandwidthIndex(uint8_t idx)
{
    portENTER_CRITICAL(&s_mux);
    s_set.bw_idx = idx;
    s_set.bw_hz = bandwidthPresets(s_set.mode)[idx];
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setBandwidthHz(uint32_t hz)
{
    portENTER_CRITICAL(&s_mux);
    BwRange r = bandwidthRange(s_set.mode);
    hz = (hz + r.step / 2) / r.step * r.step;
    hz = hz < r.lo ? r.lo : hz > r.hi ? r.hi : hz;
    const uint32_t *p = bandwidthPresets(s_set.mode);
    s_set.bw_idx = BW_CUSTOM;
    for (int i = 0; p[i]; i++) if (p[i] == hz) s_set.bw_idx = i;
    s_set.bw_hz = hz;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setShift(int hz)
{
    portENTER_CRITICAL(&s_mux);
    int m = bandwidthRange(s_set.mode).shift_max;
    s_set.shift = hz < -m ? -m : hz > m ? m : hz;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setMute(bool on) { s_mute = on; }
bool muted() { return s_mute; }

void setVolume(int v)
{
    s_mute = false;
    if (v < 0) v = 0;
    if (v > 30) v = 30;
    portENTER_CRITICAL(&s_mux);
    s_set.volume = v;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setAgc(Agc a)
{
    portENTER_CRITICAL(&s_mux);
    s_set.agc = a < AGC_COUNT ? a : AGC_MED;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setNr(int level)
{
    portENTER_CRITICAL(&s_mux);
    s_set.nr = level < 0 ? 0 : level > 3 ? 3 : level;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setNb(int level)
{
    portENTER_CRITICAL(&s_mux);
    s_set.nb = level < 0 ? 0 : level > 3 ? 3 : level;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setAr(bool on)
{
    portENTER_CRITICAL(&s_mux);
    s_set.ar = on;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void blankerStats(uint32_t &impulses, uint32_t &samples, uint32_t &ar_repaired)
{
    impulses = s_bl_imp;
    samples = s_bl_smp;
    ar_repaired = s_bl_ar;
}

void setNotch(bool on)
{
    portENTER_CRITICAL(&s_mux);
    s_set.notch = on;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

void setSquelch(int level)
{
    portENTER_CRITICAL(&s_mux);
    s_set.sql = level < 0 ? 0 : level > 3 ? 3 : level;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

int  notches() { return s_demod.notches(); }
bool samLocked() { return s_demod.samLocked(); }
float samOffsetHz() { return s_demod.samOffsetHz(); }
bool squelchOpen() { return s_demod.squelchOpen(); }
bool signalPresent(int level) { return s_demod.squelchWouldOpen(level); }
float squelchMetric() { return s_demod.squelchMetric(); }

void setAgcGain(int db)
{
    if (db < 0) db = 0;
    if (db > 100) db = 100;
    portENTER_CRITICAL(&s_mux);
    s_set.agc_gain = db;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

float agcGainDb() { return s_agc_db; }

void setTestTone(bool on)
{
    portENTER_CRITICAL(&s_mux);
    s_set.test_tone = on;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

float bandwidthHz()
{
    return settings().bw_hz;
}

void setZoom(int z)
{
    if (z != 1 && z != 2 && z != 4 && z != 8 && z != 16) z = 2;
    portENTER_CRITICAL(&s_mux);
    s_zoom = z;
    s_set.center = s_set.freq;
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}

int zoom() { return s_zoom; }

bool takeSpectrum(float *dst, int *zoom, double *center)
{
    if (s_spec_state != 2) return false;
    __sync_synchronize();
    *zoom = s_spec_zoom;
    memcpy(dst, s_spec, SPEC_N * 2 * sizeof(float));
    *center = s_spec_center;
    s_spec_state = 0;
    return true;
}

float signalDb() { return s_sig_db; }
void setPpm(float p)
{
    s_ppm = p;
    fpga::setPpm(p);
    s_force_fpga = true;
}
float ppm() { return s_ppm; }
float carrierOffsetHz() { return s_carrier_hz; }
float carrierDb() { return s_carrier_db; }
void setCtrlXor(uint32_t bits)
{
    s_ctrl_xor = bits & 0x7F;
    portENTER_CRITICAL(&s_mux);
    s_gen++;
    portEXIT_CRITICAL(&s_mux);
}
uint32_t ctrlXor() { return s_ctrl_xor; }

bool captureRaw(uint16_t *codes, uint32_t timeout_ms)
{
    s_raw_req = codes;
    uint32_t t0 = millis();
    while (s_raw_req) {
        if (millis() - t0 > timeout_ms) { s_raw_req = nullptr; return false; }
        delay(1);
    }
    return true;
}

bool pauseLink(bool on, uint32_t timeout_ms)
{
    s_park_req = on;
    if (!on) return true;
    uint32_t t0 = millis();
    while (!s_parked) {
        if (millis() - t0 > timeout_ms) { s_park_req = false; return false; }
        delay(1);
    }
    return true;
}

void setBlankerRaw(int thr, int hold)
{
    s_nb_raw = thr > 0 ? ((uint32_t)(hold & 0xFF) << 8) | (thr & 31) : 0;
    s_nb_raw_dirty = true;
    s_force_fpga = true;
}

void clockMHz(double &f27, double &fadc)
{
    f27 = s_f27;
    fadc = s_fadc;
}

uint32_t audioUnderruns() { return s_underruns; }

AudioStats audioStats()
{
    AudioStats a;
    a.fill = s_ring_wr - s_ring_rd;
    a.ppm = s_corr * 1e6f;
    a.underruns = s_underruns;
    a.overruns = s_overruns;
    a.impulses = s_impulses;
    a.bursts = s_bursts;
    a.gap_max_us = s_audio_gap_max;
    s_audio_gap_max = 0;
    a.imp_peak_db = s_imp_peak > 0 ? 10 * log10f(s_imp_peak) : 0;
    s_imp_peak = 0;
    // measured rates since the previous call
    static int64_t t0 = 0;
    static uint32_t f0 = 0, b0 = 0;
    int64_t t = esp_timer_get_time();
    uint32_t f = s_i2s_frames, b = s_iq_blocks;
    if (t0 && t > t0) {
        a.i2s_hz = (f - f0) * 1e6 / (t - t0);
        a.iq_hz = (double)(b - b0) * FPGA_CH_BLOCK * 1e6 / (t - t0);   // channel rate, 48k
    } else {
        a.i2s_hz = a.iq_hz = 0;
    }
    t0 = t; f0 = f; b0 = b;
    return a;
}
FpgaStatus status() { return s_status; }
bool linkOk() { return s_link_ok; }
uint32_t droppedBlocks() { return s_dropped; }
float dspLoad() { return s_load; }
LinkDiag linkDiag() { return s_diag; }


} // namespace radio
