#include "hw_test.hpp"
#include "hw_test_corpus.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

extern CORDIC_HandleTypeDef hcordic;
extern FMAC_HandleTypeDef hfmac;

namespace {
    inline constexpr float PI_F = 3.14159265358979323846f;
    inline constexpr float Q31_SCALE = 2147483648.0f;

    int32_t floatToQ31(float x) {
        if (x >= 0.9999999f) return 0x7FFFFFFF;
        if (x <= -1.0f) return static_cast<int32_t>(0x80000000U);
        return static_cast<int32_t>(x * Q31_SCALE);
    }

    float q31ToFloat(int32_t v) {
        return static_cast<float>(v) / Q31_SCALE;
    }

    int16_t satQ15(int64_t acc) {
        if (acc > 32767LL) return 32767;
        if (acc < -32768LL) return -32768;
        return static_cast<int16_t>(acc);
    }

    //256-point in-place radix-2 Cooley-Tukey FFT/IFFT
    inline constexpr size_t FFT_N = 256U;
    float g_fft_re[FFT_N]{};
    float g_fft_im[FFT_N]{};
    float g_fft_orig[FFT_N]{};

    void runFft(float* re, float* im, bool inverse) {
        for (size_t i = 1U, j = 0U; i < FFT_N; ++i) {
            size_t bit = FFT_N >> 1U;
            for (; (j & bit) != 0U; bit >>= 1U) j ^= bit;
            j ^= bit;
            if (i < j) {
                const float tr = re[i]; re[i] = re[j]; re[j] = tr;
                const float ti = im[i]; im[i] = im[j]; im[j] = ti;
            }
        }
        const float dir = inverse ? 2.0f : -2.0f;
        for (size_t len = 2U; len <= FFT_N; len <<= 1U) {
            const float ang = dir * PI_F / static_cast<float>(len);
            const float wlen_re = std::cosf(ang);
            const float wlen_im = std::sinf(ang);
            for (size_t i = 0U; i < FFT_N; i += len) {
                float w_re = 1.0f;
                float w_im = 0.0f;
                const size_t half = len >> 1U;
                for (size_t j = 0U; j < half; ++j) {
                    const float u_re = re[i + j];
                    const float u_im = im[i + j];
                    const float v_re = re[i + j + half] * w_re - im[i + j + half] * w_im;
                    const float v_im = re[i + j + half] * w_im + im[i + j + half] * w_re;
                    re[i + j] = u_re + v_re;
                    im[i + j] = u_im + v_im;
                    re[i + j + half] = u_re - v_re;
                    im[i + j + half] = u_im - v_im;
                    const float nw_re = w_re * wlen_re - w_im * wlen_im;
                    w_im = w_re * wlen_im + w_im * wlen_re;
                    w_re = nw_re;
                }
            }
        }
        if (inverse) {
            const float inv_n = 1.0f / static_cast<float>(FFT_N);
            for (size_t i = 0U; i < FFT_N; ++i) {
                re[i] *= inv_n;
                im[i] *= inv_n;
            }
        }
    }

    //FMAC static scratch buffers
    int16_t g_fmac_in[128]{};
    int16_t g_fmac_out[128]{};
    int16_t g_fmac_ref[128]{};

    bool runFmacFirCheck(const int16_t* coeffs, uint8_t taps, uint32_t block_idx) {
        const int16_t* src = reinterpret_cast<const int16_t*>(HwTest::Corpus::qno_flash_dsp_corpus) + (block_idx * 128U);
        for (size_t i = 0U; i < 128U; ++i) {
            g_fmac_in[i] = static_cast<int16_t>(src[i] >> 3); //scale to [-4096..4095] to avoid Q15 saturation
        }

        FMAC_FilterConfigTypeDef cfg{};
        cfg.InputBaseAddress = 0x40U;
        cfg.InputBufferSize = 64U;
        cfg.InputThreshold = FMAC_THRESHOLD_1;
        cfg.CoeffBaseAddress = 0x00U;
        cfg.CoeffBufferSize = taps;
        cfg.OutputBaseAddress = 0x80U;
        cfg.OutputBufferSize = 64U;
        cfg.OutputThreshold = FMAC_THRESHOLD_1;
        cfg.pCoeffA = nullptr;
        cfg.CoeffASize = 0U;
        cfg.pCoeffB = const_cast<int16_t*>(coeffs);
        cfg.CoeffBSize = taps;
        cfg.InputAccess = FMAC_BUFFER_ACCESS_POLLING;
        cfg.OutputAccess = FMAC_BUFFER_ACCESS_POLLING;
        cfg.Clip = FMAC_CLIP_ENABLED;
        cfg.Filter = FMAC_FUNC_CONVO_FIR;
        cfg.P = taps;
        cfg.Q = 0U;
        cfg.R = 0U;

        if (HAL_FMAC_FilterConfig(&hfmac, &cfg) != HAL_OK) return false;
        int16_t zeros[32]{};
        if (HAL_FMAC_FilterPreload(&hfmac, zeros, static_cast<uint8_t>(taps - 1U), nullptr, 0U) != HAL_OK) return false;

        if (HAL_FMAC_FilterStart(&hfmac, nullptr, nullptr) != HAL_OK) return false;
        size_t wr = 0U, rd = 0U;
        const uint64_t t0 = QNO::Time::micros();
        while (rd < 128U && (QNO::Time::micros() - t0) < 50000ULL) {
            if (wr < 128U && (FMAC->SR & FMAC_SR_X1FULL) == 0U) {
                FMAC->WDATA = static_cast<uint16_t>(g_fmac_in[wr++]);
            }
            if ((FMAC->SR & FMAC_SR_YEMPTY) == 0U) {
                g_fmac_out[rd++] = static_cast<int16_t>(FMAC->RDATA);
            }
        }
        HAL_FMAC_FilterStop(&hfmac);
        if (rd != 128U) return false;

        //software Q15 FIR reference: y[n] = sum_{k=0..taps-1} (b[k] * x[n-k]) >> 15
        for (size_t n = 0U; n < 128U; ++n) {
            int64_t acc = 0LL;
            for (size_t k = 0U; k < taps; ++k) {
                const int16_t xn = (n >= k) ? g_fmac_in[n - k] : 0;
                acc += static_cast<int64_t>(coeffs[k]) * static_cast<int64_t>(xn);
            }
            g_fmac_ref[n] = satQ15(acc >> 15);
            const int32_t diff = static_cast<int32_t>(g_fmac_out[n]) - static_cast<int32_t>(g_fmac_ref[n]);
            if (diff > 2 || diff < -2) return false;
        }
        return true;
    }

    bool runFmacIirCheck(uint32_t block_idx) {
        //stable 2nd-order Q15 low-pass IIR (with R=1 -> factor 2 shift, so coeffs are scaled by 0.5)
        int16_t b[3] = { 1024, 2048, 1024 };
        int16_t a[2] = { 12288, -4096 }; //feedback y[n-1], y[n-2]

        const int16_t* src = reinterpret_cast<const int16_t*>(HwTest::Corpus::qno_flash_dsp_corpus) + ((block_idx + 40U) * 128U);
        for (size_t i = 0U; i < 128U; ++i) {
            g_fmac_in[i] = static_cast<int16_t>(src[i] >> 4);
        }

        FMAC_FilterConfigTypeDef cfg{};
        cfg.InputBaseAddress = 0x20U;
        cfg.InputBufferSize = 64U;
        cfg.InputThreshold = FMAC_THRESHOLD_1;
        cfg.CoeffBaseAddress = 0x00U;
        cfg.CoeffBufferSize = 5U;
        cfg.OutputBaseAddress = 0x70U;
        cfg.OutputBufferSize = 64U;
        cfg.OutputThreshold = FMAC_THRESHOLD_1;
        cfg.pCoeffA = a;
        cfg.CoeffASize = 2U;
        cfg.pCoeffB = b;
        cfg.CoeffBSize = 3U;
        cfg.InputAccess = FMAC_BUFFER_ACCESS_POLLING;
        cfg.OutputAccess = FMAC_BUFFER_ACCESS_POLLING;
        cfg.Clip = FMAC_CLIP_ENABLED;
        cfg.Filter = FMAC_FUNC_IIR_DIRECT_FORM_1;
        cfg.P = 3U;
        cfg.Q = 2U;
        cfg.R = 1U;

        if (HAL_FMAC_FilterConfig(&hfmac, &cfg) != HAL_OK) return false;
        int16_t z_in[2]{};
        int16_t z_out[2]{};
        if (HAL_FMAC_FilterPreload(&hfmac, z_in, 2U, z_out, 2U) != HAL_OK) return false;

        if (HAL_FMAC_FilterStart(&hfmac, nullptr, nullptr) != HAL_OK) return false;
        size_t wr = 0U, rd = 0U;
        const uint64_t t0 = QNO::Time::micros();
        while (rd < 128U && (QNO::Time::micros() - t0) < 50000ULL) {
            if (wr < 128U && (FMAC->SR & FMAC_SR_X1FULL) == 0U) {
                FMAC->WDATA = static_cast<uint16_t>(g_fmac_in[wr++]);
            }
            if ((FMAC->SR & FMAC_SR_YEMPTY) == 0U) {
                g_fmac_out[rd++] = static_cast<int16_t>(FMAC->RDATA);
            }
        }
        HAL_FMAC_FilterStop(&hfmac);
        if (rd != 128U) return false;

        //software Q15 Direct-Form 1 IIR reference with R=1 (output shift << 1)
        for (size_t n = 0U; n < 128U; ++n) {
            int64_t acc = 0LL;
            for (size_t k = 0U; k < 3U; ++k) {
                const int16_t xn = (n >= k) ? g_fmac_in[n - k] : 0;
                acc += static_cast<int64_t>(b[k]) * static_cast<int64_t>(xn);
            }
            for (size_t k = 1U; k <= 2U; ++k) {
                const int16_t yn = (n >= k) ? g_fmac_ref[n - k] : 0;
                acc += static_cast<int64_t>(a[k - 1U]) * static_cast<int64_t>(yn);
            }
            g_fmac_ref[n] = satQ15((acc >> 15) << 1);
            const int32_t diff = static_cast<int32_t>(g_fmac_out[n]) - static_cast<int32_t>(g_fmac_ref[n]);
            if (diff > 16 || diff < -16) return false;
        }
        return true;
    }

    //linear algebra helpers (8x8 Gauss-Jordan inverse, 8x8 Cholesky, 16x16 matmul)
    bool invert8x8(const float A[8][8], float inv[8][8]) {
        float aug[8][16]{};
        for (int r = 0; r < 8; ++r) {
            for (int c = 0; c < 8; ++c) {
                aug[r][c] = A[r][c];
                aug[r][c + 8] = (r == c) ? 1.0f : 0.0f;
            }
        }
        for (int col = 0; col < 8; ++col) {
            int piv = col;
            float max_v = std::fabsf(aug[col][col]);
            for (int r = col + 1; r < 8; ++r) {
                if (std::fabsf(aug[r][col]) > max_v) {
                    max_v = std::fabsf(aug[r][col]);
                    piv = r;
                }
            }
            if (max_v < 1e-6f) return false;
            if (piv != col) {
                for (int c = 0; c < 16; ++c) {
                    const float tmp = aug[col][c];
                    aug[col][c] = aug[piv][c];
                    aug[piv][c] = tmp;
                }
            }
            const float inv_p = 1.0f / aug[col][col];
            for (int c = 0; c < 16; ++c) aug[col][c] *= inv_p;
            for (int r = 0; r < 8; ++r) {
                if (r == col) continue;
                const float f = aug[r][col];
                for (int c = 0; c < 16; ++c) aug[r][c] -= f * aug[col][c];
            }
        }
        for (int r = 0; r < 8; ++r) {
            for (int c = 0; c < 8; ++c) inv[r][c] = aug[r][c + 8];
        }
        return true;
    }

    bool cholesky8x8(const float A[8][8], float L[8][8]) {
        std::memset(L, 0, sizeof(float) * 64U);
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j <= i; ++j) {
                float sum = A[i][j];
                for (int k = 0; k < j; ++k) sum -= L[i][k] * L[j][k];
                if (i == j) {
                    if (sum <= 0.0f) return false;
                    L[i][j] = std::sqrtf(sum);
                } else {
                    L[i][j] = sum / L[j][j];
                }
            }
        }
        return true;
    }

    float g_m16_a[16][16]{};
    float g_m16_b[16][16]{};
    float g_m16_c[16][16]{};
    float g_m16_ab[16][16]{};
    float g_m16_bc[16][16]{};
    float g_m16_lhs[16][16]{};
    float g_m16_rhs[16][16]{};

    void mul16x16(const float X[16][16], const float Y[16][16], float Z[16][16]) {
        for (int i = 0; i < 16; ++i) {
            for (int j = 0; j < 16; ++j) {
                float acc = 0.0f;
                for (int k = 0; k < 16; ++k) acc += X[i][k] * Y[k][j];
                Z[i][j] = acc;
            }
        }
    }
}

namespace HwTest {
    void runDspComputeTests() {
        section("SILICON DSP & FPU COMPUTE (HW CORDIC, HW FMAC FIR/IIR, 256-pt FFT, Linear Algebra, Kalman/PID)");

        // 1. Hardware CORDIC (96 sub-cases: 24 cos + 24 sin + 16 atan2 + 16 hypot + 16 sqrt)
        uint32_t cordic_ok = 0U;
        const uint64_t cordic_t0 = QNO::Time::micros();

        CORDIC_ConfigTypeDef ccfg{};
        ccfg.Function = CORDIC_FUNCTION_COSINE;
        ccfg.Scale = CORDIC_SCALE_0;
        ccfg.InSize = CORDIC_INSIZE_32BITS;
        ccfg.OutSize = CORDIC_OUTSIZE_32BITS;
        ccfg.NbWrite = CORDIC_NBWRITE_1;
        ccfg.NbRead = CORDIC_NBREAD_2;
        ccfg.Precision = CORDIC_PRECISION_6CYCLES;
        HAL_CORDIC_Configure(&hcordic, &ccfg);

        for (int i = 0; i < 24; ++i) {
            const float norm_ang = -0.95f + (1.90f * static_cast<float>(i) / 23.0f); //[-0.95..+0.95] * pi
            const int32_t in_q31 = floatToQ31(norm_ang);
            int32_t out_q31[2]{};
            const bool st = (HAL_CORDIC_Calculate(&hcordic, &in_q31, out_q31, 1U, 100U) == HAL_OK);
            const float rad = norm_ang * PI_F;
            const bool cos_ok = st && (std::fabsf(q31ToFloat(out_q31[0]) - std::cosf(rad)) < 1e-4f);
            const bool sin_ok = st && (std::fabsf(q31ToFloat(out_q31[1]) - std::sinf(rad)) < 1e-4f);
            checkQuiet(cos_ok, "HW CORDIC cosine matches FPU cosf");
            checkQuiet(sin_ok, "HW CORDIC sine matches FPU sinf");
            if (cos_ok) ++cordic_ok;
            if (sin_ok) ++cordic_ok;
        }

        ccfg.Function = CORDIC_FUNCTION_PHASE;
        ccfg.NbWrite = CORDIC_NBWRITE_2;
        ccfg.NbRead = CORDIC_NBREAD_2;
        HAL_CORDIC_Configure(&hcordic, &ccfg);

        for (int i = 0; i < 16; ++i) {
            const float rad = -2.8f + (5.6f * static_cast<float>(i) / 15.0f);
            const float r = 0.25f + 0.04f * static_cast<float>(i);
            const float x = r * std::cosf(rad);
            const float y = r * std::sinf(rad);
            const int32_t in_pair[2] = { floatToQ31(x), floatToQ31(y) };
            int32_t out_pair[2]{};
            const bool st = (HAL_CORDIC_Calculate(&hcordic, in_pair, out_pair, 1U, 100U) == HAL_OK);
            const float got_ang = q31ToFloat(out_pair[0]) * PI_F;
            const float got_mod = q31ToFloat(out_pair[1]);
            const float exp_ang = std::atan2f(y, x);
            const float exp_mod = std::sqrtf(x * x + y * y);
            const bool ang_ok = st && (std::fabsf(got_ang - exp_ang) < 2e-4f);
            const bool mod_ok = st && (std::fabsf(got_mod - exp_mod) < 2e-4f);
            checkQuiet(ang_ok, "HW CORDIC phase atan2 matches FPU");
            checkQuiet(mod_ok, "HW CORDIC modulus hypot matches FPU");
            if (ang_ok) ++cordic_ok;
            if (mod_ok) ++cordic_ok;
        }

        ccfg.Function = CORDIC_FUNCTION_SQUAREROOT;
        ccfg.Scale = CORDIC_SCALE_0;
        ccfg.NbWrite = CORDIC_NBWRITE_1;
        ccfg.NbRead = CORDIC_NBREAD_1;
        HAL_CORDIC_Configure(&hcordic, &ccfg);

        for (int i = 0; i < 16; ++i) {
            const float x = 0.04f + (0.68f * static_cast<float>(i) / 15.0f); //[0.04..0.72] valid for SCALE_0
            const int32_t in_q31 = floatToQ31(x);
            int32_t out_q31 = 0;
            const bool st = (HAL_CORDIC_Calculate(&hcordic, &in_q31, &out_q31, 1U, 100U) == HAL_OK);
            const bool sq_ok = st && (std::fabsf(q31ToFloat(out_q31) - std::sqrtf(x)) < 2e-4f);
            checkQuiet(sq_ok, "HW CORDIC sqrt matches FPU sqrtf");
            if (sq_ok) ++cordic_ok;
        }
        const uint64_t cordic_us = QNO::Time::micros() - cordic_t0;
        std::printf("  CORDIC: 96 cos/sin/atan2/hypot/sqrt checks in %lu us\r\n", static_cast<unsigned long>(cordic_us));
        summaryCheck(cordic_ok == 96U, cordic_ok, 96U, "HW CORDIC cos/sin/atan2/modulus/sqrt verified vs FPU");

        // 2. Hardware FMAC (48 sub-cases: 16x 15-tap FIR + 16x 31-tap FIR + 16x 2nd-order IIR on Flash DSP Corpus)
        const uint64_t fmac_t0 = QNO::Time::micros();
        static const int16_t FIR15_COEFFS[15] = {
            512, 1024, 1536, 2048, 2560, 3072, 3584, 4096, 3584, 3072, 2560, 2048, 1536, 1024, 512
        };
        int16_t fir31_coeffs[31]{};
        for (int k = 0; k < 31; ++k) {
            const int dist = (k < 15) ? (15 - k) : (k - 15);
            fir31_coeffs[k] = static_cast<int16_t>(1600 - dist * 80);
        }

        uint32_t fmac_ok = 0U;
        for (uint32_t b = 0U; b < 16U; ++b) {
            const bool ok15 = runFmacFirCheck(FIR15_COEFFS, 15U, b);
            checkQuiet(ok15, "HW FMAC 15-tap Q15 FIR matches SW MAC reference");
            if (ok15) ++fmac_ok;
        }
        for (uint32_t b = 0U; b < 16U; ++b) {
            const bool ok31 = runFmacFirCheck(fir31_coeffs, 31U, b + 16U);
            checkQuiet(ok31, "HW FMAC 31-tap Q15 FIR matches SW MAC reference");
            if (ok31) ++fmac_ok;
        }
        for (uint32_t b = 0U; b < 16U; ++b) {
            const bool ok_iir = runFmacIirCheck(b);
            checkQuiet(ok_iir, "HW FMAC 2nd-order Q15 IIR DF1 matches SW reference");
            if (ok_iir) ++fmac_ok;
        }
        const uint64_t fmac_us = QNO::Time::micros() - fmac_t0;
        std::printf("  FMAC: 48 x 128-sample Q15 FIR/IIR blocks (6,144 samples) in %lu us\r\n",
                    static_cast<unsigned long>(fmac_us));
        summaryCheck(fmac_ok == 48U, fmac_ok, 48U, "HW FMAC 15-tap/31-tap FIR & 2nd-order IIR verified bit-close");

        // 3. 256-Point Radix-2 Cooley-Tukey FFT & IFFT (64 sub-cases)
        const uint64_t fft_t0 = QNO::Time::micros();
        uint32_t fft_ok = 0U;
        for (uint32_t trial = 0U; trial < 16U; ++trial) {
            const size_t k1 = 3U + (trial * 5U);
            const size_t k2 = 17U + (trial * 4U);
            float time_energy = 0.0f;
            for (size_t n = 0U; n < FFT_N; ++n) {
                const float t = static_cast<float>(n) / static_cast<float>(FFT_N);
                const float s = 1.5f * std::cosf(2.0f * PI_F * static_cast<float>(k1) * t) +
                                0.6f * std::sinf(2.0f * PI_F * static_cast<float>(k2) * t);
                g_fft_orig[n] = s;
                g_fft_re[n] = s;
                g_fft_im[n] = 0.0f;
                time_energy += s * s;
            }
            runFft(g_fft_re, g_fft_im, false);

            size_t peak_bin = 0U;
            float peak_mag = -1.0f;
            float freq_energy = 0.0f;
            bool sym_ok = true;
            for (size_t k = 0U; k < FFT_N; ++k) {
                const float mag2 = g_fft_re[k] * g_fft_re[k] + g_fft_im[k] * g_fft_im[k];
                freq_energy += mag2;
                if (k > 0U && k < (FFT_N / 2U) && mag2 > peak_mag) {
                    peak_mag = mag2;
                    peak_bin = k;
                }
                if (k > 0U && k < (FFT_N / 2U)) {
                    const float m_lo = std::sqrtf(mag2);
                    const float m_hi = std::sqrtf(g_fft_re[FFT_N - k] * g_fft_re[FFT_N - k] +
                                                  g_fft_im[FFT_N - k] * g_fft_im[FFT_N - k]);
                    if (std::fabsf(m_lo - m_hi) > 1e-2f) sym_ok = false;
                }
            }
            freq_energy /= static_cast<float>(FFT_N);
            const bool peak_ok = (peak_bin == k1);
            const bool parseval_ok = (std::fabsf(time_energy - freq_energy) < 1e-2f);

            runFft(g_fft_re, g_fft_im, true);
            float max_err = 0.0f;
            for (size_t n = 0U; n < FFT_N; ++n) {
                const float err = std::fabsf(g_fft_re[n] - g_fft_orig[n]);
                if (err > max_err) max_err = err;
            }
            const bool ifft_ok = (max_err < 1e-3f);

            checkQuiet(peak_ok, "256-pt FFT exact dominant harmonic peak bin");
            checkQuiet(parseval_ok, "256-pt FFT Parseval energy conservation");
            checkQuiet(sym_ok, "256-pt FFT conjugate symmetry |X[k]| == |X[N-k]|");
            checkQuiet(ifft_ok, "256-pt IFFT reconstruction error < 1e-3");
            if (peak_ok) ++fft_ok;
            if (parseval_ok) ++fft_ok;
            if (sym_ok) ++fft_ok;
            if (ifft_ok) ++fft_ok;
        }
        const uint64_t fft_us = QNO::Time::micros() - fft_t0;
        std::printf("  FPU FFT: 16 x 256-pt FFT+IFFT pairs in %lu us\r\n", static_cast<unsigned long>(fft_us));
        summaryCheck(fft_ok == 64U, fft_ok, 64U, "256-pt Radix-2 FFT/IFFT (peak, Parseval, symmetry, round-trip)");

        // 4. FPU Linear Algebra (8x8 Gauss-Jordan Inverse, 8x8 Cholesky, 16x16 MatMul Associativity = 40 sub-cases)
        const uint64_t la_t0 = QNO::Time::micros();
        uint32_t la_ok = 0U;
        uint32_t rng = 0x55AA1234U;
        for (int t = 0; t < 16; ++t) {
            float A[8][8]{};
            float inv[8][8]{};
            for (int r = 0; r < 8; ++r) {
                float row_sum = 0.0f;
                for (int c = 0; c < 8; ++c) {
                    rng = Corpus::nextLcg(rng);
                    const float v = (static_cast<float>(static_cast<int32_t>(rng >> 16) - 32768) / 32768.0f);
                    A[r][c] = v;
                    if (r != c) row_sum += std::fabsf(v);
                }
                A[r][r] = row_sum + 2.5f; //strictly diagonally dominant -> well-conditioned
            }
            bool inv_ok = invert8x8(A, inv);
            if (inv_ok) {
                for (int r = 0; r < 8 && inv_ok; ++r) {
                    for (int c = 0; c < 8; ++c) {
                        float acc = 0.0f;
                        for (int k = 0; k < 8; ++k) acc += A[r][k] * inv[k][c];
                        const float exp = (r == c) ? 1.0f : 0.0f;
                        if (std::fabsf(acc - exp) > 1e-3f) { inv_ok = false; break; }
                    }
                }
            }
            checkQuiet(inv_ok, "8x8 Gauss-Jordan A * A^-1 == I");
            if (inv_ok) ++la_ok;

            //symmetric positive definite S = M^T * M + 4*I -> Cholesky L * L^T == S
            float S[8][8]{};
            float L[8][8]{};
            for (int r = 0; r < 8; ++r) {
                for (int c = 0; c < 8; ++c) {
                    float acc = (r == c) ? 4.0f : 0.0f;
                    for (int k = 0; k < 8; ++k) acc += A[k][r] * A[k][c] * 0.05f;
                    S[r][c] = acc;
                }
            }
            bool chol_ok = cholesky8x8(S, L);
            if (chol_ok) {
                for (int r = 0; r < 8 && chol_ok; ++r) {
                    for (int c = 0; c < 8; ++c) {
                        float acc = 0.0f;
                        for (int k = 0; k < 8; ++k) acc += L[r][k] * L[c][k];
                        if (std::fabsf(acc - S[r][c]) > 1e-3f) { chol_ok = false; break; }
                    }
                }
            }
            checkQuiet(chol_ok, "8x8 Cholesky L * L^T == S");
            if (chol_ok) ++la_ok;
        }
        //8 x 16x16 dense matrix associativity trials: (A*B)*C == A*(B*C)
        for (int t = 0; t < 8; ++t) {
            for (int r = 0; r < 16; ++r) {
                for (int c = 0; c < 16; ++c) {
                    rng = Corpus::nextLcg(rng); g_m16_a[r][c] = static_cast<float>(static_cast<int32_t>(rng >> 20) - 2048) / 2048.0f;
                    rng = Corpus::nextLcg(rng); g_m16_b[r][c] = static_cast<float>(static_cast<int32_t>(rng >> 20) - 2048) / 2048.0f;
                    rng = Corpus::nextLcg(rng); g_m16_c[r][c] = static_cast<float>(static_cast<int32_t>(rng >> 20) - 2048) / 2048.0f;
                }
            }
            mul16x16(g_m16_a, g_m16_b, g_m16_ab);
            mul16x16(g_m16_ab, g_m16_c, g_m16_lhs);
            mul16x16(g_m16_b, g_m16_c, g_m16_bc);
            mul16x16(g_m16_a, g_m16_bc, g_m16_rhs);
            bool assoc_ok = true;
            for (int r = 0; r < 16 && assoc_ok; ++r) {
                for (int c = 0; c < 16; ++c) {
                    if (std::fabsf(g_m16_lhs[r][c] - g_m16_rhs[r][c]) > 1e-3f) { assoc_ok = false; break; }
                }
            }
            checkQuiet(assoc_ok, "16x16 dense FPU matmul associativity (A*B)*C == A*(B*C)");
            if (assoc_ok) ++la_ok;
        }
        const uint64_t la_us = QNO::Time::micros() - la_t0;
        std::printf("  Linear Algebra: 16x inv(8x8) + 16x chol(8x8) + 8x mul(16x16) in %lu us\r\n",
                    static_cast<unsigned long>(la_us));
        summaryCheck(la_ok == 40U, la_ok, 40U, "FPU Linear Algebra (8x8 inverse, Cholesky, 16x16 matmul)");

        // 5. Kalman Filter & Closed-Loop PID Control (24 sub-cases)
        uint32_t ctrl_ok = 0U;
        for (int t = 0; t < 12; ++t) {
            const float dt = 0.05f;
            float x_pos = 0.0f, x_vel = 1.0f + 0.25f * static_cast<float>(t);
            float est_p = 0.0f, est_v = 0.0f;
            float P00 = 10.0f, P01 = 0.0f, P10 = 0.0f, P11 = 10.0f;
            const float q_noise = 0.001f;
            const float r_noise = 1.0f;
            float raw_se = 0.0f, kf_se = 0.0f;
            for (int k = 0; k < 200; ++k) {
                x_pos += x_vel * dt;
                rng = Corpus::nextLcg(rng);
                const float n1 = static_cast<float>(static_cast<int32_t>(rng >> 16) - 32768) / 32768.0f;
                const float z = x_pos + n1 * 1.5f;
                //predict
                est_p += est_v * dt;
                const float nP00 = P00 + dt * (P10 + P01) + dt * dt * P11 + q_noise;
                const float nP01 = P01 + dt * P11;
                const float nP10 = P10 + dt * P11;
                const float nP11 = P11 + q_noise;
                //update
                const float S = nP00 + r_noise;
                const float K0 = nP00 / S;
                const float K1 = nP10 / S;
                const float y = z - est_p;
                est_p += K0 * y;
                est_v += K1 * y;
                P00 = (1.0f - K0) * nP00;
                P01 = (1.0f - K0) * nP01;
                P10 = nP10 - K1 * nP00;
                P11 = nP11 - K1 * nP01;
                if (k >= 50) {
                    raw_se += (z - x_pos) * (z - x_pos);
                    kf_se += (est_p - x_pos) * (est_p - x_pos);
                }
            }
            const bool kf_good = (kf_se * 3.0f < raw_se) && (std::fabsf(est_v - x_vel) < 0.25f);
            checkQuiet(kf_good, "2-state Kalman filter reduces RMSE > 3x & tracks velocity");
            if (kf_good) ++ctrl_ok;
        }
        for (int t = 0; t < 12; ++t) {
            const float target = 10.0f + static_cast<float>(t) * 2.5f;
            const float kp = 2.0f + 0.2f * static_cast<float>(t);
            const float ki = 1.2f + 0.1f * static_cast<float>(t);
            const float kd = 0.6f;
            const float dt = 0.01f;
            float y = 0.0f, dy = 0.0f, integ = 0.0f, prev_e = target;
            for (int step = 0; step < 800; ++step) {
                const float e = target - y;
                integ += e * dt;
                const float deriv = (e - prev_e) / dt;
                prev_e = e;
                const float u = kp * e + ki * integ + kd * deriv;
                //2nd-order damped plant: y'' = u - 1.5*y' - 0.5*y
                const float ddy = u - 1.5f * dy - 0.5f * y;
                dy += ddy * dt;
                y += dy * dt;
            }
            const bool pid_good = (std::fabsf(target - y) < (0.02f * target)) && (std::fabsf(dy) < 0.2f);
            checkQuiet(pid_good, "Closed-loop PID converges within 2% on 2nd-order plant");
            if (pid_good) ++ctrl_ok;
        }
        summaryCheck(ctrl_ok == 24U, ctrl_ok, 24U, "Kalman filter tracking & PID 2nd-order plant convergence");
    }
}
