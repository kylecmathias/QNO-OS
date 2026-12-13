#include "hw_test.hpp"
#include "hw_test_corpus.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "qno_time.hpp"

#include "stm32u5xx_hal.h"

extern RNG_HandleTypeDef hrng;
extern CRC_HandleTypeDef hcrc;
extern HASH_HandleTypeDef hhash;
extern CRYP_HandleTypeDef hcryp;

namespace {
    //software CRC-32/MPEG-2 matching STM32 default CRC hardware (poly 0x04C11DB7, init 0xFFFFFFFF, no reflect)
    uint32_t swCrc32Mpeg2(const uint8_t* data, size_t len) {
        uint32_t crc = 0xFFFFFFFFU;
        for (size_t i = 0U; i < len; ++i) {
            crc ^= static_cast<uint32_t>(data[i]) << 24U;
            for (int b = 0; b < 8; ++b) {
                crc = (crc & 0x80000000U) ? ((crc << 1U) ^ 0x04C11DB7U) : (crc << 1U);
            }
        }
        return crc;
    }

    //independent FIPS 180-4 software SHA-256 for cross-checking STM32 HASH silicon
    struct SwSha256 {
        uint32_t h[8]{};
        uint8_t buf[64]{};
        size_t buf_len = 0U;
        uint64_t total_bits = 0ULL;

        static inline constexpr uint32_t K[64] = {
            0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
            0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
            0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
            0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
            0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
            0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
            0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
            0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
        };

        static uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32U - n)); }

        void init() {
            h[0] = 0x6a09e667U; h[1] = 0xbb67ae85U; h[2] = 0x3c6ef372U; h[3] = 0xa54ff53aU;
            h[4] = 0x510e527fU; h[5] = 0x9b05688cU; h[6] = 0x1f83d9abU; h[7] = 0x5be0cd19U;
            buf_len = 0U;
            total_bits = 0ULL;
        }

        void compress(const uint8_t blk[64]) {
            uint32_t w[64]{};
            for (int i = 0; i < 16; ++i) {
                w[i] = (static_cast<uint32_t>(blk[i * 4]) << 24U) |
                       (static_cast<uint32_t>(blk[i * 4 + 1]) << 16U) |
                       (static_cast<uint32_t>(blk[i * 4 + 2]) << 8U) |
                       static_cast<uint32_t>(blk[i * 4 + 3]);
            }
            for (int i = 16; i < 64; ++i) {
                const uint32_t s0 = rotr(w[i - 15], 7U) ^ rotr(w[i - 15], 18U) ^ (w[i - 15] >> 3U);
                const uint32_t s1 = rotr(w[i - 2], 17U) ^ rotr(w[i - 2], 19U) ^ (w[i - 2] >> 10U);
                w[i] = w[i - 16] + s0 + w[i - 7] + s1;
            }
            uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
            uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
            for (int i = 0; i < 64; ++i) {
                const uint32_t S1 = rotr(e, 6U) ^ rotr(e, 11U) ^ rotr(e, 25U);
                const uint32_t ch = (e & f) ^ ((~e) & g);
                const uint32_t t1 = hh + S1 + ch + K[i] + w[i];
                const uint32_t S0 = rotr(a, 2U) ^ rotr(a, 13U) ^ rotr(a, 22U);
                const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
                const uint32_t t2 = S0 + maj;
                hh = g; g = f; f = e; e = d + t1;
                d = c; c = b; b = a; a = t1 + t2;
            }
            h[0] += a; h[1] += b; h[2] += c; h[3] += d;
            h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
        }

        void update(const uint8_t* data, size_t len) {
            total_bits += static_cast<uint64_t>(len) * 8ULL;
            size_t off = 0U;
            if (buf_len > 0U) {
                const size_t take = (len < (64U - buf_len)) ? len : (64U - buf_len);
                std::memcpy(buf + buf_len, data, take);
                buf_len += take;
                off += take;
                if (buf_len == 64U) {
                    compress(buf);
                    buf_len = 0U;
                }
            }
            while ((len - off) >= 64U) {
                compress(data + off);
                off += 64U;
            }
            if (off < len) {
                buf_len = len - off;
                std::memcpy(buf, data + off, buf_len);
            }
        }

        void finish(uint8_t out[32]) {
            buf[buf_len++] = 0x80U;
            if (buf_len > 56U) {
                std::memset(buf + buf_len, 0, 64U - buf_len);
                compress(buf);
                buf_len = 0U;
            }
            std::memset(buf + buf_len, 0, 56U - buf_len);
            for (int i = 0; i < 8; ++i) {
                buf[56 + i] = static_cast<uint8_t>((total_bits >> (56 - i * 8)) & 0xFFU);
            }
            compress(buf);
            for (int i = 0; i < 8; ++i) {
                out[i * 4 + 0] = static_cast<uint8_t>((h[i] >> 24U) & 0xFFU);
                out[i * 4 + 1] = static_cast<uint8_t>((h[i] >> 16U) & 0xFFU);
                out[i * 4 + 2] = static_cast<uint8_t>((h[i] >> 8U) & 0xFFU);
                out[i * 4 + 3] = static_cast<uint8_t>(h[i] & 0xFFU);
            }
        }

        static void hash(const uint8_t* data, size_t len, uint8_t out[32]) {
            SwSha256 ctx{};
            ctx.init();
            ctx.update(data, len);
            ctx.finish(out);
        }
    };

    inline constexpr size_t TRNG_WORDS = 4096U; //16 KB true entropy
    alignas(4) uint32_t g_trng_buf[TRNG_WORDS]{};
    alignas(4) uint8_t g_aes_pt[4096]{};
    alignas(4) uint8_t g_aes_ct[4096]{};
    alignas(4) uint8_t g_aes_dec[4096]{};

    uint32_t popcnt32(uint32_t v) { return static_cast<uint32_t>(__builtin_popcount(v)); }

    bool hwAesConfig(uint32_t algo, const uint32_t key[4], const uint32_t* iv) {
        hcryp.Init.DataType = CRYP_BYTE_SWAP;
        hcryp.Init.KeySize = CRYP_KEYSIZE_128B;
        hcryp.Init.pKey = const_cast<uint32_t*>(key);
        hcryp.Init.pInitVect = const_cast<uint32_t*>(iv);
        hcryp.Init.Algorithm = algo;
        hcryp.Init.DataWidthUnit = CRYP_DATAWIDTHUNIT_BYTE;
        hcryp.Init.HeaderWidthUnit = CRYP_DATAWIDTHUNIT_WORD;
        hcryp.Init.KeyIVConfigSkip = CRYP_KEYIVCONFIG_ALWAYS;
        hcryp.Init.KeyMode = CRYP_KEYMODE_NORMAL;
        return HAL_CRYP_Init(&hcryp) == HAL_OK;
    }

    bool verifyFlashCorpusRegion(const uint32_t* base, size_t words, uint32_t seed, uint32_t regions) {
        uint32_t s = seed;
        const size_t chunk = words / regions;
        uint32_t ok = 0U;
        for (uint32_t r = 0U; r < regions; ++r) {
            bool good = true;
            const size_t start = r * chunk;
            const size_t end = (r + 1U == regions) ? words : (start + chunk);
            for (size_t i = start; i < end; ++i) {
                s = HwTest::Corpus::nextLcg(s);
                if (base[i] != s) good = false;
            }
            HwTest::checkQuiet(good, "Dual-bank Flash corpus LCG integrity region");
            if (good) ++ok;
        }
        return ok == regions;
    }
}

namespace HwTest {
    void runCryptoSiliconTests() {
        section("SILICON CRYPTO & DUAL-BANK FLASH (TRNG, HW CRC-32, HW SHA-256, HW AES-128, ICACHE)");

        // 1. Hardware TRNG (16 KB true analog ring-oscillator entropy + 68 statistical checks)
        const uint64_t trng_t0 = QNO::Time::micros();
        uint32_t trng_hal_ok = 0U;
        for (size_t i = 0U; i < TRNG_WORDS; ++i) {
            uint32_t w = 0U;
            if (HAL_RNG_GenerateRandomNumber(&hrng, &w) == HAL_OK) {
                g_trng_buf[i] = w;
                ++trng_hal_ok;
            }
        }
        const uint64_t trng_us = QNO::Time::micros() - trng_t0;
        const uint32_t trng_kbps = (trng_us > 0ULL) ? static_cast<uint32_t>((TRNG_WORDS * 4ULL * 1000ULL) / trng_us) : 0U;
        std::printf("  TRNG: 16 KB entropy in %lu us (~%lu KB/s)\r\n",
                    static_cast<unsigned long>(trng_us), static_cast<unsigned long>(trng_kbps));
        check(trng_hal_ok == TRNG_WORDS, "Hardware TRNG generated 4,096 x 32-bit entropy words");

        uint32_t trng_sub_ok = 0U;
        uint32_t total_ones = 0U;
        uint32_t nibble_hist[16]{};
        uint32_t byte_hist[256]{};
        const uint8_t* trng_bytes = reinterpret_cast<const uint8_t*>(g_trng_buf);

        //32 x 512-byte chunk monobit + zero/all-FF checks (64 quiet cases)
        for (uint32_t c = 0U; c < 32U; ++c) {
            uint32_t ones = 0U;
            bool bad_word = false;
            for (uint32_t j = 0U; j < 128U; ++j) {
                const uint32_t w = g_trng_buf[c * 128U + j];
                ones += popcnt32(w);
                if (w == 0U || w == 0xFFFFFFFFU) bad_word = true;
            }
            total_ones += ones;
            const bool monobit_ok = (ones >= 1800U && ones <= 2296U);
            checkQuiet(monobit_ok, "TRNG 512B chunk monobit balance");
            checkQuiet(!bad_word, "TRNG 512B chunk has no degenerate 0/0xFFFFFFFF words");
            if (monobit_ok) ++trng_sub_ok;
            if (!bad_word) ++trng_sub_ok;
        }
        for (size_t i = 0U; i < TRNG_WORDS * 4U; ++i) {
            const uint8_t b = trng_bytes[i];
            ++byte_hist[b];
            ++nibble_hist[b & 0x0FU];
            ++nibble_hist[(b >> 4U) & 0x0FU];
        }
        //4-bit poker chi-square test across 32,768 nibbles (expected 2048 each)
        float chi2 = 0.0f;
        for (int n = 0; n < 16; ++n) {
            const float diff = static_cast<float>(nibble_hist[n]) - 2048.0f;
            chi2 += (diff * diff) / 2048.0f;
        }
        float shannon = 0.0f;
        const float inv_n = 1.0f / static_cast<float>(TRNG_WORDS * 4U);
        for (int b = 0; b < 256; ++b) {
            if (byte_hist[b] > 0U) {
                const float p = static_cast<float>(byte_hist[b]) * inv_n;
                shannon -= p * std::log2f(p);
            }
        }
        bool dup64 = false;
        for (size_t i = 0U; i + 2U < TRNG_WORDS; i += 2U) {
            if (g_trng_buf[i] == g_trng_buf[i + 2U] && g_trng_buf[i + 1U] == g_trng_buf[i + 3U]) dup64 = true;
        }
        const bool global_mono = (total_ones >= 64000U && total_ones <= 67072U);
        const bool poker_ok = (chi2 < 50.0f);
        const bool entropy_ok = (shannon >= 7.90f);
        checkQuiet(global_mono, "TRNG global 131,072-bit monobit balance");
        checkQuiet(poker_ok, "TRNG 4-bit poker chi-square test");
        checkQuiet(entropy_ok, "TRNG Shannon byte entropy >= 7.90 bits/byte");
        checkQuiet(!dup64, "TRNG zero adjacent duplicate 64-bit blocks");
        if (global_mono) ++trng_sub_ok;
        if (poker_ok) ++trng_sub_ok;
        if (entropy_ok) ++trng_sub_ok;
        if (!dup64) ++trng_sub_ok;
        std::printf("  TRNG Stats: ones=%lu/131072, poker_chi2=%d.%02d, entropy=%d.%02d bits/B\r\n",
                    static_cast<unsigned long>(total_ones),
                    static_cast<int>(chi2), static_cast<int>((chi2 - static_cast<int>(chi2)) * 100.0f),
                    static_cast<int>(shannon), static_cast<int>((shannon - static_cast<int>(shannon)) * 100.0f));
        summaryCheck(trng_sub_ok == 68U, trng_sub_ok, 68U, "TRNG statistical & entropy battery (monobit/poker/Shannon)");

        // 2. Hardware CRC-32 vs Software MPEG-2 CRC-32 (64 size/alignment cases + 128 x 4KB Flash pages = 192 sub-cases)
        uint32_t crc_edge_ok = 0U;
        const uint8_t* flash_cbytes = reinterpret_cast<const uint8_t*>(Corpus::qno_flash_crypto_corpus);
        for (uint32_t i = 0U; i < 64U; ++i) {
            const size_t align_off = i & 3U;
            const size_t len = (i < 16U) ? (i + 1U) : ((i * 61U) % 4093U + 1U);
            const uint8_t* ptr = flash_cbytes + (i * 131U) + align_off;
            const uint32_t hw = HAL_CRC_Calculate(&hcrc, reinterpret_cast<uint32_t*>(const_cast<uint8_t*>(ptr)), len);
            const uint32_t sw = swCrc32Mpeg2(ptr, len);
            const bool match = (hw == sw);
            checkQuiet(match, "HW CRC-32 matches SW MPEG-2 across sizes & unaligned offsets");
            if (match) ++crc_edge_ok;
        }
        summaryCheck(crc_edge_ok == 64U, crc_edge_ok, 64U, "HW CRC-32 vs SW MPEG-2 (64 sizes & +0..+3 alignments)");

        uint32_t crc_page_ok = 0U;
        const uint64_t crc_hw_t0 = QNO::Time::micros();
        uint32_t hw_page_crcs[128]{};
        for (uint32_t p = 0U; p < 128U; ++p) {
            const uint8_t* page = flash_cbytes + (p * 4096U);
            hw_page_crcs[p] = HAL_CRC_Calculate(&hcrc, reinterpret_cast<uint32_t*>(const_cast<uint8_t*>(page)), 4096U);
        }
        const uint64_t crc_hw_us = QNO::Time::micros() - crc_hw_t0;

        const uint64_t crc_sw_t0 = QNO::Time::micros();
        for (uint32_t p = 0U; p < 128U; ++p) {
            const uint8_t* page = flash_cbytes + (p * 4096U);
            const uint32_t sw = swCrc32Mpeg2(page, 4096U);
            const bool match = (hw_page_crcs[p] == sw);
            checkQuiet(match, "HW CRC-32 matches SW on 4KB Flash corpus page");
            if (match) ++crc_page_ok;
        }
        const uint64_t crc_sw_us = QNO::Time::micros() - crc_sw_t0;

        //verify incremental HAL_CRC_Accumulate across 4 chunks matches single-shot 16 KB
        const uint32_t crc_single = HAL_CRC_Calculate(&hcrc, reinterpret_cast<uint32_t*>(const_cast<uint8_t*>(flash_cbytes)), 16384U);
        uint32_t crc_acc = HAL_CRC_Calculate(&hcrc, reinterpret_cast<uint32_t*>(const_cast<uint8_t*>(flash_cbytes)), 4096U);
        for (uint32_t k = 1U; k < 4U; ++k) {
            crc_acc = HAL_CRC_Accumulate(&hcrc, reinterpret_cast<uint32_t*>(const_cast<uint8_t*>(flash_cbytes + k * 4096U)), 4096U);
        }
        check(crc_single == crc_acc, "HAL_CRC_Accumulate 4x4KB matches single-shot 16KB CRC-32");
        std::printf("  CRC-32 512 KB Flash: HW=%lu us vs SW=%lu us (%lux speedup)\r\n",
                    static_cast<unsigned long>(crc_hw_us),
                    static_cast<unsigned long>(crc_sw_us),
                    static_cast<unsigned long>((crc_hw_us > 0ULL) ? (crc_sw_us / crc_hw_us) : 0ULL));
        summaryCheck(crc_page_ok == 128U, crc_page_ok, 128U, "HW CRC-32 verified 128 x 4KB (512 KB) Flash pages");

        // 3. Hardware SHA-256 vs FIPS 180-4 Vectors & SW SHA-256 (80 sub-cases)
        hhash.Init.DataType = HASH_DATATYPE_8B;
        check(HAL_HASH_Init(&hhash) == HAL_OK, "Hardware HASH peripheral configured for 8-bit SHA-256");

        uint32_t sha_vec_ok = 0U;
        uint8_t hw_dig[32]{};
        uint8_t sw_dig[32]{};

        //NIST Vector 1: ""
        static const uint8_t NIST_EMPTY[32] = {
            0xe3,0xb0,0xc4,0x42,0x98,0xfc,0x1c,0x14,0x9a,0xfb,0xf4,0xc8,0x99,0x6f,0xb9,0x24,
            0x27,0xae,0x41,0xe4,0x64,0x9b,0x93,0x4c,0xa4,0x95,0x99,0x1b,0x78,0x52,0xb8,0x55
        };
        const uint8_t dummy = 0U;
        const bool v1 = (HAL_HASHEx_SHA256_Start(&hhash, &dummy, 0U, hw_dig, 1000U) == HAL_OK) &&
                        (std::memcmp(hw_dig, NIST_EMPTY, 32U) == 0);
        checkQuiet(v1, "HW SHA-256 NIST empty string vector");
        if (v1) ++sha_vec_ok;

        //NIST Vector 2: "abc"
        static const uint8_t NIST_ABC[32] = {
            0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,
            0xb0,0x03,0x61,0xa3,0x96,0x17,0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad
        };
        const uint8_t msg_abc[3] = { 'a', 'b', 'c' };
        const bool v2 = (HAL_HASHEx_SHA256_Start(&hhash, msg_abc, 3U, hw_dig, 1000U) == HAL_OK) &&
                        (std::memcmp(hw_dig, NIST_ABC, 32U) == 0);
        checkQuiet(v2, "HW SHA-256 NIST 'abc' vector");
        if (v2) ++sha_vec_ok;

        //NIST Vector 3: 56-byte multi-block string
        static const uint8_t NIST_56[32] = {
            0x24,0x8d,0x6a,0x61,0xd2,0x06,0x38,0xb8,0xe5,0xc0,0x26,0x93,0x0c,0x3e,0x60,0x39,
            0xa3,0x3c,0xe4,0x59,0x64,0xff,0x21,0x67,0xf6,0xec,0xed,0xd4,0x19,0xdb,0x06,0xc1
        };
        const char* msg56 = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        const bool v3 = (HAL_HASHEx_SHA256_Start(&hhash, reinterpret_cast<const uint8_t*>(msg56), 56U, hw_dig, 1000U) == HAL_OK) &&
                        (std::memcmp(hw_dig, NIST_56, 32U) == 0);
        checkQuiet(v3, "HW SHA-256 NIST 56-byte two-block vector");
        if (v3) ++sha_vec_ok;

        //NIST Vector 4: 1,000,000 x 'a' via incremental HAL_HASHEx_SHA256_Accmlt (1000 x 1000B)
        static const uint8_t NIST_1M[32] = {
            0xcd,0xc7,0x6e,0x5c,0x99,0x14,0xfb,0x92,0x81,0xa1,0xc7,0xe2,0x84,0xd7,0x3e,0x67,
            0xf1,0x80,0x9a,0x48,0xa4,0x97,0x20,0x0e,0x04,0x6d,0x39,0xcc,0xc7,0x11,0x2c,0xd0
        };
        std::memset(g_aes_pt, 'a', 1000U);
        bool acc_ok = true;
        for (int blk = 0; blk < 999; ++blk) {
            if (HAL_HASHEx_SHA256_Accmlt(&hhash, g_aes_pt, 1000U) != HAL_OK) { acc_ok = false; break; }
        }
        if (acc_ok && HAL_HASHEx_SHA256_Accmlt_End(&hhash, g_aes_pt, 1000U, hw_dig, 1000U) != HAL_OK) {
            acc_ok = false;
        }
        const bool v4 = acc_ok && (std::memcmp(hw_dig, NIST_1M, 32U) == 0);
        checkQuiet(v4, "HW SHA-256 NIST 1,000,000 x 'a' incremental streaming vector");
        if (v4) ++sha_vec_ok;

        //12 SHA-256 padding boundary lengths (54..66, 119..129) HW vs SW
        static constexpr size_t SHA_LENS[12] = { 1U, 15U, 54U, 55U, 56U, 63U, 64U, 65U, 119U, 120U, 128U, 129U };
        for (size_t i = 0U; i < 12U; ++i) {
            const uint8_t* src = flash_cbytes + (i * 256U);
            const bool h_ok = (HAL_HASHEx_SHA256_Start(&hhash, src, SHA_LENS[i], hw_dig, 1000U) == HAL_OK);
            SwSha256::hash(src, SHA_LENS[i], sw_dig);
            const bool match = h_ok && (std::memcmp(hw_dig, sw_dig, 32U) == 0);
            checkQuiet(match, "HW SHA-256 matches SW on padding boundary length");
            if (match) ++sha_vec_ok;
        }
        summaryCheck(sha_vec_ok == 16U, sha_vec_ok, 16U, "HW SHA-256 FIPS 180-4 vectors (incl. 1MB stream) & boundary lengths");

        //64 x 4 KB Flash pages (256 KB) HW SHA-256 vs SW SHA-256 + throughput benchmark
        uint32_t sha_page_ok = 0U;
        uint64_t sha_hw_us = 0ULL;
        uint64_t sha_sw_us = 0ULL;
        for (uint32_t p = 0U; p < 64U; ++p) {
            const uint8_t* page = flash_cbytes + (p * 8192U);
            const uint64_t th0 = QNO::Time::micros();
            const bool h_ok = (HAL_HASHEx_SHA256_Start(&hhash, page, 4096U, hw_dig, 1000U) == HAL_OK);
            sha_hw_us += (QNO::Time::micros() - th0);

            const uint64_t ts0 = QNO::Time::micros();
            SwSha256::hash(page, 4096U, sw_dig);
            sha_sw_us += (QNO::Time::micros() - ts0);

            const bool match = h_ok && (std::memcmp(hw_dig, sw_dig, 32U) == 0);
            checkQuiet(match, "HW SHA-256 matches SW on 4KB Flash page");
            if (match) ++sha_page_ok;
        }
        //full 512 KB single-pass HW SHA-256 benchmark
        const uint64_t sha_full_t0 = QNO::Time::micros();
        const bool sha_full_ok = (HAL_HASHEx_SHA256_Start(&hhash, flash_cbytes, Corpus::CRYPTO_BYTES, hw_dig, 2000U) == HAL_OK);
        const uint64_t sha_full_us = QNO::Time::micros() - sha_full_t0;
        const uint32_t sha_mbps_x10 = (sha_full_us > 0ULL) ? static_cast<uint32_t>((static_cast<uint64_t>(Corpus::CRYPTO_BYTES) * 10ULL) / sha_full_us) : 0U;
        std::printf("  SHA-256 256 KB: HW=%lu us vs SW=%lu us | 512 KB HW=%lu us (~%lu.%lu MB/s)\r\n",
                    static_cast<unsigned long>(sha_hw_us),
                    static_cast<unsigned long>(sha_sw_us),
                    static_cast<unsigned long>(sha_full_us),
                    static_cast<unsigned long>(sha_mbps_x10 / 10U),
                    static_cast<unsigned long>(sha_mbps_x10 % 10U));
        check(sha_full_ok, "HW SHA-256 hashed entire 512 KB Flash crypto corpus");
        summaryCheck(sha_page_ok == 64U, sha_page_ok, 64U, "HW SHA-256 bit-exact match vs SW on 64 x 4KB Flash pages");

        // 4. Hardware AES-128 (NIST SP 800-38A ECB/CBC/CTR + 64 TRNG round-trips + avalanche + 128 KB bulk)
        static const uint32_t NIST_KEY[4] = { 0x2b7e1516U, 0x28aed2a6U, 0xabf71588U, 0x09cf4f3cU };
        static const uint32_t NIST_CBC_IV[4] = { 0x00010203U, 0x04050607U, 0x08090a0bU, 0x0c0d0e0fU };
        static const uint32_t NIST_CTR_IV[4] = { 0xf0f1f2f3U, 0xf4f5f6f7U, 0xf8f9fafbU, 0xfcfdfeffU };
        alignas(4) static const uint8_t NIST_PT[16] = {
            0x6b,0xc1,0xbe,0xe2,0x2e,0x40,0x9f,0x96,0xe9,0x3d,0x7e,0x11,0x73,0x93,0x17,0x2a
        };
        alignas(4) static const uint8_t NIST_ECB_CT[16] = {
            0x3a,0xd7,0x7b,0xb4,0x0d,0x7a,0x36,0x60,0xa8,0x9e,0xca,0xf3,0x24,0x66,0xef,0x97
        };
        alignas(4) static const uint8_t NIST_CBC_CT[16] = {
            0x76,0x49,0xab,0xac,0x81,0x19,0xb2,0x46,0xce,0xe9,0x8e,0x9b,0x12,0xe9,0x19,0x7d
        };
        alignas(4) static const uint8_t NIST_CTR_CT[16] = {
            0x87,0x4d,0x61,0x91,0xb6,0x20,0xe3,0x26,0x1b,0xef,0x68,0x64,0x99,0x0d,0xb6,0xce
        };

        std::memcpy(g_aes_pt, NIST_PT, 16U);
        bool ecb_nist = hwAesConfig(CRYP_AES_ECB, NIST_KEY, nullptr) &&
                        (HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), 16U, reinterpret_cast<uint32_t*>(g_aes_ct), 1000U) == HAL_OK) &&
                        (std::memcmp(g_aes_ct, NIST_ECB_CT, 16U) == 0) &&
                        (HAL_CRYP_Decrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_ct), 16U, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U) == HAL_OK) &&
                        (std::memcmp(g_aes_dec, NIST_PT, 16U) == 0);
        check(ecb_nist, "HW AES-128-ECB matches NIST SP 800-38A F.1.1 encrypt + decrypt");

        bool cbc_nist = hwAesConfig(CRYP_AES_CBC, NIST_KEY, NIST_CBC_IV) &&
                        (HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), 16U, reinterpret_cast<uint32_t*>(g_aes_ct), 1000U) == HAL_OK) &&
                        (std::memcmp(g_aes_ct, NIST_CBC_CT, 16U) == 0) &&
                        hwAesConfig(CRYP_AES_CBC, NIST_KEY, NIST_CBC_IV) &&
                        (HAL_CRYP_Decrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_ct), 16U, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U) == HAL_OK) &&
                        (std::memcmp(g_aes_dec, NIST_PT, 16U) == 0);
        check(cbc_nist, "HW AES-128-CBC matches NIST SP 800-38A F.2.1 encrypt + decrypt");

        bool ctr_nist = hwAesConfig(CRYP_AES_CTR, NIST_KEY, NIST_CTR_IV) &&
                        (HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), 16U, reinterpret_cast<uint32_t*>(g_aes_ct), 1000U) == HAL_OK) &&
                        (std::memcmp(g_aes_ct, NIST_CTR_CT, 16U) == 0) &&
                        hwAesConfig(CRYP_AES_CTR, NIST_KEY, NIST_CTR_IV) &&
                        (HAL_CRYP_Decrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_ct), 16U, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U) == HAL_OK) &&
                        (std::memcmp(g_aes_dec, NIST_PT, 16U) == 0);
        check(ctr_nist, "HW AES-128-CTR matches NIST SP 800-38A F.5.1 encrypt + decrypt");

        //64 TRNG-keyed multi-mode AES round-trips (ECB/CBC/CTR, 16 B..4096 B, incl. in-place & avalanche)
        uint32_t aes_rt_ok = 0U;
        for (uint32_t t = 0U; t < 64U; ++t) {
            const uint32_t mode = (t % 3U == 0U) ? CRYP_AES_ECB : ((t % 3U == 1U) ? CRYP_AES_CBC : CRYP_AES_CTR);
            const uint32_t key[4] = { g_trng_buf[t * 8U], g_trng_buf[t * 8U + 1U], g_trng_buf[t * 8U + 2U], g_trng_buf[t * 8U + 3U] };
            const uint32_t iv[4] = { g_trng_buf[t * 8U + 4U], g_trng_buf[t * 8U + 5U], g_trng_buf[t * 8U + 6U], g_trng_buf[t * 8U + 7U] };
            const uint16_t sz = static_cast<uint16_t>(((t % 16U) + 1U) * 16U * ((t >= 48U) ? 16U : 1U));
            std::memcpy(g_aes_pt, flash_cbytes + (t * 4096U), sz);
            bool ok = hwAesConfig(mode, key, (mode == CRYP_AES_ECB) ? nullptr : iv);
            if (ok) {
                ok = (HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), sz, reinterpret_cast<uint32_t*>(g_aes_ct), 1000U) == HAL_OK);
            }
            if (ok && std::memcmp(g_aes_pt, g_aes_ct, sz) == 0) ok = false;
            if (ok) {
                //re-init key/IV before decrypt; test in-place on odd trials
                ok = hwAesConfig(mode, key, (mode == CRYP_AES_ECB) ? nullptr : iv);
                if (ok) {
                    if ((t & 1U) != 0U) {
                        std::memcpy(g_aes_dec, g_aes_ct, sz);
                        ok = (HAL_CRYP_Decrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_dec), sz, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U) == HAL_OK);
                    } else {
                        ok = (HAL_CRYP_Decrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_ct), sz, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U) == HAL_OK);
                    }
                }
            }
            if (ok && std::memcmp(g_aes_pt, g_aes_dec, sz) != 0) ok = false;
            checkQuiet(ok, "HW AES-128 TRNG-keyed round-trip");
            if (ok) ++aes_rt_ok;
        }
        summaryCheck(aes_rt_ok == 64U, aes_rt_ok, 64U, "HW AES-128 ECB/CBC/CTR 64 TRNG-keyed round-trips (incl. in-place)");

        //AES avalanche test: flipping 1 plaintext bit flips ~50% (35..93) of 128 ciphertext bits
        std::memcpy(g_aes_pt, NIST_PT, 16U);
        hwAesConfig(CRYP_AES_ECB, NIST_KEY, nullptr);
        HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), 16U, reinterpret_cast<uint32_t*>(g_aes_ct), 1000U);
        g_aes_pt[0] ^= 0x01U;
        hwAesConfig(CRYP_AES_ECB, NIST_KEY, nullptr);
        HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), 16U, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U);
        uint32_t diff_bits = 0U;
        for (int i = 0; i < 16; ++i) diff_bits += popcnt32(static_cast<uint32_t>(g_aes_ct[i] ^ g_aes_dec[i]));
        check(diff_bits >= 35U && diff_bits <= 93U, "HW AES-128 1-bit plaintext flip avalanche criterion (~50% bits)");

        //128 KB bulk AES-CBC encrypt+decrypt throughput benchmark from Flash Bank 1/2
        const uint64_t aes_t0 = QNO::Time::micros();
        uint32_t bulk_ok = 0U;
        for (uint32_t p = 0U; p < 32U; ++p) {
            std::memcpy(g_aes_pt, flash_cbytes + p * 4096U, 4096U);
            bool ok = hwAesConfig(CRYP_AES_CBC, NIST_KEY, NIST_CBC_IV) &&
                      (HAL_CRYP_Encrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_pt), 4096U, reinterpret_cast<uint32_t*>(g_aes_ct), 1000U) == HAL_OK) &&
                      hwAesConfig(CRYP_AES_CBC, NIST_KEY, NIST_CBC_IV) &&
                      (HAL_CRYP_Decrypt(&hcryp, reinterpret_cast<uint32_t*>(g_aes_ct), 4096U, reinterpret_cast<uint32_t*>(g_aes_dec), 1000U) == HAL_OK) &&
                      (std::memcmp(g_aes_pt, g_aes_dec, 4096U) == 0);
            checkQuiet(ok, "HW AES-128-CBC 4KB bulk page round-trip");
            if (ok) ++bulk_ok;
        }
        const uint64_t aes_us = QNO::Time::micros() - aes_t0;
        std::printf("  AES-128-CBC 128 KB enc+dec (256 KB crypto): %lu us (~%lu KB/s)\r\n",
                    static_cast<unsigned long>(aes_us),
                    static_cast<unsigned long>((aes_us > 0ULL) ? ((256ULL * 1000000ULL) / aes_us) : 0ULL));
        summaryCheck(bulk_ok == 32U, bulk_ok, 32U, "HW AES-128-CBC 128 KB bulk Flash-to-RAM round-trip");

        // 5. Dual-Bank Flash (Bank 1 + Bank 2) & ICACHE Verification (48 sub-cases)
        const uintptr_t crypto_start = reinterpret_cast<uintptr_t>(Corpus::qno_flash_crypto_corpus);
        const uintptr_t rail_end = reinterpret_cast<uintptr_t>(Corpus::qno_flash_rail_corpus) + Corpus::RAIL_BYTES;
        check(crypto_start >= Corpus::FLASH_BANK1_BASE && crypto_start < Corpus::FLASH_BANK2_BASE,
              "Flash corpus begins in STM32U585 Bank 1 (0x08000000..0x080FFFFF)");
        check(rail_end > Corpus::FLASH_BANK2_BASE && rail_end <= Corpus::FLASH_END_ADDR,
              "Flash corpus & firmware span deep into STM32U585 Bank 2 (>= 0x08100000)");
        check((ICACHE->CR & ICACHE_CR_EN) != 0U, "STM32U585 8 KB ICACHE actively enabled");

        const uint64_t fl_t0 = QNO::Time::micros();
        const bool c_ok = verifyFlashCorpusRegion(Corpus::qno_flash_crypto_corpus, Corpus::CRYPTO_WORDS, Corpus::CRYPTO_SEED, 16U);
        const bool d_ok = verifyFlashCorpusRegion(Corpus::qno_flash_dsp_corpus, Corpus::DSP_WORDS, Corpus::DSP_SEED, 16U);
        const bool r_ok = verifyFlashCorpusRegion(Corpus::qno_flash_rail_corpus, Corpus::RAIL_WORDS, Corpus::RAIL_SEED, 16U);
        const uint64_t fl_us = QNO::Time::micros() - fl_t0;
        const uint32_t fl_mbps = (fl_us > 0ULL) ? static_cast<uint32_t>((static_cast<uint64_t>(Corpus::TOTAL_BYTES) * 10ULL) / fl_us) : 0U;
        std::printf("  Dual-Bank Flash XIP verify (1,280 KB): %lu us (~%lu.%lu MB/s)\r\n",
                    static_cast<unsigned long>(fl_us),
                    static_cast<unsigned long>(fl_mbps / 10U),
                    static_cast<unsigned long>(fl_mbps % 10U));
        summaryCheck(c_ok && d_ok && r_ok,
                     (c_ok ? 16U : 0U) + (d_ok ? 16U : 0U) + (r_ok ? 16U : 0U),
                     48U,
                     "1,280 KB Dual-Bank Flash XIP bit-exact verification (Bank 1 + Bank 2)");
    }
}
