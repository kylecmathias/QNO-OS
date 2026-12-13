#pragma once

#include <cstddef>
#include <cstdint>

namespace HwTest::Corpus {
    inline constexpr size_t CRYPTO_WORDS = 131072U; //512 KB
    inline constexpr size_t CRYPTO_BYTES = CRYPTO_WORDS * sizeof(uint32_t);
    inline constexpr uint32_t CRYPTO_SEED = 0x13579BDFU;

    inline constexpr size_t DSP_WORDS = 98304U; //384 KB (196,608 Q15 samples)
    inline constexpr size_t DSP_BYTES = DSP_WORDS * sizeof(uint32_t);
    inline constexpr uint32_t DSP_SEED = 0x2468ACE1U;

    inline constexpr size_t RAIL_WORDS = 98304U; //384 KB (deep into Flash Bank 2)
    inline constexpr size_t RAIL_BYTES = RAIL_WORDS * sizeof(uint32_t);
    inline constexpr uint32_t RAIL_SEED = 0xC0FFEE42U;

    inline constexpr size_t TOTAL_BYTES = CRYPTO_BYTES + DSP_BYTES + RAIL_BYTES; //1,280 KB
    inline constexpr uintptr_t FLASH_BANK1_BASE = 0x08000000U;
    inline constexpr uintptr_t FLASH_BANK2_BASE = 0x08100000U;
    inline constexpr uintptr_t FLASH_END_ADDR = 0x08200000U;

    //deterministic LCG matching the assembler-emitted .rodata corpus
    inline constexpr uint32_t nextLcg(uint32_t s) {
        return static_cast<uint32_t>((s * 1664525UL) + 1013904223UL);
    }

    extern "C" {
        extern const uint32_t qno_flash_crypto_corpus[CRYPTO_WORDS];
        extern const uint32_t qno_flash_dsp_corpus[DSP_WORDS];
        extern const uint32_t qno_flash_rail_corpus[RAIL_WORDS];
    }
}
