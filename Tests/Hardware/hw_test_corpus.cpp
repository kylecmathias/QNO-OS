#include "hw_test_corpus.hpp"

//deterministic 1,280 KB dual-bank Flash .rodata corpus (512 KB crypto + 384 KB DSP + 384 KB Rail)
//emitted via GNU assembler .rept so compilation takes <0.2s while filling STM32U585 Bank 1 & Bank 2
asm(
    ".macro qno_emit8\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".set _s, (_s * 1664525 + 1013904223) & 0xFFFFFFFF\n"
    ".word _s\n"
    ".endm\n"

    ".section .rodata.qno_corpus_crypto,\"a\",%progbits\n"
    ".balign 4\n"
    ".global qno_flash_crypto_corpus\n"
    "qno_flash_crypto_corpus:\n"
    ".set _s, 0x13579BDF\n"
    ".rept 16384\n" //16384 * 8 = 131072 words = 512 KB
    "qno_emit8\n"
    ".endr\n"

    ".section .rodata.qno_corpus_dsp,\"a\",%progbits\n"
    ".balign 4\n"
    ".global qno_flash_dsp_corpus\n"
    "qno_flash_dsp_corpus:\n"
    ".set _s, 0x2468ACE1\n"
    ".rept 12288\n" //12288 * 8 = 98304 words = 384 KB
    "qno_emit8\n"
    ".endr\n"

    ".section .rodata.qno_corpus_rail,\"a\",%progbits\n"
    ".balign 4\n"
    ".global qno_flash_rail_corpus\n"
    "qno_flash_rail_corpus:\n"
    ".set _s, 0xC0FFEE42\n"
    ".rept 12288\n" //12288 * 8 = 98304 words = 384 KB
    "qno_emit8\n"
    ".endr\n"
    ".text\n"
);
