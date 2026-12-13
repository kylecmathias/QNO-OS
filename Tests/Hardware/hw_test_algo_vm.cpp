#include "hw_test.hpp"
#include "hw_test_corpus.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>

#include "qno_time.hpp"

namespace {
    // =========================================================================
    //  1. QnoVM: 32-bit Register Bytecode Virtual Machine (16 regs, call stack)
    // =========================================================================
    enum Op : uint8_t {
        OP_HALT = 0, OP_MOVI, OP_MOV, OP_ADD, OP_SUB, OP_MUL, OP_MOD, OP_XOR,
        OP_AND, OP_SHR, OP_CMP, OP_JMP, OP_JZ, OP_JNZ, OP_JLT, OP_CALL, OP_RET,
        OP_LD, OP_ST
    };

    struct Instr {
        uint8_t op;
        uint8_t rd;
        uint8_t ra;
        uint8_t rb;
        int32_t imm;
    };

    struct QnoVm {
        uint32_t r[16]{};
        uint32_t mem[128]{};
        uint32_t cstack[32]{};
        uint32_t sp = 0U;
        uint32_t pc = 0U;
        int32_t cmp_flag = 0;

        bool run(const Instr* prog, size_t len, uint32_t max_steps = 50000U) {
            pc = 0U;
            sp = 0U;
            cmp_flag = 0;
            for (uint32_t step = 0U; step < max_steps; ++step) {
                if (pc >= len) return false;
                const Instr& ins = prog[pc++];
                switch (static_cast<Op>(ins.op)) {
                    case OP_HALT: return true;
                    case OP_MOVI: r[ins.rd] = static_cast<uint32_t>(ins.imm); break;
                    case OP_MOV:  r[ins.rd] = r[ins.ra]; break;
                    case OP_ADD:  r[ins.rd] = r[ins.ra] + r[ins.rb]; break;
                    case OP_SUB:  r[ins.rd] = r[ins.ra] - r[ins.rb]; break;
                    case OP_MUL:  r[ins.rd] = r[ins.ra] * r[ins.rb]; break;
                    case OP_MOD:  if (r[ins.rb] == 0U) return false; r[ins.rd] = r[ins.ra] % r[ins.rb]; break;
                    case OP_XOR:  r[ins.rd] = r[ins.ra] ^ r[ins.rb]; break;
                    case OP_AND:  r[ins.rd] = r[ins.ra] & r[ins.rb]; break;
                    case OP_SHR:  r[ins.rd] = r[ins.ra] >> (r[ins.rb] & 31U); break;
                    case OP_CMP:  cmp_flag = (r[ins.ra] == r[ins.rb]) ? 0 : ((r[ins.ra] < r[ins.rb]) ? -1 : 1); break;
                    case OP_JMP:  pc = static_cast<uint32_t>(ins.imm); break;
                    case OP_JZ:   if (cmp_flag == 0) pc = static_cast<uint32_t>(ins.imm); break;
                    case OP_JNZ:  if (cmp_flag != 0) pc = static_cast<uint32_t>(ins.imm); break;
                    case OP_JLT:  if (cmp_flag < 0) pc = static_cast<uint32_t>(ins.imm); break;
                    case OP_CALL: if (sp >= 32U) return false; cstack[sp++] = pc; pc = static_cast<uint32_t>(ins.imm); break;
                    case OP_RET:  if (sp == 0U) return false; pc = cstack[--sp]; break;
                    case OP_LD:   if (r[ins.ra] >= 128U) return false; r[ins.rd] = mem[r[ins.ra]]; break;
                    case OP_ST:   if (r[ins.ra] >= 128U) return false; mem[r[ins.ra]] = r[ins.rd]; break;
                    default: return false;
                }
            }
            return false;
        }
    };

    QnoVm g_vm{};

    // =========================================================================
    //  2. Lossless LZ77 Sliding-Window Compressor & Decompressor
    // =========================================================================
    uint8_t g_lz_src[1024]{};
    uint8_t g_lz_comp[1536]{};
    uint8_t g_lz_dec[1024]{};

    size_t lz77Compress(const uint8_t* in, size_t in_len, uint8_t* out, size_t out_cap) {
        size_t ip = 0U;
        size_t op = 0U;
        while (ip < in_len) {
            if (op >= out_cap) return 0U;
            const size_t flag_pos = op++;
            uint8_t flags = 0U;
            for (int bit = 0; bit < 8 && ip < in_len; ++bit) {
                size_t best_len = 0U;
                size_t best_dist = 0U;
                const size_t win_start = (ip > 255U) ? (ip - 255U) : 0U;
                const size_t max_len = ((in_len - ip) < 18U) ? (in_len - ip) : 18U;
                for (size_t pos = win_start; pos < ip; ++pos) {
                    size_t l = 0U;
                    while (l < max_len && in[pos + l] == in[ip + l]) ++l;
                    if (l > best_len) {
                        best_len = l;
                        best_dist = ip - pos;
                        if (best_len == max_len) break;
                    }
                }
                if (best_len >= 3U) {
                    if (op + 2U > out_cap) return 0U;
                    flags |= static_cast<uint8_t>(1U << bit);
                    out[op++] = static_cast<uint8_t>(best_dist);
                    out[op++] = static_cast<uint8_t>(best_len - 3U);
                    ip += best_len;
                } else {
                    if (op + 1U > out_cap) return 0U;
                    out[op++] = in[ip++];
                }
            }
            out[flag_pos] = flags;
        }
        return op;
    }

    size_t lz77Decompress(const uint8_t* in, size_t in_len, uint8_t* out, size_t out_cap) {
        size_t ip = 0U;
        size_t op = 0U;
        while (ip < in_len) {
            const uint8_t flags = in[ip++];
            for (int bit = 0; bit < 8 && ip < in_len; ++bit) {
                if ((flags & (1U << bit)) != 0U) {
                    if (ip + 2U > in_len) return 0U;
                    const size_t dist = in[ip++];
                    const size_t len = static_cast<size_t>(in[ip++]) + 3U;
                    if (dist == 0U || dist > op || (op + len) > out_cap) return 0U;
                    for (size_t k = 0U; k < len; ++k) {
                        out[op] = out[op - dist];
                        ++op;
                    }
                } else {
                    if (op >= out_cap) return 0U;
                    out[op++] = in[ip++];
                }
            }
        }
        return op;
    }

    // =========================================================================
    //  3. Graph Shortest Path (Dijkstra vs Bellman-Ford) & A* vs BFS Grid
    // =========================================================================
    inline constexpr size_t G_NODES = 32U;
    inline constexpr size_t G_EDGES = 160U;
    struct Edge { uint8_t u; uint8_t v; uint16_t w; };
    Edge g_edges[G_EDGES]{};

    bool verifyGraphShortestPath(uint32_t& rng) {
        for (size_t i = 0U; i < G_EDGES; ++i) {
            rng = HwTest::Corpus::nextLcg(rng);
            const uint8_t u = static_cast<uint8_t>((rng >> 16) % G_NODES);
            rng = HwTest::Corpus::nextLcg(rng);
            uint8_t v = static_cast<uint8_t>((rng >> 16) % G_NODES);
            if (v == u) v = static_cast<uint8_t>((v + 1U) % G_NODES);
            rng = HwTest::Corpus::nextLcg(rng);
            const uint16_t w = static_cast<uint16_t>(1U + ((rng >> 16) % 250U));
            g_edges[i] = { u, v, w };
        }
        //ensure connected backbone 0->1->...->31
        for (uint8_t i = 0U; i < G_NODES - 1U; ++i) {
            g_edges[i] = { i, static_cast<uint8_t>(i + 1U), static_cast<uint16_t>(5U + (i * 3U)) };
        }

        constexpr uint32_t INF = 0x3FFFFFFFU;
        uint32_t d_dijk[G_NODES]{};
        bool vis[G_NODES]{};
        for (size_t i = 0U; i < G_NODES; ++i) { d_dijk[i] = INF; vis[i] = false; }
        d_dijk[0] = 0U;
        for (size_t iter = 0U; iter < G_NODES; ++iter) {
            int best = -1;
            uint32_t best_d = INF;
            for (size_t i = 0U; i < G_NODES; ++i) {
                if (!vis[i] && d_dijk[i] < best_d) { best_d = d_dijk[i]; best = static_cast<int>(i); }
            }
            if (best < 0) break;
            vis[best] = true;
            for (size_t e = 0U; e < G_EDGES; ++e) {
                if (g_edges[e].u == static_cast<uint8_t>(best)) {
                    const uint32_t nd = d_dijk[best] + g_edges[e].w;
                    if (nd < d_dijk[g_edges[e].v]) d_dijk[g_edges[e].v] = nd;
                }
            }
        }

        uint32_t d_bf[G_NODES]{};
        for (size_t i = 0U; i < G_NODES; ++i) d_bf[i] = INF;
        d_bf[0] = 0U;
        for (size_t iter = 0U; iter < G_NODES - 1U; ++iter) {
            for (size_t e = 0U; e < G_EDGES; ++e) {
                if (d_bf[g_edges[e].u] != INF) {
                    const uint32_t nd = d_bf[g_edges[e].u] + g_edges[e].w;
                    if (nd < d_bf[g_edges[e].v]) d_bf[g_edges[e].v] = nd;
                }
            }
        }
        return std::memcmp(d_dijk, d_bf, sizeof(d_dijk)) == 0;
    }

    bool verifyAstarMaze(uint32_t& rng) {
        constexpr int N = 16;
        uint8_t grid[N][N]{};
        for (int r = 0; r < N; ++r) {
            for (int c = 0; c < N; ++c) {
                rng = HwTest::Corpus::nextLcg(rng);
                grid[r][c] = ((rng >> 24) < 64U) ? 1U : 0U; //~25% walls
            }
        }
        //carve guaranteed passable L-corridor + clear start/goal
        for (int i = 0; i < N; ++i) { grid[0][i] = 0U; grid[i][N - 1] = 0U; }
        grid[0][0] = 0U; grid[N - 1][N - 1] = 0U;

        //BFS ground truth distance
        int bfs_d[N * N]{};
        int q[N * N]{};
        for (int i = 0; i < N * N; ++i) bfs_d[i] = -1;
        int qh = 0, qt = 0;
        bfs_d[0] = 0;
        q[qt++] = 0;
        static constexpr int DR[4] = { -1, 1, 0, 0 };
        static constexpr int DC[4] = { 0, 0, -1, 1 };
        while (qh < qt) {
            const int cur = q[qh++];
            const int r = cur / N, c = cur % N;
            for (int k = 0; k < 4; ++k) {
                const int nr = r + DR[k], nc = c + DC[k];
                if (nr >= 0 && nr < N && nc >= 0 && nc < N && grid[nr][nc] == 0U) {
                    const int ni = nr * N + nc;
                    if (bfs_d[ni] < 0) {
                        bfs_d[ni] = bfs_d[cur] + 1;
                        q[qt++] = ni;
                    }
                }
            }
        }
        const int goal = N * N - 1;
        if (bfs_d[goal] < 0) return false;

        //A* with Manhattan heuristic
        int g_score[N * N]{};
        int parent[N * N]{};
        bool closed[N * N]{};
        bool open[N * N]{};
        for (int i = 0; i < N * N; ++i) { g_score[i] = 100000; parent[i] = -1; closed[i] = false; open[i] = false; }
        g_score[0] = 0;
        open[0] = true;

        while (true) {
            int cur = -1;
            int best_f = 1000000;
            for (int i = 0; i < N * N; ++i) {
                if (open[i] && !closed[i]) {
                    const int h = (N - 1 - (i / N)) + (N - 1 - (i % N));
                    const int f = g_score[i] + h;
                    if (f < best_f) { best_f = f; cur = i; }
                }
            }
            if (cur < 0 || cur == goal) break;
            open[cur] = false;
            closed[cur] = true;
            const int r = cur / N, c = cur % N;
            for (int k = 0; k < 4; ++k) {
                const int nr = r + DR[k], nc = c + DC[k];
                if (nr >= 0 && nr < N && nc >= 0 && nc < N && grid[nr][nc] == 0U) {
                    const int ni = nr * N + nc;
                    if (closed[ni]) continue;
                    const int ng = g_score[cur] + 1;
                    if (ng < g_score[ni]) {
                        g_score[ni] = ng;
                        parent[ni] = cur;
                        open[ni] = true;
                    }
                }
            }
        }
        if (g_score[goal] != bfs_d[goal]) return false;
        //walk back path verifying zero wall hits & exact step count
        int steps = 0;
        int node = goal;
        while (node != 0) {
            if (node < 0 || grid[node / N][node % N] != 0U || steps > N * N) return false;
            node = parent[node];
            ++steps;
        }
        return steps == bfs_d[goal];
    }

    // =========================================================================
    //  4. Sorting (Quicksort, Heapsort, LSD Radix Sort) & Data Structures
    // =========================================================================
    inline constexpr size_t SORT_N = 512U;
    uint32_t g_sort_a[SORT_N]{};
    uint32_t g_sort_b[SORT_N]{};
    uint32_t g_sort_c[SORT_N]{};
    uint32_t g_sort_tmp[SORT_N]{};

    void quickSort(uint32_t* a, int lo, int hi) {
        while (lo < hi) {
            const uint32_t piv = a[lo + (hi - lo) / 2];
            int i = lo, j = hi;
            while (i <= j) {
                while (a[i] < piv) ++i;
                while (a[j] > piv) --j;
                if (i <= j) {
                    const uint32_t t = a[i]; a[i] = a[j]; a[j] = t;
                    ++i; --j;
                }
            }
            //recurse only on the smaller half -> guarantees O(log N) stack depth even on adversarial inputs
            if ((j - lo) < (hi - i)) {
                if (lo < j) quickSort(a, lo, j);
                lo = i;
            } else {
                if (i < hi) quickSort(a, i, hi);
                hi = j;
            }
        }
    }

    void heapSiftDown(uint32_t* a, size_t root, size_t n) {
        while ((root * 2U + 1U) < n) {
            size_t child = root * 2U + 1U;
            if (child + 1U < n && a[child + 1U] > a[child]) ++child;
            if (a[root] < a[child]) {
                const uint32_t t = a[root]; a[root] = a[child]; a[child] = t;
                root = child;
            } else {
                break;
            }
        }
    }

    void heapSort(uint32_t* a, size_t n) {
        for (size_t i = n / 2U; i > 0U; --i) heapSiftDown(a, i - 1U, n);
        for (size_t end = n; end > 1U; --end) {
            const uint32_t t = a[0]; a[0] = a[end - 1U]; a[end - 1U] = t;
            heapSiftDown(a, 0U, end - 1U);
        }
    }

    void radixSort(uint32_t* a, uint32_t* tmp, size_t n) {
        uint32_t* src = a;
        uint32_t* dst = tmp;
        for (uint32_t shift = 0U; shift < 32U; shift += 8U) {
            uint32_t cnt[256]{};
            for (size_t i = 0U; i < n; ++i) ++cnt[(src[i] >> shift) & 0xFFU];
            uint32_t sum = 0U;
            for (int b = 0; b < 256; ++b) { const uint32_t c = cnt[b]; cnt[b] = sum; sum += c; }
            for (size_t i = 0U; i < n; ++i) {
                const uint8_t bucket = static_cast<uint8_t>((src[i] >> shift) & 0xFFU);
                dst[cnt[bucket]++] = src[i];
            }
            uint32_t* swp = src; src = dst; dst = swp;
        }
    }

    //Robin Hood open-addressing hash table (1024 slots)
    inline constexpr size_t HT_CAP = 1024U;
    struct HtSlot { uint32_t key; uint32_t val; uint8_t state; }; //0=empty, 1=used, 2=tombstone
    HtSlot g_ht[HT_CAP]{};

    uint32_t htHash(uint32_t k) {
        k ^= k >> 16U; k *= 0x7FEB352DU; k ^= k >> 15U; k *= 0x846CA68BU; k ^= k >> 16U;
        return k & (HT_CAP - 1U);
    }

    bool htPut(uint32_t k, uint32_t v) {
        uint32_t idx = htHash(k);
        int first_tomb = -1;
        for (size_t p = 0U; p < HT_CAP; ++p) {
            if (g_ht[idx].state == 1U && g_ht[idx].key == k) { g_ht[idx].val = v; return true; }
            if (g_ht[idx].state == 2U && first_tomb < 0) first_tomb = static_cast<int>(idx);
            if (g_ht[idx].state == 0U) {
                const size_t dst = (first_tomb >= 0) ? static_cast<size_t>(first_tomb) : idx;
                g_ht[dst] = { k, v, 1U };
                return true;
            }
            idx = (idx + 1U) & (HT_CAP - 1U);
        }
        return false;
    }

    bool htGet(uint32_t k, uint32_t& out) {
        uint32_t idx = htHash(k);
        for (size_t p = 0U; p < HT_CAP; ++p) {
            if (g_ht[idx].state == 0U) return false;
            if (g_ht[idx].state == 1U && g_ht[idx].key == k) { out = g_ht[idx].val; return true; }
            idx = (idx + 1U) & (HT_CAP - 1U);
        }
        return false;
    }

    bool htDel(uint32_t k) {
        uint32_t idx = htHash(k);
        for (size_t p = 0U; p < HT_CAP; ++p) {
            if (g_ht[idx].state == 0U) return false;
            if (g_ht[idx].state == 1U && g_ht[idx].key == k) { g_ht[idx].state = 2U; return true; }
            idx = (idx + 1U) & (HT_CAP - 1U);
        }
        return false;
    }
}

namespace HwTest {
    void runAlgoVmTests() {
        section("SYSTEMS ALGORITHMS & ENGINE SUITE (QnoVM Bytecode VM, LZ77 Codec, Dijkstra/A*, Sorts, Hash/Bloom)");
        const uint64_t t_all0 = QNO::Time::micros();

        // 1. QnoVM 32-bit Bytecode Virtual Machine (64 sub-cases)
        uint32_t vm_ok = 0U;
        //Program A: Fibonacci(N) -> 20 cases (N=1..20)
        static const Instr PROG_FIB[] = {
            { OP_MOVI, 1, 0, 0, 0 },   //R1 = a = 0
            { OP_MOVI, 2, 0, 0, 1 },   //R2 = b = 1
            { OP_MOVI, 4, 0, 0, 1 },   //R4 = 1
            { OP_MOVI, 5, 0, 0, 0 },   //R5 = 0
            { OP_CMP,  0, 0, 5, 0 },   //loop(4): cmp R0, 0
            { OP_JZ,   0, 0, 0, 11 },  //if N == 0 -> halt(11)
            { OP_ADD,  3, 1, 2, 0 },   //R3 = a + b
            { OP_MOV,  1, 2, 0, 0 },   //a = b
            { OP_MOV,  2, 3, 0, 0 },   //b = R3
            { OP_SUB,  0, 0, 4, 0 },   //N -= 1
            { OP_JMP,  0, 0, 0, 4 },   //goto loop
            { OP_HALT, 0, 0, 0, 0 }
        };
        uint32_t fa = 0U, fb = 1U;
        for (uint32_t n = 1U; n <= 20U; ++n) {
            const uint32_t next = fa + fb; fa = fb; fb = next;
            g_vm.r[0] = n;
            const bool ok = g_vm.run(PROG_FIB, sizeof(PROG_FIB) / sizeof(PROG_FIB[0])) && (g_vm.r[1] == fa);
            checkQuiet(ok, "QnoVM Fibonacci bytecode execution");
            if (ok) ++vm_ok;
        }

        //Program B: Euclidean GCD(R0, R1) -> 16 cases
        static const Instr PROG_GCD[] = {
            { OP_MOVI, 5, 0, 0, 0 },
            { OP_CMP,  0, 1, 5, 0 },   //loop(1): cmp R1, 0
            { OP_JZ,   0, 0, 0, 6 },   //done(6)
            { OP_MOD,  2, 0, 1, 0 },   //R2 = R0 % R1
            { OP_MOV,  0, 1, 0, 0 },   //R0 = R1
            { OP_MOV,  1, 2, 0, 0 },   //R1 = R2
            { OP_JMP,  0, 0, 0, 1 },
            { OP_HALT, 0, 0, 0, 0 }
        };
        //fix jump target: done is index 7!
        Instr prog_gcd[8]{};
        std::memcpy(prog_gcd, PROG_GCD, sizeof(PROG_GCD));
        prog_gcd[2].imm = 7;
        for (uint32_t i = 0U; i < 16U; ++i) {
            uint32_t a = 1071U + i * 317U;
            uint32_t b = 462U + i * 191U;
            g_vm.r[0] = a; g_vm.r[1] = b;
            while (b != 0U) { const uint32_t t = a % b; a = b; b = t; }
            const bool ok = g_vm.run(prog_gcd, 8U) && (g_vm.r[0] == a);
            checkQuiet(ok, "QnoVM Euclidean GCD bytecode execution");
            if (ok) ++vm_ok;
        }

        //Program C: Modular Exponentiation (R0^R1 mod R2) -> 12 cases
        static const Instr PROG_MODEXP[] = {
            { OP_MOVI, 3, 0, 0, 1 },   //res = 1
            { OP_MOVI, 4, 0, 0, 0 },   //zero = 0
            { OP_MOVI, 5, 0, 0, 1 },   //one = 1
            { OP_MOD,  0, 0, 2, 0 },   //base %= mod
            { OP_CMP,  0, 1, 4, 0 },   //loop(4): cmp exp, 0
            { OP_JZ,   0, 0, 0, 13 },  //halt(13)
            { OP_AND,  6, 1, 5, 0 },   //R6 = exp & 1
            { OP_CMP,  0, 6, 4, 0 },   //cmp R6, 0
            { OP_JZ,   0, 0, 0, 11 },  //skip(11)
            { OP_MUL,  3, 3, 0, 0 },   //res *= base
            { OP_MOD,  3, 3, 2, 0 },   //res %= mod
            { OP_MUL,  0, 0, 0, 0 },   //base *= base (11)
            { OP_MOD,  0, 0, 2, 0 },   //base %= mod
            { OP_SHR,  1, 1, 5, 0 },   //exp >>= 1
            { OP_JMP,  0, 0, 0, 4 },
            { OP_HALT, 0, 0, 0, 0 }
        };
        Instr prog_modexp[16]{};
        std::memcpy(prog_modexp, PROG_MODEXP, sizeof(PROG_MODEXP));
        prog_modexp[5].imm = 15; //HALT is at index 15
        for (uint32_t i = 0U; i < 12U; ++i) {
            const uint32_t base = 3U + i * 7U;
            const uint32_t exp = 5U + i * 3U;
            const uint32_t mod = 997U + i * 14U;
            uint32_t ref = 1U, b = base % mod, e = exp;
            while (e > 0U) { if (e & 1U) ref = (ref * b) % mod; b = (b * b) % mod; e >>= 1U; }
            g_vm.r[0] = base; g_vm.r[1] = exp; g_vm.r[2] = mod;
            const bool ok = g_vm.run(prog_modexp, 16U) && (g_vm.r[3] == ref);
            checkQuiet(ok, "QnoVM modular exponentiation bytecode");
            if (ok) ++vm_ok;
        }

        //Program D: Recursive Factorial via CALL/RET stack frames -> 8 cases (0!..7!)
        static const Instr PROG_FACT[] = {
            { OP_MOVI, 2, 0, 0, 1 },   //R2 = 1
            { OP_MOVI, 3, 0, 0, 1 },   //R3 = acc = 1
            { OP_CALL, 0, 0, 0, 4 },   //call fact(4)
            { OP_HALT, 0, 0, 0, 0 },   //done(3)
            //fact(4): if R0 <= 1 return
            { OP_CMP,  0, 0, 2, 0 },   //4: cmp R0, 1
            { OP_JLT,  0, 0, 0, 10 },  //5: if R0 < 1 -> ret(10)
            { OP_JZ,   0, 0, 0, 10 },  //6: if R0 == 1 -> ret(10)
            { OP_MUL,  3, 3, 0, 0 },   //7: acc *= R0
            { OP_SUB,  0, 0, 2, 0 },   //8: R0 -= 1
            { OP_CALL, 0, 0, 0, 4 },   //9: recurse!
            { OP_RET,  0, 0, 0, 0 }    //10: ret
        };
        uint32_t fact = 1U;
        for (uint32_t n = 0U; n < 8U; ++n) {
            if (n > 1U) fact *= n;
            g_vm.r[0] = n;
            const bool ok = g_vm.run(PROG_FACT, sizeof(PROG_FACT) / sizeof(PROG_FACT[0])) && (g_vm.r[3] == fact) && (g_vm.sp == 0U);
            checkQuiet(ok, "QnoVM recursive CALL/RET factorial bytecode");
            if (ok) ++vm_ok;
        }

        //Program E: In-VM RAM array sum + XOR checksum (LD/ST) -> 8 cases
        static const Instr PROG_MEMSUM[] = {
            { OP_MOVI, 1, 0, 0, 0 },   //i = 0
            { OP_MOVI, 2, 0, 0, 0 },   //sum = 0
            { OP_MOVI, 3, 0, 0, 1 },   //one = 1
            { OP_CMP,  0, 1, 0, 0 },   //loop(3): cmp i, N(R0)
            { OP_JZ,   0, 0, 0, 10 },  //done(10)
            { OP_LD,   4, 1, 0, 0 },   //R4 = mem[i]
            { OP_ADD,  2, 2, 4, 0 },   //sum += R4
            { OP_XOR,  4, 4, 1, 0 },   //R4 ^= i
            { OP_ST,   4, 1, 0, 0 },   //mem[i] = R4
            { OP_ADD,  1, 1, 3, 0 },   //i++
            { OP_JMP,  0, 0, 0, 3 },   //10 -> wait! fix done to 11
            { OP_HALT, 0, 0, 0, 0 }
        };
        Instr prog_memsum[12]{};
        std::memcpy(prog_memsum, PROG_MEMSUM, sizeof(PROG_MEMSUM));
        prog_memsum[4].imm = 11;
        for (uint32_t t = 0U; t < 8U; ++t) {
            uint32_t exp_sum = 0U;
            for (uint32_t i = 0U; i < 32U; ++i) {
                const uint32_t v = (t + 1U) * 100U + i * 7U;
                g_vm.mem[i] = v;
                exp_sum += v;
            }
            g_vm.r[0] = 32U;
            bool ok = g_vm.run(prog_memsum, 12U) && (g_vm.r[2] == exp_sum);
            for (uint32_t i = 0U; i < 32U && ok; ++i) {
                if (g_vm.mem[i] != (((t + 1U) * 100U + i * 7U) ^ i)) ok = false;
            }
            checkQuiet(ok, "QnoVM memory LD/ST array transform bytecode");
            if (ok) ++vm_ok;
        }
        summaryCheck(vm_ok == 64U, vm_ok, 64U, "QnoVM 32-bit Bytecode VM (Fib, GCD, ModExp, Recursive Fact, MemOps)");

        // 2. Lossless LZ77 Compression/Decompression Engine (64 sub-cases across 32 buffers)
        uint32_t lz_ok = 0U;
        for (uint32_t t = 0U; t < 32U; ++t) {
            const size_t len = 256U + (t % 4U) * 256U; //256..1024 B
            //structured telemetry / repeating dictionary data mixed with Flash Rail corpus seeds
            const uint8_t* corpus = reinterpret_cast<const uint8_t*>(Corpus::qno_flash_rail_corpus) + (t * 64U);
            for (size_t i = 0U; i < len; ++i) {
                g_lz_src[i] = ((i % 24U) < 18U) ? corpus[i % 12U] : static_cast<uint8_t>('A' + ((i + t) % 7U));
            }
            const size_t c_len = lz77Compress(g_lz_src, len, g_lz_comp, sizeof(g_lz_comp));
            const size_t d_len = (c_len > 0U) ? lz77Decompress(g_lz_comp, c_len, g_lz_dec, sizeof(g_lz_dec)) : 0U;
            const bool exact = (d_len == len) && (std::memcmp(g_lz_src, g_lz_dec, len) == 0);
            const bool ratio_ok = (c_len > 0U) && (c_len * 10U < len * 7U); //at least 30% compression
            checkQuiet(exact, "LZ77 lossless bit-exact round-trip");
            checkQuiet(ratio_ok, "LZ77 achieved >30% compression ratio on structured payload");
            if (exact) ++lz_ok;
            if (ratio_ok) ++lz_ok;
        }
        summaryCheck(lz_ok == 64U, lz_ok, 64U, "Lossless LZ77 sliding-window codec (32 payloads, exact + ratio)");

        // 3. Graph Shortest-Path (Dijkstra vs Bellman-Ford) & A* Maze Solver (32 sub-cases)
        uint32_t graph_ok = 0U;
        uint32_t rng = 0x77771337U;
        for (int i = 0; i < 16; ++i) {
            const bool ok = verifyGraphShortestPath(rng);
            checkQuiet(ok, "Dijkstra 32-node/160-edge shortest path matches Bellman-Ford");
            if (ok) ++graph_ok;
        }
        for (int i = 0; i < 16; ++i) {
            const bool ok = verifyAstarMaze(rng);
            checkQuiet(ok, "A* 16x16 obstacle maze path matches optimal BFS distance");
            if (ok) ++graph_ok;
        }
        summaryCheck(graph_ok == 32U, graph_ok, 32U, "Graph Algorithms (16x Dijkstra vs Bellman-Ford + 16x A* vs BFS)");

        // 4. Multi-Algorithm Sorting & Data Structures (96 sub-cases)
        uint32_t ds_ok = 0U;
        for (int t = 0; t < 16; ++t) {
            for (size_t i = 0U; i < SORT_N; ++i) {
                uint32_t v = 0U;
                if ((t % 4) == 0) { rng = Corpus::nextLcg(rng); v = rng; }
                else if ((t % 4) == 1) { v = static_cast<uint32_t>(SORT_N - i); }
                else if ((t % 4) == 2) { v = static_cast<uint32_t>((i < SORT_N / 2U) ? i : (SORT_N - i)); }
                else { rng = Corpus::nextLcg(rng); v = rng & 0x0FU; }
                g_sort_a[i] = v; g_sort_b[i] = v; g_sort_c[i] = v;
            }
            quickSort(g_sort_a, 0, static_cast<int>(SORT_N) - 1);
            heapSort(g_sort_b, SORT_N);
            radixSort(g_sort_c, g_sort_tmp, SORT_N);
            bool mono = true;
            for (size_t i = 1U; i < SORT_N; ++i) { if (g_sort_a[i] < g_sort_a[i - 1U]) mono = false; }
            const bool match = (std::memcmp(g_sort_a, g_sort_b, sizeof(g_sort_a)) == 0) &&
                               (std::memcmp(g_sort_a, g_sort_c, sizeof(g_sort_a)) == 0);
            checkQuiet(mono, "512-element sort output strictly non-decreasing");
            checkQuiet(match, "Quicksort == Heapsort == LSD Radix Sort bit-identical");
            if (mono) ++ds_ok;
            if (match) ++ds_ok;
        }

        //Open-addressing Hash Table (32 batch checks: 512 inserts, 256 updates, 256 deletes)
        std::memset(g_ht, 0, sizeof(g_ht));
        for (uint32_t i = 0U; i < 512U; ++i) htPut(1000U + i * 17U, i * 3U + 1U);
        for (uint32_t i = 0U; i < 256U; ++i) htPut(1000U + i * 17U, i * 9U + 7U); //update first half
        for (uint32_t i = 256U; i < 512U; ++i) htDel(1000U + i * 17U);           //delete second half
        for (uint32_t batch = 0U; batch < 32U; ++batch) {
            bool ok = true;
            for (uint32_t j = 0U; j < 16U; ++j) {
                const uint32_t idx = batch * 16U + j;
                const uint32_t key = 1000U + idx * 17U;
                uint32_t val = 0U;
                const bool found = htGet(key, val);
                if (idx < 256U) {
                    if (!found || val != (idx * 9U + 7U)) ok = false;
                } else {
                    if (found) ok = false;
                }
            }
            checkQuiet(ok, "Open-addressing hash table batch lookup/update/tombstone verify");
            if (ok) ++ds_ok;
        }

        //Bloom filter (4096 bits, 3 hashes, 16 trials x 2 checks = 32 sub-cases)
        uint8_t bloom[512]{};
        for (uint32_t trial = 0U; trial < 16U; ++trial) {
            std::memset(bloom, 0, sizeof(bloom));
            auto setBit = [&](uint32_t k) {
                const uint32_t h1 = (k * 2654435761U) & 4095U;
                const uint32_t h2 = ((k ^ 0x5A5A5A5AU) * 2246822519U) & 4095U;
                const uint32_t h3 = ((k + 0x9E3779B9U) * 3266489917U) & 4095U;
                bloom[h1 >> 3U] |= static_cast<uint8_t>(1U << (h1 & 7U));
                bloom[h2 >> 3U] |= static_cast<uint8_t>(1U << (h2 & 7U));
                bloom[h3 >> 3U] |= static_cast<uint8_t>(1U << (h3 & 7U));
            };
            auto hasBit = [&](uint32_t k) -> bool {
                const uint32_t h1 = (k * 2654435761U) & 4095U;
                const uint32_t h2 = ((k ^ 0x5A5A5A5AU) * 2246822519U) & 4095U;
                const uint32_t h3 = ((k + 0x9E3779B9U) * 3266489917U) & 4095U;
                return ((bloom[h1 >> 3U] & (1U << (h1 & 7U))) != 0U) &&
                       ((bloom[h2 >> 3U] & (1U << (h2 & 7U))) != 0U) &&
                       ((bloom[h3 >> 3U] & (1U << (h3 & 7U))) != 0U);
            };
            const uint32_t base = trial * 10000U + 1U;
            for (uint32_t i = 0U; i < 256U; ++i) setBit(base + i);
            bool zero_fn = true;
            for (uint32_t i = 0U; i < 256U; ++i) { if (!hasBit(base + i)) zero_fn = false; }
            uint32_t fp = 0U;
            for (uint32_t i = 0U; i < 512U; ++i) { if (hasBit(base + 5000U + i)) ++fp; }
            const bool low_fp = (fp < 64U); //<12.5% FP rate
            checkQuiet(zero_fn, "Bloom filter 0% false negatives across 256 keys");
            checkQuiet(low_fp, "Bloom filter <12.5% false positive rate across 512 unseen keys");
            if (zero_fn) ++ds_ok;
            if (low_fp) ++ds_ok;
        }
        const uint64_t algo_us = QNO::Time::micros() - t_all0;
        std::printf("  Algorithms & VM Suite finished in %lu us\r\n", static_cast<unsigned long>(algo_us));
        summaryCheck(ds_ok == 96U, ds_ok, 96U, "Sorting (Quick/Heap/Radix), Hash Table (512 ops) & Bloom Filter (16 trials)");
    }
}
