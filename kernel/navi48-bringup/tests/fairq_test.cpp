// 0.0.950 host test: the decoder service turn queue (amd/vcn_fairq_pure.h) and the two session budgets
// (amd/vcn_service_pure.h admits()).
#include "vcn_fairq_pure.h"
#include "vcn_service_pure.h"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdint>
#include <deque>
#include <mutex>
#include <random>
#include <thread>
#include <vector>
using namespace n48vcnfq;
static int fails;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static void rules() {
    Queue q{};
    CHECK(waiting(q) == 0);
    done(q);                                   // nobody holds a turn: nothing moves
    CHECK(q.head == 0 && q.tail == 0);
    const uint64_t a = take(q), b = take(q), c = take(q), d = take(q);
    CHECK(a == 0 && b == 1 && c == 2 && d == 3);
    CHECK(my_turn(q, a) && !my_turn(q, b));
    give_up(q, c);                             // a waiter in the middle leaves
    CHECK(my_turn(q, a) && q.skipped == bit(c));
    done(q);                                   // a done -> b
    CHECK(my_turn(q, b));
    done(q);                                   // b done -> c is skipped -> d
    CHECK(my_turn(q, d) && q.skipped == 0);
    give_up(q, d);                             // the turn had reached d when it gave up: passed on, queue empty
    CHECK(q.head == q.tail && q.skipped == 0);
    const uint64_t e = take(q);
    CHECK(e == 4 && my_turn(q, e));
    done(q);
    // Full ring: kRing outstanding tickets, the next caller gets none.
    for (uint32_t i = 0; i < kRing; i++) CHECK(take(q) != kNoTicket);
    CHECK(take(q) == kNoTicket && waiting(q) == kRing);
    // All but the first give up; one done() runs the turn to the end and clears every mark.
    for (uint64_t t = q.head + 1; t < q.tail; t++) give_up(q, t);
    done(q);
    CHECK(q.head == q.tail && q.skipped == 0);
    CHECK(take(q) != kNoTicket);
}

// Random model: callers arrive, some give up while waiting; served tickets must come in ticket order, exactly the ones
// that did not give up, one at a time.
static void model() {
    std::mt19937_64 rng(950);
    Queue q{};
    std::deque<uint64_t> live;                 // tickets still wanting service, in arrival order
    uint64_t served = 0, gaveUp = 0, refused = 0, lastServed = ~0ull;
    bool holding = false; uint64_t holder = 0;
    for (int step = 0; step < 400000; step++) {
        const unsigned r = unsigned(rng() % 100);
        if (r < 45) {                          // a caller arrives
            const uint64_t t = take(q);
            if (t == kNoTicket) { refused++; CHECK(waiting(q) == kRing); continue; }
            live.push_back(t);
        } else if (r < 55 && live.size() > 1) { // a waiter (not the holder) gives up
            const size_t i = 1 + size_t(rng() % (live.size() - 1));
            const uint64_t t = live[i];
            if (holding && t == holder) continue;
            give_up(q, t); live.erase(live.begin() + long(i)); gaveUp++;
        } else if (holding) {                  // the holder finishes
            CHECK(my_turn(q, holder));
            done(q); holding = false; live.pop_front(); served++;
        }
        if (!holding && !live.empty()) {       // the head of the line takes the turn
            CHECK(my_turn(q, live.front()));
            for (size_t i = 1; i < live.size(); i++) CHECK(!my_turn(q, live[i]));
            holder = live.front(); holding = true;
            CHECK(lastServed == ~0ull || holder > lastServed); lastServed = holder;
        }
        CHECK(waiting(q) <= kRing);
        if (live.empty()) CHECK(q.head == q.tail && q.skipped == 0);
    }
    std::printf("model: %llu served, %llu gave up, %llu refused (ring full)\n", (unsigned long long)served, (unsigned long long)gaveUp, (unsigned long long)refused);
    CHECK(served > 100000 && gaveUp > 1000);
}

// Threads, the way the kernel uses the queue (a lock + timed sleeps + wake-all): one caller inside at a time, served in
// ticket order, no call lost.
static void threads() {
    std::mutex m; std::condition_variable cv; Queue q{};
    std::atomic<int> inside{0}; std::atomic<uint64_t> calls{0}; uint64_t lastTicket = ~0ull; bool order = true, alone = true;
    auto call = [&]() {
        uint64_t t;
        { std::unique_lock<std::mutex> l(m); t = take(q); if (t == kNoTicket) return false;
          while (!my_turn(q, t)) cv.wait_for(l, std::chrono::milliseconds(kSliceMs));
          if (lastTicket != ~0ull && t <= lastTicket) order = false; lastTicket = t; }
        if (inside.fetch_add(1) != 0) alone = false;
        std::this_thread::yield();
        inside.fetch_sub(1); calls.fetch_add(1);
        { std::lock_guard<std::mutex> l(m); done(q); } cv.notify_all();
        return true;
    };
    std::vector<std::thread> ts;
    for (int i = 0; i < 12; i++) ts.emplace_back([&]() { for (int k = 0; k < 2000; k++) CHECK(call()); });
    for (auto &t : ts) t.join();
    CHECK(calls.load() == 24000 && order && alone && q.head == q.tail && q.skipped == 0);
    std::printf("threads: %llu calls from 12 threads, in ticket order, one at a time\n", (unsigned long long)calls.load());
}

static n48v_create mk(uint32_t codec, uint32_t w, uint32_t h, uint32_t profile, uint32_t level, uint32_t dpb) {
    n48v_create c{}; c.version = 1; c.codec = codec; c.width = w; c.height = h; c.profile = profile; c.level = level; c.max_dpb = dpb; return c;
}
static void budgets() {
    using namespace n48vcn48;
    const auto vp9_4k = layout(mk(N48V_CODEC_VP9, 3840, 2160, 0, 0, N48V_VP9_SLOTS));
    const auto h264_4k17 = layout(mk(1, 3840, 2160, 100, 51, 17));
    const auto h264_1080 = layout(mk(1, 1920, 1080, 100, 41, 17));
    const auto hevc10_4k17 = layout(mk(N48V_CODEC_HEVC, 3840, 2160, 2, 0, 17));
    const double M = 1024.0 * 1024.0;
    std::printf("session sizes (total / CPU-visible part, MiB): VP9 4K %.0f / %.0f, H.264 4K dpb 17 %.0f / %.0f, H.264 1080p dpb 17 %.0f / %.0f, HEVC10 4K dpb 17 %.0f / %.0f\n",
                bytes(vp9_4k) / M, visibleBytes(vp9_4k) / M, bytes(h264_4k17) / M, visibleBytes(h264_4k17) / M,
                bytes(h264_1080) / M, visibleBytes(h264_1080) / M, bytes(hevc10_4k17) / M, visibleBytes(hevc10_4k17) / M);
    CHECK(vp9_4k.dpb && h264_4k17.dpb && hevc10_4k17.dpb);
    CHECK(visibleBytes(vp9_4k) < bytes(vp9_4k) && visibleBytes(vp9_4k) + align(vp9_4k.dpb, 16384) == bytes(vp9_4k));
    // The old single budget refused these pairs; the new one takes them.
    CHECK(bytes(hevc10_4k17) + bytes(vp9_4k) > 512ull * 1024 * 1024);
    CHECK(admits(0, 0, 0, hevc10_4k17));
    CHECK(admits(1, bytes(hevc10_4k17), visibleBytes(hevc10_4k17), vp9_4k));
    CHECK(admits(2, bytes(hevc10_4k17) + bytes(vp9_4k), visibleBytes(hevc10_4k17) + visibleBytes(vp9_4k), h264_4k17));
    // 0.0.986: 8 session slots and a 4 GiB total. Eight of the largest sessions fit (8 x 447 MiB < 4 GiB, 8 x 41 MiB of the
    // 512 MiB visible part), so the slot count is what stops a ninth.
    // 19 Dec 2026: 16 slots and 8 GiB: the 512 MiB visible budget is what stops the largest kind now.
    CHECK(kDecodeSlots == 16u && Budget == 8192ull * 1024 * 1024);
    uint64_t all = 0, vis = 0; unsigned n = 0;
    while (admits(n, all, vis, hevc10_4k17)) { all += bytes(hevc10_4k17); vis += visibleBytes(hevc10_4k17); n++; }
    { unsigned want = kDecodeSlots; if (VisibleBudget / visibleBytes(hevc10_4k17) < want) want = unsigned(VisibleBudget / visibleBytes(hevc10_4k17)); if (Budget / bytes(hevc10_4k17) < want) want = unsigned(Budget / bytes(hevc10_4k17)); CHECK(n == want); }
    // Never more sessions than slots, however small.
    CHECK(admits(kDecodeSlots - 1, 0, 0, h264_1080));
    CHECK(!admits(kDecodeSlots, 0, 0, h264_1080));
    // The visible budget binds on its own: with the visible pool part used up, nothing is admitted whatever the total.
    CHECK(!admits(1, 100ull << 20, VisibleBudget, h264_1080));
    CHECK(!admits(1, 100ull << 20, VisibleBudget - visibleBytes(h264_1080) + 1, h264_1080));
    CHECK(admits(1, 100ull << 20, VisibleBudget - visibleBytes(h264_1080), h264_1080));
    // The total binds too, and the sums cannot wrap.
    CHECK(!admits(1, Budget - bytes(h264_1080) + 1, 0, h264_1080));
    CHECK(admits(1, Budget - bytes(h264_1080), 0, h264_1080));
    CHECK(!admits(1, ~0ull, 0, h264_1080) && !admits(1, 0, ~0ull, h264_1080));
    // H.264 4K with 17 reference pictures: its visible part is the large hardware context; count how many fit.
    all = vis = 0; n = 0;
    while (admits(n, all, vis, h264_4k17)) { all += bytes(h264_4k17); vis += visibleBytes(h264_4k17); n++; }
    std::printf("H.264 4K dpb 17 sessions admitted side by side: %u\n", n);
    CHECK(n >= 3);
}

int main() {
    rules(); model(); threads(); budgets();
    std::printf(fails ? "fairq_test: %d FAILED\n" : "fairq_test: all ok\n", fails);
    return fails ? 1 : 0;
}
