// Use a scripted receiver to check retransmission and failure handling.
#define main sender_main
#include "sender.cc"
#undef main
#include <cassert>

static int calls;
static std::vector<uint8_t> first;
int send_frame(const uint8_t* frame, int size) {
    std::vector<uint8_t> bytes(frame, frame + size);
    if (++calls == 1) {
        first = bytes;
        return NETSIM_NAK;
    }
    if (calls == 2) {
        assert(first == bytes);
        return NETSIM_ACK;
    }
    return NETSIM_ERROR;
}

int main(int argc, char** argv) {
    assert(argc == 2);
    assert(sender_main(argc, argv) == 2 && calls == 3);
    for (double ber : {1e-12, 1e-7, 1e-5, 1e-4, 1e-3, 0.02}) {
        auto score = [=](double p) {
            return std::log1p(256.0 / p) - 8 * (p + 4) * std::log1p(-ber);
        };
        const int best = best_payload_for_ber(ber);
        for (int p : payload_candidates()) assert(score(best) <= score(p) + 1e-12);
    }
    g_stats = {{800, 40001, 1}};
    g_total_naks = 1;
    g_total_bits = 800LL * 40002;
    record_attempt(800, true);
    assert(g_total_naks == 0 && g_total_bits == 800LL * 20001);
    g_total_bits = 480;
    const int target = best_payload_for_ber(0.25 / g_total_bits);
    assert(96 < target && target < 192);
    assert(choose_next_payload(96) == target);
}
