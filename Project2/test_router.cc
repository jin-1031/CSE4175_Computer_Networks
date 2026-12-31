// Compile alone with -I pointing to the course header directory.
#include "router.cc"
#include <cassert>

static int64_t now;
int64_t get_now() { return now; }
void send_control(int, const uint8_t*, int) {}

int main() {
    const int neighbor = 1, cost = 2;
    auto* s = router_init(0, 3, &neighbor, &cost, 1);
    auto learn = [&](int origin, uint64_t seq, std::vector<int> row) {
        auto p = build_lsa(origin, seq, row, 3);
        on_control(s, 1, p.data(), p.size());
    };
    assert(on_packet(s, 1) == 1);
    assert(on_packet(s, 2) == 1); // only possible origin and first hop
    now = 2;
    assert(on_packet(s, 2) == -1);
    learn(1, 1, {2, -1, 4});
    assert(on_packet(s, 2) == -1);
    learn(2, 65535, {-1, 4, -1});
    assert(on_packet(s, 2) == 1);
    learn(2, 65536, {-1, -1, -1});
    learn(2, 65535, {-1, 4, -1});
    assert(on_packet(s, 2) == -1);
    learn(2, 200000, {-1, 4, -1});
    assert(on_packet(s, 2) == 1);
    learn(2, 200001, {-1, 101, -1});
    assert(s->seq[2] == 200000);
    for (auto bad : std::vector<std::vector<uint8_t>>{
            {2, 128}, {2, 0}, {2, 129, 0}, {2, 128, 128, 128, 128, 128,
            128, 128, 128, 128, 2}}) {
        uint64_t seq;
        assert(read_version(bad.data(), bad.size(), seq) == -1);
    }
    learn(2, UINT64_MAX, {-1, -1, -1});
    learn(2, 1, {-1, 4, -1});
    assert(on_packet(s, 2) == -1);
    on_link_change(s, 1, NO_LINK);
    assert(on_packet(s, 1) == -1);
    on_link_change(s, 2, 5);
    assert(on_packet(s, 2) == 2);
    router_shutdown(s);
}
