// Compile alone with -I pointing to the course header directory.
#include "router.cc"
#include <cassert>

static int64_t now;
int64_t get_now() { return now; }
void send_control(int, const uint8_t*, int) {}

// Triangle: local node 0, a cheap path through 1, and a direct exit to 2.
static RouterState* triangle(int direct, int remote) {
    const int ids[] = {1, 2}, costs[] = {1, direct};
    auto* s = router_init(0, 3, ids, costs, 2);
    auto a = build_lsa(1, 1, {1, -1, remote}, 3);
    auto b = build_lsa(2, 1, {direct, remote, -1}, 3);
    on_control(s, 1, a.data(), a.size());
    on_control(s, 2, b.data(), b.size());
    return s;
}

static void transition_tests() {
    now = 100;
    auto* s = triangle(5, 12);
    on_link_change(s, 2, 30); // no packet before the cost change
    assert(on_packet(s, 2) == 2);
    now = 102;
    assert(on_packet(s, 2) == 2);
    now = 103;
    assert(on_packet(s, 2) == 1);
    router_shutdown(s);

    s = triangle(5, 12);
    on_link_change(s, 2, 30);
    assert(on_packet(s, 2) == 2);
    on_link_change(s, 2, NO_LINK);
    assert(on_packet(s, 2) == 1); // withdrawal cancels the transition immediately
    router_shutdown(s);

    s = triangle(12, 30);
    assert(on_packet(s, 2) == 2);
    auto cheaper = build_lsa(1, 2, {1, -1, 5}, 3);
    on_control(s, 1, cheaper.data(), cheaper.size());
    assert(on_packet(s, 2) == 1);
    auto down = build_lsa(2, 2, {12, -1, -1}, 3);
    on_control(s, 2, down.data(), down.size());
    assert(on_packet(s, 2) == 2);
    on_control(s, 1, cheaper.data(), cheaper.size());
    assert(on_packet(s, 2) == 2);
    router_shutdown(s);
}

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
    transition_tests();
}
