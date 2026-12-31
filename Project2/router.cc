#include "netsim2.h"
#include <algorithm> // min, max
#include <climits> // LLONG_MAX
#include <cstdint> // uint64_t, uint8_t
#include <queue> // priority_queue
#include <utility> // pair
#include <vector>
#include <functional> // greater

// 끊어진 링크 상태나 유효하지 않은 경로를 나타내는 상수
constexpr int NO_LINK = NETSIM2_NO_LINK;

struct RouterState {
    int my_id; // 현재 라우터의 고유 ID
    int initial_exit = -1;
    int num_nodes; // 네트워크의 전체 노드 수

    // O(1) 접근을 위한 1차원/2차원 평면 배열 구조
    std::vector<int> links;                 // 내가 직접 연결된 이웃의 cost
    uint64_t my_seq;                        // 내 상태 정보(LSA)의 현재 시퀀스 번호

    std::vector<uint64_t> seq;              // 각 노드별 최신 LSA 시퀀스 번호 기록
    std::vector<uint8_t> have;              // 각 노드의 LSA 수신 여부
    std::vector<std::vector<int>> adj;      // LSDB 전체 지도: adj[origin][neighbor] = cost

    // 양쪽의 광고를 반영한 대칭 비용과 실제 탐색 대상
    std::vector<std::vector<int>> metric;
    std::vector<std::vector<int>> neighbors;

    // 비용 상승 시 이전 경로와 새 경로 사이의 일시적인 역방향 전환을 제한한다.
    int64_t changed_at = 0;
    bool rising = false;
    std::vector<long long> distance;
    std::vector<int> old_hop;
    std::vector<int64_t> delay;
    bool dirty;                             // 토폴로지 변경 여부
    std::vector<int> next_hop;              // 계산된 다음 홉 저장 (캐시)
};

// 링크가 정상적으로 연결되어 있는지(비용이 1 이상인지) 확인하는 함수
static bool up(int c) { return c >= 1; }

// 시뮬레이터 실행 중 발신자별 단조 증가 번호를 사용한다.
// 작은 번호는 한 바이트로 전송하고, 잘린 값과 비정규 인코딩은 거부한다.
static int read_version(const uint8_t* data, int len, uint64_t& seq) {
    seq = 0;
    for (int i = 1; i < len && i <= 10; ++i) {
        const uint8_t b = data[i];
        if (i == 10 && b > 1) return -1;
        seq |= uint64_t(b & 127) << (7 * (i - 1));
        if (!(b & 128)) return b ? i + 1 : -1;
    }
    return -1;
}

// LSA 메시지를 압축된 바이트 배열 포맷으로 생성하는 함수
static std::vector<uint8_t> build_lsa(int origin, uint64_t seq, const std::vector<int>& links_array, int num_nodes) {
    std::vector<uint8_t> p;
    p.reserve(11 + num_nodes * 2);
    p.push_back(static_cast<uint8_t>(origin));
    do {
        uint8_t b = seq & 127;
        seq >>= 7;
        p.push_back(seq ? b | 128 : b);
    } while (seq);

    // 배열을 순회하며 살아있는 링크 정보만 (이웃 ID, 비용) 쌍으로 패킹
    for (int v = 0; v < num_nodes; ++v) {
        if (up(links_array[v])) {
            p.push_back(static_cast<uint8_t>(v));
            p.push_back(static_cast<uint8_t>(links_array[v]));
        }
    }
    return p;
}

// 특정 노드의 LSA 정보를 지정한 이웃에게 단방향으로 전송(동기화)하는 함수
static void send_lsa_to(RouterState* s, int origin, int to) {
    if (!s->have[origin]) return; // 해당 노드의 정보를 아직 모르면 전송 불가
    std::vector<uint8_t> p = build_lsa(origin, s->seq[origin], s->adj[origin], s->num_nodes);
    send_control(to, p.data(), static_cast<int>(p.size()));
}

// 자신의 최신 링크 상태를 갱신하고 살아있는 모든 이웃에게 플러딩(전파)하는 함수
static void publish_self(RouterState* s, int skip_neighbor) {
    s->adj[s->my_id] = s->links; // 내 LSDB에 현재 내 실제 링크 상태 최신화
    s->seq[s->my_id] = s->my_seq; // 내 시퀀스 갱신
    s->have[s->my_id] = 1; // 내 정보 수신 완료 마킹
    s->dirty = true; // 토폴로지가 변했으므로 라우팅 테이블 다익스트라 재계산 플래그 ON

    // 전파할 내 압축 LSA 메시지 생성
    std::vector<uint8_t> p = build_lsa(s->my_id, s->my_seq, s->links, s->num_nodes);
    for (int v = 0; v < s->num_nodes; ++v) {
        // 특정 이웃(skip_neighbor)을 제외하고 연결된 모든 이웃에게 전송
        if (up(s->links[v]) && v != skip_neighbor) {
            send_control(v, p.data(), static_cast<int>(p.size()));
        }
    }
}

// 직접 연결은 로컬 이벤트가 우선한다. 단절은 한쪽에서만 알려도 즉시 반영한다.
static void set_edge(RouterState* s, int u, int v, int cost) {
    int old = s->metric[u][v];
    if (up(old) != up(cost)) {
        auto update = [&](int from, int to) {
            auto& peers = s->neighbors[from];
            if (up(cost)) peers.push_back(to);
            else peers.erase(std::remove(peers.begin(), peers.end(), to), peers.end());
        };
        update(u, v);
        update(v, u);
    }
    s->metric[u][v] = s->metric[v][u] = cost;
}

static void refresh_routes(RouterState* s) {
    int n = s->num_nodes;
    std::vector<long long> dist(n, LLONG_MAX); // 최소 비용 거리 배열
    std::vector<int> first(n, -1); // 목적지까지 가기 위해 거쳐야 할 첫 번째 이웃 노드

    using Node = std::pair<long long, int>; // <비용 누적값, 노드 ID>
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq; // 최소 힙 기반 우선순위 큐

    dist[s->my_id] = 0; // 나 자신까지의 거리는 0
    first[s->my_id] = s->my_id;
    pq.push({0LL, s->my_id});

    while (!pq.empty()) {
        Node cur = pq.top();
        pq.pop();

        long long d = cur.first;
        int u = cur.second;
        if (d != dist[u]) continue; // 이미 더 짧은 경로로 방문한 적이 있다면 스킵

        for (int v : s->neighbors[u]) {
            int c = s->metric[u][v];

            // 첫 번째 홉 계산: 현재 내 노드에서 직접 뻗어나가는 경우 v가 첫 홉, 그 외는 출발지(u)의 첫 홉을 상속
            int cand = (u == s->my_id) ? v : first[u];
            if (cand < 0) continue;

            long long nd = d + c;
            // 일관된 라우팅을 위해 경로 비용이 같을 경우 노드 ID가 작은 쪽을 우선시
            if (nd < dist[v] || (nd == dist[v] && (first[v] < 0 || cand < first[v]))) {
                dist[v] = nd;
                first[v] = cand; // 다음 홉 업데이트
                pq.push({nd, v});
            }
        }
    }
    for (int d = 0; d < n; ++d) {
        int old = s->next_hop[d];
        s->delay[d] = 0;
        if (s->rising && old >= 0 && first[d] >= 0 && old != first[d] &&
            up(s->links[old]) && dist[d] > s->distance[d]) {
            s->old_hop[d] = old;
            const long long slack = dist[d] - s->distance[d];
            // 새 방향에서 이전 경로를 따라 되돌아올 수 있는 구간의 왕복 시간을
            // 추정한다. 비용 증가분을 넘겨 이전 홉을 유지하지 않는다.
            for (int x = 0; x < n; ++x) {
                if (first[x] == first[d] && dist[x] <= slack / 2)
                    s->delay[d] = std::max<int64_t>(s->delay[d], 2 * dist[x]);
            }
        }
    }
    s->distance.swap(dist);
    s->next_hop.swap(first);
    s->dirty = false;
    s->rising = false;
}

extern "C" {

// 라우터 초기화 콜백: 시뮬레이션 시작 시 호출되어 초기 상태를 구성하는 함수
RouterState* router_init(int my_id, int num_nodes, const int* neighbor_ids, const int* link_costs, int num_neighbors) {
    RouterState* s = new RouterState();
    s->my_id = my_id;
    s->num_nodes = num_nodes;
    s->my_seq = 1; // 초기 시퀀스 번호는 1부터 시작

    // O(1) 접근이 가능한 벡터 배열 크기 및 기본값 초기화
    s->links.assign(num_nodes, NO_LINK);
    s->seq.assign(num_nodes, 0);
    s->have.assign(num_nodes, 0);
    s->neighbors.resize(num_nodes);
    s->metric.assign(num_nodes, std::vector<int>(num_nodes, NO_LINK));
    s->adj.assign(num_nodes, std::vector<int>(num_nodes, NO_LINK));
    s->dirty = true; // 최초 상태이므로 라우팅 테이블 계산 플래그 ON
    s->next_hop.assign(num_nodes, -1);
    s->distance.assign(num_nodes, LLONG_MAX);
    s->old_hop.assign(num_nodes, -1);
    s->delay.assign(num_nodes, 0);

    // 초기 주어진 이웃 노드들과의 링크 비용 등록
    for (int i = 0; i < num_neighbors; ++i) {
        if (neighbor_ids[i] >= 0 && neighbor_ids[i] < num_nodes) {
            s->links[neighbor_ids[i]] = link_costs[i];
            set_edge(s, my_id, neighbor_ids[i], link_costs[i]);
        }
    }

    if (num_neighbors == 1) s->initial_exit = neighbor_ids[0];
    publish_self(s, -1); // 내 초기 정보를 주변 이웃들에게 전파
    return s; // 생성된 상태 객체 반환 (이후 시뮬레이터 콜백에서 계속 사용됨)
}

// 인접한 링크의 비용이 변하거나, 끊어지거나, 새로 연결되었을 때 호출되는 콜백 함수
void on_link_change(RouterState* s, int neighbor, int new_cost) {
    if (!s || neighbor < 0 || neighbor >= s->num_nodes || neighbor == s->my_id ||
        (new_cost != NO_LINK && (new_cost < 1 || new_cost > 100)) ||
        s->links[neighbor] == new_cost) return;

    const bool rising = up(s->links[neighbor]) && new_cost > s->links[neighbor];
    // 변경 직전까지 패킷이 없던 라우터도 전환 기준이 필요하다.
    if (rising && s->dirty) refresh_routes(s);
    s->changed_at = get_now();
    s->rising = rising;
    s->initial_exit = -1;
    bool was_up = up(s->links[neighbor]); // 기존에 연결되어 있었는지 여부
    bool is_up = new_cost != NO_LINK; // 새 상태가 연결 상태인지 여부

    // 두 망이 합쳐질 때 이전 경로 캐시가 남아 있어도 상태를 교환한다.
    set_edge(s, s->my_id, neighbor, new_cost);
    const bool need_sync = is_up && !was_up;
    s->links[neighbor] = is_up ? new_cost : NO_LINK; // 내 로컬 링크 정보 업데이트
    s->dirty = true;
    if (s->my_seq == UINT64_MAX) return; // 번호를 재사용하지 않는다.
    ++s->my_seq;

    if (need_sync) { // 새 파티션 결합으로 인한 정보 불일치 해결
        for (int o = 0; o < s->num_nodes; ++o) {
            // 내가 아는 모든 노드의 최신 지도를 새로 연결된 이웃에게 통째로 넘겨주어 싱크 수행
            if (o != s->my_id && s->have[o]) {
                send_lsa_to(s, o, neighbor);
            }
        }
    }
    publish_self(s, -1); // 변동된 내 상태는 살아있는 모든 이웃에게 즉시 전파
}

// 이웃 라우터로부터 제어 메시지(LSA)를 수신했을 때 호출되는 콜백 함수
void on_control(RouterState* s, int from, const uint8_t* payload, int len) {
    if (!s || !payload || len < 2 || from < 0 || from >= s->num_nodes ||
        !up(s->links[from])) return;
    const int origin = payload[0];
    if (origin >= s->num_nodes || origin == s->my_id) return;
    uint64_t rseq;
    const int start = read_version(payload, len, rseq);
    if (start < 0 || (len - start) % 2 || rseq <= s->seq[origin]) return;

    std::vector<int> row(s->num_nodes, NO_LINK);
    for (int i = start; i < len; i += 2) {
        const int v = payload[i], cost = payload[i + 1];
        if (v >= s->num_nodes || v == origin || !up(cost) || cost > 100 || up(row[v])) return;
        row[v] = cost;
    }
    bool changed = false, increase = true;
    for (int v = 0; v < s->num_nodes; ++v) {
        if (row[v] == s->adj[origin][v]) continue;
        const int previous = s->adj[origin][v];
        s->adj[origin][v] = row[v];
        if (v == s->my_id) continue;
        const int old = s->metric[origin][v];
        const int reverse = s->adj[v][origin];
        int cost = NO_LINK;
        if (up(row[v]) && up(reverse)) {
            // 직전에 양쪽 비용이 일치했다면 먼저 도착한 변경을 사용한다.
            // 여러 변경이 겹쳐 순서를 알 수 없을 때는 큰 비용을 유지한다.
            cost = previous == reverse ? row[v] : std::max(row[v], reverse);
        }
        if (cost == old) continue;
        if (!changed && s->dirty && up(old) && cost > old) refresh_routes(s);
        set_edge(s, origin, v, cost);
        changed = true;
        increase &= up(old) && cost > old;
    }
    s->seq[origin] = rseq;
    s->have[origin] = 1;
    if (changed) {
        s->changed_at = get_now();
        s->rising = !s->dirty && increase;
        s->dirty = true;
    }

    // 수신한 새 정보를 나를 제외한 다른 이웃들에게 릴레이(재플러딩)
    for (int v = 0; v < s->num_nodes; ++v) {
        // 정보를 준 사람(from)과 정보의 주체(origin)에게는 다시 메아리칠 필요 없음
        if (up(s->links[v]) && v != from && v != origin) {
            send_control(v, payload, len);
        }
    }
}

// 데이터 패킷이 도착했을 때, 이 패킷을 전달할 다음 이웃(Next Hop)을 결정하는 콜백 함수
int on_packet(RouterState* s, int dst) {
    if (!s || dst < 0 || dst >= s->num_nodes || dst == s->my_id) return -1; // 목적지가 비정상이면 패킷 명시적 폐기(Drop)

    if (s->dirty) refresh_routes(s);
    if (s->delay[dst] && get_now() - s->changed_at <= s->delay[dst] &&
        up(s->links[s->old_hop[dst]])) return s->old_hop[dst];

    int h = s->next_hop[dst];
    // 계산된 목적지 첫 홉이 유효하고 현재 실제로 살아있는 이웃이라면 정상 포워딩
    if (h >= 0 && up(s->links[h])) {
        return h;
    }

    // 초기 단일 링크의 지연보다 이른 시점에는 외부 패킷이 도착할 수 없다.
    // 따라서 이 노드가 출발지이며, 도달 가능한 목적지로 가는 첫 홉은 유일하다.
    const int only = s->initial_exit;
    if (only >= 0 && up(s->links[only]) && get_now() < s->links[only]) return only;

    // 경로가 없으면 임의의 이웃으로 전달하지 않는다.
    return -1;
}

// 타이머 예약 시 호출되는 콜백 함수
void on_timer(RouterState* s) {
    (void)s; // 주기적 갱신을 사용하지 않아 Cost를 아끼기 위해 의도적으로 비워둠
}

// 시뮬레이션 종료 시 호출되는 콜백 함수
void router_shutdown(RouterState* s) {
    delete s; // 동적 할당된 라우터 상태 메모리를 해제하여 메모리 누수 방지
}

}
