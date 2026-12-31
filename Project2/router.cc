#include "netsim2.h"
#include <algorithm> // min, max
#include <climits> // LLONG_MAX
#include <cstdint> // uint16_t, uint8_t
#include <queue> // priority_queue
#include <utility> // pair
#include <vector>
#include <functional> // greater

// 끊어진 링크 상태나 유효하지 않은 경로를 나타내는 상수
constexpr int NO_LINK = NETSIM2_NO_LINK;

struct RouterState {
    int my_id; // 현재 라우터의 고유 ID
    int num_nodes; // 네트워크의 전체 노드 수
    
    // O(1) 접근을 위한 1차원/2차원 평면 배열 구조
    // std::map 제거하여 메모리 할당 병목 및 연산 최소화
    std::vector<int> links;                 // 내가 직접 연결된 이웃의 cost
    uint16_t my_seq;                        // 내 상태 정보(LSA)의 현재 시퀀스 번호

    std::vector<uint16_t> seq;              // 각 노드별 최신 LSA 시퀀스 번호 기록
    std::vector<uint8_t> have;              // 각 노드의 LSA 수신 여부
    std::vector<std::vector<int>> adj;      // LSDB 전체 지도: adj[origin][neighbor] = cost

    // 성능 최적화용 캐시 및 상태
    bool dirty;                             // 토폴로지 변경 여부
    std::vector<int> next_hop;              // 계산된 다음 홉 저장 (캐시)
    std::vector<int> fallback_cursor;       // 분산 핑퐁을 위한 커서
};

// 링크가 정상적으로 연결되어 있는지(비용이 1 이상인지) 확인하는 함수
static bool up(int c) { return c >= 1; }

// 수신한 시퀀스 번호가 기존 번호보다 최신인지 판별하는 함수
static bool newer(uint16_t a, uint16_t b) {
    if (b == 0) return a != 0; // 초기 상태(0)라면 무조건 수신한 것을 최신으로 간주
    return a != b && static_cast<int16_t>(a - b) > 0;
}

// 시퀀스 번호를 1 증가시키되, 0은 미수신 예약어이므로 건너뛰는 함수
static void bump(uint16_t& x) {
    ++x;
    if (x == 0) ++x;
}

// LSA 메시지를 압축된 바이트 배열 포맷으로 생성하는 함수
static std::vector<uint8_t> build_lsa(int origin, uint16_t seq, const std::vector<int>& links_array, int num_nodes) {
    std::vector<uint8_t> p;
    p.reserve(3 + num_nodes * 2); // 헤더(3바이트) + (최대 간선 수 * 2바이트) 만큼 메모리 미리 할당
    p.push_back(static_cast<uint8_t>(origin)); // 1바이트: 발신자 ID
    p.push_back(static_cast<uint8_t>(seq & 0xff)); // 1바이트: 시퀀스 번호 하위 8비트
    p.push_back(static_cast<uint8_t>((seq >> 8) & 0xff)); // 1바이트: 시퀀스 번호 상위 8비트
    
    // 배열을 순회하며 살아있는 링크 정보만 (이웃 ID, 비용) 쌍으로 패킹
    for (int v = 0; v < num_nodes; ++v) {
        if (up(links_array[v])) {
            p.push_back(static_cast<uint8_t>(v));
            p.push_back(static_cast<uint8_t>(links_array[v]));
        }
    }
    return p; // 완성된 최소 용량의 압축 LSA 반환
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

// 두 노드(u, v) 사이의 간선 비용을 산출하는 함수 (단방향/양방향 정보 교차 검증)
static int edge_cost(const RouterState* s, int u, int v, bool lenient) {
    int uv = (u == s->my_id) ? s->links[v] : s->adj[u][v]; // u가 주장하는 v로의 비용
    if (u == s->my_id) return uv; // 내가(u) 직접 아는 연결 정보는 신뢰하여 즉시 반환
    
    int vu = (v == s->my_id) ? s->links[u] : s->adj[v][u];
    
    // 관대 모드: LSA 정보가 아직 동기화되지 않은 상황에 한쪽이라도 연결을 주장하면 길로 인정
    if (lenient) {
        if (up(uv) && up(vu)) return std::min(uv, vu); // 양쪽 모두 주장시 더 작은 비용 선택
        if (up(uv)) return uv;
        if (up(vu)) return vu;
        return NO_LINK;
    }

    // 엄격 모드: 유령 경로 원천 차단, 양쪽 노드가 모두 서로를 이웃으로 인정해야만 유효한 길로 취급
    if (!up(uv) || !up(vu)) return NO_LINK;
    return std::min(uv, vu);
}

// 다익스트라 알고리즘을 사용해 모든 노드로 가는 최단 경로의 첫 번째 홉을 계산하는 함수
static std::vector<int> dijkstra(const RouterState* s, bool lenient) {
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

        for (int v = 0; v < n; ++v) {
            if (u == v) continue;
            int c = edge_cost(s, u, v, lenient); // 모드(엄격/관대)에 따른 간선 비용 확인
            if (!up(c)) continue; // 끊어진 링크면 스킵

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
    return first; // 계산된 모든 목적지별 다음 홉 배열 반환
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
    s->adj.assign(num_nodes, std::vector<int>(num_nodes, NO_LINK));
    s->dirty = true; // 최초 상태이므로 라우팅 테이블 계산 플래그 ON
    s->next_hop.assign(num_nodes, -1);
    s->fallback_cursor.assign(num_nodes, 0);

    // 초기 주어진 이웃 노드들과의 링크 비용 등록
    for (int i = 0; i < num_neighbors; ++i) {
        if (neighbor_ids[i] >= 0 && neighbor_ids[i] < num_nodes) {
            s->links[neighbor_ids[i]] = link_costs[i];
        }
    }

    publish_self(s, -1); // 내 초기 정보를 주변 이웃들에게 전파
    return s; // 생성된 상태 객체 반환 (이후 시뮬레이터 콜백에서 계속 사용됨)
}

// 인접한 링크의 비용이 변하거나, 끊어지거나, 새로 연결되었을 때 호출되는 콜백 함수
void on_link_change(RouterState* s, int neighbor, int new_cost) {
    if (!s || neighbor < 0 || neighbor >= s->num_nodes) return;
    
    bool was_up = up(s->links[neighbor]); // 기존에 연결되어 있었는지 여부
    bool is_up = new_cost != NO_LINK; // 새 상태가 연결 상태인지 여부
    
    // 새 파티션 여부 검증 (진짜 필요한 경우에만 전체 DB를 강제로 동기화)
    bool need_sync = false;
    if (is_up && !was_up) { // 새로 연결된 이웃일 경우
        std::vector<int> nh = dijkstra(s, false); // 엄격한 경로 탐색
        need_sync = (nh[neighbor] < 0);           // 우회로조차 갈 수 없는 곳이었다면 완전히 새로운 파티션 결합 상황으로 판단
    }

    s->links[neighbor] = is_up ? new_cost : NO_LINK; // 내 로컬 링크 정보 업데이트
    bump(s->my_seq); // 링크 상태가 변했으므로 내 시퀀스 증가
    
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
    // 패킷 최소 길이(헤더 3바이트) 및 페이로드 구조(노드+비용 쌍이므로 짝수) 유효성 검증
    if (!s || !payload || len < 3 || ((len - 3) % 2) != 0) return;
    
    int origin = payload[0]; // 정보의 최초 발신 노드
    // 유효하지 않은 발신자이거나, 내가 보낸 정보가 돌아온 것이라면 처리 무시
    if (origin < 0 || origin >= s->num_nodes || origin == s->my_id) return;

    // 16비트 시퀀스 번호 복원
    uint16_t rseq = static_cast<uint16_t>(static_cast<uint16_t>(payload[1]) | (static_cast<uint16_t>(payload[2]) << 8));
    // 이미 받은 적 있는 정보인데 더 최신이 아니라면(과거/중복 정보) 폐기하여 무한 플러딩 루프 방지
    if (s->have[origin] && !newer(rseq, s->seq[origin])) return; 

    // LSA 패킷 내부 데이터 안전성 검증
    std::vector<uint8_t> seen(s->num_nodes, 0);
    for (int i = 3; i < len; i += 2) {
        int v = payload[i];
        int c = payload[i + 1];
        // 유효하지 않은 노드 ID, 자기 자신 참조, 비정상 비용, 중복 데이터가 하나라도 있으면 즉시 폐기
        if (v < 0 || v >= s->num_nodes || v == origin || c < 1 || c > 100 || seen[v]) return;
        seen[v] = 1;
    }

    // 안전성 검증이 끝난 데이터를 내 LSDB에 반영
    s->seq[origin] = rseq; // 최신 시퀀스 업데이트
    s->have[origin] = 1; // 수신 완료 마킹
    s->adj[origin].assign(s->num_nodes, NO_LINK); // 기존 해당 노드의 링크 정보 덮어쓰기를 위해 초기화
    for (int i = 3; i < len; i += 2) {
        s->adj[origin][payload[i]] = payload[i + 1]; // 새로운 링크 정보 등록
    }
    s->dirty = true; // 지도가 바뀌었으므로 다익스트라 재계산 예약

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
    if (!s || dst < 0 || dst >= s->num_nodes) return -1; // 목적지가 비정상이면 패킷 명시적 폐기(Drop)
    
    // 1단계: 엄격한 다익스트라 탐색 (성능 최적화를 위해 캐시 활용)
    if (s->dirty) {
        s->next_hop = dijkstra(s, false); // 양방향 검증을 거친 확실한 최단 경로 테이블 캐싱
        s->dirty = false;
    }

    int h = s->next_hop[dst];
    // 계산된 목적지 첫 홉이 유효하고 현재 실제로 살아있는 이웃이라면 정상 포워딩
    if (h >= 0 && up(s->links[h])) {
        return h;
    }

    // 2단계: 관대한 다익스트라 탐색
    std::vector<int> lenient_nh = dijkstra(s, true); // 한쪽 연결 정보만 있어도 긍정적으로 탐색
    h = lenient_nh[dst];
    if (h >= 0 && up(s->links[h])) { // 유망한 경로가 도출되었다면 그쪽으로 포워딩 시도
        return h;
    }

    // 3단계: 라운드 로빈 분산 스톨링 (패킷 Drop 원천 봉쇄)
    int active_neighbors = 0;
    for (int v = 0; v < s->num_nodes; ++v) {
        if (up(s->links[v])) active_neighbors++; // 현재 살아있는 전체 이웃 수 집계
    }
    
    // 살아있는 이웃이 단 하나도 없다면 물리적으로 불가능하므로 패킷 Drop
    if (active_neighbors == 0) return -1; 

    // 살아있는 이웃들에게 목적지별로 공평하게 돌아가며 패킷을 떠넘김 (핑퐁 분산)
    // 이를 통해 라우팅 정보가 퍼져 네트워크가 안정화될 때까지 패킷을 버리지 않고 공중에 띄워두며 시간을 범
    int start_idx = s->fallback_cursor[dst] % active_neighbors;
    s->fallback_cursor[dst] = (start_idx + 1) % active_neighbors; // 다음 패킷은 다른 이웃에게 주도록 커서 이동

    int current_idx = 0;
    for (int v = 0; v < s->num_nodes; ++v) {
        if (up(s->links[v])) {
            if (current_idx == start_idx) return v; // 선택된 인덱스의 이웃에게 포워딩
            current_idx++;
        }
    }

    return -1; // 논리적으로 도달 불가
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