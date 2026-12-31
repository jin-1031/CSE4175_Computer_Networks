#include "netsim.h"
#include <algorithm> // min, max, uniqe
#include <cmath> // log, exp 
#include <cstdint>
#include <cstring> // memcpy
#include <fstream>
#include <vector>

namespace { // 다른 소스 파일과의 충돌을 제한

constexpr int kMaxPayload = 65535; // 최대 페이로드(데이터) 크기
constexpr int kHeaderBytes = 2; // 프레임 헤더, 페이로드 크기를 나타냄
constexpr int kCrcBytes = 4; // CRC-32 체크섬
constexpr int kRoundTripCost = 250; // 기본 고정 비용
constexpr double kMaxBerEstimate = 0.02; // 추정할 비트 에러율 상한

struct StatBin { // 특정 비트 크기별 전송 결과를 기록(통계)
    int bits = 0; // 에러 검출 총 비트 수
    long long ack = 0; // ack 받은 수
    long long nak = 0; // nak 받은 수
};

std::vector<StatBin> g_stats; // 통계데이터 누적 저장
long long g_total_bits = 0; // 누적 전송 시도 비트 수
long long g_total_naks = 0; // 누적 nak 횟수

// CRC 테이블
uint32_t g_crc_table[256];

void init_crc32_table() { // 테이블 미리 채워두기
    for (int i = 0; i < 256; ++i) {
        uint32_t crc = static_cast<uint32_t>(i) << 24; // MSB 위치로 이동
        for (int j = 0; j < 8; ++j) { 
            // 최상위 비트가 1이면 왼쪽 시프트 후 다항식과 XOR, 0이면 시프트만
            crc = (crc & 0x80000000u) ? ((crc << 1) ^ 0x04C11DB7u) : (crc << 1);
        }
        g_crc_table[i] = crc; // 계산 완료된 32비트 CRC 저장
    }
}

// 미리 계산된 테이블로 CRC32를 빠르게 계산하는 함수
uint32_t crc32_fast(const uint8_t *data, int len) {
    uint32_t crc = 0;
    for (int i = 0; i < len; ++i) { // 입력받은 데이터의 모든 바이트 순회
        // 기존 CRC의 최상위 바이트와 현재 데이터 바이트를 XOR하여 인덱스 결정한 뒤 최적화
        crc = (crc << 8) ^ g_crc_table[static_cast<uint8_t>((crc >> 24) ^ data[i])];
    }
    return crc;
}

// 프레임 전송 결과를 분석해 통계 기록하는 함수
void record_attempt(int protected_bits, bool acked) {
    // 누적 데이터로 인한 알고리즘 둔감화 방지
    // 최근 트렌드 반영을 위한 통계 감쇠
    if (g_total_bits > 32000000LL) { 
        g_total_bits /= 2;
        g_total_naks /= 2;
        for (auto &bin : g_stats) {
            bin.ack /= 2;
            bin.nak /= 2;
        }
    }

    g_total_bits += protected_bits;
    if (!acked) ++g_total_naks; // 실패(nak)인 경우 증가

    for (auto &bin : g_stats) { // 기존 목록 중 현재 전송 비트 크기와 동일한 그룹 검색
        if (bin.bits == protected_bits) {
            if (acked) ++bin.ack; // 해당 그룹 ack 증가
            else ++bin.nak; // 실패시 nak 증가
            return;
        }
    }

    StatBin bin; // 기존에 없던 크기라면 새 객체 생성
    bin.bits = protected_bits; // 현재 크기 할당
    bin.ack = acked ? 1 : 0; // 첫 시도에 맞춰 ack를 1 또는 0 초기화
    bin.nak = acked ? 0 : 1; 
    g_stats.push_back(bin); // 새로 만든 그룹 추가
}

// 동적 윈도우 크기 조절시 페이로드 크기 후보를 생성하는 함수
const std::vector<int> &payload_candidates() {
    static std::vector<int> candidates;

    // 이미 후보군 리스트가 만들어져 있다면 새로 만들지 않고 그대로 반환
    if (!candidates.empty()) return candidates;

    // 네트워크 환경이 매우 극악할 때 사용할 소형 페이로드 크기 정의
    const int tiny[] = {1, 2, 4, 8, 12, 16, 24, 32, 40};

    // 후보 벡터에 삽입
    candidates.insert(candidates.end(), tiny, tiny + sizeof(tiny) / sizeof(tiny[0]));

    // 48바이트~256바이트 8바이트 간격으로 조밀하게 추가
    for (int p = 48; p <= 256; p += 8) candidates.push_back(p);
    
    // 288바이트~1024바이트 32바이트 간격으로 추가
    for (int p = 288; p <= 1024; p += 32) candidates.push_back(p);

    // 1088~4096바이트 128바이트 간격으로 추가
    for (int p = 1088; p <= 4096; p += 128) candidates.push_back(p);

    // 4352바이트~16384바이트 512바이트 간격으로 추가
    for (int p = 4352; p <= 16384; p += 512) candidates.push_back(p);

    // 17408바이트~ 2048바이트 간격으로 추가
    for (int p = 17408; p <= 65536; p += 2048) {
        // 상한선이 최대 페이로드(65535) 크기를 초과하지 않도록
        candidates.push_back(std::min(p, kMaxPayload));
    }

    // 마지막 요소가 최대값(65535)이 아니라면 명시적으로 추가
    if (candidates.back() != kMaxPayload) candidates.push_back(kMaxPayload);
    // 중복 제거
    candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
    return candidates;
}

// 주어진 제한 값 이하 중에서 가장 큰 페이로드 후보 값 찾는 함수
int largest_candidate_at_most(int limit) {
    const auto &candidates = payload_candidates();
    int best = candidates.front(); // 최소 크기 선택
    for (int p : candidates) {
        if (p > limit) break; // 제한 크기보다 커지만 반복 중단
        best = p; // 제한 이하 중 가장 큰 값을 정답 후보로 업데이트
    }
    return best; // 조건에 부합한 가장 큰 후보 반환
}

// MLE 알고리즘
// 수집된 통계를 기반으로 현재 채널의 ber를 추정하는 함수
double mle_ber_from_observations() {
    // 에러가 한 번도 없었다면 이상적인 채널로 간주(ber 0.0)
    if (g_total_naks == 0) return 0.0;

    // MLE 미분 방정식 수식을 구현
    auto derivative = [](double p) {
        // log(1-p) 계산
        const double log_ok = std::log1p(-p);
        double d = 0.0;

        // 통계를 돌며 각 크기별 미분항을 계산해 누적
        for (const auto &bin : g_stats) {
            const double bits = static_cast<double>(bin.bits);
            if (bin.ack) { // 해당 크기에서 ack 이력 존재시
                // ack 성공 확률 미분 변화량 누적
                d -= static_cast<double>(bin.ack) * bits / (1.0 - p);
            }
            if (bin.nak) { // 해당 크기에서 nak 이력 존재시
                const double x = bits * log_ok;
                double term = 0.0;
                if (x > -50.0) { // 언더플로우 방지
                    // nak 발생 확률 미분 수식
                    term = bits * std::exp((bits - 1.0) * log_ok) / (-std::expm1(x));
                }
                // 실패 카운트를 곱해 미분 총합에 가산
                d += static_cast<double>(bin.nak) * term;
            }
        }
        return d;
    };

    double lo = 1e-12; // 이분 탐색 범위 하한선
    double hi = kMaxBerEstimate; // 탐색 범위 상한선(정의된 최대 에러율)

    // 상한선에서도 미분값이 양수라면 최고 에려율 반환
    if (derivative(hi) > 0.0) return hi;

    // 이분 탐색을 50회 동안 반복 수행(정밀함을 위해)
    for (int i = 0; i < 50; ++i) {
        const double mid = (lo + hi) * 0.5; // 중간값 계산
        if (derivative(mid) > 0.0) lo = mid; // 미분값이 0보다 크면 하한선을 mid로 이동
        else hi = mid; // 미분값이 0보다 작거나 같으면 상한선을 mid로 이동ㅇ
    }
    return (lo + hi) * 0.5; // ber 추정치 반환
}

// 주어진 ber에서 가성비가 극대화되는 페이로드 크기 찾는 함수
int best_payload_for_ber(double ber) {
    ber = std::max(1e-12, std::min(kMaxBerEstimate, ber));
    const double log_ok = std::log1p(-ber); // 1비트가 에러 없이 전송될 확률

    int best_payload = 96;
    double best_score = 1e300;

    // 사용 가능한 모든 페이로드 후보들 검증
    for (int payload : payload_candidates()) {
        const double p = static_cast<double>(payload);
        // 에러 검출 대상이 되는 총 비트 수
        const double protected_bits = 8.0 * (p + kCrcBytes);

        const double score =
            std::log(p + kHeaderBytes + kCrcBytes + kRoundTripCost)
            - std::log(p)
            - protected_bits * log_ok;

        if (score < best_score) { // 더 효율적이라면
            best_score = score; // 갱신
            best_payload = payload;
        }
    }
    return best_payload; // 전송 효율이 가장 높은 페이로드 후보 크기 반환
}

// 다음에 보낼 페이로드 크기를 결정하는 함수
int choose_next_payload(int current_payload) {
    // 현재까지 수집된 통계로 예측 채널의 비트 에러율 계산
    double ber = mle_ber_from_observations();

    // 보수적 하한선 조정
    // 데이터 전송 초기 페이로드가 폭발적으로 커지는 현상 방지
    const double conservative_floor = 0.5 / static_cast<double>(std::max<long long>(1, g_total_bits));
    ber = std::max(ber, conservative_floor); 

    int target = best_payload_for_ber(ber); // 이론상 최적 페이로드 크기 도출

    if (target > current_payload) { // 목표 크기가 더 커서 윈도우 확장 필요시
        // 급격한 확장을 막기 위해 증가를 제한
        const int growth_cap = std::min(
            kMaxPayload,
            std::max(current_payload + 1, current_payload * 2)
        );
        // 제한된 상한선 이하에 있는 공식 페이로드 후보 중 가장 큰 후보 선택
        target = largest_candidate_at_most(growth_cap);
    }

    else if (target < current_payload) {
        // 급격한 패킷 크기 감소 방지
        // 무작정 패킷을 최소 단위로 쪼개서 스코어가 망가지는 현상을 원천 차단
        int shrink_cap = std::max(16, current_payload / 2); 
        target = std::max(target, shrink_cap);
        target = largest_candidate_at_most(target); 
    }

    // 최종 페이로드 크기가 1바이트-65535 바이트 범위를 절대 벗어나지 않도록
    return std::max(1, std::min(kMaxPayload, target));
}

// 원본 데이터에 헤더와 CRC를 붙여 프레임을 조립하는 함수
int make_frame(const uint8_t *payload, int payload_size, std::vector<uint8_t> *frame) {
    // Big-Endian (Network Byte Order) 2바이트 size 저장
    // 페이로드 크기의 상위 8비트를 프레임의 첫 바이트에 저장
    (*frame)[0] = static_cast<uint8_t>((payload_size >> 8) & 0xff);
    // 페이로드 크기의 하위 8비트를 프레임의 두번째 바이트에 저장
    (*frame)[1] = static_cast<uint8_t>(payload_size & 0xff);

    // 2바이트 헤더 뒤 공강네 실제 페이로드 데이터 복사
    std::memcpy(frame->data() + kHeaderBytes, payload, static_cast<size_t>(payload_size));

    const int crc_offset = kHeaderBytes + payload_size;
    // 헤더부터 페이로드 전체에 대해 CRC-32 체크섬 생성 
    const uint32_t crc = crc32_fast(frame->data(), crc_offset);

    // 4바이트 CRC 저장
    // 32비트 CRC 중 가장 상위 바이트 저장
    (*frame)[crc_offset] = static_cast<uint8_t>((crc >> 24) & 0xff);
    (*frame)[crc_offset + 1] = static_cast<uint8_t>((crc >> 16) & 0xff);
    (*frame)[crc_offset + 2] = static_cast<uint8_t>((crc >> 8) & 0xff);
    (*frame)[crc_offset + 3] = static_cast<uint8_t>(crc & 0xff);

    return crc_offset + kCrcBytes; // 프레임의 최종 바이트 크기 반환
}

}  // namespace

// 메인 함수
int main(int argc, char **argv) {
    // 오직 input_file 경로 하나만 인자로 받음
    if (argc != 2) return 1; // 인자 개수가 정확히 2개(실행파일명, 파일경로)가 아니라면 비정상 종료 코드 1 반환

    // 입력 받은 경로의 파일을 바이너리 모드로 열기
    std::ifstream input(argv[1], std::ios::binary);
    if (!input) return 1;

    init_crc32_table(); // 프로그램 시작 전후 CRC 테이블 초기화

    std::vector<uint8_t> payload(kMaxPayload);
    std::vector<uint8_t> frame(kHeaderBytes + kMaxPayload + kCrcBytes);

    int next_payload = 96; // 최초 시작 페이로드 크기로 96 설정

    while (true) { // 파일 전체 내용을 다 전송할 때까지 무한 루프
        // 현재 결정된 다음 페이로드 크기만큼 바이트 읽기
        input.read(reinterpret_cast<char *>(payload.data()), next_payload);
        // 실제로 파일에서 읽어온 데이터의 바이트 크기
        const int payload_size = static_cast<int>(input.gcount());

        if (payload_size <= 0) break; // 읽어온 데이터가 없다면 루프 탈출

        // 읽어온 데이터 버퍼를 프레임으로 빌드하고 총 길이 반환
        const int frame_size = make_frame(payload.data(), payload_size, &frame);
        const int protected_bits = 8 * (payload_size + kCrcBytes);

        while (true) { // 네트워크 프레임 전송 상태에 따른 재전송 처리
            const int result = send_frame(frame.data(), frame_size);

            if (result == NETSIM_ACK) { // ack
                record_attempt(protected_bits, true);
                break;
            }

            if (result == NETSIM_NAK) { // nak
                record_attempt(protected_bits, false);
                continue;
            }

            // NETSIM_ERROR 발생 시 예외 처리
            return 2;
        }

        // 현재 전송 결과를 반영해 다음 전송시 사용할 페이로드 크기 계산
        next_payload = choose_next_payload(next_payload);
    }

    return 0; // 정상 종료
}