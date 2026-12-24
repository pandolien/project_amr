// 다리 신경망 학습 (C++11, 외부 라이브러리 없음)
//   빌드: g++ -std=c++11 -O2 train.cpp -o train
//   사용: ./train leg12_table.csv <나갈 폴더> [가운데 칸 수=16] [시드=1] [full|holdout|nophase]
//     full    49줄 모두로 학습
//     holdout 5줄마다 1줄을 빼고 학습한 뒤, 뺀 줄로 시험
//     nophase 박자를 빼고 속도만 넣는다 (박자가 왜 필요한지 보는 실험)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

const int NI = 3, NO = 12;            // 입력: 속도, sin, cos / 출력: 관절 12개
const double OUT_SCALE = 30.0;        // 각도(도)를 30 으로 나눠 신경망이 다루기 쉬운 크기로
const double PI = 3.14159265358979;

struct Row { double x[NI], y[NO]; };

double scaleSpeed(double v) { return (v - 3.2) / 1.8; }   // 1.4 -> -1, 5.0 -> +1

// 가중치는 한 줄로 늘어놓는다: [가운데 층 (NI+1) x H] [출력 층 (H+1) x NO], 각 칸의 마지막은 편향
class LegNet {
public:
    LegNet(int hidden, unsigned seed) : h_(hidden), w_((NI + 1) * hidden + (hidden + 1) * NO), hid_(hidden) {
        std::mt19937 rng(seed);
        std::normal_distribution<double> a(0, 1.0), b(0, 1.0 / std::sqrt(static_cast<double>(hidden)));
        for (int i = 0; i < size(); i++) w_[i] = i < (NI + 1) * h_ ? a(rng) : b(rng);
    }
    int size() const { return static_cast<int>(w_.size()); }
    std::vector<double>& weights() { return w_; }

    // 앞으로: 입력 -> 가운데 칸(tanh) -> 출력
    void forward(const double* x, double* y) {
        for (int j = 0; j < h_; j++) {
            const double* w = &w_[j * (NI + 1)];
            double s = w[NI];
            for (int i = 0; i < NI; i++) s += w[i] * x[i];
            hid_[j] = std::tanh(s);
        }
        for (int k = 0; k < NO; k++) {
            const double* w = &w_[(NI + 1) * h_ + k * (h_ + 1)];
            y[k] = w[h_];
            for (int j = 0; j < h_; j++) y[k] += w[j] * hid_[j];
        }
    }
    // 역전파: 출력의 틀린 정도 err 를 뒤에서 앞으로 나눠 주며 가중치마다 기울기를 grad 에 더한다
    void backward(const double* x, const double* err, std::vector<double>& grad) const {
        std::vector<double> back(h_, 0.0);
        for (int k = 0; k < NO; k++) {
            const int o = (NI + 1) * h_ + k * (h_ + 1);
            for (int j = 0; j < h_; j++) { grad[o + j] += err[k] * hid_[j]; back[j] += err[k] * w_[o + j]; }
            grad[o + h_] += err[k];
        }
        for (int j = 0; j < h_; j++) {
            const double d = back[j] * (1 - hid_[j] * hid_[j]);   // tanh 의 미분 = 1 - tanh^2
            for (int i = 0; i < NI; i++) grad[j * (NI + 1) + i] += d * x[i];
            grad[j * (NI + 1) + NI] += d;
        }
    }
private:
    int h_;
    std::vector<double> w_, hid_;
};

// 손실 = 제곱 오차의 평균. grad 가 있으면 기울기도 구한다
double loss(LegNet& net, const std::vector<Row>& d, std::vector<double>* grad) {
    double sum = 0;
    const double n = static_cast<double>(d.size() * NO);
    if (grad) grad->assign(net.size(), 0.0);
    for (size_t r = 0; r < d.size(); r++) {
        double y[NO], e[NO];
        net.forward(d[r].x, y);
        for (int k = 0; k < NO; k++) { e[k] = y[k] - d[r].y[k]; sum += e[k] * e[k] / n; e[k] *= 2 / n; }
        if (grad) net.backward(d[r].x, e, *grad);
    }
    return sum;
}
double rmsDeg(LegNet& net, const std::vector<Row>& d) { return std::sqrt(loss(net, d, NULL)) * OUT_SCALE; }

// 미분 검산: 가중치를 아주 조금 움직여 잰 기울기와 역전파 기울기의 가장 큰 차이
double gradCheck(LegNet& net, const std::vector<Row>& d) {
    std::vector<double> g;
    loss(net, d, &g);
    double worst = 0;
    for (int i = 0; i < net.size(); i++) {
        double& w = net.weights()[i];
        const double keep = w, e = 1e-5;
        w = keep + e; const double a = loss(net, d, NULL);
        w = keep - e; const double b = loss(net, d, NULL);
        w = keep;
        worst = std::max(worst, std::fabs((a - b) / (2 * e) - g[i]));
    }
    return worst;
}

const int SNAPS = 7;
const int SNAP_AT[SNAPS] = {0, 10, 30, 100, 300, 1000, 5000};

void saveWeights(LegNet& net, int hidden, const std::string& path) {
    std::ofstream f(path);
    f.precision(10);
    f << NI << " " << hidden << " " << NO << "\n";
    for (int i = 0; i < net.size(); i++) f << net.weights()[i] << "\n";
}

int main(int argc, char** argv) {
    if (argc < 3) { std::printf("사용: train <표.csv> <폴더> [칸] [시드] [full|holdout|nophase]\n"); return 1; }
    const std::string out = argv[2], mode = argc > 5 ? argv[5] : "full";
    const int hidden = argc > 3 ? std::atoi(argv[3]) : 16;
    const unsigned seed = argc > 4 ? static_cast<unsigned>(std::atoi(argv[4])) : 1;
    const bool noPhase = mode == "nophase";

    std::vector<Row> train, test;
    std::ifstream f(argv[1]);
    std::string line;
    std::getline(f, line);
    for (int n = 0; std::getline(f, line); n++) {
        std::stringstream ss(line);
        std::string c;
        std::vector<double> v;
        std::getline(ss, c, ',');   // 동작 이름
        while (std::getline(ss, c, ',')) v.push_back(std::atof(c.c_str()));
        if (v.size() != 4 + NO) { std::printf("줄 %d 의 칸 수가 다릅니다\n", n + 2); return 1; }
        Row r;
        r.x[0] = scaleSpeed(v[0]); r.x[1] = noPhase ? 0 : v[2]; r.x[2] = noPhase ? 0 : v[3];
        for (int k = 0; k < NO; k++) r.y[k] = v[4 + k] / OUT_SCALE;
        (mode == "holdout" && n % 5 == 2 ? test : train).push_back(r);
    }
    if (train.empty()) { std::printf("표를 읽지 못했습니다\n"); return 1; }

    LegNet net(hidden, seed);
    std::printf("%s 칸 %d 가중치 %d, 학습 %d줄 시험 %d줄, 미분 검산 차이 %.1e\n", mode.c_str(), hidden, net.size(),
                static_cast<int>(train.size()), static_cast<int>(test.size()), gradCheck(net, train));

    // 학습: Adam (기울기의 평균 m 과 크기 s 를 기억해 걸음 폭을 맞추는 경사 하강)
    const int STEPS = 20000;
    std::vector<double> g, m(net.size(), 0.0), s(net.size(), 0.0);
    std::ofstream log(out + "/loss_" + mode + ".csv");
    log << "step,rms_deg\n";
    for (int t = 0; t <= STEPS; t++) {
        const double L = loss(net, train, &g);
        if (t < 100 ? t % 5 == 0 : t % 100 == 0) log << t << "," << std::sqrt(L) * OUT_SCALE << "\n";
        if (t == 0 || t == 100 || t == 1000 || t == 5000 || t == STEPS) std::printf("  %6d번: 평균 오차 %.2f도\n", t, std::sqrt(L) * OUT_SCALE);
        for (int k = 0; k < SNAPS; k++)
            if (t == SNAP_AT[k]) saveWeights(net, hidden, out + "/weights_" + mode + "_" + std::to_string(t) + ".txt");   // 배우는 과정 보기용
        if (t == STEPS) break;
        const double lr = 0.01 * (t < STEPS / 2 ? 1.0 : 2.0 * (STEPS - t) / STEPS);   // 뒤로 갈수록 살살
        for (int i = 0; i < net.size(); i++) {
            m[i] = 0.9 * m[i] + 0.1 * g[i];
            s[i] = 0.999 * s[i] + 0.001 * g[i] * g[i];
            net.weights()[i] -= lr * (m[i] / (1 - std::pow(0.9, t + 1))) / (std::sqrt(s[i] / (1 - std::pow(0.999, t + 1))) + 1e-8);
        }
    }
    std::printf("학습 오차 %.2f도", rmsDeg(net, train));
    if (!test.empty()) std::printf(", 시험 오차 %.2f도", rmsDeg(net, test));
    std::printf("\n");

    // 속도별로 한 주기를 100 칸으로 나눠 예측을 적는다
    std::ofstream p(out + "/pred_" + mode + ".csv");
    p << "speed,phase,q0..q11\n";
    const double speeds[] = {1.4, 2.0, 3.0, 4.0, 5.0};
    for (double v : speeds) for (int i = 0; i < 100; i++) {
        const double a = 2 * PI * i / 100, x[NI] = {scaleSpeed(v), noPhase ? 0 : std::sin(a), noPhase ? 0 : std::cos(a)};
        double y[NO];
        net.forward(x, y);
        p << v << "," << i / 100.0;
        for (int k = 0; k < NO; k++) p << "," << y[k] * OUT_SCALE;
        p << "\n";
    }
    saveWeights(net, hidden, out + "/weights_" + mode + ".txt");
    return 0;
}
