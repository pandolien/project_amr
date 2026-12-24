#include "CLegNet/LegNet.h"

#include "CBase/Math.h"
#include "CBase/Text.h"

namespace simul {
namespace legnet {

namespace {
const int kInputs = 3;
const double kTwoPi = 6.283185307179586;
double wrap01(double p) { return p - Floor(p); }
bool fail(String* error, const String& why) {
    if (error) *error = why;
    return false;
}
}  // namespace

const char* const kJointNames[kJoints] = {"l_hip_yaw", "l_hip_roll", "l_hip_pitch", "l_knee", "l_ankle_pitch", "l_ankle_roll",
                                          "r_hip_yaw", "r_hip_roll", "r_hip_pitch", "r_knee", "r_ankle_pitch", "r_ankle_roll"};

bool LegNet::Parse(const String& text, String* error) {
    Lines lines(text);
    String line;
    if (!lines.Next(&line)) return fail(error, "가중치 파일이 비어 있습니다");
    int in = 0, hidden = 0, out = 0;
    Tokens head(line);
    if (!head.NextInt(&in) || !head.NextInt(&hidden) || !head.NextInt(&out)) return fail(error, "첫 줄은 \"3 칸수 12\" 여야 합니다");
    if (in != kInputs || out != kJoints || hidden < 1 || hidden > 4096) return fail(error, "신경망 모양이 맞지 않습니다 (입력 3, 출력 12 여야 합니다)");
    Array<double> w;
    while (lines.Next(&line)) {
        if (Trim(line).empty()) continue;
        double v = 0;
        if (!ToDouble(line, &v) || !IsFinite(v)) return fail(error, "숫자가 아닌 가중치가 있습니다: " + line);
        w.push_back(v);
    }
    const size_t need = static_cast<size_t>((kInputs + 1) * hidden + (hidden + 1) * kJoints);
    if (w.size() != need) return fail(error, Format("가중치는 %d개여야 하는데 %d개입니다", static_cast<int>(need), static_cast<int>(w.size())));
    hidden_ = hidden;
    w_ = w;
    return true;
}

bool LegNet::Eval(double speed, double phase, double deg[kJoints], Array<double>* hidden) const {
    if (!Ready()) return false;
    const double x[kInputs] = {(speed - 3.2) / 1.8, Sin(kTwoPi * phase), Cos(kTwoPi * phase)};
    const double* w = w_.data();
    Array<double> h(static_cast<size_t>(hidden_));
    for (int j = 0; j < hidden_; j++, w += kInputs + 1) {
        double s = w[kInputs];
        for (int i = 0; i < kInputs; i++) s += w[i] * x[i];
        h[static_cast<size_t>(j)] = Tanh(s);
    }
    for (int k = 0; k < kJoints; k++, w += hidden_ + 1) {
        double s = w[hidden_];
        for (int j = 0; j < hidden_; j++) s += w[j] * h[static_cast<size_t>(j)];
        deg[k] = s * 30.0;
    }
    if (hidden) *hidden = h;
    return true;
}

bool LegTable::Parse(const String& csv, String* error) {
    Lines lines(csv);
    String line;
    lines.Next(&line);   // 제목 줄
    Array<Set> sets;
    for (int n = 2; lines.Next(&line); n++) {
        if (Trim(line).empty()) continue;
        // 칸: 동작 이름, 속도, 박자, sin, cos, 관절 12개
        Array<double> v;
        size_t from = line.find(',');
        while (from != String::npos) {
            const size_t to = line.find(',', from + 1);
            double x = 0;
            if (!ToDouble(line.substr(from + 1, to == String::npos ? String::npos : to - from - 1), &x) || !IsFinite(x)) return fail(error, Format("정답 표 %d번째 줄에 숫자가 아닌 칸이 있습니다", n));
            v.push_back(x);
            from = to;
        }
        if (v.size() != static_cast<size_t>(4 + kJoints)) return fail(error, Format("정답 표 %d번째 줄의 칸 수가 다릅니다", n));
        if (sets.empty() || Abs(sets.back().speed - v[0]) > 1e-9) {
            sets.push_back(Set());
            sets.back().speed = v[0];
        }
        Set& s = sets.back();
        if (v[1] < 0 || v[1] >= 1 || (!s.phase.empty() && v[1] <= s.phase.back())) return fail(error, Format("정답 표 %d번째 줄: 박자는 0 이상 1 미만이고 점점 커져야 합니다", n));
        s.phase.push_back(v[1]);
        for (int k = 0; k < kJoints; k++) s.deg.push_back(v[static_cast<size_t>(4 + k)]);
    }
    if (sets.empty()) return fail(error, "정답 표가 비어 있습니다");
    sets_ = sets;
    return true;
}

int LegTable::nearest(double speed) const {
    int best = -1;
    for (int i = 0; i < SpeedCount(); i++)
        if (best < 0 || Abs(Speed(i) - speed) < Abs(Speed(best) - speed)) best = i;
    return best;
}

double LegTable::NearestSpeed(double speed) const { return sets_.empty() ? 0.0 : Speed(nearest(speed)); }

bool LegTable::Eval(double speed, double phase, double deg[kJoints]) const {
    if (sets_.empty()) return false;
    const Set& s = sets_[static_cast<size_t>(nearest(speed))];
    const double p = wrap01(phase);
    const size_t n = s.phase.size();
    size_t b = 0;
    while (b < n && s.phase[b] <= p) b++;
    const size_t a = b == 0 ? n - 1 : b - 1;   // 첫 줄보다 앞이면 마지막 줄과 잇는다 (한 주기는 고리)
    const size_t c = b == n ? 0 : b;
    double span = s.phase[c] - s.phase[a], at = p - s.phase[a];
    if (span <= 0) span += 1.0;
    if (at < 0) at += 1.0;
    const double u = at / span;
    for (size_t k = 0; k < static_cast<size_t>(kJoints); k++) {
        const double x = s.deg[a * kJoints + k], y = s.deg[c * kJoints + k];
        deg[k] = x + (y - x) * u;
    }
    return true;
}

double AverageError(const LegNet& net, const LegTable& table, double speed) {
    const int kSteps = 50;
    double sum = 0;
    for (int i = 0; i < kSteps; i++) {
        double a[kJoints], b[kJoints];
        const double p = static_cast<double>(i) / kSteps;
        if (!net.Eval(speed, p, a) || !table.Eval(speed, p, b)) return -1.0;
        for (int k = 0; k < kJoints; k++) sum += Abs(a[k] - b[k]);
    }
    return sum / (kSteps * kJoints);
}

}  // namespace legnet
}  // namespace simul
