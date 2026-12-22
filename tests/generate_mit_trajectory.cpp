#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "Motorctl_CAN/mit_protocol.h"
#include "taihu/experiment_io.h"
#include "taihu/log_paths.h"

// ===== 实验参数：修改后重新编译；位置单位为绝对角度（度） =====
namespace settings {
constexpr double start_deg = 0.0;
constexpr double end_deg = 180.0;
constexpr double travel_seconds = 1.5; // 单段点到点时间，默认不自动返回
constexpr double sample_hz = 200.0;
constexpr double kp = 300.0, kd = 12.0;
constexpr double feedforward_torque_nm = 0.0;
constexpr double desired_current_a = 0.0; // 电流模式轨迹参考
} // namespace settings
namespace {
struct Args {
    std::string model = "5060";
    std::string kind = "quintic";
    double duration = settings::travel_seconds;
    double hz = settings::sample_hz;
    double start = settings::start_deg * M_PI / 180.0;
    double target = settings::end_deg * M_PI / 180.0;
    std::vector<double> points;
    double offset = 0.0;
    double amplitude = 0.25;
    double frequency = 0.2;
    double torque = settings::feedforward_torque_nm;
    double kp = settings::kp;
    double kd = settings::kd;
    double current = settings::desired_current_a;
};

void usage() {
    std::cout << "用法：generate_mit_trajectory [选项]\n"
              << "输出固定写到 " << taihu::log_paths::mitTrajectoryFile() << "，每次运行覆盖上一份。\n"
              << "  --model 3040|5060       电机型号\n"
              << "  --kind quintic|sine     轨迹类型\n"
              << "  --duration SEC          总时长\n"
              << "  --hz HZ                 CSV 采样频率\n"
              << "  --start RAD             起点\n"
              << "  --target RAD            单段终点\n"
              << "  --points RAD,...         多点绝对位置（覆盖 target）\n"
              << "  --offset RAD --amplitude RAD --frequency HZ\n"
              << "  --kp VALUE --kd VALUE --torque NM\n"
              << "  --current A             电流模式轨迹参考\n";
}

bool nextValue(int& i, int argc, char** argv, std::string& out) {
    if (i + 1 >= argc) { std::cerr << "缺少参数值：" << argv[i] << "\n"; return false; }
    out = argv[++i];
    return true;
}

bool parseDouble(const std::string& s, double& v) {
    try { size_t n = 0; v = std::stod(s, &n); return n == s.size() && std::isfinite(v); }
    catch (...) { return false; }
}

bool parseArgs(int argc, char** argv, Args& a) {
    for (int i = 1; i < argc; ++i) {
        const std::string key = argv[i];
        if (key == "--help" || key == "-h") { usage(); return false; }
        std::string value;
        if (key == "--model") { if (!nextValue(i, argc, argv, value)) return false; a.model = value; }
        else if (key == "--current") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.current)) return false; }
        else if (key == "--kind") { if (!nextValue(i, argc, argv, value)) return false; a.kind = value; }
        else if (key == "--duration") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.duration)) return false; }
        else if (key == "--hz") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.hz)) return false; }
        else if (key == "--start") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.start)) return false; }
        else if (key == "--target") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.target)) return false; }
        else if (key == "--offset") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.offset)) return false; }
        else if (key == "--amplitude") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.amplitude)) return false; }
        else if (key == "--frequency") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.frequency)) return false; }
        else if (key == "--torque") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.torque)) return false; }
        else if (key == "--kp") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.kp)) return false; }
        else if (key == "--kd") { if (!nextValue(i, argc, argv, value) || !parseDouble(value, a.kd)) return false; }
        else if (key == "--points") {
            if (!nextValue(i, argc, argv, value)) return false;
            std::stringstream ss(value); std::string item;
            while (std::getline(ss, item, ',')) { double x = 0; if (!parseDouble(item, x)) return false; a.points.push_back(x); }
        } else { std::cerr << "未知参数：" << key << "\n"; usage(); return false; }
    }
    if (a.duration <= 0 || a.hz <= 0 || (a.kind != "quintic" && a.kind != "sine")) return false;
    if (!a.points.empty() && a.kind != "quintic") { std::cerr << "--points 只适用于 quintic\n"; return false; }
    return true;
}

double smooth(double u) { return 6*u*u*u*u*u - 15*u*u*u*u + 10*u*u*u; }
double smoothDerivative(double u) { return 30*u*u*u*u - 60*u*u*u + 30*u*u; }
}

int run(int argc, char** argv) {
    if(argc==2 && (std::string(argv[1])=="--help" || std::string(argv[1])=="-h")) { usage(); return 0; }
    Args a;
    if (!parseArgs(argc, argv, a)) return 2;
    try { (void)taihu::mitModel(a.model); }
    catch (const std::exception& e) { std::cerr << e.what() << "\n"; return 2; }

    std::vector<double> waypoints;
    waypoints.push_back(a.start);
    waypoints.insert(waypoints.end(), a.points.begin(), a.points.end());
    if (a.points.empty()) waypoints.push_back(a.target);
    if(a.duration*a.hz>10000000 || a.duration*a.hz<1) throw std::runtime_error("采样数必须在 1~10000000");
    const int samples = static_cast<int>(std::ceil(a.duration * a.hz));
    const auto& model=taihu::mitModel(a.model);
    if(a.kp<0 || a.kp>1000 || a.kd<0 || a.kd>30 || a.torque<model.torque_min_nm || a.torque>model.torque_max_nm || a.current<model.current_min_a || a.current>model.current_max_a) throw std::runtime_error("参数超出编码范围");
    for(double p:waypoints) if(std::abs(p)>12.5) throw std::runtime_error("位置超出 ±12.5rad");
    if(a.kind=="quintic") {
        for(size_t i=1;i<waypoints.size();++i)
            if(1.875*std::abs(waypoints[i]-waypoints[i-1])/(a.duration/(waypoints.size()-1))>18) throw std::runtime_error("轨迹峰值速度超出 ±18rad/s");
    } else if(std::abs(a.offset)+std::abs(a.amplitude)>12.5 || std::abs(a.amplitude*2*M_PI*a.frequency)>18) throw std::runtime_error("正弦轨迹超出编码范围");
    const std::string output = taihu::experiment::overwrite(taihu::log_paths::mitTrajectoryFile()).string();
    std::ofstream out(output);
    if (!out) { std::cerr << "无法写入：" << output << "\n"; return 1; }
    out << "time_s,target_pos_rad,target_vel_rad_s,target_torque_nm,kp,kd,target_current_a\n";
    out << std::fixed << std::setprecision(9);
    for (int i = 0; i <= samples; ++i) {
        const double t = std::min(a.duration, static_cast<double>(i) / a.hz);
        double pos = a.start, vel = 0.0;
        if (a.kind == "sine") {
            const double w = 2.0 * M_PI * a.frequency;
            pos = a.offset + a.amplitude * std::sin(w * t);
            vel = a.amplitude * w * std::cos(w * t);
        } else {
            const int segments = static_cast<int>(waypoints.size()) - 1;
            const double segDuration = a.duration / segments;
            const double raw = std::min(static_cast<double>(segments) - 1e-12, t / segDuration);
            const int seg = std::max(0, static_cast<int>(std::floor(raw)));
            const double u = std::clamp((t - seg * segDuration) / segDuration, 0.0, 1.0);
            const double delta = waypoints[seg + 1] - waypoints[seg];
            pos = waypoints[seg] + delta * smooth(u);
            vel = delta * smoothDerivative(u) / segDuration;
            if (i == samples) { pos = waypoints.back(); vel = 0.0; }
        }
        out << t << ',' << pos << ',' << vel << ',' << a.torque << ',' << a.kp << ',' << a.kd << ',' << a.current << '\n';
    }
    out.flush(); if(!out) throw std::runtime_error("轨迹写盘失败");
    std::cout << "已生成 " << output << "：" << samples + 1 << " 点，"
              << a.duration << "s @ " << a.hz << "Hz\n";
    return 0;
}

int main(int argc,char**argv) { try { return run(argc,argv); } catch(const std::exception& e) { std::cerr<<e.what()<<"\n"; return 1; } }
