/**
 * @file mpt_tools.cpp
 * @brief MPT 磁编码器工具集合 —— 把 /tools/mpt 下四个独立 demo 收进一个交互式菜单。
 *
 * 四个被合并的 demo（仍在同目录，各自的 main 已改名为 xxx_main）：
 *   1. taihu_mpt_encoder        —— 编码器交互查看（z 设零位 / d 改地址 / w 日志）
 *   2. encoder_rtt_bench        —— BUS(D) 协议只读 RTT 与可达频率基准
 *   3. mpt2mit_read_test        —— 纯编码器读数自检（不碰 CAN）
 *   4. taihu_encoder_can_bridge —— 编码器 RS485 → CAN 软件网关
 *
 * 安全约定：本外壳自身不做任何 IO，只负责转发参数；
 *   是否真的打开串口 / CAN 完全由被调用的子工具决定，它们都保留了原有的
 *   --dry-run / --execute / 确认词 等保护。
 */

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

// 四个子 demo 的入口（原 main，已改名）
int taihu_mpt_encoder_main(int argc, char** argv);
int encoder_rtt_bench_main(int argc, char** argv);
int mpt2mit_read_test_main(int argc, char** argv);
int taihu_encoder_can_bridge_main(int argc, char** argv);

namespace {

/// stdin 是否已经到达 EOF。EOF 后 readLine 恒返回空串，
/// 菜单循环必须据此退出，否则会无限刷屏。
bool g_stdin_closed = false;

std::string readLine(const char* prompt) {
    if (g_stdin_closed) return std::string();
    std::printf("%s", prompt);
    std::fflush(stdout);
    std::string line;
    if (!std::getline(std::cin, line)) {
        g_stdin_closed = true;
        return std::string();
    }
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n' || line.back() == ' ')) {
        line.pop_back();
    }
    std::size_t begin = 0;
    while (begin < line.size() && line[begin] == ' ') ++begin;
    return line.substr(begin);
}

int readInt(const char* prompt, int def) {
    const std::string line = readLine(prompt);
    if (line.empty()) return def;
    try {
        return std::stoi(line);
    } catch (...) {
        return def;
    }
}

void printMenu() {
    std::printf("\n");
    std::printf("========================================\n");
    std::printf("  MPT 磁编码器工具集  mpt_tools\n");
    std::printf("========================================\n");
    std::printf("  1 —— 交互查看（角度/原始值/状态，z 设零位、d 改地址、w 日志）\n");
    std::printf("  2 —— BUS(D) 协议只读 RTT / 可达频率基准\n");
    std::printf("  3 —— 编码器读数自检（纯编码器，不碰 CAN）\n");
    std::printf("  4 —— 编码器 RS485 → CAN 软件网关\n");
    std::printf("----------------------------------------\n");
    std::printf("  0 —— 退出\n");
}

/// 1. 交互查看
int runInteractive() {
    const std::string device = readLine("串口设备（默认 /dev/ttyUSB0）：");
    const std::string baud = readLine("波特率（默认 2500000）：");
    const std::string addr = readLine("BUS 地址（0x00~0x1F，留空=自动探测）：");
    if (baud.empty() && addr.empty()) {
        const std::string args[] = {"taihu_mpt_encoder", device.empty() ? "/dev/ttyUSB0" : device};
        std::vector<char*> argv;
        for (const auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
        const int rc = taihu_mpt_encoder_main(static_cast<int>(argv.size()), argv.data());
        std::printf("\n[子工具返回 %d]\n", rc);
        return rc;
    }
    const std::string args[] = {"taihu_mpt_encoder",
                                device.empty() ? "/dev/ttyUSB0" : device,
                                baud.empty() ? "2500000" : baud,
                                addr};
    std::vector<char*> argv;
    for (const auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
    int argc = static_cast<int>(argv.size());
    if (addr.empty()) --argc;
    const int rc = taihu_mpt_encoder_main(argc, argv.data());
    std::printf("\n[子工具返回 %d]\n", rc);
    return rc;
}

/// 2. RTT 基准
int runRtt() {
    std::printf("\n[说明] 只发送 BUS 协议 op=0b00（纯读），绝不写 Flash\n");
    const std::string device = readLine("串口设备（默认 /dev/ttyUSB0）：");
    const std::string baud = readLine("波特率（默认 2500000）：");
    const std::string addr = readLine("BUS 地址（默认 31）：");
    const std::string count = readLine("样本数（默认 3000）：");
    const std::string soak = readLine("巡航频率 Hz（默认 500，0=只做单次基准）：");

    std::vector<std::string> store = {"encoder_rtt_bench",
                                      device.empty() ? "/dev/ttyUSB0" : device,
                                      baud.empty() ? "2500000" : baud,
                                      addr.empty() ? "31" : addr,
                                      count.empty() ? "3000" : count,
                                      soak.empty() ? "500" : soak};
    std::vector<char*> argv;
    for (auto& a : store) argv.push_back(const_cast<char*>(a.c_str()));
    const int rc = encoder_rtt_bench_main(static_cast<int>(argv.size()), argv.data());
    std::printf("\n[子工具返回 %d]\n", rc);
    return rc;
}

/// 3. 读数自检
int runSelfTest() {
    std::printf("\n[说明] 纯编码器读数链路验证，不使能电机、不发任何 CAN 帧\n");
    const std::string joint = readLine("关节（P1 / P2，默认 P1）：");
    const std::string device = readLine("串口设备（默认 /dev/ttyUSB0）：");
    const std::string baud = readLine("波特率（默认 2500000）：");
    const std::string addr = readLine("地址（0~31，默认 31）：");
    const std::string seconds = readLine("运行时长秒（0 或留空=不限）：");
    const std::string execute = readLine("是否真正打开串口采样？输入 YES 才执行，其它为 dry-run：");

    std::vector<std::string> store = {"mpt2mit_read_test"};
    if (!joint.empty()) { store.push_back("--joint"); store.push_back(joint); }
    if (!device.empty()) { store.push_back("--device"); store.push_back(device); }
    if (!baud.empty()) { store.push_back("--baud"); store.push_back(baud); }
    if (!addr.empty()) { store.push_back("--addr"); store.push_back(addr); }
    if (!seconds.empty() && seconds != "0") { store.push_back("--seconds"); store.push_back(seconds); }
    if (execute == "YES") store.push_back("--execute");
    else std::printf("[信息] 未输入 YES，按 dry-run 执行\n");

    std::vector<char*> argv;
    for (auto& a : store) argv.push_back(const_cast<char*>(a.c_str()));
    const int rc = mpt2mit_read_test_main(static_cast<int>(argv.size()), argv.data());
    std::printf("\n[子工具返回 %d]\n", rc);
    return rc;
}

/// 4. RS485 → CAN 网关
int runBridge() {
    std::printf("\n[说明] 本工具会把编码器读数打到 CAN 总线上，请在确认总线空闲后使用\n");
    const std::string device = readLine("串口设备（默认 /dev/ttyUSB0）：");
    const std::string ifname = readLine("CAN 接口（默认 can0）：");
    const std::string rate = readLine("发布频率 Hz（默认 200）：");
    const std::string data_id = readLine("数据帧 ID（默认 0x20）：");
    const std::string cmd_id = readLine("命令帧 ID（默认 0x21）：");

    std::vector<std::string> store = {"taihu_encoder_can_bridge",
                                      device.empty() ? "/dev/ttyUSB0" : device,
                                      ifname.empty() ? "can0" : ifname};
    if (!rate.empty()) store.push_back(rate);
    if (!data_id.empty()) store.push_back(data_id);
    if (!cmd_id.empty()) store.push_back(cmd_id);

    std::vector<char*> argv;
    for (auto& a : store) argv.push_back(const_cast<char*>(a.c_str()));
    const int rc = taihu_encoder_can_bridge_main(static_cast<int>(argv.size()), argv.data());
    std::printf("\n[子工具返回 %d]\n", rc);
    return rc;
}

}  // namespace

int main() {
    std::printf("========================================\n");
    std::printf("  MPT 磁编码器工具集  mpt_tools\n");
    std::printf("========================================\n");

    while (true) {
        if (g_stdin_closed) {
            std::printf("\n[信息] stdin 已关闭，退出 mpt_tools\n");
            return 0;
        }
        printMenu();
        const int choice = readInt("请选择：", -1);
        switch (choice) {
            case 0:
                std::printf("[信息] 已退出 mpt_tools\n");
                return 0;
            case 1:
                runInteractive();
                break;
            case 2:
                runRtt();
                break;
            case 3:
                runSelfTest();
                break;
            case 4:
                runBridge();
                break;
            default:
                std::printf("[提示] 无效选择（1~4 选功能，0 退出）\n");
                break;
        }
    }
}