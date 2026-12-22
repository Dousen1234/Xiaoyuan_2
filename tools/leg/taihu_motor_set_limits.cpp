#include <chrono>
#include <cstdint>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

#include "taihu/can_interface.h"
#include "taihu/socket_can.h"

namespace {
struct Reply { taihu::CanFrame frame{}; bool ok=false; };

void usage() {
    std::cout << "用法：taihu_motor_set_limits --can can0 --id ID [选项] --execute\n"
              << "  --max-current-ma VALUE   最大正电流，协议原生单位 mA\n"
              << "  --min-current-ma VALUE   最小负电流，协议原生单位 mA\n"
              << "  --max-speed VALUE        最大速度，协议原生单位 0.01Hz\n"
              << "  --min-speed VALUE        最小速度，协议原生单位 0.01Hz\n"
              << "  --save                   设置完成后写入 Flash（0x0E）\n"
              << "  --execute                执行写入；不加只打印帧\n";
}

bool receiveReply(taihu::CanInterface& can, uint32_t id, uint8_t cmd, Reply& reply) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
    while (std::chrono::steady_clock::now() < deadline) {
        taihu::CanFrame f;
        if (!can.receive(f, 50)) continue;
        if (f.id == id && f.dlc >= 5 && f.data[0] == cmd) { reply.frame=f; reply.ok=true; return true; }
    }
    return false;
}

int32_t value(const Reply& r) {
    return static_cast<int32_t>(r.frame.data[1]) |
           (static_cast<int32_t>(r.frame.data[2]) << 8) |
           (static_cast<int32_t>(r.frame.data[3]) << 16) |
           (static_cast<int32_t>(r.frame.data[4]) << 24);
}

void printFrame(const char* label, uint32_t id, uint8_t cmd, int32_t data) {
    std::cout << label << ": id=0x" << std::hex << id << std::dec << " dlc=5";
    std::cout << " " << std::hex << std::uppercase << static_cast<int>(cmd);
    for (int i=0;i<4;++i) std::cout << " " << static_cast<int>((data>>(8*i))&0xFF);
    std::cout << std::dec << "\n";
}

bool writeAndVerify(taihu::CanInterface* can, uint32_t id, uint8_t write_cmd,
                    uint8_t read_cmd, int32_t desired, bool execute) {
    printFrame("计划写入", id, write_cmd, desired);
    if (!execute) return true;
    taihu::CanFrame f; f.id=id; f.dlc=5; f.data[0]=write_cmd;
    for(int i=0;i<4;++i) f.data[i+1]=static_cast<uint8_t>((desired>>(8*i))&0xFF);
    can->drain();
    if (!can->send(f)) { std::cerr << "发送写命令失败：0x" << std::hex << static_cast<int>(write_cmd) << std::dec << "\n"; return false; }
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    // 写命令完成后使用协议规定的读命令读回，确认运行参数已生效。
    taihu::CanFrame read; read.id=id; read.dlc=1; read.data[0]=read_cmd;
    can->drain();
    if (!can->send(read)) { std::cerr << "发送读回命令失败：0x" << std::hex << static_cast<int>(read_cmd) << std::dec << "\n"; return false; }
    Reply reply; if (!receiveReply(*can,id,read_cmd,reply)) { std::cerr << "读回失败：0x" << std::hex << static_cast<int>(read_cmd) << std::dec << "\n"; return false; }
    const int32_t actual=value(reply);
    std::cout << "读回 0x" << std::hex << static_cast<int>(read_cmd) << std::dec << "：" << actual << "\n";
    if (actual != desired) { std::cerr << "读回值与目标不一致，停止后续写入\n"; return false; }
    return true;
}
}

int main(int argc,char**argv){
    std::string iface="can0"; uint32_t id=1; double maxCurrent=7653.8,minCurrent=-7653.8; int32_t maxSpeed=8000,minSpeed=-8000; bool execute=false,save=false;
    for(int i=1;i<argc;++i){std::string k=argv[i];auto next=[&](std::string&v){if(i+1>=argc)return false;v=argv[++i];return true;};std::string v;
        if(k=="--help"||k=="-h"){usage();return 0;} else if(k=="--execute")execute=true; else if(k=="--save")save=true;
        else if(k=="--can"){if(!next(v))return 2;iface=v;} else if(k=="--id"){if(!next(v))return 2;id=static_cast<uint32_t>(std::stoul(v,nullptr,0));}
        else if(k=="--max-current-ma"){if(!next(v))return 2;maxCurrent=std::stod(v);} else if(k=="--min-current-ma"){if(!next(v))return 2;minCurrent=std::stod(v);}
        else if(k=="--max-speed"){if(!next(v))return 2;maxSpeed=static_cast<int32_t>(std::stol(v));} else if(k=="--min-speed"){if(!next(v))return 2;minSpeed=static_cast<int32_t>(std::stol(v));}
        else {std::cerr<<"未知参数："<<k<<"\n";return 2;}
    }
    const int32_t maxCurrentMa=static_cast<int32_t>(std::llround(maxCurrent));
    const int32_t minCurrentMa=static_cast<int32_t>(std::llround(minCurrent));
    std::cout<<"目标原生参数：最大电流 "<<maxCurrentMa<<" mA，最小电流 "<<minCurrentMa<<" mA，最大速度 "<<maxSpeed<<"，最小速度 "<<minSpeed<<" (0.01Hz)\n";
    if(!execute){writeAndVerify(nullptr,id,0x20,0x35,maxCurrentMa,false);writeAndVerify(nullptr,id,0x21,0x36,minCurrentMa,false);writeAndVerify(nullptr,id,0x24,0x18,maxSpeed,false);writeAndVerify(nullptr,id,0x25,0x19,minSpeed,false);std::cout<<"dry-run：未打开 CAN、未写入参数。\n";return 0;}
    taihu::SocketCanInterface can;if(!can.open(iface.c_str(),0)){std::cerr<<"打开 CAN 失败："<<iface<<"\n";return 1;}
    if(!writeAndVerify(&can,id,0x20,0x35,maxCurrentMa,true)||!writeAndVerify(&can,id,0x21,0x36,minCurrentMa,true)||!writeAndVerify(&can,id,0x24,0x18,maxSpeed,true)||!writeAndVerify(&can,id,0x25,0x19,minSpeed,true))return 1;
    if(save){taihu::CanFrame f;f.id=id;f.dlc=1;f.data[0]=0x0E;if(!can.send(f)){std::cerr<<"发送保存参数 0x0E 失败\n";return 1;}std::this_thread::sleep_for(std::chrono::milliseconds(300));std::cout<<"已发送 0x0E，参数已请求保存到 Flash\n";}
    return 0;
}
