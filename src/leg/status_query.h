#pragma once
#include <map>
#include <vector>
#include <stdexcept>
#include <string>
#include <regex>
#include <sstream>
#include <cstring>
#include <iomanip>
#include "taihu/can_interface.h"
namespace taihu::status {
struct Item { const char* name; const char* unit; };
inline const std::map<unsigned,Item> reads = {
    {0x03,{"获取运行模式","-"}},
    {0x04,{"获取当前电流","mA"}},
    {0x05,{"获取目标电流","mA"}},
    {0x06,{"获取当前速度","0.01Hz"}},
    {0x07,{"获取目标转速","0.01Hz"}},
    {0x08,{"获取当前位置","cnt"}},
    {0x09,{"获取目标位置","cnt"}},
    {0x0A,{"获取错误状态","-"}},
    {0x10,{"获取速度环KP","-"}},
    {0x11,{"获取速度环KI","-"}},
    {0x12,{"获取位置环KP","-"}},
    {0x13,{"获取位置环KD","-"}},
    {0x14,{"获取母线电压","V"}},
    {0x16,{"获取最大加速度","0.01Hz/ms"}},
    {0x17,{"获取最小加速度","0.01Hz/ms"}},
    {0x18,{"获取最大速度","0.01Hz"}},
    {0x19,{"获取最小速度","0.01Hz"}},
    {0x1A,{"获取最大软件限位","cnt"}},
    {0x1B,{"获取最小软件限位","cnt"}},
    {0x31,{"获取线圈NTC温度值","℃"}},
    {0x32,{"获取Mos管温度值","℃"}},
    {0x33,{"获取速度环KD","-"}},
    {0x34,{"获取位置环KI","-"}},
    {0x35,{"获取最大电流值","mA"}},
    {0x36,{"获取最小电流值","mA"}},
    {0x37,{"获取最大电流绝对值","mA"}},
    {0x39,{"获取电角度对齐值","cnt"}},
    {0x3B,{"轮廓加速度","cnt/s/s"}},
    {0x3C,{"轮廓加加速度","cnt/s/s/s"}},
    {0x54,{"获取当前位置偏移","cnt"}},
    {0x85,{"获取电流环KP","-"}},
    {0x86,{"获取电流环KI","-"}},
    {0x64,{"电机型号","-"}},
    {0x65,{"电机软件版本号","-"}},
    {0x66,{"电机硬件版本号","-"}},
    {0x6F,{"获取电角度对齐值","cnt"}},
    {0x70,{"获取双编位置限制选择","-"}},
    {0x71,{"获取8字节模式选择（0 PT-MIT/1轮廓位置）","-"}},
    {0x78,{"获取编码器电池电压","V"}},
    {0x79,{"获取当前位置(内圈)","-"}},
    {0x8A,{"获取过压阈值","V"}},
    {0x8B,{"获取正常电压","V"}},
    {0x8C,{"获取低压阈值","V"}},
    {0x8F,{"获取线圈过温阈值","℃"}},
    {0x93,{"获取驱动板过温阈值","℃"}},
    {0x94,{"获取内部单圈值","cnt"}},
    {0x95,{"获取内部多圈数","-"}},
    {0x96,{"获取输出端单圈值","cnt"}},
    {0x97,{"获取输出多圈数","-"}},
    {0x41,{"电流/速度/位置","mA,0.01Hz,cnt"}},
};
inline const std::map<unsigned,Item> pt = {
    {0x41,{"PT减速比",""}},{0x42,{"PT解析KP",""}},{0x43,{"PT解析KD",""}},
    {0x44,{"PT解析Kt","Nm/A"}},{0x46,{"PT最小扭矩","Nm"}},{0x47,{"PT最大扭矩","Nm"}},
    {0x48,{"PT最小电流","A"}},{0x49,{"PT最大电流","A"}},
    {0x96,{"NTC类型",""}},{0x97,{"位置环PID功能",""}},
    {0x98,{"位置环PID功能最小值",""}},{0x99,{"位置环PID功能最大值",""}},{0x9A,{"EtherCAT ID",""}}
};
inline bool valid(const CanFrame& f) {
    if(f.id<1 || f.id>127 || f.is_extended) return false;
    if(f.dlc==1) return reads.count(f.data[0]);
    return f.dlc==6 && pt.count(f.data[0]) && f.data[1]==0x40 &&
        f.data[2]==0 && f.data[3]==0 && f.data[4]==0 && f.data[5]==0;
}
inline CanFrame parse(std::string s,unsigned default_id) {
    CanFrame f; f.id=default_id; std::vector<std::string> bytes;
    if(s.find('#')!=std::string::npos) {
        if(!std::regex_match(s,std::regex("[0-9A-Fa-f]{1,3}#[0-9A-Fa-f]{2,16}"))) throw std::runtime_error("格式需为 003#04 或 003#424000000000");
        auto i=s.find('#');f.id=std::stoul(s.substr(0,i),nullptr,16);auto data=s.substr(i+1);
        if(data.size()%2) throw std::runtime_error("数据必须为完整字节");
        for(size_t j=0;j<data.size();j+=2) bytes.push_back(data.substr(j,2));
    } else {std::istringstream in(s);std::string b;while(in>>b)bytes.push_back(b);}
    if(bytes.empty()||bytes.size()>8)throw std::runtime_error("DLC须为1~8");
    for(const auto& b:bytes) {
        if(!std::regex_match(b,std::regex("[0-9A-Fa-f]{2}"))) throw std::runtime_error("每字节须为两位十六进制");
        f.data[f.dlc++]=std::stoul(b,nullptr,16);
    }
    if(!valid(f))throw std::runtime_error("不是受支持的只读状态帧；写入、清错、使能、停止、OTA和运动帧均不发送");
    return f;
}
inline int32_t i32(const uint8_t* p) {
    uint32_t u=uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);
    int32_t n;std::memcpy(&n,&u,4);return n;
}
inline int16_t i16(const uint8_t* p) {uint16_t u=uint16_t(p[0])|(uint16_t(p[1])<<8);int16_t n;std::memcpy(&n,&u,2);return n;}
inline bool matches(const CanFrame& q,const CanFrame& f) {
    if(f.id!=q.id||f.is_extended)return false;
    if(q.dlc==6)return f.dlc==6&&f.data[0]==q.data[0]&&f.data[1]==0x40;
    if(q.data[0]==0x41)return f.dlc==8;
    return f.dlc==5&&f.data[0]==q.data[0];
}
inline std::string hex(const CanFrame& f) {
    std::ostringstream s;s<<std::hex<<std::uppercase<<std::setfill('0')<<std::setw(3)<<f.id<<"#";
    for(int i=0;i<f.dlc;++i)s<<std::setw(2)<<unsigned(f.data[i]);
    return s.str();
}
inline std::string decode(const CanFrame& q,const CanFrame& f) {
    if(!matches(q,f))throw std::runtime_error("反馈不匹配查询");
    std::ostringstream s;
    if(q.dlc==1 && q.data[0]==0x41) {
        s<<"电流="<<i16(f.data)<<" mA，速度="<<i16(f.data+2)<<" (0.01Hz)，位置="<<i32(f.data+4)<<" cnt";
    } else if(q.dlc==6) {
        auto item=pt.at(q.data[0]);s<<item.name<<"=";
        if(q.data[0]==0x41 || q.data[0]>=0x96)s<<i32(f.data+2);
        else {int32_t bits=i32(f.data+2);float v;std::memcpy(&v,&bits,4);s<<v;}
        s<<" "<<item.unit;
    } else {
        auto item=reads.at(q.data[0]);s<<item.name<<"="<<i32(f.data+1)<<" "<<item.unit;
        if(q.data[0]==0x0A)s<<" (0x"<<std::hex<<uint32_t(i32(f.data+1))<<")";
    }
    return s.str();
}
}
