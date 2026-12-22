#pragma once
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace taihu::experiment {
namespace fs = std::filesystem;
inline double number(const std::string& s) {
    size_t n=0; double v=std::stod(s,&n);
    if(n!=s.size() || !std::isfinite(v)) throw std::runtime_error("无效数值: "+s);
    return v;
}
inline std::vector<std::string> split(std::string s) {
    if(!s.empty() && s.back()=='\r') s.pop_back();
    std::vector<std::string> a; std::stringstream in(s); std::string x;
    while(std::getline(in,x,',')) a.push_back(x);
    if(!s.empty() && s.back()==',') a.emplace_back();
    return a;
}
// MIT 实验统一使用固定路径、每次运行覆盖上一份，不再自动编号。
// 父目录不存在时自动创建；已存在的同名文件直接截断重写。
inline fs::path overwrite(const fs::path& p) {
    if(!p.parent_path().empty()) fs::create_directories(p.parent_path());
    return p;
}
struct Row { double t=0,pos=0,vel=0,torque=0,kp=0,kd=0,current=0; };
inline std::vector<Row> load(const fs::path& path, double torque_per_amp) {
    std::ifstream in(path); if(!in) throw std::runtime_error("无法读取轨迹: "+path.string());
    std::string line; std::getline(in,line); auto h=split(line);
    auto index=[&](const std::string& s) { auto it=std::find(h.begin(),h.end(),s); if(it==h.end()) throw std::runtime_error("缺少轨迹列: "+s); return size_t(it-h.begin()); };
    const auto t=index("time_s"), p=index("target_pos_rad"), v=index("target_vel_rad_s"), q=index("target_torque_nm"), kp=index("kp"), kd=index("kd");
    auto it=std::find(h.begin(),h.end(),"target_current_a"); size_t ci=it-h.begin();
    std::vector<Row> rows;
    while(std::getline(in,line)) {
        if(line.empty()) continue;
        auto a=split(line); if(a.size()!=h.size()) throw std::runtime_error("轨迹列数错误");
        Row r{number(a[t]),number(a[p]),number(a[v]),number(a[q]),number(a[kp]),number(a[kd]),0};
        r.current=ci<h.size()?number(a[ci]):r.torque/torque_per_amp;
        if(r.t<0 || (!rows.empty() && r.t<=rows.back().t)) throw std::runtime_error("轨迹时间须严格递增");
        if(std::abs(r.pos)>12.5 || std::abs(r.vel)>18 || r.kp<0 || r.kp>1000 || r.kd<0 || r.kd>30) throw std::runtime_error("轨迹超出 MIT 编码范围");
        rows.push_back(r);
    }
    if(rows.size()<2 || rows.front().t!=0) throw std::runtime_error("轨迹至少两个样点且起始时间必须为 0");
    return rows;
}
inline Row sample(const std::vector<Row>& rows, double t) {
    if(t<=0) return rows.front();
    if(t>=rows.back().t) return rows.back();
    auto hi=std::lower_bound(rows.begin(),rows.end(),t,[](const Row& r,double x){return r.t<x;});
    const auto& a=*(hi-1); const auto& b=*hi; double u=(t-a.t)/(b.t-a.t);
    return {t,a.pos+(b.pos-a.pos)*u,a.vel+(b.vel-a.vel)*u,a.torque+(b.torque-a.torque)*u,a.kp,a.kd,a.current+(b.current-a.current)*u};
}
}
