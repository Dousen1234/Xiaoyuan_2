// ===== 默认连接参数；本工具只发送协议白名单中的读取帧 =====
#include <string>
namespace settings { const std::string can_interface="can0"; constexpr unsigned motor_id=2; }
#include <chrono>
#include <iostream>
#include <vector>
#include <stdexcept>
#include "taihu/status_query.h"
#include "taihu/socket_can.h"

int run(int argc,char**argv) {
    std::string iface=settings::can_interface;unsigned id=settings::motor_id;bool execute=false,all=false;
    for(int i=1;i<argc;++i) {
        std::string k=argv[i];auto next=[&](){if(++i>=argc)throw std::runtime_error("缺少参数");return std::string(argv[i]);};
        if(k=="--help"||k=="-h") {
            std::cout<<"taihu_motor_query [--can can0 --id 2] [--execute] [--all]\n"
                <<"默认交互输入：04 或 003#04 或 42 40 00 00 00 00；q退出，help列出查询码。\n"
                <<"不加 --execute 只验证输入，不打开CAN；--all 一次读取全部状态。\n";return 0;
        }
        else if(k=="--can")iface=next();
        else if(k=="--id"){auto s=next();size_t n;auto v=std::stoul(s,&n,0);if(n!=s.size()||v<1||v>127)throw std::runtime_error("ID须为1~127");id=v;}
        else if(k=="--model"){auto s=next();if(s!="5060"&&s!="3040")throw std::runtime_error("未知型号");} // 原生值解码不依赖型号
        else if(k=="--execute")execute=true;
        else if(k=="--all")all=true;
        else throw std::runtime_error("未知参数: "+k);
    }
    taihu::SocketCanInterface can;
    if(execute&&!can.open(iface.c_str(),0))throw std::runtime_error("打开CAN失败");
    auto query=[&](const taihu::CanFrame& q){
        std::cout<<(execute?"TX ":"dry-run ")<<taihu::status::hex(q)<<'\n';
        if(!execute)return;
        can.drain();if(!can.send(q))throw std::runtime_error("发送失败");
        auto end=std::chrono::steady_clock::now()+std::chrono::milliseconds(600);
        while(std::chrono::steady_clock::now()<end) {
            taihu::CanFrame f;
            if(can.receive(f,20)&&taihu::status::matches(q,f)) {
                std::cout<<"RX "<<taihu::status::hex(f)<<"  "<<taihu::status::decode(q,f)<<'\n';return;
            }
        }
        std::cout<<"超时：未收到匹配反馈\n";
    };
    if(all) {
        for(auto&[cmd,item]:taihu::status::reads){taihu::CanFrame q;q.id=id;q.dlc=1;q.data[0]=cmd;query(q);}
        for(auto&[cmd,item]:taihu::status::pt){taihu::CanFrame q;q.id=id;q.dlc=6;q.data[0]=cmd;q.data[1]=0x40;query(q);}
        return 0;
    }
    std::cout<<"输入只读状态帧（十六进制，q退出，help帮助）\n";
    std::string line;
    while(std::cout<<"> "<<std::flush,std::getline(std::cin,line)) {
        if(line=="q"||line=="quit")break;
        if(line=="help") {
            for(auto&[cmd,item]:taihu::status::reads)std::cout<<std::hex<<cmd<<std::dec<<" "<<item.name<<'\n';
            std::cout<<"PT参数使用六字节 cmd 40 00 00 00 00：41/42/43/44/46/47/48/49/96~9A\n";continue;
        }
        try{query(taihu::status::parse(line,id));}catch(const std::exception&e){std::cerr<<"错误："<<e.what()<<"，请重新输入\n";}
    }
    return 0;
}
int main(int argc,char**argv){try{return run(argc,argv);}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
