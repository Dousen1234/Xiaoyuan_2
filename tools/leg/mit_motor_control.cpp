// ===== 实验参数：修改这里后重新编译；执行前程序会要求现场确认 =====
#include <string>
namespace settings {
// MIT 实验统一固定路径，每次运行覆盖上一份，不再按日期分目录。
const std::string trajectory_file = "trajectory.csv";
const std::string log_name = "mit_log";     // 真机日志
const std::string sim_log_name = "sim_log"; // --simulate 日志
const std::string can_interface = "can0", model = "5060", mode = "position";
constexpr unsigned motor_id = 2;
constexpr double kp = 300.0, kd = 12.0;
constexpr double feedforward_torque_nm = 0.0; // 输出端 Nm，不是 N
constexpr double desired_position_rad = 0.0;
constexpr double desired_velocity_rad_s = 0.0;
constexpr double desired_current_a = 0.0;
constexpr bool position_from_trajectory = true;
constexpr bool velocity_from_trajectory = true; // velocity/mit 使用；position 模式下发速度 0
constexpr bool torque_from_trajectory = true;
constexpr bool current_from_trajectory = true;
constexpr double gear_ratio = 81.0, kt_nm_per_a = 0.089; // 此现场 5060 的参数
constexpr double send_hz = 200.0, log_hz = 100.0;
constexpr double feedback_timeout_ms = 100.0;
constexpr double approach_seconds = 2.0; // 回首点用平滑过渡，时间不计入测试
constexpr double start_timeout = 8.0, start_tolerance_rad = 0.03;
constexpr double settle_speed_rad_s = 0.1, settle_seconds = 0.2;
}
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <future>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>
#include "experiment_io.h"
#include "taihu/motor_controller.h"
#include "taihu/mit_protocol.h"
#include "taihu/log_paths.h"
#include "taihu/socket_can.h"

namespace {
using namespace taihu::experiment;
using Clock=std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted=0;
void signalStop(int) { interrupted=1; }
struct Args {
    std::string can=settings::can_interface, model=settings::model, mode=settings::mode;
    unsigned id=settings::motor_id;
    double kp=settings::kp,kd=settings::kd,torque=settings::feedforward_torque_nm;
    double pos=settings::desired_position_rad,vel=settings::desired_velocity_rad_s,current=settings::desired_current_a;
    bool pos_file=settings::position_from_trajectory,vel_file=settings::velocity_from_trajectory;
    bool torque_file=settings::torque_from_trajectory,current_file=settings::current_from_trajectory;
    double send_hz=settings::send_hz,log_hz=settings::log_hz,timeout=settings::feedback_timeout_ms;
    double start_timeout=settings::start_timeout,tolerance=settings::start_tolerance_rad;
    bool execute=false,simulate=false,move=false,zero=false;
};
void usage() {
    std::cout<<"默认读取代码顶部配置。无 --execute 时只预览，不打开 CAN。\n"
        <<"轨迹固定读 "<<taihu::log_paths::mitTrajectoryFile()<<"\n"
        <<"日志自动写到 data_logger/measurements/（或 simulation/），固定名覆盖上一次。\n"
        <<"--mode position|velocity|current|mit|torque --kp K --kd D --torque NM\n"
        <<"--position RAD --velocity RAD/S --current A （覆盖轨迹对应列）\n"
        <<"--can can0 --id 2 --model 5060 --send-hz 200 --log-hz 100\n"
        <<"--move-to-start --zero-only --start-tolerance RAD --start-timeout SEC\n"
        <<"--feedback-timeout-ms MS --execute --simulate（纯软件合成反馈，绝不打开CAN）\n"
        <<"兼容 --enable --brake-on-exit --pt-mode-value 0；PT/MIT 固定使用 0x71=0。\n";
}
Args parse(int argc,char**argv) {
    Args a;
    for(int i=1;i<argc;++i) {
        std::string k=argv[i];
        auto next=[&](){if(++i>=argc) throw std::runtime_error("缺少参数: "+k);return std::string(argv[i]);};
        if(k=="--execute") a.execute=true;
        else if(k=="--simulate") a.simulate=true;
        else if(k=="--enable" || k=="--brake-on-exit") {}
        else if(k=="--force-mode") std::cerr<<"--force-mode 不再绕过写后模式读回检查\n";
        else if(k=="--pt-mode-value") {if(next()!="0") throw std::runtime_error("PT/MIT 模式必须使用 0x71=0");}
        else if(k=="--move-to-start") a.move=true;
        else if(k=="--zero-only") {a.zero=true;a.move=true;}
        else if(k=="--can") a.can=next();
        else if(k=="--model") a.model=next();
        else if(k=="--mode") a.mode=next();
        else if(k=="--id") { auto s=next();size_t n;auto v=std::stoul(s,&n,0);if(n!=s.size()||v<1||v>127)throw std::runtime_error("ID 须为1~127");a.id=v; }
        else if(k=="--kp") a.kp=number(next());
        else if(k=="--kd") a.kd=number(next());
        else if(k=="--torque") {a.torque=number(next());a.torque_file=false;}
        else if(k=="--position") {a.pos=number(next());a.pos_file=false;}
        else if(k=="--velocity") {a.vel=number(next());a.vel_file=false;}
        else if(k=="--current") {a.current=number(next());a.current_file=false;}
        else if(k=="--send-hz") a.send_hz=number(next());
        else if(k=="--log-hz") a.log_hz=number(next());
        else if(k=="--feedback-timeout-ms") a.timeout=number(next());
        else if(k=="--start-tolerance") a.tolerance=number(next());
        else if(k=="--start-timeout") a.start_timeout=number(next());
        else throw std::runtime_error("未知参数: "+k);
    }
    if(a.mode!="position"&&a.mode!="velocity"&&a.mode!="current"&&a.mode!="mit"&&a.mode!="torque") throw std::runtime_error("无效控制模式");
    if(a.execute&&a.simulate) throw std::runtime_error("execute 与 simulate 互斥");
    if(a.send_hz<=0 || a.send_hz>1000 || a.log_hz<=0 || a.log_hz>a.send_hz || a.timeout<=0 || a.tolerance<=0 || a.start_timeout<=settings::approach_seconds) throw std::runtime_error("频率/超时/容差参数无效");
    if(a.move && a.mode!="position" && a.mode!="mit") throw std::runtime_error("回首点需要位置控制模式");
    return a;
}
struct Command { double kp,kd,pos,vel,torque; };
Command command(const Args&a,const Row&r,const taihu::MitModel&m) {
    double p=a.pos_file?r.pos:a.pos, v=a.vel_file?r.vel:a.vel, t=a.torque_file?r.torque:a.torque;
    // position：期望位置（常值或轨迹）+ Kp/Kd；期望速度按协议明确置 0。
    if(a.mode=="position") return {a.kp,a.kd,p,0,t};
    // velocity：只使用期望速度（常值或轨迹）+ Kd；位置和 Kp 明确置 0。
    if(a.mode=="velocity") return {0,a.kd,0,v,t};
    if(a.mode=="current") return {0,0,0,0,(a.current_file?r.current:a.current)*m.gear_ratio*m.kt_nm_per_a};
    if(a.mode=="torque") return {0,0,0,0,t};
    // mit：跟踪 PT 形式的轨迹，同时发送期望位置、期望速度、Kp/Kd 和前馈力矩。
    return {a.kp,a.kd,p,v,t};
}
void check(const Command& c,const taihu::MitModel&m) {
    for(double x:{c.kp,c.kd,c.pos,c.vel,c.torque}) if(!std::isfinite(x)) throw std::runtime_error("非有限控制参数");
    if(c.kp<0||c.kp>1000||c.kd<0||c.kd>30||std::abs(c.pos)>12.5||std::abs(c.vel)>18||c.torque<m.torque_min_nm||c.torque>m.torque_max_nm) throw std::runtime_error("指令超出 MIT 量程；拒绝静默截断");
}
bool read8ByteMode(taihu::CanInterface& can,unsigned id,uint32_t& mode) {
    can.drain(); taihu::CanFrame q; q.id=id;q.dlc=1;q.data[0]=0x71;
    if(!can.send(q)) return false;
    auto end=Clock::now()+std::chrono::milliseconds(600);
    while(Clock::now()<end && !interrupted) {
        taihu::CanFrame f;
        if(can.receive(f,10)&&f.id==id&&!f.is_extended&&f.dlc==5&&f.data[0]==0x71) {
            mode=static_cast<uint32_t>(f.data[1]) |
                 (static_cast<uint32_t>(f.data[2])<<8) |
                 (static_cast<uint32_t>(f.data[3])<<16) |
                 (static_cast<uint32_t>(f.data[4])<<24);
            return true;
        }
    }
    return false;
}

// 协议设置项规定：0x71=0 为人型接口 PT/MIT，0x71=1 为轮廓位置。
// 写入没有应答，因此发送后重新读取确认。
bool setMitMode(taihu::CanInterface& can,unsigned id) {
    can.drain();
    taihu::CanFrame w{}; w.id=id; w.dlc=5; w.data[0]=0x71; w.data[1]=0;
    if(!can.send(w)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    uint32_t mode=0;
    return read8ByteMode(can,id,mode) && mode==0;
}
struct Record { double t,feedback_t; Row reference; Command sent; taihu::MitFeedback fb; bool valid; };
struct Queue {
    std::mutex mutex; std::condition_variable cv; std::deque<Record> rows;
    bool done=false; std::atomic<bool> failed{false}; std::string error;
    void push(Record r) {
        std::lock_guard<std::mutex> lock(mutex);
        if(rows.size()>=2000) throw std::runtime_error("日志队列已满");
        rows.push_back(r);cv.notify_one();
    }
};
void writeLog(Queue& q,std::ofstream& out,const Args& a,const taihu::MitModel& m) {
    try {
        out<<"time_s,mode,model,motor_id,target_pos_rad,target_vel_rad_s,target_torque_nm,kp,kd,actual_pos_rad,actual_vel_rad_s,actual_current_a,actual_torque_nm,coil_temp_c,board_temp_c,error_code,feedback_age_ms,target_current_a,command_pos_rad,command_vel_rad_s,command_torque_nm,feedback_time_s,feedback_valid,simulation\n";
        out<<std::fixed<<std::setprecision(9);
        for(;;) {
            Record r;
            { std::unique_lock<std::mutex> lock(q.mutex); q.cv.wait(lock,[&]{return q.done||!q.rows.empty();});
              if(q.rows.empty()) break;
              r=q.rows.front();q.rows.pop_front(); }
            out<<r.t<<','<<a.mode<<','<<m.key<<','<<a.id<<','<<r.reference.pos<<','<<r.reference.vel<<','<<r.reference.torque<<','<<r.sent.kp<<','<<r.sent.kd<<',';
            if(r.valid) out<<r.fb.position_rad<<','<<r.fb.speed_rad_s<<','<<r.fb.current_a<<','<<r.fb.torque_nm<<','<<r.fb.coil_temp_c<<','<<r.fb.board_temp_c<<','<<r.fb.error_code<<','<<(r.t-r.feedback_t)*1000;
            else out<<",,,,,,,";
            out<<','<<r.reference.current<<','<<r.sent.pos<<','<<r.sent.vel<<','<<r.sent.torque<<','<<r.feedback_t<<','<<r.valid<<','<<a.simulate<<'\n';
            out.flush(); if(!out) throw std::runtime_error("日志写盘失败");
        }
    } catch(const std::exception& e) { q.error=e.what();q.failed=true; }
}
int control(const Args&a,const taihu::MitModel&m,const std::vector<Row>&rows,Queue&q) {
    taihu::SocketCanInterface can;
    struct StopGuard { taihu::SocketCanInterface& can; unsigned id;bool armed=false;
        ~StopGuard(){if(armed){taihu::CanFrame f;f.id=id;f.dlc=1;f.data[0]=2;if(!can.send(f))std::cerr<<"停止帧发送失败，请使用现场急停\n";}} } guard{can,a.id};
    auto send=[&](Command c){check(c,m);if(!can.send(taihu::packMitCommand(m,a.id,c.kp,c.kd,c.pos,c.vel,c.torque)))throw std::runtime_error("CAN发送失败");};
    auto alive=[&]{if(interrupted)throw std::runtime_error("用户停止");if(q.failed)throw std::runtime_error("日志线程失败");};
    taihu::MitFeedback fb; bool have=false; auto last=Clock::now();
    auto receive=[&] {
        taihu::CanFrame f;
        for(int i=0;i<64 && can.receive(f,0);++i) {
            if(f.id!=a.id||f.is_extended) continue;
            if(f.dlc!=8 || f.data[0]!=1) throw std::runtime_error("反馈格式/状态异常：拒绝将轮廓帧当作MIT反馈");
            if(!taihu::unpackMitFeedback(m,f,fb)) throw std::runtime_error("MIT反馈解析失败");
            last=Clock::now();have=true;
        }
        if(std::chrono::duration<double,std::milli>(Clock::now()-last).count()>a.timeout) throw std::runtime_error("电机反馈超时");
    };
    const auto period=std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1/a.send_hz));
    auto waitTick=[&](Clock::time_point& tick){tick+=period;if(tick<Clock::now())tick=Clock::now()+period;std::this_thread::sleep_until(tick);};
    if(!a.simulate) {
        if(!can.open(a.can.c_str(),0)) throw std::runtime_error("打开 CAN 失败");
        taihu::MotorController joint(can,a.id,a.id); uint32_t err=0; double p=0;
        if(!joint.readErrorState(err)||err!=0) throw std::runtime_error("电机状态异常或查询失败，请先诊断；不自动清错");
        if(!joint.readPosition(p)||!std::isfinite(p)||std::abs(p)>12.45) throw std::runtime_error("原生位置读取失败或超出MIT范围，拒绝使能/自动回零");
        if(!setMitMode(can,a.id)) throw std::runtime_error("写入 0x71=0（PT/MIT）后读回不一致，拒绝运动");
        Command hold=command(a,rows.front(),m); hold.pos=p;hold.vel=0;hold.torque=0;
        if(hold.kp==0)hold.kd=0;
        if((a.mode=="position"||a.mode=="mit") && !a.move && std::abs(p-command(a,rows.front(),m).pos)>a.tolerance) throw std::runtime_error("当前位置不在首点，请显式选择 --move-to-start");
        guard.armed=true;
        if(!joint.setTargetCurrent(0))throw std::runtime_error("解抱闸发送失败");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if(!setMitMode(can,a.id))throw std::runtime_error("使能后写入 0x71=0（PT/MIT）复核失败");
        can.drain(); last=Clock::now(); auto tick=Clock::now();
        for(int i=0;i<10;++i){alive();send(hold);waitTick(tick);receive();}
        if(!have||std::abs(fb.position_rad-p)>0.1)throw std::runtime_error("MIT反馈与原生位置不一致，停止");
        if(a.move) {
            if(hold.kp<=0)throw std::runtime_error("回首点必须Kp>0");
            double target=a.zero?0:command(a,rows.front(),m).pos;
            double ramp=std::max(settings::approach_seconds,1.875*std::abs(target-p)/1.0); // 峰值目标变化率≤1rad/s
            if(ramp+settings::settle_seconds>=a.start_timeout)throw std::runtime_error("回首点时间不足以平滑到位，请增大 start-timeout");
            auto begin=Clock::now(), stable=begin; bool settled=false;
            std::cout<<"平滑回首点 "<<p<<" -> "<<target<<" rad，过渡 "<<ramp<<"s\n";
            while(std::chrono::duration<double>(Clock::now()-begin).count()<a.start_timeout) {
                alive();double t=std::chrono::duration<double>(Clock::now()-begin).count();double u=std::min(1.0,t/ramp);
                hold.pos=p+(target-p)*(10*u*u*u-15*u*u*u*u+6*u*u*u*u*u);
                send(hold);waitTick(tick);receive();
                if(t<ramp || !have || std::abs(fb.position_rad-target)>a.tolerance || std::abs(fb.speed_rad_s)>settings::settle_speed_rad_s) stable=Clock::now();
                else if(std::chrono::duration<double>(Clock::now()-stable).count()>=settings::settle_seconds) {settled=true;break;}
            }
            if(!settled)throw std::runtime_error("回首点未稳定到位；停止，不进入轨迹");
            std::cout<<"已稳定到位\n";
        }
    }
    if(a.zero){std::cout<<"仅回零完成，未执行轨迹\n";return 0;}
    auto start=Clock::now(),tick=start;double nextLog=0;size_t sent=0;
    while(true) {
        alive();double t=std::chrono::duration<double>(Clock::now()-start).count();
        bool finish=t>=rows.back().t;t=std::min(t,rows.back().t);
        Row r=sample(rows,t);
        if(!a.current_file) r.current=a.current;
        Command c=command(a,r,m);
        if(a.simulate){fb.position_rad=r.pos;fb.speed_rad_s=r.vel;fb.current_a=r.current;fb.torque_nm=r.current*m.kt_nm_per_a*m.gear_ratio;have=true;last=Clock::now();}
        else {send(c);receive();}
        ++sent;
        if(t+1e-6>=nextLog || finish) {
            double ft=std::chrono::duration<double>(last-start).count();
            // 用真实接收时间计算新鲜度；末端样点时间取真实时钟，不伪造负 age。
            double now=std::chrono::duration<double>(Clock::now()-start).count();
            q.push({now,ft,r,c,fb,have});nextLog+=1/a.log_hz;
            if(nextLog<t) nextLog=t+1/a.log_hz;
        }
        if(finish)break;
        waitTick(tick);
    }
    std::cout<<"轨迹完成，发送 "<<sent<<" 帧；"<<(a.simulate?"软件模拟":"退出时停止/抱闸")<<"\n";
    return 0;
}
int run(int argc,char**argv) {
    if(argc==2 && (std::string(argv[1])=="--help"||std::string(argv[1])=="-h")){usage();return 0;}
    Args a=parse(argc,argv);auto model=taihu::mitModel(a.model);
    if(a.model=="5060"){model.gear_ratio=settings::gear_ratio;model.kt_nm_per_a=settings::kt_nm_per_a;}
    const std::string trajectory=taihu::log_paths::mitTrajectoryFile();
    // 独立加载线程：完整载入 vector 后才允许控制，运行期间数据只读。
    auto reader=std::async(std::launch::async,[&]{return load(trajectory,model.gear_ratio*model.kt_nm_per_a);});
    auto rows=reader.get();for(const auto&r:rows)check(command(a,r,model),model);
    std::cout<<"轨迹 "<<trajectory<<"，"<<rows.size()<<"点，"<<rows.back().t<<"s，模式 "<<a.mode<<"，控制/记录 "<<a.send_hz<<"/"<<a.log_hz<<"Hz\n";
    if(!a.execute&&!a.simulate){std::cout<<"dry-run：未打开CAN、未生成测量文件\n";return 0;}
    if(a.execute){std::cout<<"即将解抱闸并运动："<<a.can<<" ID="<<a.id<<"；Ctrl+C请求停止，现场急停优先。准备好后输入 RUN："<<std::flush;std::string confirm;std::getline(std::cin,confirm);if(confirm!="RUN"){std::cout<<"已取消\n";return 2;}}
    // 固定日志路径：每次运行覆盖上一份，不再按日期或序号另存。
    const std::string log_file=a.simulate
        ?taihu::log_paths::mitSimulationFile(settings::sim_log_name)
        :taihu::log_paths::mitMeasurementFile(settings::log_name);
    fs::path path=overwrite(log_file);
    std::ofstream out(path);
    if(!out)throw std::runtime_error("无法打开日志: "+path.string());
    // 与日志同名的轨迹快照，覆盖旧快照，保证事后能追溯本次参考轨迹。
    fs::copy_file(trajectory,path.string()+".trajectory.csv",fs::copy_options::overwrite_existing);
    std::ofstream meta(path.string()+".meta.txt");
    meta<<"trajectory="<<fs::absolute(trajectory).string()<<"\nmode="<<a.mode<<"\nkp="<<a.kp<<"\nkd="<<a.kd<<"\ngear_ratio="<<model.gear_ratio<<"\nkt="<<model.kt_nm_per_a<<"\nsimulation="<<a.simulate<<"\n";
    meta.flush();if(!meta)throw std::runtime_error("元信息保存失败");
    std::signal(SIGINT,signalStop);std::signal(SIGTERM,signalStop);
    Queue queue;std::thread writer(writeLog,std::ref(queue),std::ref(out),std::cref(a),std::cref(model));
    int code=0;std::string error;
    try {
        std::thread worker([&]{try{code=control(a,model,rows,queue);}catch(const std::exception&e){error=e.what();code=1;}});
        worker.join();
    }catch(const std::exception&e){error=e.what();code=1;}
    {std::lock_guard<std::mutex> lock(queue.mutex);queue.done=true;}queue.cv.notify_all();writer.join();
    if(queue.failed){error=queue.error;code=1;}
    meta<<"result="<<(code?"failed":"completed")<<"\nerror="<<error<<"\n";
    if(code)std::cerr<<error<<'\n';
    std::cout<<"日志："<<path<<'\n';return code;
}
}
int main(int argc,char**argv){try{return run(argc,argv);}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
