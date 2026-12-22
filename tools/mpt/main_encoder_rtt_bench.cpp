// main_encoder_rtt_bench.cpp —— mpt_tools 集合中 encoder_rtt_bench 子命令的单跑入口。
// 实现主体在 encoder_rtt_bench.cpp（入口函数 encoder_rtt_bench_main），此处只提供一个 main 转发，
// 便于命令行直接使用；交互式集合请用 mpt_tools。
int encoder_rtt_bench_main(int argc, char** argv);

int main(int argc, char** argv) {
    return encoder_rtt_bench_main(argc, argv);
}
