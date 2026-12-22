// main_taihu_mpt_encoder.cpp —— mpt_tools 集合中 taihu_mpt_encoder 子命令的单跑入口。
// 实现主体在 taihu_mpt_encoder.cpp（入口函数 taihu_mpt_encoder_main），此处只提供一个 main 转发，
// 便于命令行直接使用；交互式集合请用 mpt_tools。
int taihu_mpt_encoder_main(int argc, char** argv);

int main(int argc, char** argv) {
    return taihu_mpt_encoder_main(argc, argv);
}
