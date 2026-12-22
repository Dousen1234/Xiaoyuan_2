// main_taihu_encoder_can_bridge.cpp —— mpt_tools 集合中 taihu_encoder_can_bridge 子命令的单跑入口。
// 实现主体在 taihu_encoder_can_bridge.cpp（入口函数 taihu_encoder_can_bridge_main），此处只提供一个 main 转发，
// 便于命令行直接使用；交互式集合请用 mpt_tools。
int taihu_encoder_can_bridge_main(int argc, char** argv);

int main(int argc, char** argv) {
    return taihu_encoder_can_bridge_main(argc, argv);
}
