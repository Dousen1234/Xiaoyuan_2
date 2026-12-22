// main_mpt2mit_read_test.cpp —— mpt_tools 集合中 mpt2mit_read_test 子命令的单跑入口。
// 实现主体在 mpt2mit_read_test.cpp（入口函数 mpt2mit_read_test_main），此处只提供一个 main 转发，
// 便于命令行直接使用；交互式集合请用 mpt_tools。
int mpt2mit_read_test_main(int argc, char** argv);

int main(int argc, char** argv) {
    return mpt2mit_read_test_main(argc, argv);
}
