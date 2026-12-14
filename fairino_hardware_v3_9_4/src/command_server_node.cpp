#include "fairino_hardware/command_server.hpp"
#include "rclcpp/rclcpp.hpp"
#include "fairino_hardware/CNDE_thread.hpp"

int main(int argc, char *argv[]){
    //该main函数用于创建简化指令客户端的app
    rclcpp::init(argc,argv);
    rclcpp::executors::MultiThreadedExecutor mulexecutor;

    //创建用户指令节点（状态反馈通过SDK获取，不再依赖8081端口）
    auto command_server_node = std::make_shared<robot_command_thread>("fr_command_server");
    mulexecutor.add_node(command_server_node);
    auto CNDE_node = std::make_shared<CNDE_recv_thread>("CNDE_thread");
    mulexecutor.add_node(CNDE_node);//状态反馈节点加入执行器

    // The same wall timer polls the SDK cache, independently of command RPCs.
    rclcpp::executors::SingleThreadedExecutor feedback;
    feedback.add_callback_group(command_server_node->state_group(),
        command_server_node->get_node_base_interface());
    std::thread poller([&feedback] {feedback.spin();});
    mulexecutor.spin();
    rclcpp::shutdown();
    poller.join();

    return 0;
}
