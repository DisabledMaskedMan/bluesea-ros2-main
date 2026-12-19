#include "nav6_cpp/action/roundtrip.hpp"
#include "nav6_cpp/config.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <chrono>
#include <iostream>
#include <poll.h>
#include <unistd.h>
int main(int argc,char **argv) {
  using Action=nav6_cpp::action::Roundtrip; using namespace std::chrono_literals;
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<rclcpp::Node>("nav6_keyboard");
    const auto path=node->declare_parameter<std::string>("config_file",ament_index_cpp::get_package_share_directory("nav6_cpp")+"/config/config.yaml");
    const auto config=nav6_cpp::Config::load(path);
    auto client=rclcpp_action::create_client<Action>(node,config.ros.action_name);
    rclcpp_action::ClientGoalHandle<Action>::SharedPtr active;
    bool submitting=false,exit=false;
    std::cout<<"回车执行一次往返（配置轮数 "<<config.motion.default_cycles<<"，模式 "<<config.motion.mode<<"）；c 回车取消；q 回车取消并退出。\n";
    while(rclcpp::ok()) {
      rclcpp::spin_some(node);
      if(exit && !active && !submitting) break;
      pollfd input{STDIN_FILENO,POLLIN,0}; if(exit || ::poll(&input,1,50)<=0) { if(exit) std::this_thread::sleep_for(50ms); continue; }
      std::string line; if(!std::getline(std::cin,line)) line="q";
      if(line=="q" || line=="c") {
        if(active) client->async_cancel_goal(active);
        if(line=="q") exit=true;
        continue;
      }
      if(!line.empty()) continue;
      if(active || submitting) { std::cout<<"任务正在运行；c 回车取消。\n"; continue; }
      if(!client->wait_for_action_server(2s)) { std::cout<<"Action 服务不可用\n"; continue; }
      Action::Goal goal; goal.cycles=config.motion.default_cycles; goal.pause_seconds=config.motion.default_pause_s; goal.outbound_speed_scale=config.motion.default_speed_scale;
      rclcpp_action::Client<Action>::SendGoalOptions options;
      options.goal_response_callback=[&](auto handle) { submitting=false; active=handle; if(!handle) std::cout<<"任务被拒绝\n"; else if(exit) client->async_cancel_goal(handle); };
      options.feedback_callback=[](auto,const std::shared_ptr<const Action::Feedback> feedback) { std::cout<<"轮次 "<<feedback->current_cycle<<" "<<feedback->stage<<" "<<static_cast<int>(100*feedback->progress)<<"%\r"<<std::flush; };
      options.result_callback=[&](const auto &result) { active.reset(); std::cout<<"\n"<<result.result->message<<"；完成轮数="<<result.result->completed_cycles<<'\n'; std::cout<<(result.result->success?"本次往返完成，等待再次启动（回车）。\n":"任务结束，等待再次启动（回车）。\n"); };
      submitting=true; client->async_send_goal(goal,options);
    }
  } catch(const std::exception &e) { std::cerr<<e.what()<<'\n'; rclcpp::shutdown(); return 1; }
  rclcpp::shutdown(); return 0;
}
