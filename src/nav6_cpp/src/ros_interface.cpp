#include "nav6_cpp/ros_interface.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
namespace nav6_cpp {
Nav6Node::Nav6Node():Node("nav6") {
  const auto share=ament_index_cpp::get_package_share_directory("nav6_cpp");
  const auto path=declare_parameter<std::string>("config_file",share+"/config/config.yaml");
  config_=Config::load(path);
  bool explicit_clock=false;
  for(const auto &p:get_node_options().parameter_overrides()) if(p.get_name()=="use_sim_time") explicit_clock=true;
  if(!explicit_clock) set_parameter(rclcpp::Parameter("use_sim_time",config_.ros.use_sim_time));
  detection_=std::make_unique<Detection>(config_.detection,config_.lidar);
  perception_=std::make_unique<Perception>(config_);
  motion_=std::make_unique<MotionControl>(config_,*perception_,[this]{return detection_->healthy(now().nanoseconds(),steady_seconds());},
    [this](bool value,const std::string &phase,double distance_m){ publish_person_detect(value,phase,distance_m); });
  scan_=create_subscription<sensor_msgs::msg::LaserScan>(config_.ros.scan_topic,rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
      Scan scan; scan.stamp_ns=rclcpp::Time(msg->header.stamp).nanoseconds(); scan.frame_id=msg->header.frame_id;
      scan.angle_min=msg->angle_min; scan.angle_increment=msg->angle_increment; scan.time_increment=msg->time_increment;
      scan.scan_time=msg->scan_time; scan.range_min=msg->range_min; scan.range_max=msg->range_max; scan.ranges=msg->ranges;
      const auto ros_now=now().nanoseconds(); const auto steady=steady_seconds();
      if(detection_->ingest(scan,ros_now,steady)) perception_->scan(std::move(scan),ros_now,steady);
    });
  state_=create_publisher<std_msgs::msg::String>(config_.ros.state_topic,1);
  roundtrip_done_=create_publisher<std_msgs::msg::String>(config_.ros.roundtrip_done_topic,
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());
  person_detect_=create_publisher<std_msgs::msg::Bool>("/person_detect",10);
  trigger_=create_subscription<std_msgs::msg::String>(config_.ros.trigger_topic,
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),[this](std_msgs::msg::String::ConstSharedPtr msg) {
    if(msg->data!="ok") { RCLCPP_DEBUG(get_logger(),"忽略非ok启动消息"); return; }
    const double received_ok=steady_seconds();
    RCLCPP_INFO(get_logger(),"收到话题 %s: ok",config_.ros.trigger_topic.c_str());
    const TaskRequest request{config_.motion.default_cycles,config_.motion.default_pause_s,config_.motion.default_speed_scale};
    const auto admission=motion_->admit(request);
    if(!admission.accepted) { RCLCPP_WARN(get_logger(),"topic 任务被拒绝: %s",admission.reason.c_str()); return; }
    ok_timing_.begin(received_ok);
    RCLCPP_INFO(get_logger(),"往返计时开始：已用 0.0 秒");
    RCLCPP_INFO(get_logger(),"收到 topic 触发，模式=%s",config_.motion.mode.c_str());
    try { motion_->start(request,{},[this](const TaskResult &result) { RCLCPP_INFO(get_logger(),"topic 任务结束: %s",result.message.c_str());finish_topic_timing(result.canceled?"任务取消":result.success?"任务结束":"任务失败"); },
      [this](std::uint32_t cycle){publish_roundtrip_done(cycle,true);}); }
    catch(const std::exception &e) { finish_topic_timing("任务启动失败");motion_->release_reservation(); RCLCPP_ERROR(get_logger(),"任务启动失败: %s",e.what()); }
  });
  action_=rclcpp_action::create_server<Roundtrip>(this,config_.ros.action_name,
    [this](const rclcpp_action::GoalUUID &,std::shared_ptr<const Roundtrip::Goal> goal) {
      const auto admission=motion_->admit({goal->cycles,goal->pause_seconds,goal->outbound_speed_scale});
      if(!admission.accepted) RCLCPP_WARN(get_logger(),"Action 被拒绝: %s",admission.reason.c_str());
      return admission.accepted?rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE:rclcpp_action::GoalResponse::REJECT;
    },
    [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Roundtrip>>) {
      motion_->cancel(); return rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Roundtrip>> handle) {
      const auto goal=handle->get_goal();
      try { motion_->start({goal->cycles,goal->pause_seconds,goal->outbound_speed_scale},
        [handle](const TaskFeedback &value) {
          if(!handle->is_active()) return;
          auto feedback=std::make_shared<Roundtrip::Feedback>(); feedback->current_cycle=value.cycle;
          feedback->stage=value.stage; feedback->progress=static_cast<float>(value.progress); handle->publish_feedback(feedback);
        },
        [handle](const TaskResult &value) {
          auto result=std::make_shared<Roundtrip::Result>(); result->completed_cycles=value.completed_cycles;
          result->success=value.success; result->failed_stage=value.failed_stage; result->message=value.message;
          // Cancel response changes the ROS goal state on the executor thread.
          for(int i=0;value.canceled && !handle->is_canceling() && i<50;++i) std::this_thread::sleep_for(std::chrono::milliseconds(2));
          if(handle->is_canceling()) { result->success=false; handle->canceled(result); }
          else if(value.success) handle->succeed(result); else handle->abort(result);
        },[this](std::uint32_t cycle){publish_roundtrip_done(cycle);});
      } catch(const std::exception &e) {
        motion_->release_reservation(); auto result=std::make_shared<Roundtrip::Result>(); result->success=false; result->failed_stage="START"; result->message=e.what(); handle->abort(result);
      }
    });
  timer_=create_wall_timer(std::chrono::duration<double>(config_.ros.state_period_s),[this] {
    std_msgs::msg::String msg; msg.data=state_json(); state_->publish(msg);
  });
  ok_timer_=create_wall_timer(std::chrono::milliseconds(100),[this] {
    if(auto value=ok_timing_.tick(steady_seconds()))RCLCPP_INFO(get_logger(),"往返计时：已用 %.1f 秒",value->elapsed_s);
  });
  if(config_.web.static_root.empty()) config_.web.static_root=share+"/web";
  web_=std::make_unique<WebServer>(config_.web,[this](bool snapshot){return state_json(snapshot);},
    [this]{return detection_->healthy(now().nanoseconds(),steady_seconds());});
  RCLCPP_INFO(get_logger(),"nav6 C++ mode=%s, trigger=%s, action=%s, config=%s",config_.motion.mode.c_str(),config_.ros.trigger_topic.c_str(),config_.ros.action_name.c_str(),path.c_str());
}
std::string Nav6Node::state_json(bool snapshot) const {
  return "{\"scan\":"+detection_->state_json(now().nanoseconds(),steady_seconds(),snapshot)+",\"perception\":"+perception_->json()+",\"task\":"+motion_->json()+"}";
}
void Nav6Node::publish_roundtrip_done(std::uint32_t cycle,bool topic_timing) {
  try {
    std_msgs::msg::String msg;msg.data="ok";roundtrip_done_->publish(msg);
    const double published_at=steady_seconds();
    if(topic_timing)if(auto value=ok_timing_.published(published_at))
      RCLCPP_INFO(get_logger(),"已发送完成 ok，本次往返总耗时：%.3f 秒（第%u轮，自收到启动ok累计）",value->elapsed_s,cycle);
    RCLCPP_INFO(get_logger(),"发送话题 %s: ok（第%u轮往返完成）",config_.ros.roundtrip_done_topic.c_str(),cycle);
  } catch(const std::exception &e) {
    if(topic_timing)ok_timing_.publish_failed();
    RCLCPP_ERROR(get_logger(),"往返完成通知发布失败: %s",e.what());throw;
  }
}
void Nav6Node::finish_topic_timing(const char *result) {
  if(auto value=ok_timing_.finish(steady_seconds())) {
    if(!value->sent)RCLCPP_INFO(get_logger(),"%s，已用 %.3f 秒；未发送完成 ok（发布失败%u次）",result,value->elapsed_s,value->failed);
    else RCLCPP_INFO(get_logger(),"%s，已用 %.3f 秒；已发送完成 ok %u次，发布失败%u次",result,value->elapsed_s,value->sent,value->failed);
  }
}
void Nav6Node::publish_person_detect(bool value,const std::string &phase,double distance_m) {
  const auto distance=std::isfinite(distance_m)?std::to_string(distance_m)+"米":"无定位距离";
  const bool verified=phase=="pickup_prepare" || phase=="table_distance" || phase=="table_controller_completed";
  try {
    std_msgs::msg::Bool msg;msg.data=value;person_detect_->publish(msg);
    RCLCPP_INFO(get_logger(),"发布 /person_detect: %s（阶段=%s，距离=%s，480核验=%s）",value?"true":"false",
      phase.c_str(),distance.c_str(),verified?"成功":"不涉及，任务结束复位");
  } catch(const std::exception &e) {
    RCLCPP_ERROR(get_logger(),"/person_detect 发布失败（值=%s，阶段=%s，距离=%s，480核验=%s）: %s",
      value?"true":"false",phase.c_str(),distance.c_str(),verified?"成功":"不涉及",e.what());
    throw;
  }
}
Nav6Node::~Nav6Node() { web_.reset(); timer_.reset();ok_timer_.reset(); trigger_.reset(); motion_.reset();finish_topic_timing("节点退出"); roundtrip_done_.reset(); person_detect_.reset(); }
}
