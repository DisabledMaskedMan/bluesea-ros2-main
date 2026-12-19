#include "nav6_cpp/config.hpp"
#include "nav6_cpp/parameter_schema.hpp"
#include "nav6_cpp/geometry.hpp"
#include <yaml-cpp/yaml.h>
#include <boost/asio/ip/address.hpp>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <limits>
#include <set>
#include <regex>
#include <stdexcept>

namespace nav6_cpp {
namespace {
void validate_tree(const YAML::Node &node,const YAML::Node &schema,const std::string &path) {
  if(schema.IsMap()) {
    if(!node.IsMap()) throw std::runtime_error(path+": 必须是映射");
    std::set<std::string> seen;
    for(const auto &item:node) {
      const auto key=item.first.as<std::string>();
      if(!seen.insert(key).second) throw std::runtime_error(path+": 重复参数 "+key);
      const auto expected=schema[key]?schema[key]:schema[key+"?"];
      if(!expected) throw std::runtime_error(path+": 未知参数 "+key);
      validate_tree(item.second,expected,path+"."+key);
    }
    for(const auto &item:schema) {
      const auto key=item.first.as<std::string>();
      if(key.back()!='?' && !node[key]) throw std::runtime_error(path+": 缺少参数 "+key);
    }
  } else if(schema.IsSequence()) {
    if(!node.IsSequence() || node.size()==0 || node.size()>1000000) throw std::runtime_error(path+": 必须是非空有限列表");
    for(const auto &item:node) validate_tree(item,schema[0],path+"[]");
  } else {
    if(!node.IsScalar()) throw std::runtime_error(path+": 必须是标量");
    const auto kind=schema.as<std::string>();
    if(kind=="string") { node.as<std::string>(); return; }
    if(kind=="boolean") { if(node.Scalar()!="true" && node.Scalar()!="false") throw std::runtime_error(path+": 只允许 true/false"); return; }
    if(node.Tag()=="!" || node.Scalar()=="true" || node.Scalar()=="false") throw std::runtime_error(path+": 需要数值");
    if(kind=="integer" && !std::regex_match(node.Scalar(),std::regex("-?[0-9]+"))) throw std::runtime_error(path+": 需要整数");
    const double value=node.as<double>();
    if(!std::isfinite(value) || std::abs(value)>1e9) throw std::runtime_error(path+": 数值不是有限合理值");
    const bool signed_value=path.find(".extrinsics.")!=std::string::npos || path.find(".roi[]")!=std::string::npos || path.find(".steering_sign")!=std::string::npos || path.find(".final_approach.target_pose[]")!=std::string::npos;
    if(!signed_value && value<0) throw std::runtime_error(path+": 不允许负值");
    if(path.size()>=8 && path.substr(path.size()-8)==".enabled" && value!=0 && value!=1) throw std::runtime_error(path+": 开关只允许0/1");
  }
}
void keys(const YAML::Node &node, const std::set<std::string> &expected, const std::string &where) {
  if (!node.IsMap()) throw std::runtime_error(where + ": 必须为映射");
  std::set<std::string> found;
  for (const auto &item : node) {
    const auto key = item.first.as<std::string>();
    if (!expected.count(key) || !found.insert(key).second)
      throw std::runtime_error(where + ": 未知或重复参数 " + key);
  }
  if (found != expected) throw std::runtime_error(where + ": 缺少参数");
}
void number(double value, double minimum, double maximum, const char *name, bool exclusive = false) {
  if (!std::isfinite(value) || value > maximum || (exclusive ? value <= minimum : value < minimum))
    throw std::runtime_error(std::string(name) + ": 超出允许范围");
}
void topic(const std::string &value) {
  if (value.size() < 2 || value.front() != '/' || value.back() == '/' || value.find("//") != std::string::npos)
    throw std::runtime_error("接口名称必须是非空绝对 ROS 名称: " + value);
  bool first = true;
  for (std::size_t i = 1; i < value.size(); ++i) {
    const char c = value[i];
    if (c == '/') { first = true; continue; }
    const bool alpha = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
    if (!alpha && (first || c < '0' || c > '9')) throw std::runtime_error("非法 ROS 名称: " + value);
    first = false;
  }
}
}
Config Config::load(const std::string &path) {
  const auto root = YAML::LoadFile(path);
  validate_tree(root,YAML::Load(parameter_schema),"config");
  keys(root, {"detection", "motion_control", "ros_communication", "webserver"}, "config");
  const auto d = root["detection"], m = root["motion_control"], r = root["ros_communication"], w = root["webserver"];
  keys(d, {"max_scan_age_s", "future_tolerance_s", "stream_timeout_s", "max_scan_points", "lidar", "perception", "target_lock", "sensor_continuity", "target_age_s", "stable_samples", "target_spread_m", "target_spread_deg", "target_jump_m", "target_jump_deg"}, "detection");
  keys(m, {"mode", "default_cycles", "default_pause_s", "default_speed_scale", "record_directory", "original_project", "mission", "return_route"}, "motion_control");
  std::set<std::string> ros_keys{"scan_topic", "action_name", "state_topic", "state_period_s", "trigger_topic", "use_sim_time"};
  if(r["roundtrip_done_topic"]) ros_keys.insert("roundtrip_done_topic");
  keys(r, ros_keys, "ros_communication");
  keys(w, {"enabled", "bind_address", "port", "request_timeout_s", "static_root"}, "webserver");
  Config c;
  c.lidar = YAML::Clone(d["lidar"]);
  if(!c.lidar["beam"]["dual_box"]) c.lidar["beam"]["dual_box"]=YAML::Load("{enabled: 0, total_width_min_m: 1.6, total_width_max_m: 2.0, nominal_seam_m: 0.015, seam_min_m: 0.005, seam_max_m: 0.030, total_width_tolerance_m: 0.08}");
  c.mission = YAML::Clone(m["mission"]);
  c.return_route = YAML::Clone(m["return_route"]);
  if(!c.mission["pickup_contact"]) c.mission["pickup_contact"]=YAML::Load("{enabled: 1, speed_mps: 0.05, max_extra_distance_m: 0.30, timeout_s: 10.0, stable_samples: 3, stable_duration_s: 0.10, stop_speed_mps: 0.01}");
  if(!c.return_route["remote_tracking"]) c.return_route["remote_tracking"]=YAML::Load("{lookahead_m: 0.6, withdrawal_speed_mps: 0.2, withdrawal_margin_m: 0.1, stop_remaining_m: 0.5, cross_track_limit_m: 0.3, heading_limit_deg: 45.0}");
  if(!c.return_route["mode"]) c.return_route["mode"]="table_direct";
  if(!c.return_route["table_change_480_enabled"]) c.return_route["table_change_480_enabled"]=0;
  if(!c.return_route["table_release_distance_m"]) c.return_route["table_release_distance_m"]=3.0;
  if(!c.return_route["final_approach"]) c.return_route["final_approach"]=YAML::Load("{enabled: 1, target_pose: [0.0, 0.0, 0.0], position_tolerance_m: 0.20, heading_tolerance_deg: 5.0, cross_track_limit_m: 0.30, lookahead_m: 0.60, speed_mps: 0.30}");
  if(!c.return_route["final_approach"]["speed_mps"]) c.return_route["final_approach"]["speed_mps"]=0.30;
  if(!c.mission["pickup_lift"]) c.mission["pickup_lift"]=YAML::Load("{target_height_m: 0.08, tolerance_m: 0.01, timeout_s: 25.0}");
  if(!c.mission["startup_lift"]) c.mission["startup_lift"]=YAML::Load("{enabled: 1}");
  for (const auto *key : {"perception", "target_lock", "sensor_continuity", "target_age_s", "stable_samples", "target_spread_m", "target_spread_deg", "target_jump_m", "target_jump_deg"})
    c.mission[key] = YAML::Clone(d[key]);
  if(!c.mission["target_lock"]["initial_max_fork_angle_deg"])
    c.mission["target_lock"]["initial_max_fork_angle_deg"]=20.;
  if(!c.mission["target_lock"]["initial_selection"]) c.mission["target_lock"]["initial_selection"]="centerline";
  if(!c.mission["target_lock"]["initial_longitudinal_margin_m"]) c.mission["target_lock"]["initial_longitudinal_margin_m"]=.05;
  if(!c.mission["target_lock"]["initial_centerline_margin_m"]) c.mission["target_lock"]["initial_centerline_margin_m"]=.05;
  if(!c.return_route["motion_start_timeout_s"]) c.return_route["motion_start_timeout_s"]=8.;
  if(!c.return_route["motion_start_min_displacement_m"]) c.return_route["motion_start_min_displacement_m"]=.005;
  c.detection = {d["max_scan_age_s"].as<double>(), d["future_tolerance_s"].as<double>(),
    d["stream_timeout_s"].as<double>(), d["max_scan_points"].as<std::size_t>()};
  c.motion = {m["mode"].as<std::string>(), m["record_directory"].as<std::string>(), m["original_project"].as<std::string>(), m["default_cycles"].as<std::uint32_t>(),
    m["default_pause_s"].as<double>(), m["default_speed_scale"].as<double>()};
  c.ros = {r["scan_topic"].as<std::string>(), r["action_name"].as<std::string>(), r["state_topic"].as<std::string>(),
    r["trigger_topic"].as<std::string>(), r["state_period_s"].as<double>(), r["use_sim_time"].as<bool>()};
  if(r["roundtrip_done_topic"]) c.ros.roundtrip_done_topic=r["roundtrip_done_topic"].as<std::string>();
  const int port = w["port"].as<int>();
  if (port < 1 || port > 65535) throw std::runtime_error("webserver.port: 必须为 1..65535");
  c.web = {w["enabled"].as<bool>(), w["bind_address"].as<std::string>(), w["static_root"].as<std::string>(),
    static_cast<std::uint16_t>(port), w["request_timeout_s"].as<double>()};
  if (c.motion.mode != "shadow" && c.motion.mode != "live") throw std::runtime_error("mode 必须为 shadow 或 live");
  if(!std::filesystem::path(c.motion.record_directory).is_absolute() || !std::filesystem::path(c.motion.original_project).is_absolute()) throw std::runtime_error("record_directory 和 original_project 必须为绝对路径");
  number(c.detection.max_scan_age_s, 0, 60, "max_scan_age_s", true);
  number(c.detection.future_tolerance_s, 0, 10, "future_tolerance_s");
  number(c.detection.stream_timeout_s, 0, 60, "stream_timeout_s", true);
  if (c.detection.max_scan_points < 2 || c.detection.max_scan_points > 1000000)
    throw std::runtime_error("max_scan_points: 必须为 2..1000000");
  if (c.motion.default_cycles < 1 || c.motion.default_cycles > 1000)
    throw std::runtime_error("default_cycles: 必须为 1..1000");
  number(c.motion.default_pause_s, 0, 300, "default_pause_s");
  number(c.motion.default_speed_scale, .1, 1, "default_speed_scale");
  number(c.ros.state_period_s, 0.01, 60, "state_period_s");
  number(c.web.request_timeout_s, 0, 60, "request_timeout_s", true);
  std::set<std::string> names;
  for (const auto &name : {c.ros.scan_topic, c.ros.action_name, c.ros.state_topic, c.ros.trigger_topic,c.ros.roundtrip_done_topic}) {
    topic(name);
    if (!names.insert(name).second) throw std::runtime_error("ROS 接口名称重复: " + name);
  }
  boost::asio::ip::make_address(c.web.bind_address);
  if (!c.web.static_root.empty() && !std::filesystem::path(c.web.static_root).is_absolute())
    throw std::runtime_error("static_root 必须是绝对目录");
  const auto need=[](bool ok,const char *message) { if(!ok) throw std::runtime_error(message); };
  auto mission=c.mission,h=mission["hardware"],planning=mission["speed_planning"],profile=mission["motion_profile"];
  const auto positive=[&](const YAML::Node &n,const std::vector<std::string> &keys) {
    for(const auto &key:keys) number(n[key].as<double>(),0,1e9,key.c_str(),true);
  };
  positive(mission,{"detect_height_m","target_height_m","detect_height_timeout_s","control_hz","max_duration_s","initial_wait_s","position_tolerance_m","heading_tolerance_deg","settle_s","height_tolerance_m","lower_timeout_s","max_pose_jump_m","max_pose_jump_deg","pose_stall_s","max_tracking_heading_deg","max_travel_m"});
  for(const char *key:{"feedback_request_timeout_s","drive_send_timeout_s"})
    if(!h[key]) h[key]=h["request_timeout_s"].as<double>();
  positive(h,{"feedback_request_timeout_s","drive_send_timeout_s","request_timeout_s","status_request_timeout_s","status_poll_hz","feedback_poll_hz","feedback_max_age_s","status_cache_max_age_s","height_feedback_timeout_s","command_rate_hz","command_ttl_s","max_steering_rate_rps","max_steering_rad","stop_timeout_s","steering_center_timeout_s","lowered_height_tolerance_m","startup_height_settle_s","telemetry_timeout_s","feedback_recovery_timeout_s","feedback_recovery_stop_timeout_s"});
  need(h["pose_table_address"].as<std::string>()=="100" && h["pose_table_len"].as<int>()==12 && h["pose_table_count"].as<int>()==3,"定位TABLE必须为0x100、12字节、三个float");
  positive(c.return_route,{"poll_interval_s","rpc_timeout_s","feedback_outage_timeout_s","route_timeout_s","start_timeout_s","stop_timeout_s","max_route_distance_m","node_speed_mps","position_tolerance_m","heading_tolerance_deg"});
  const auto return_mode=c.return_route["mode"].as<std::string>();
  need(return_mode=="table_direct" || return_mode=="remote_direct","return_route.mode 必须为 table_direct 或 remote_direct");
  need(c.return_route["table_change_480_enabled"].as<int>()==0 || c.return_route["table_change_480_enabled"].as<int>()==1,"table_change_480_enabled 必须为整数 0 或 1");
  positive(c.return_route,{"table_release_distance_m"});
  need(c.return_route["table_release_distance_m"].as<double>()<=c.return_route["max_route_distance_m"].as<double>(),"TABLE解除屏蔽距离不能超过最大路线距离");
  positive(c.return_route["motion_profile"],{"220","224","600","604"});
  positive(mission["perception"],{"max_scan_age_s","max_pose_gap_s","max_rpc_s"});
  positive(profile,{"220","224","600","604"});
  const auto prediction=mission["pose_prediction"];
  positive(prediction,{"max_extrapolation_s","max_center_speed_mps","max_correction_m","max_correction_deg"});
  const double lower_age=h["runtime_guards"]["lower_feedback_sample_max_age_s"].as<double>();
  const bool predicts=prediction["enabled"].as<int>()!=0;
  const double feedback_period=1/h[predicts?"status_poll_hz":"feedback_poll_hz"].as<double>();
  const double pose_age=h["feedback_max_age_s"].as<double>();
  number(h["status_poll_hz"].as<double>(),.1,20,"status_poll_hz");
  number(h["feedback_poll_hz"].as<double>(),1,100,"feedback_poll_hz");
  need(pose_age>1/h["feedback_poll_hz"].as<double>() && pose_age<=h["status_cache_max_age_s"].as<double>(),"高频反馈年龄必须大于采样周期且不超过状态缓存年龄");
  number(lower_age,0,predicts?std::min(h["status_cache_max_age_s"].as<double>(),prediction["max_extrapolation_s"].as<double>()):pose_age,"lower_feedback_sample_max_age_s",true);
  need(mission["perception"]["max_pose_gap_s"].as<double>()>feedback_period,"定位配对间隔必须大于采集周期");
  if(predicts) need(prediction["max_extrapolation_s"].as<double>()>feedback_period && prediction["max_extrapolation_s"].as<double>()<=h["status_cache_max_age_s"].as<double>(),"外推时限必须大于采样周期且不超过反馈缓存年龄");
  need(mission["perception"]["max_pose_gap_s"].as<double>()<=(predicts?h["status_cache_max_age_s"].as<double>():pose_age),"配对间隔不能超过定位反馈年龄");
  need(prediction["max_center_speed_mps"].as<double>()<=profile["220"].as<double>(),"中心速度不能超过车辆速度上限");

  need(h["stable_samples"].as<int>()>=3 && h["stable_samples"].as<int>()<=20 && mission["height_stable_samples"].as<int>()>=3 && mission["height_stable_samples"].as<int>()<=100,"叉高/停车至少需要3个连续独立样本");
  need(c.return_route["stable_samples"].as<int>()>=3 && c.return_route["stable_samples"].as<int>()<=20,"返程/基线样本数必须为3..20");
  need(mission["stable_samples"].as<int>()>=2 && mission["stable_samples"].as<int>()<=100,"目标稳定样本数必须为2..100");
  const auto lock=mission["target_lock"];
  const auto strategy=lock["initial_selection"].as<std::string>();
  need(strategy=="nearest_x_then_centerline" || strategy=="centerline" || strategy=="score","initial_selection 必须为 nearest_x_then_centerline、centerline 或 score");
  number(lock["initial_longitudinal_margin_m"].as<double>(),0,1,"initial_longitudinal_margin_m");
  number(lock["initial_centerline_margin_m"].as<double>(),0,1,"initial_centerline_margin_m");
  positive(c.return_route,{"motion_start_timeout_s","motion_start_min_displacement_m"});
  need(c.return_route["motion_start_timeout_s"].as<double>()<c.return_route["route_timeout_s"].as<double>(),"返程起步窗口必须小于总超时");
  need(c.return_route["motion_start_min_displacement_m"].as<double>()<=c.return_route["max_route_distance_m"].as<double>(),"返程起步最小位移超过最大路线距离");
  number(lock["initial_max_fork_angle_deg"].as<double>(),0,45,"initial_max_fork_angle_deg",true);
  positive(mission,{"target_jump_m","target_jump_deg","target_age_s","target_spread_m","target_spread_deg"});
  number(mission["target_jump_deg"].as<double>(),0,180,"target_jump_deg",true);
  positive(lock,{"position_deadband_m","heading_deadband_deg","update_spread_m","update_spread_deg"});
  need(lock["update_samples"].as<int>()>=2 && lock["update_samples"].as<int>()<=100,"目标更新样本数必须为2..100");
  need(mission["perception"]["history_size"].as<int>()>=2 && mission["perception"]["history_size"].as<int>()<=10000,"定位历史缓冲长度必须为2..10000");
  need(mission["sensor_continuity"]["pairing_buffer_size"].as<int>()>=1 && mission["sensor_continuity"]["pairing_buffer_size"].as<int>()<=1000,"扫描配对缓冲长度必须为1..1000");
  const auto contact=mission["pickup_contact"],remote=c.return_route["remote_tracking"];
  positive(contact,{"speed_mps","max_extra_distance_m","timeout_s","stable_duration_s","stop_speed_mps"});
  need(contact["stable_samples"].as<int>()>=3 && contact["stable_samples"].as<int>()<=100,"贴货稳定样本数必须为3..100");
  need(contact["stop_speed_mps"].as<double>()<contact["speed_mps"].as<double>(),"贴货停稳门限必须小于补进速度");
  need(contact["speed_mps"].as<double>()<=profile["220"].as<double>(),"补进速度超过去程上限");
  need(!contact["enabled"].as<int>() || !mission["pose_prediction"]["enabled"].as<int>(),"贴货控制要求真实高频反馈，禁止预测模式");
  positive(remote,{"lookahead_m","withdrawal_speed_mps","withdrawal_margin_m","stop_remaining_m","cross_track_limit_m","heading_limit_deg"});
  const auto final=c.return_route["final_approach"];
  need(final["target_pose"].IsSequence() && final["target_pose"].size()==3,"最终直线目标必须为[x,y,yaw]");
  positive(final,{"position_tolerance_m","heading_tolerance_deg","cross_track_limit_m","lookahead_m","speed_mps"});
  need(final["position_tolerance_m"].as<double>()<=c.return_route["position_tolerance_m"].as<double>(),"最终目标位置容差不能超过返程总保护容差");
  need(final["heading_tolerance_deg"].as<double>()<=c.return_route["heading_tolerance_deg"].as<double>(),"最终目标朝向容差不能超过返程总保护容差");
  need(final["speed_mps"].as<double>()<=c.return_route["node_speed_mps"].as<double>(),"最终直线段速度超过返程节点速度上限");
  need(remote["heading_limit_deg"].as<double>()<=90 && remote["stop_remaining_m"].as<double>()<c.return_route["position_tolerance_m"].as<double>(),"遥控返程保护或停车窗口无效");
  need(remote["withdrawal_speed_mps"].as<double>()<=c.return_route["node_speed_mps"].as<double>(),"出架速度超过返程上限");
  positive(mission["pickup_lift"],{"target_height_m","tolerance_m","timeout_s"});
  const double lift=mission["pickup_lift"]["target_height_m"].as<double>(),lift_tol=mission["pickup_lift"]["tolerance_m"].as<double>();
  const double target=mission["target_height_m"].as<double>(),tol=h["lowered_height_tolerance_m"].as<double>();
  need(lift-lift_tol>target+tol,"到点抬叉窗口必须高于进叉低位窗口");
  need(lift+lift_tol<=mission["runtime_guards"]["max_fork_height_m"].as<double>(),"到点抬叉窗口超过运行保护上限");
  need(h["startup_height_stability_span_m"].as<double>()<=2*lift_tol,"抬叉稳定跨度不能大于抬叉窗口");
  h["lowered_height_min_m"]=target-tol; h["lowered_height_max_m"]=target+tol;
  h["max_speed_mps"]=profile["220"].as<double>(); h["height_tolerance_m"]=mission["height_tolerance_m"].as<double>();
  need(target>tol && mission["detect_height_m"].as<double>()-h["startup_height_lower_tolerance_m"].as<double>()>target+tol,"检测叉高窗口必须高于降叉验收窗口，且降叉下界大于0");
  need(mission["detect_height_m"].as<double>()+h["startup_height_upper_tolerance_m"].as<double>()<=mission["runtime_guards"]["max_fork_height_m"].as<double>(),"检测叉高窗口超过运行保护上限");
  need(mission["height_tolerance_m"].as<double>()<=2*tol,"叉高稳定跨度不能大于降叉验收窗口");
  need(h["command_ttl_s"].as<double>()>1/h["command_rate_hz"].as<double>()+2*h["drive_send_timeout_s"].as<double>()+h["dispatch_margin_s"].as<double>(),"命令TTL不足以覆盖发送周期与零速保护预算");
  need(1/mission["control_hz"].as<double>()<h["command_ttl_s"].as<double>(),"控制周期必须短于命令TTL");
  need(h["steering_rate_rps"].as<double>()>0 && h["steering_rate_rps"].as<double>()<=h["max_steering_rate_rps"].as<double>(),"舵角速率超过硬件限制");
  const auto servo=mission["servo"],pre=mission["prealignment"];
  need(pre["algorithm"].as<std::string>()=="quintic_hermite" || pre["algorithm"].as<std::string>()=="cubic","unknown prealignment algorithm");
  number(pre["steering_rate_budget_ratio"].as<double>(),0,1,"steering_rate_budget_ratio",true);
  need(servo["steering_sign"].as<int>()==1 || servo["steering_sign"].as<int>()==-1,"转舵方向必须为±1");
  need(servo["max_steering_rad"].as<double>()>0 && servo["max_steering_rad"].as<double>()<=h["max_steering_rad"].as<double>(),"servo转舵上限超过硬件限制");
  positive(pre,{"terminal_straight_front_clearance_m","planning_wheelbase_m","planning_max_steering_rad","candidate_step_m","minimum_curve_length_m","curvature_utilization"});
  need(pre["planning_max_steering_rad"].as<double>()<1.56 && pre["planning_max_steering_rad"].as<double>()<=servo["max_steering_rad"].as<double>(),"规划舵角无效");
  need(pre["curvature_samples"].as<int>()>=31 && pre["curvature_samples"].as<int>()<=10001,"曲率采样数必须为31..10001");
  need(pre["curvature_utilization"].as<double>()<=1 && pre["progress_ratio"].as<double>()>0 && pre["progress_ratio"].as<double>()<1,"预对正比例必须在允许范围");
  auto boost=planning["alignment_boost"];
  boost["release_lateral_m"]=boost["engage_lateral_m"].as<double>()+boost["release_lateral_margin_m"].as<double>();
  boost["release_heading_deg"]=boost["engage_heading_deg"].as<double>()+boost["release_heading_margin_deg"].as<double>();
  const auto adaptive=planning["adaptive_speed"];
  positive(adaptive,{"quality_rise_time_s","height_gate_blend_m","max_lateral_accel_mps2"});
  for(const char *axis:{"lateral","heading","steering"}) {
    const std::string suffix=std::string(axis)=="lateral"?"_m":"_deg";
    need(adaptive["full_"+std::string(axis)+suffix].as<double>()<adaptive["slow_"+std::string(axis)+suffix].as<double>(),"连续速度的全速门限必须小于减速门限");
  }
  double previous_distance=0,previous_speed=0;
  for(const char *name:{"precision","entry","approach","cruise"}) {
    const double d=adaptive[std::string(name)+"_distance_m"].as<double>(),v=adaptive[std::string(name)+"_speed_mps"].as<double>();
    need(d>previous_distance && v>=previous_speed && v<=h["max_speed_mps"].as<double>(),"连续速度锚点必须距离递增、速度不减且不超过硬件上限");
    previous_distance=d;previous_speed=v;
  }
  const auto stages=planning["stages"]; double last=1e9;
  for(const auto &s:stages) {
    positive(s,{"speed_mps","turn_speed_mps","lookahead_m","steering_rate_rps"});
    need(s["min_distance_m"].as<double>()<last,"速度档距离必须从远到近严格递减");last=s["min_distance_m"].as<double>();
    need(s["speed_mps"].as<double>()<=h["max_speed_mps"].as<double>() && s["turn_speed_mps"].as<double>()<=s["speed_mps"].as<double>() && s["steering_rate_rps"].as<double>()<=h["max_steering_rate_rps"].as<double>(),"速度档超过车辆速度/舵角速率限制");
    if(s["fallback_speed_mps"]) need(s["fallback_speed_mps"].as<double>()<=s["speed_mps"].as<double>(),"fallback速度不能大于该档速度");
  }
  need(last==0,"末速度档余距下界必须为0");
  const auto beam=c.lidar["beam"],roi=beam["roi"];
  need(roi.size()==4 && roi[0].as<double>()<roi[1].as<double>() && roi[2].as<double>()<roi[3].as<double>(),"检测ROI必须为有序的四个边界");
  need(c.lidar["extrinsics"]["translation_B_from_Lu_m"].size()==3,"外参平移必须为三个数值");
  // Validate the configured AGV-B rectangle and its inverse-transformed Lu polygon at startup.
  (void)roi_geometry(c.lidar);
  positive(beam,{"gap","residual","expected_length","min_factor","max_factor","max_rmse"});
  need(beam["min_points"].as<int>()>=3 && beam["min_points"].as<int>()<=10000 && beam["min_factor"].as<double>()<beam["max_factor"].as<double>(),"横梁点数/长度窗口无效");
  positive(beam["face_filter"],{"split_residual_m","merge_angle_deg"});
  const auto dual=beam["dual_box"];
  positive(dual,{"total_width_min_m","total_width_max_m","nominal_seam_m","seam_min_m","seam_max_m","total_width_tolerance_m"});
  need(dual["total_width_min_m"].as<double>()<dual["total_width_max_m"].as<double>() &&
    dual["seam_min_m"].as<double>()<=dual["nominal_seam_m"].as<double>() && dual["nominal_seam_m"].as<double>()<=dual["seam_max_m"].as<double>() &&
    dual["seam_max_m"].as<double>()<dual["total_width_min_m"].as<double>(),"双箱总宽/接缝窗口无效");
  need(c.return_route["node_speed_mps"].as<double>()<=c.return_route["motion_profile"]["220"].as<double>(),"返程节点速度超过返程运动参数上限");
  need(c.motion.mode!="live" || !c.ros.use_sim_time,"live 模式必须使用实时时钟");
  return c;
}
}
