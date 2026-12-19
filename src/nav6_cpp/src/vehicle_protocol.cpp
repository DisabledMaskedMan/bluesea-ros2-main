#include "nav6_cpp/vehicle_protocol.hpp"
#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <cmath>
#include <future>
#include <iomanip>
#include <locale>
#include <mutex>
#include <sstream>
#include <thread>
#include <algorithm>
#include <cctype>

namespace nav6_cpp {
namespace asio=boost::asio;
namespace beast=boost::beast;
namespace websocket=beast::websocket;
using tcp=asio::ip::tcp;
namespace {
using Duration=std::chrono::steady_clock::duration;
Duration duration(double seconds) { return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(seconds)); }
double finite(const YAML::Node &n,const char *name) {
  if(!n.IsScalar() || n.Tag()=="!" || n.Scalar()=="true" || n.Scalar()=="false") throw std::runtime_error(std::string("missing/non-numeric ")+name);
  const double v=n.as<double>();
  if(!std::isfinite(v)) throw std::runtime_error(std::string("nonfinite ")+name);
  return v;
}
std::string text(const YAML::Node &n,const char *key) { return n[key]?n[key].as<std::string>():""; }
bool flag(const YAML::Node &n,const char *name) {
  const auto s=n.IsScalar()?n.Scalar():"";
  if(s=="1" || s=="true" || s=="True") return true;
  if(s=="0" || s=="false" || s=="False") return false;
  throw std::runtime_error(std::string("invalid flag ")+name);
}
bool fault(const YAML::Node &n) {
  if(!n || n.IsNull() || (n.IsScalar() && n.Scalar().empty())) return false;
  if(n.IsSequence()) { for(const auto &v:n) if(fault(v)) return true; return false; }
  if(n.IsScalar()) {
    if(n.Scalar()=="0") return false;
    if(!n.Scalar().empty() && n.Scalar().front()=='[') return fault(YAML::Load(n.Scalar()));
  }
  return true;
}
void result(const YAML::Node &reply,bool required=true) {
  bool success=false;
  for(const char *key:{"code","status"}) if(reply[key] && !reply[key].IsNull() && text(reply,key)!="") {
    if(text(reply,key)!="0") throw std::runtime_error(std::string("controller failure ")+key+": "+text(reply,key));
    success=true;
  }
  if(required && !success) throw std::runtime_error("missing explicit success acknowledgement");
}
std::string address(const std::string &input) {
  std::string s=input;
  if(s.rfind("0x",0)==0 || s.rfind("0X",0)==0) s=s.substr(2);
  if(!s.empty() && (s.back()=='h' || s.back()=='H')) s.pop_back();
  if(s.empty() || s.find_first_not_of("0123456789abcdefABCDEF")!=std::string::npos) throw std::invalid_argument("invalid TABLE address");
  const auto value=std::stoull(s,nullptr,16);
  if(value>0xffffffffULL) throw std::invalid_argument("TABLE address exceeds uint32");
  std::ostringstream out; out<<std::hex<<value; return out.str();
}
std::string number(double value) {
  if(!std::isfinite(value)) throw std::invalid_argument("nonfinite protocol value");
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(17)<<value; return out.str();
}
std::string row(const std::string &a,int length,const char *kind,const std::string &data) {
  return "{\"address\":"+json_string(address(a))+",\"len\":"+std::to_string(length)+",\"type\":"+json_string(kind)+",\"cmd\":\"write\",\"data\":["+data+"]}";
}
}
struct WebSocketChannel::Impl {
  asio::io_context io;
  asio::executor_work_guard<asio::io_context::executor_type> work{io.get_executor()};
  websocket::stream<beast::tcp_stream> ws{io};
  asio::steady_timer timer{io};
  beast::flat_buffer buffer;
  std::thread worker;
  std::mutex caller;
  std::shared_ptr<std::promise<YAML::Node>> pending;
  Matcher matcher;
  bool failed=false;
  bool write_done=true;
  YAML::Node received_reply;
  std::string failure;
  void fail(const std::string &reason) {
    failed=true; failure=reason;
    beast::error_code ignored;
    timer.cancel(ignored);
    beast::get_lowest_layer(ws).socket().close(ignored);
    if(pending) {
      auto promise=std::move(pending);
      promise->set_exception(std::make_exception_ptr(TransportError(reason)));
    }
  }
  void arm(double timeout) {
    timer.expires_after(duration(timeout));
    timer.async_wait([this](beast::error_code ec){ if(!ec) fail("WebSocket deadline elapsed; channel discarded, command not replayed"); });
  }
  void finish(const YAML::Node &value) {
    if(!pending) return;
    beast::error_code ignored; timer.cancel(ignored);
    auto promise=std::move(pending); matcher={}; promise->set_value(value);
  }
  void receive() {
    ws.async_read(buffer,[this](beast::error_code ec,std::size_t) {
      if(ec) { fail("WebSocket read: "+ec.message()); return; }
      const auto content=beast::buffers_to_string(buffer.data()); buffer.consume(buffer.size());
      try {
        if(pending && matcher) {
          const auto value=YAML::Load(content);
          if(value.IsMap() && matcher(value)) {
            if(write_done) finish(value);
            else received_reply=value;
          }
        }
      } catch(const std::exception &e) { fail(std::string("invalid WebSocket reply: ")+e.what()); return; }
      if(!failed) receive();
    });
  }
  Impl(const std::string &url,double timeout) {
    if(url.rfind("ws://",0)!=0) throw std::invalid_argument("only ws:// numeric-IP endpoints supported");
    const auto slash=url.find('/',5);
    const auto authority=url.substr(5,slash==std::string::npos?std::string::npos:slash-5);
    const auto colon=authority.rfind(':');
    if(colon==std::string::npos) throw std::invalid_argument("WebSocket URL requires port");
    const auto host=authority.substr(0,colon);
    const auto port=std::stoi(authority.substr(colon+1));
    if(port<1 || port>65535) throw std::invalid_argument("invalid WebSocket port");
    const tcp::endpoint endpoint(asio::ip::make_address(host),static_cast<unsigned short>(port));
    const auto target=slash==std::string::npos?"/":url.substr(slash);
    ws.read_message_max(1024*1024);
    pending=std::make_shared<std::promise<YAML::Node>>();
    auto ready=pending->get_future();
    arm(timeout);
    beast::get_lowest_layer(ws).async_connect(endpoint,[this,authority,target](beast::error_code ec) {
      if(ec) { fail("WebSocket connect: "+ec.message()); return; }
      ws.async_handshake(authority,target,[this](beast::error_code ec) {
        if(ec) { fail("WebSocket handshake: "+ec.message()); return; }
        ws.text(true); finish(YAML::Node()); receive();
      });
    });
    worker=std::thread([this]{io.run();});
    try { ready.get(); } catch(...) { io.stop(); worker.join(); throw; }
  }
  ~Impl() { io.stop(); if(worker.joinable()) worker.join(); }
  YAML::Node request(std::string payload,Matcher wanted,double timeout) {
    if(!std::isfinite(timeout) || timeout<=0) throw std::invalid_argument("invalid request timeout");
    std::lock_guard<std::mutex> lock(caller);
    auto promise=std::make_shared<std::promise<YAML::Node>>();
    auto response=promise->get_future();
    auto bytes=std::make_shared<std::string>(std::move(payload));
    asio::post(io,[this,promise,bytes,wanted=std::move(wanted),timeout]() mutable {
      if(failed) { promise->set_exception(std::make_exception_ptr(TransportError(failure))); return; }
      pending=promise; matcher=std::move(wanted); write_done=false; received_reply=YAML::Node(); arm(timeout);
      ws.async_write(asio::buffer(*bytes),[this,bytes](beast::error_code ec,std::size_t) {
        if(ec) { fail("WebSocket write outcome uncertain: "+ec.message()); return; }
        write_done=true;
        if(!matcher) finish(YAML::Node());
        else if(received_reply.IsMap()) finish(received_reply);
      });
    });
    return response.get();
  }
};
WebSocketChannel::WebSocketChannel(const std::string &url,double timeout):impl_(std::make_unique<Impl>(url,timeout)) {}
WebSocketChannel::~WebSocketChannel()=default;
YAML::Node WebSocketChannel::request(const std::string &payload,Matcher matcher,double timeout) { return impl_->request(payload,std::move(matcher),timeout); }
void WebSocketChannel::send(const std::string &payload,double timeout) { impl_->request(payload,{},timeout); }
TableClient::TableClient(std::string url,double timeout,bool writes_allowed,RpcObserver observer,std::string channel_name):url_(std::move(url)),timeout_(timeout),writes_allowed_(writes_allowed),
  channel_(std::make_unique<WebSocketChannel>(url_,timeout)),observer_(std::move(observer)),channel_name_(std::move(channel_name)) {}
YAML::Node TableClient::request(const std::string &payload,WebSocketChannel::Matcher matcher,double timeout) {
  const double began=steady_seconds();
  auto record=[&](const std::string &error) {
    if(!observer_) return;
    const auto message=YAML::Load(payload);
    std::string addresses="[";
    YAML::Node rows;
    if(message["reads"]) rows.reset(message["reads"]);
    else if(message["writes"]) rows.reset(message["writes"]);
    if(rows.IsSequence()) for(const auto &row:rows) {if(addresses.size()>1) addresses+=',';addresses+=json_string(text(row,"address"));}
    addresses+=']';
    observer_("vehicle_rpc","{\"channel\":"+json_string(channel_name_)+",\"cmd\":"+json_string(text(message,"cmd"))+",\"operation\":"+json_string(text(message,"command"))+",\"addresses\":"+addresses+",\"started\":"+std::to_string(began)+",\"elapsed_s\":"+std::to_string(steady_seconds()-began)+",\"timeout_s\":"+std::to_string(timeout)+",\"error\":"+json_string(error)+"}");
  };
  YAML::Node reply;
  try {reply=channel_->request(payload,std::move(matcher),timeout);}
  catch(const std::exception &e) {record(e.what());throw;}
  record({});return reply;
}
void TableClient::set_timeout(double value) {
  if(!std::isfinite(value) || value<=0) throw TransportError("request deadline elapsed");
  timeout_=value;
}
YAML::Node TableClient::status(bool control,double timeout) {
  const auto command=control?"getControlState":"getAgvStatus",expected=control?"controlState_result":"agvStatus_result";
  auto reply=request("{\"cmd\":"+json_string(command)+"}",[expected](const YAML::Node &v){return text(v,"cmd")==expected;},timeout>0?timeout:timeout_);
  result(reply,false);
  if(!reply["data"].IsMap() || reply["data"].size()==0) throw std::runtime_error("invalid status data");
  return reply["data"];
}
YAML::Node TableClient::values(const std::string &a,int length,const char *type) {
  const auto canonical=address(a);
  const auto payload="{\"cmd\":\"table\",\"command\":\"get\",\"reads\":[{\"address\":"+json_string(canonical)+
    ",\"len\":"+std::to_string(length)+",\"type\":"+json_string(type)+",\"cmd\":\"read\"}]}";
  const double deadline=steady_seconds()+timeout_;
  for(int attempt=0;attempt<4;++attempt) {
    const double remaining=deadline-steady_seconds();
    if(remaining<=0) throw std::runtime_error("TABLE read deadline");
    auto reply=request(payload,[canonical](const YAML::Node &v) {
      const auto cmd=text(v,"cmd");
      if(cmd!="table_read_result" && cmd!="table_reads_result" && cmd!="table_get_result" && text(v,"type")!="table_get_result") return false;
      bool any=false;
      if(v["data"].IsSequence()) for(const auto &r:v["data"]) {
        try { const auto a=address(text(r,"address")); any=true; if(a==canonical) return true; } catch(...) {}
      }
      return !any;
    },remaining);
    if(text(reply,"code")=="-1" && attempt<3) continue;
    result(reply);
    if(reply["data"].IsSequence()) for(const auto &r:reply["data"]) if(address(text(r,"address"))==canonical) {
      const auto data=r["value"]?r["value"]:r["data"];
      if(data.IsSequence() && data.size()>0) return data;
    }
    throw std::runtime_error("TABLE read returned no values");
  }
  throw std::runtime_error("TABLE read failed");
}
double TableClient::read_float(const std::string &a) { return finite(values(a,4,"float")[0],"TABLE float"); }
std::vector<double> TableClient::read_floats(const std::string &a,int length) {
  const auto data=values(a,length,"float");
  std::vector<double> result;
  result.reserve(data.size());
  for(std::size_t i=0;i<data.size();++i) result.push_back(finite(data[i],"TABLE float"));
  return result;
}
std::array<double,3> TableClient::read_pose() {
  const auto data=read_floats("100",12);
  if(data.size()!=3) throw std::runtime_error("TABLE pose 0x100 requires exactly three floats");
  return {data[0],data[1],data[2]};
}
VehicleSample TableClient::decode_feedback(const YAML::Node &reply) {
  result(reply);
  if(!reply["data"].IsSequence() || reply["data"].size()!=3) throw std::runtime_error("feedback requires 0x100, 0x20 and 0x55 rows");
  VehicleSample sample; bool pose=false,motion=false;
  for(const auto &row:reply["data"]) {
    const auto a=address(text(row,"address"));const auto data=row["value"];
    if(a=="55") {
      if(sample.has_contact_feedback || !data.IsSequence() || data.size()!=1) throw std::runtime_error("invalid contact 0x55 row");
      const double v=finite(data[0],"contact 0x55");
      if(v!=0 && v!=1) throw std::runtime_error("contact 0x55 must be 0 or 1");
      sample.has_contact_feedback=true;sample.contact_input=static_cast<unsigned>(v);continue;
    }
    if(!data.IsSequence() || data.size()!=3) throw std::runtime_error("feedback row requires exactly three floats");
    std::array<double,3> v{};for(int i=0;i<3;++i)v[i]=finite(data[i],"feedback float");
    if(a=="100" && !pose) {sample.pose=v;pose=true;}
    else if(a=="20" && !motion) {sample.motion_feedback=v;motion=true;}
    else throw std::runtime_error("duplicate or unexpected feedback address");
  }
  if(!pose || !motion || !sample.has_contact_feedback) throw std::runtime_error("missing feedback address");
  sample.has_motion_feedback=true;sample.height=sample.motion_feedback[2];return sample;
}
VehicleSample TableClient::read_feedback() {
  const double started=steady_seconds();
  const auto reply=request(
    "{\"cmd\":\"table\",\"command\":\"get\",\"reads\":[{\"address\":\"100\",\"len\":12,\"type\":\"float\",\"cmd\":\"read\"},{\"address\":\"20\",\"len\":12,\"type\":\"float\",\"cmd\":\"read\"},{\"address\":\"55\",\"len\":1,\"type\":\"uint8\",\"cmd\":\"read\"}]}",
    [](const YAML::Node &v){const auto cmd=text(v,"cmd");return cmd=="table_reads_result" || cmd=="table_read_result" || cmd=="table_get_result";},timeout_);
  const double received=steady_seconds();auto sample=decode_feedback(reply);
  sample.pose_requested=sample.motion_requested=sample.height_requested=sample.contact_requested=started;
  sample.pose_received=sample.motion_received=sample.height_received=sample.contact_received=received;
  return sample;
}
unsigned TableClient::read_u8(const std::string &a) {
  const double v=finite(values(a,1,"uint8")[0],"TABLE uint8");
  if(v<0 || v>255 || std::floor(v)!=v) throw std::runtime_error("invalid TABLE uint8");
  return static_cast<unsigned>(v);
}
unsigned TableClient::read_u16(const std::string &a) {
  const double v=finite(values(a,2,"uint16")[0],"TABLE uint16");
  if(v<0 || v>65535 || std::floor(v)!=v) throw std::runtime_error("invalid TABLE uint16");
  return static_cast<unsigned>(v);
}
void TableClient::write(const std::string &rows) {
  if(!writes_allowed_) throw std::runtime_error("vehicle writes disabled");
  auto reply=request("{\"cmd\":\"table\",\"command\":\"set\",\"writes\":["+rows+"]}",[](const YAML::Node &v) {
    const auto cmd=text(v,"cmd");
    return cmd=="table_write_result" || cmd=="table_writes_result" || cmd=="table_set_result" || text(v,"type")=="table_set_result";
  },timeout_);
  result(reply);
}
void TableClient::write_float(const std::string &a,double v) { write(row(a,4,"float",number(v))); }
void TableClient::write_u8(const std::string &a,unsigned v) { if(v>255) throw std::invalid_argument("uint8 overflow"); write(row(a,1,"uint8",std::to_string(v))); }
void TableClient::write_u16(const std::string &a,unsigned v) { if(v>65535) throw std::invalid_argument("uint16 overflow"); write(row(a,2,"uint16",std::to_string(v))); }
void TableClient::soft_stop() {
  if(!writes_allowed_) throw std::runtime_error("vehicle writes disabled");
  const auto reply=request("{\"cmd\":\"softScram\",\"data\":true}",[](const YAML::Node &v){return text(v,"cmd")=="softScram_result";},timeout_);
  result(reply);
}
void TableClient::cancel_route() {
  if(!writes_allowed_) throw std::runtime_error("vehicle writes disabled");
  const auto reply=request("{\"cmd\":\"clearTask\"}",[](const YAML::Node &v){return text(v,"cmd")=="clearTask_result" || text(v,"cmd")=="clearTaskResult";},timeout_);
  result(reply,false);
}
void TableClient::stage_return(const Pose &start,const Pose &goal,double height,double speed) {
  for(int i=0;i<2;++i) {
    const auto pose=i==0?start:goal;
    std::string rows=row("24c",32,"int32",i==0?"22":"21")+',';
    rows+=row("260",16,"float",number(pose[0])+','+number(pose[1])+','+number(pose[2])+','+number(height))+',';
    rows+=row("257",1,"int8","6")+','+row("256",1,"int8",i==0?"0":"3")+','+row("253",1,"int8","0")+',';
    rows+=row("290",16,"string","\"\"")+','+row("2f0",4,"float",number(speed))+','+row("251",1,"int8",std::to_string(i));
    write(rows);
    // Read the staging registers after each node commit. Do not start an
    // unverified route, and never replay a route write on an uncertain ACK.
    const auto actual=read_floats("260",16);
    if(actual.size()!=4) throw std::runtime_error("TABLE route pose readback length mismatch");
    for(int j=0;j<4;++j) if(std::abs(actual[j]-(j==3?height:pose[j]))>1e-5)
      throw std::runtime_error("TABLE route pose readback mismatch");
    if(std::abs(read_float("2f0")-speed)>1e-5 || read_u8("253")!=0 ||
       read_u8("257")!=6 || read_u8("256")!=static_cast<unsigned>(i==0?0:3) || read_u8("251")!=static_cast<unsigned>(i))
      throw std::runtime_error("TABLE route parameter readback mismatch");
  }
}
YAML::Node TableClient::without_soft_pause(const YAML::Node &status) {
  auto out=YAML::Clone(status);
  for(const char *key:{"issoftpause","isSoftPause"}) if(out[key])out[key]=false;
  for(const char *key:{"errorcode","errcode"}) if(out[key]) {
    auto value=out[key];
    if(value.IsScalar() && !value.Scalar().empty() && value.Scalar().front()=='[')value.reset(YAML::Load(value.Scalar()));
    if(value.IsSequence()) {
      YAML::Node clean(YAML::NodeType::Sequence);
      for(const auto &code:value)if(!code.IsScalar() || code.Scalar()!="10003")clean.push_back(code);
      out[key]=clean;
    } else if(value.IsScalar() && value.Scalar()=="10003")out[key]=YAML::Node(YAML::NodeType::Sequence);
  }
  return out;
}
bool TableClient::soft_pause_active(const YAML::Node &s) {
  if(!s.IsMap() || (!s["issoftpause"] && !s["isSoftPause"]))throw std::runtime_error("missing soft-pause feedback");
  bool active=false;int seen=-1;
  for(const char *key:{"issoftpause","isSoftPause"})if(s[key]) {
    const bool value=flag(s[key],key);
    if(seen>=0 && value!=bool(seen))throw std::runtime_error("conflicting soft-pause feedback");
    seen=value;active=value;
  }
  for(const char *key:{"errorcode","errcode"})if(s[key]) {
    auto value=s[key];
    if(value.IsScalar() && !value.Scalar().empty() && value.Scalar().front()=='[')value.reset(YAML::Load(value.Scalar()));
    if(value.IsSequence()) {for(const auto &code:value)if(code.IsScalar() && code.Scalar()=="10003")active=true;}
    else if(value.IsScalar() && value.Scalar()=="10003")active=true;
  }
  return active;
}
void TableClient::check_status(const YAML::Node &s) {
  if(!s.IsMap() || (!s["emgstop"] && !s["emgStop"])) throw std::runtime_error("missing emergency-stop feedback");
  for(const char *key:{"emgstop","emgStop","wheellock","wheelLock","issoftpause","isSoftPause","collisionwarning","collisionWarning"})
    if(s[key] && flag(s[key],key)) throw std::runtime_error(std::string("vehicle safety interlock: ")+key);
  if(!s["errorcode"] && !s["errcode"]) throw std::runtime_error("missing controller fault feedback");
  if(fault(s["errorcode"]) || fault(s["errcode"])) throw std::runtime_error("controller fault");
  for(const char *key:{"currentFv","currentBv"}) if(s[key] && finite(s[key],key)>=0) throw std::runtime_error("collision protection active");
}
VehicleSample TableClient::decode_status(const YAML::Node &s) {
  VehicleSample sample; sample.status=s;
  const auto pos=s["pos"],speed=s["agvSpeed"];
  sample.map_name=pos["mapname"]?text(pos,"mapname"):text(pos,"mapName");
  if(sample.map_name.empty()) throw std::runtime_error("missing map name");
  sample.linear=finite(speed["x"],"agvSpeed.x"); sample.angular=finite(speed["t"],"agvSpeed.t");
  sample.movement=flag(s["movement"],"movement"); return sample;
}
VehicleSample TableClient::sample(bool safety,double status_timeout,double height_timeout,double deadline) {
  const double before=steady_seconds();
  const double st=status_timeout>0?status_timeout:timeout_,ht=height_timeout>0?height_timeout:timeout_;
  // One snapshot contains getAgvStatus, the 0x100 pose read and the 0x28
  // fork-height read. Reserve a request budget for both TABLE reads.
  const double end=deadline>0?std::min(deadline,before+st+2*timeout_):before+st+2*timeout_;
  auto s=status(false,std::min(st,end-steady_seconds()));
  auto sample=decode_status(s); sample.requested=before; sample.status_requested=before; sample.status_received=steady_seconds(); sample.received=sample.status_received;
  if(safety) check_status(s);
  sample.pose_requested=steady_seconds();
  const auto pose=read_pose();
  sample.pose={pose[0],pose[1],pose[2]};
  sample.pose_received=steady_seconds();
  const double saved=timeout_;
  sample.height_requested=steady_seconds();
  try { set_timeout(std::min(ht,end-steady_seconds())); sample.height=read_float("28"); timeout_=saved; }
  catch(...) { timeout_=saved; throw; }
  sample.height_received=steady_seconds();
  if(sample.height<0) throw std::runtime_error("negative fork height");
  if(sample.height_received>end) throw TransportError("vehicle snapshot deadline elapsed");
  return sample;
}
void TableClient::check_idle(const YAML::Node &c) {
  for(const char *key:{"action_exist","c_action_exist","currentpathsize","nav_model","moveaccess"})
    if(!c[key]) throw std::runtime_error(std::string("missing idle control field: ")+key);
  std::string mode=text(c,"nav_model");
  std::transform(mode.begin(),mode.end(),mode.begin(),[](unsigned char v){return std::toupper(v);});
  if(flag(c["action_exist"],"action_exist") || flag(c["c_action_exist"],"c_action_exist") ||
     finite(c["currentpathsize"],"currentpathsize")!=0 || (mode!="" && mode!="FREE") || !flag(c["moveaccess"],"moveaccess"))
    throw std::runtime_error("navigation busy or motion access unavailable");
  if(c["result"] && !c["result"].IsNull() && text(c,"result")!="-2" && text(c,"result")!="1")
    throw std::runtime_error("navigation retains failed result");
}
std::string drive_payload(double speed,double steering,double rate) {
  return "{\"packet\":{\"cmd\":\"region\",\"region\":\"cmd_vel\",\"index\":1},\"msg\":{\"xvel\":"+number(-speed)+
    ",\"wheelTheta\":"+number(steering)+",\"thetavel\":"+number(rate)+",\"isRemote\":true}}";
}
}
