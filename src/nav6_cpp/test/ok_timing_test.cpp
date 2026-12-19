#include "nav6_cpp/ok_timing.hpp"
#include <cmath>
#include <stdexcept>
using namespace nav6_cpp;
static void require(bool v){if(!v)throw std::runtime_error("ok timing assertion failed");}
int main(){
  OkTiming t;require(!t.tick(10));require(!t.published(10));
  t.begin(100);require(!t.tick(100.999));auto v=t.tick(101);require(v && v->elapsed_s==1);
  require(!t.tick(101.1));v=t.tick(104.8);require(v && std::abs(v->elapsed_s-4.8)<1e-9);require(!t.tick(104.9));
  t.publish_failed();v=t.published(110);require(v && v->sent==1 && v->failed==1 && v->elapsed_s==10);
  v=t.published(120);require(v && v->sent==2 && v->elapsed_s==20); // multi-cycle cumulative
  v=t.finish(120.01);require(v && v->sent==2);require(!t.tick(122));require(!t.finish(122));
  t.begin(200);v=t.finish(202);require(v && v->sent==0 && v->failed==0 && v->elapsed_s==2); // canceled/failed before publication
  t.begin(300);t.publish_failed();v=t.finish(301);require(v && v->sent==0 && v->failed==1);
  t.begin(400);v=t.published(401);require(v && v->elapsed_s==1 && v->sent==1 && v->failed==0); // independent next invocation
}
