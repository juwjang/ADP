#include "control_core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <f110_msgs/msg/wpnt_array.hpp>
#include <f110_msgs/msg/obstacle_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <chrono>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <array>
#ifdef ADP_ACCEPTANCE_FAULT
#include "group_evaluator.hpp"
namespace mppi_racer::b {struct ControlCoreTestAccess {
 static void inject(ControlCore& c,PlannerRuntime::GroupEvaluator fn){c.planner_->bind_group_planner(*c.group_,std::move(fn));}
 static double target(ControlCore& c){return c.steering_.target_angle();}
};}
#endif
using namespace mppi_racer;
namespace {
std::int64_t clock_ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
double clock_now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class Racer final:public rclcpp::Node {
 std::unique_ptr<b::ControlCore> core_;
 rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
 rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_;
 std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
 rclcpp::TimerBase::SharedPtr timer_;
 std::ofstream log_,profile_,timing_,detail_;
 std::string pending_timing_;std::int64_t pending_end_=0;
 void flush_timing(){if(!pending_timing_.empty()){timing_<<pending_timing_<<','<<pending_end_<<'\n';pending_timing_.clear();}}
 rclcpp::TimerBase::SharedPtr report_timer_;
 std::vector<double> stats_;bool report_enabled_=false;double report_speed_=0,report_ttc_=INFINITY;std::size_t report_shield_=0,report_obs_=0;
#ifdef ADP_ACCEPTANCE_FAULT
 bool injected_=false;int fault_calls_=0,fault_hits_=0;
#endif
 struct Input {std::uint64_t seq=0;std::int64_t received=0,ready=0;};
 std::array<Input,5> inputs_{};std::uint64_t callback_id_=0;
 void received(int i){if(timing_){++inputs_[i].seq;inputs_[i].received=clock_ns();}}
 void ready(int i){if(timing_)inputs_[i].ready=clock_ns();}
public:
 ~Racer(){flush_timing();}
 Racer():Node("mppi_racer_cpp") {
 #ifdef ADP_ACCEPTANCE_FAULT
 declare_parameter<bool>("test_reset",false);declare_parameter<bool>("test_reset_result",false);
 declare_parameter<int>("test_fault_stage",1);declare_parameter<int>("test_fault_after",20);
 declare_parameter<int>("test_fault_calls",0);declare_parameter<int>("test_fault_hits",0);
 declare_parameter<double>("test_observer_target",0.);
#endif
 MPPIParams p;
#include "mppi_parameters.inc"
 b::NodeConfig c;
#define PARAM(x) c.x=declare_parameter(#x,c.x)
 PARAM(grp_merge);PARAM(grp_ramp_k);PARAM(grp_pair_w);
 PARAM(control_rate);PARAM(k_accel);PARAM(k_brake);PARAM(state_timeout);PARAM(seed);
 PARAM(delay_comp_s);PARAM(steer_lpf_alpha);PARAM(speed_lookahead_steps);PARAM(speed_lookahead_vmin);
 PARAM(start_cap_s);PARAM(start_speed_cap);PARAM(unstick_s);PARAM(unstick_hold_s);PARAM(unstick_speed);
 PARAM(shield_stop_dist);PARAM(shield_fix);PARAM(raw_confirm_frames);PARAM(raw_min_size);
 PARAM(cd_a_dec);PARAM(cd_margin);PARAM(cd_vmin);PARAM(cd_lat);PARAM(vis_cap_scale);
 c.raw_obstacles=declare_parameter<int>("raw_obstacles",0)!=0;
 c.cond_decel=declare_parameter<int>("cond_decel",0)!=0;
 c.shield_stuck_escape=declare_parameter<int>("shield_stuck_escape",0)!=0;
#define ESC(x) c.escape.x=declare_parameter("escape_" #x,c.escape.x)
 ESC(hold_s);ESC(stationary_s_max);ESC(v_max);ESC(accel_min);ESC(ttc_min);ESC(ahead_min);
 ESC(corridor_min);ESC(wall_min);ESC(pred_gap_min);ESC(speed);ESC(speed_min);ESC(predict_s);
 auto vis=declare_parameter<std::string>("vis_cap_file","");
 if(!vis.empty()) {
 std::ifstream file(vis);if(!file)throw std::runtime_error("cannot open visibility file");
 std::string line;while(std::getline(file,line)){if(line.empty()||line[0]=='#')continue;std::replace(line.begin(),line.end(),',',' ');std::istringstream in(line);double s,v;if(!(in>>s>>v)||!std::isfinite(s)||!std::isfinite(v))throw std::runtime_error("invalid visibility row");c.vis_s.push_back(s);c.vis_v.push_back(v);}
 if(c.vis_s.empty())throw std::runtime_error("empty visibility file");
 }
 auto log=declare_parameter<std::string>("log_path",""),profile=declare_parameter<std::string>("profile_path","");
 if(!log.empty()){log_.open(log);if(!log_)throw std::runtime_error("cannot open log");log_<<"t,steer,speed,stop,callback_ms\n";}
 if(!profile.empty()){profile_.open(profile);if(!profile_)throw std::runtime_error("cannot open profile");profile_<<"t,callback_ms\n";}
 auto timing=declare_parameter<std::string>("timing_path","");
 if(!timing.empty()) {
 timing_.open(timing);if(!timing_)throw std::runtime_error("cannot open timing file");
 timing_<<"callback_id,cb_start_ns,step_begin_ns,step_end_ns,post_end_ns,drive_publish_ns,publish_return_ns,pre_timing_write_ns,published,status";
 for(auto name:{"waypoint","pose","odom","tracked","raw"})timing_<<','<<name<<"_seq,"<<name<<"_ingress_ns,"<<name<<"_ready_ns,"<<name<<"_age_ns";
 for(auto name:{"prepare","sample","rollout","cost","update","final","total"})timing_<<','<<name<<"_ms";
 timing_<<",cb_end_ns\n";timing_<<std::setprecision(17);
 }
 auto detail=declare_parameter<std::string>("detail_log_path","");
 if(!detail.empty()){detail_.open(detail);if(!detail_)throw std::runtime_error("cannot open detail log");detail_<<"t,x,y,yaw,v,s,d,steer,accel,speed_cmd,step_ms,min_ttc,shield,n_obs\n";detail_<<std::setprecision(17);}
 report_enabled_=declare_parameter<bool>("report_enabled",false);
 if(report_enabled_)report_timer_=create_wall_timer(std::chrono::seconds(2),[this](){
 if(stats_.empty())return;auto sorted=stats_;std::sort(sorted.begin(),sorted.end());double sum=0;std::size_t over=0;for(double t:stats_){sum+=t;over+=t>25.;}
 auto percentile=[&](double p){return sorted[std::max<std::size_t>(1,std::ceil(p*sorted.size()))-1];};
 RCLCPP_INFO(get_logger(),"control n=%zu mean=%.3f p50=%.3f p95=%.3f p99=%.3f max=%.3f over25=%zu speed=%.3f min_ttc=%.3f shield=%zu obs=%zu",stats_.size(),sum/stats_.size(),percentile(.5),percentile(.95),percentile(.99),sorted.back(),over,report_speed_,report_ttc_,report_shield_,report_obs_);
 stats_.clear();report_ttc_=INFINITY;report_shield_=0;
 });
 core_=std::make_unique<b::ControlCore>(p,c);
 drive_=create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive",10);
 subscriptions_.push_back(create_subscription<f110_msgs::msg::WpntArray>("/global_waypoints_scaled",10,[this](f110_msgs::msg::WpntArray::ConstSharedPtr msg){
 received(0);Array x,y,v,l,r;for(auto w:msg->wpnts){x.push_back(w.x_m);y.push_back(w.y_m);v.push_back(w.vx_mps);l.push_back(w.d_left);r.push_back(w.d_right);}
 if(!core_->waypoints(x,y,v,l,r))RCLCPP_WARN(get_logger(),"Waypoint rejected; fault=%d",core_->faulted());ready(0);
#ifdef ADP_ACCEPTANCE_FAULT
 if(core_->group() && !injected_) {
 injected_=true;
 b::ControlCoreTestAccess::inject(*core_,[this](const GroupPlan& plan,const costs::Field& query){
 ++fault_calls_;auto out=b::evaluate(plan,query);auto stage=get_parameter("test_fault_stage").as_int();
 bool hit=stage==0?query.shape.empty():query.shape.size()==2&&(stage==1?query.shape[0]>1:query.shape[0]==1);
 if(hit && fault_calls_>=get_parameter("test_fault_after").as_int()){++fault_hits_;if(out.shape.empty())out.values.clear();else ++out.shape.back();}
 return out;
 });
 }
#endif
 }));
 subscriptions_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>("/car_state/pose",10,[this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){
 received(1);auto q=m->pose.orientation;double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
 core_->pose(m->pose.position.x,m->pose.position.y,yaw,clock_now());ready(1);
 }));
 subscriptions_.push_back(create_subscription<nav_msgs::msg::Odometry>("/car_state/odom",10,[this](nav_msgs::msg::Odometry::ConstSharedPtr m){received(2);core_->odometry(m->twist.twist.linear.x,clock_now());ready(2);}));
 subscriptions_.push_back(create_subscription<f110_msgs::msg::ObstacleArray>("/perception/obstacles",10,[this](f110_msgs::msg::ObstacleArray::ConstSharedPtr m){
 received(3);std::vector<Obstacle> obs;for(auto o:m->obstacles)obs.push_back({o.s_start,o.s_end,o.d_right,o.d_left,o.is_static?0:o.vs,o.is_static?0:o.vd});core_->tracked(std::move(obs),clock_now());ready(3);
 }));
 if(c.raw_obstacles)subscriptions_.push_back(create_subscription<f110_msgs::msg::ObstacleArray>("/perception/detection/raw_obstacles",10,[this](f110_msgs::msg::ObstacleArray::ConstSharedPtr m){
 received(4);std::vector<std::array<double,4>> det;for(auto o:m->obstacles)det.push_back({o.s_start,o.s_end,o.d_right,o.d_left});core_->raw(clock_now(),det);ready(4);
 }));
 timer_=create_wall_timer(std::chrono::duration<double>(1/c.control_rate),[this](){
 const auto start=timing_?clock_ns():0;const auto id=timing_?++callback_id_:0;flush_timing();
 b::ControlTrace trace;double begin=clock_now();std::optional<b::Drive> cmd;
#ifdef ADP_ACCEPTANCE_FAULT
 if(get_parameter("test_reset").as_bool()) {
 bool reset=core_->reset_explicit(begin);set_parameters({rclcpp::Parameter("test_reset",false),rclcpp::Parameter("test_reset_result",reset)});
 cmd=b::Drive{0,0,true};trace.status="reset";
 }else
#endif
 cmd=core_->control(begin,(timing_||detail_||report_enabled_)?&trace:nullptr);
 auto record=[&](std::int64_t publish,std::int64_t returned) {
 if(!timing_)return;
 const auto end=clock_ns();std::ostringstream row;row<<std::setprecision(17);
 row<<id<<','<<start<<','<<trace.step_begin_ns<<','<<trace.step_end_ns<<','<<trace.post_end_ns<<','<<publish<<','<<returned<<','<<end<<','<<bool(cmd)<<','<<trace.status;
 for(const auto& input:inputs_)row<<','<<input.seq<<','<<input.received<<','<<input.ready<<','<<(input.seq?start-input.received:-1);
 for(auto key:{"prepare_ms","sample_ms","rollout_ms","cost_ms","update_ms","final_ms","total_ms"}) {
 auto it=trace.profile.find(key);row<<',';if(it!=trace.profile.end())row<<it->second;
 }
 pending_timing_=row.str();pending_end_=clock_ns();
 };
 if(!cmd){record(0,0);return;}
 ackermann_msgs::msg::AckermannDriveStamped m;m.header.stamp=now();m.header.frame_id="base_link";
 m.drive.steering_angle=cmd->steer;m.drive.speed=cmd->speed;const auto publish=timing_?clock_ns():0;drive_->publish(m);const auto returned=timing_?clock_ns():0;
 core_->published(m.drive.steering_angle,m.drive.speed,clock_now());
#ifdef ADP_ACCEPTANCE_FAULT
 set_parameters({rclcpp::Parameter("test_fault_calls",fault_calls_),rclcpp::Parameter("test_fault_hits",fault_hits_),rclcpp::Parameter("test_observer_target",b::ControlCoreTestAccess::target(*core_))});
#endif
 double ms=(clock_now()-begin)*1000;
 if(log_)log_<<begin<<','<<cmd->steer<<','<<cmd->speed<<','<<cmd->stop<<','<<ms<<'\n';
 if(profile_)profile_<<begin<<','<<ms<<'\n';
 if(detail_ && trace.step_end_ns){auto st=trace.state;detail_<<begin<<','<<st.x<<','<<st.y<<','<<st.yaw<<','<<st.v<<','<<trace.s<<','<<trace.d<<','<<cmd->steer<<','<<trace.accel<<','<<cmd->speed<<','<<(trace.step_end_ns-trace.step_begin_ns)/1e6<<','<<trace.min_ttc<<','<<trace.shield<<','<<trace.n_obs<<'\n';}
 if(report_enabled_){stats_.push_back(ms);report_speed_=trace.state.v;report_ttc_=std::min(report_ttc_,trace.min_ttc);report_shield_+=trace.shield;report_obs_=trace.n_obs;}
 record(publish,returned);
 });
 parameter_guard_=add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>& parameters){
 rcl_interfaces::msg::SetParametersResult result;result.successful=true;
 for(const auto& parameter:parameters){
#ifdef ADP_ACCEPTANCE_FAULT
 if(parameter.get_name().rfind("test_",0)==0)continue;
#endif
 result.successful=false;result.reason="Configuration is immutable after startup; restart with validated parameters";break;
 }
 return result;
 });
 }
};
}
int main(int argc,char** argv) {
 rclcpp::init(argc,argv);
 try {auto node=std::make_shared<Racer>();rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);executor.spin();}
 catch(const std::exception& e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
