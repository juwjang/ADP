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
#include <iomanip>
#include <limits>
#include <sstream>
using namespace mppi_racer;
namespace {
double clock_now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class Racer final:public rclcpp::Node {
 std::unique_ptr<b::ControlCore> core_;
 rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_;
 std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
 rclcpp::TimerBase::SharedPtr timer_;
 std::ofstream log_,profile_,obs_log_;
 double previous_log_ms_=std::numeric_limits<double>::quiet_NaN();
 bool visibility_logged_=false;
public:
 Racer():Node("mppi_racer_cpp") {
 MPPIParams p;
#include "mppi_parameters.inc"
 b::NodeConfig c;
#define PARAM(x) c.x=declare_parameter(#x,c.x)
 PARAM(grp_merge);PARAM(grp_ramp_k);PARAM(grp_pair_w);PARAM(grp_lock_override);
 PARAM(control_rate);PARAM(k_accel);PARAM(k_brake);PARAM(state_timeout);PARAM(seed);
 PARAM(delay_comp_s);PARAM(steer_lpf_alpha);PARAM(speed_lookahead_steps);PARAM(speed_lookahead_vmin);
 PARAM(start_cap_s);PARAM(start_speed_cap);PARAM(unstick_s);PARAM(unstick_hold_s);PARAM(unstick_speed);
 PARAM(shield_stop_dist);PARAM(shield_fix);PARAM(raw_confirm_frames);PARAM(raw_min_size);
 PARAM(cd_a_dec);PARAM(cd_margin);PARAM(cd_vmin);PARAM(cd_lat);PARAM(vis_cap_scale);
 PARAM(vis_cap_auto);PARAM(vis_cap_a_lat);PARAM(vis_cap_swerve);PARAM(vis_cap_a_dec);
 PARAM(vis_cap_vmin);PARAM(vis_cap_max_dist);PARAM(vis_cap_k_step);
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
 auto obs_log=declare_parameter<std::string>("obs_log_path","");
 c.diagnostics=!log.empty();
 if(!log.empty()){log_.open(log);if(!log_)throw std::runtime_error("cannot open log");log_<<"t,steer,speed,stop,callback_ms,wall,x,y,yaw,v,s,d,accel,min_ttc,shield,mppi_speed,n_obs,forced_stop,release_active,release_reason,plan_v0,plan_vmin,prev_log_ms,vis_cap,g_n,g_cost,g_sides,g_knots\n";}
 if(!obs_log.empty()){obs_log_.open(obs_log);if(!obs_log_)throw std::runtime_error("cannot open obstacle log");obs_log_<<"t,wall,n,s_start,s_end,d_lo,d_hi,vs,vd,...\n";}
 if(!profile.empty()){profile_.open(profile);if(!profile_)throw std::runtime_error("cannot open profile");profile_<<"t,callback_ms\n";}
 core_=std::make_unique<b::ControlCore>(p,c);
 drive_=create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive",10);
 subscriptions_.push_back(create_subscription<f110_msgs::msg::WpntArray>("/global_waypoints_scaled",10,[this](f110_msgs::msg::WpntArray::ConstSharedPtr msg){
 Array x,y,v,l,r;for(auto w:msg->wpnts){x.push_back(w.x_m);y.push_back(w.y_m);v.push_back(w.vx_mps);l.push_back(w.d_left);r.push_back(w.d_right);}
 if(!core_->waypoints(x,y,v,l,r))RCLCPP_WARN(get_logger(),"Waypoint rejected; fault=%d",core_->faulted());
 if(!visibility_logged_ && core_->visibility_stats()) {
 const auto& s=*core_->visibility_stats();
 RCLCPP_INFO(get_logger(),"Automatic visibility cap: n=%zu min=%.3f m/s at s=%.3f m below_vmax=%.1f%%",s.count,s.min_cap,s.min_s,100.0*s.below_vmax_ratio);
 visibility_logged_=true;
 }
 }));
 subscriptions_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>("/car_state/pose",10,[this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){
 auto q=m->pose.orientation;double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
 core_->pose(m->pose.position.x,m->pose.position.y,yaw,clock_now());
 }));
 subscriptions_.push_back(create_subscription<nav_msgs::msg::Odometry>("/car_state/odom",10,[this](nav_msgs::msg::Odometry::ConstSharedPtr m){core_->odometry(m->twist.twist.linear.x);}));
 subscriptions_.push_back(create_subscription<f110_msgs::msg::ObstacleArray>("/perception/obstacles",10,[this](f110_msgs::msg::ObstacleArray::ConstSharedPtr m){
 std::vector<Obstacle> obs;for(auto o:m->obstacles)obs.push_back({o.s_start,o.s_end,o.d_right,o.d_left,o.is_static?0:o.vs,o.is_static?0:o.vd});core_->tracked(std::move(obs));
 }));
 if(c.raw_obstacles)subscriptions_.push_back(create_subscription<f110_msgs::msg::ObstacleArray>("/perception/detection/raw_obstacles",10,[this](f110_msgs::msg::ObstacleArray::ConstSharedPtr m){
 std::vector<std::array<double,4>> det;for(auto o:m->obstacles)det.push_back({o.s_start,o.s_end,o.d_right,o.d_left});core_->raw(clock_now(),det);
 }));
 timer_=create_wall_timer(std::chrono::duration<double>(1/c.control_rate),[this](){
 double begin=clock_now();auto cmd=core_->control(begin);if(!cmd)return;
 ackermann_msgs::msg::AckermannDriveStamped m;m.header.stamp=now();m.header.frame_id="base_link";
 m.drive.steering_angle=cmd->steer;m.drive.speed=cmd->speed;drive_->publish(m);
 core_->published(m.drive.steering_angle,m.drive.speed,clock_now());
 double ms=(clock_now()-begin)*1000;
 if(log_.is_open() || obs_log_.is_open()) {
 const double stamp=m.header.stamp.sec + m.header.stamp.nanosec*1e-9;
 const double wall=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
 const auto& obs=core_->diagnostic_obstacles();
 if(log_.is_open()){const auto& d=core_->diagnostics();auto sd=core_->diagnostic_frenet();const auto* rel=core_->diagnostic_release();
 log_<<std::fixed<<std::setprecision(4)<<stamp<<','<<std::setprecision(8)<<m.drive.steering_angle<<','<<m.drive.speed<<','<<cmd->stop<<','<<ms<<','<<std::setprecision(6)<<wall<<','<<std::setprecision(8)<<d.x<<','<<d.y<<','<<d.yaw<<','<<d.v<<',';
 if(sd)log_<<sd->first<<','<<sd->second;else log_<<",";
 log_<<','<<d.accel<<','<<d.min_ttc<<',';if(d.shield>=0)log_<<d.shield;
 log_<<','<<d.mppi_speed<<','<<obs.size()<<',';if(d.forced_stop>=0)log_<<d.forced_stop;
 log_<<',';if(rel)log_<<rel->state().active;log_<<',';if(rel && d.shield>=0)log_<<rel->last_reason();
 log_<<','<<d.plan_v0<<','<<d.plan_vmin<<','<<previous_log_ms_<<','<<d.vis_cap<<',';
 {const auto* g=core_->group();const auto* lp=g?&g->last_plan():nullptr;
 if(lp&&lp->has_value()){const auto& q=**lp;log_<<q.n<<','<<q.cost<<',';for(std::size_t i=0;i<q.sides.size();++i)log_<<(i?":":"")<<q.sides[i];log_<<',';
 for(std::size_t i=0;i<q.knots_s.size()&&i<q.knots_d.size();++i)log_<<(i?";":"")<<std::setprecision(3)<<q.knots_s[i]<<'/'<<q.knots_d[i];}
 else log_<<",,,";}
 log_<<'\n';}
 if(obs_log_.is_open()){obs_log_<<std::fixed<<std::setprecision(4)<<stamp<<','<<std::setprecision(6)<<wall<<','<<obs.size()<<std::setprecision(8);for(const auto& o:obs)obs_log_<<','<<o.s_start<<','<<o.s_end<<','<<o.d_lo<<','<<o.d_hi<<','<<o.vs<<','<<o.vd;obs_log_<<'\n';}
 }
 if(profile_.is_open())profile_<<begin<<','<<ms<<'\n';
 if(log_.is_open() || obs_log_.is_open())previous_log_ms_=(clock_now()-begin)*1000-ms;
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
