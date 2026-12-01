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
using namespace mppi_racer;
namespace {
double clock_now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class Racer final:public rclcpp::Node {
 std::unique_ptr<b::ControlCore> core_;
 rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_;
 std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
 rclcpp::TimerBase::SharedPtr timer_;
 std::ofstream log_,profile_;
public:
 Racer():Node("mppi_racer_cpp") {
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
 core_=std::make_unique<b::ControlCore>(p,c);
 drive_=create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive",10);
 subscriptions_.push_back(create_subscription<f110_msgs::msg::WpntArray>("/global_waypoints_scaled",10,[this](f110_msgs::msg::WpntArray::ConstSharedPtr msg){
 Array x,y,v,l,r;for(auto w:msg->wpnts){x.push_back(w.x_m);y.push_back(w.y_m);v.push_back(w.vx_mps);l.push_back(w.d_left);r.push_back(w.d_right);}
 if(!core_->waypoints(x,y,v,l,r))RCLCPP_WARN(get_logger(),"Waypoint rejected; fault=%d",core_->faulted());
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
 if(log_)log_<<begin<<','<<cmd->steer<<','<<cmd->speed<<','<<cmd->stop<<','<<ms<<'\n';
 if(profile_)profile_<<begin<<','<<ms<<'\n';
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
