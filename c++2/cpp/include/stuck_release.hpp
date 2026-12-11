#pragma once
#include "mppi_racer/types.hpp"
#include <functional>
#include <map>
#include <optional>
#include <string>
namespace mppi_racer::b {
struct EscapeConfig {
 double hold_s=2,stationary_s_max=.05,v_max=.1,accel_min=1,ttc_min=.08,
 ahead_min=.4,corridor_min=.4,wall_min=.03,pred_gap_min=.35,speed=.3,speed_min=.1,predict_s=.1;
};
struct ProbeProjection {int index;double s,d;};
using Projector=std::function<ProbeProjection(double,double,int)>;
struct EscapeDetails {
 std::string reason;
 std::map<std::string,double> values;
 std::map<std::string,bool> flags;
};
struct EscapeState {
 std::optional<double> hold_start,hold_pos_s,last_t,last_speed;
 bool active=false;
 EscapeDetails last_details;
};
class ShieldStuckRelease {
 EscapeConfig c_;
 double hw_,hl_,margin_,wheelbase_,shield_speed_,ttc_floor_;
 EscapeState state_;
 bool diagnostics_=false;
 void reason(const char* r) { if(diagnostics_) state_.last_details.reason=r; }
 std::pair<bool,EscapeDetails> safe(const State&,double,double,double,
 const std::vector<Obstacle>&,const Track&,const Projector&,double) const;
public:
 ShieldStuckRelease(EscapeConfig,double half_width,double half_length,double bounds_margin,
                    double wheelbase,double shield_speed,double ttc_floor);
 void reset();
 void diagnostics(bool enabled) { diagnostics_=enabled; }
 const std::string& last_reason() const { return state_.last_details.reason; }
 void not_shield() { if(diagnostics_) { state_.last_details=EscapeDetails{}; reason("not_shield"); } }
 // ShieldStuckRelease::observe 함수는 주성호 담당
 void observe(double speed) {state_.last_speed=speed;}
 // ShieldStuckRelease::state 함수는 주성호 담당
 const EscapeState& state() const {return state_;}
 std::optional<double> consider(double now,const State&,double car_s,double car_d,double steer,
 bool shield,double accel,double min_ttc,const std::vector<Obstacle>&,
 const Track&,const Projector&,bool forced_stop=false);
};
}
