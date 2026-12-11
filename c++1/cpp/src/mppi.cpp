#include "mppi.hpp"
#include "numeric.hpp"
#include <chrono>
#include <cmath>

namespace mppi_racer {
namespace {
// extent 함수는 이주환 담당
std::size_t extent(int n) {
    if (n<0) throw std::invalid_argument("negative MPPI extent");
    return static_cast<std::size_t>(n);
}
// forward_count 함수는 이주환 담당
int forward_count(double count) {
    if (!std::isfinite(count) || count>std::numeric_limits<int>::max())
        throw std::domain_error("unrepresentable track lookahead");
    return count<1. ? 1 : static_cast<int>(count);
}
// wrapped_index 함수는 이주환 담당
int wrapped_index(long long index,int n) {
    return modulo(static_cast<int>(index%n),n);
}
// monotonic_seconds 함수는 이주환 담당
double monotonic_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
// clip 함수는 이주환 담당
double clip(double v,double lo,double hi) { return std::min(std::max(v,lo),hi); }
}

// wrap_angle 함수는 이주환 담당
double wrap_angle(double a) {
    const double pi=std::acos(-1.);
    return modulo(a+pi,2*pi)-pi;
}
// make_planner 함수는 이주환 담당
std::unique_ptr<PlannerRuntime> make_planner(TrackGeometry& geometry, MPPIParams params,
                                            std::optional<std::uint64_t> seed) {
    return std::make_unique<MPPI>(geometry, params, seed);
}

// apply_speed_profile 함수는 이주환 담당
void MPPI::apply_speed_profile(PreparedSpeedProfile profile) {
    if (profile.owner_ != &track || profile.values_.size() != track.data().s.size())
        throw std::invalid_argument("speed profile must be prepared for this track and applied once");
    profile.owner_->track_.vx.swap(profile.values_);
    idx.reset();
}

void MPPI::swap_speed_profile(PreparedSpeedProfile profile) {
    // 운행 중 모드 전환: 같은 트랙의 속도 열만 바꾸고 투영 힌트(idx)는 지킨다.
    // idx를 지우면 다음 틱이 전역 최근접부터 다시 찾는데, 경로에서 멀리 벗어난 곳에서는 다른 구간을 잡을 수 있다.
    if (profile.owner_ != &track || profile.values_.size() != track.data().s.size())
        throw std::invalid_argument("speed profile must be prepared for this track and applied once");
    profile.owner_->track_.vx.swap(profile.values_);
}

// MPPI 함수는 이주환 담당
MPPI::MPPI(const TrackGeometry& geometry,MPPIParams p,std::optional<std::uint64_t> seed,Clock clock)
    : track(geometry), params(p), u({extent(p.horizon),2}), times(extent(p.horizon)),
      clock_(clock ? std::move(clock) : Clock(monotonic_seconds)), rng_(seed ? *seed : std::random_device{}()) {
    // footprint 옵션은 장주원 담당
    if ((p.footprint<0 || p.footprint>2) ||
        !std::isfinite(p.fp_front) || !std::isfinite(p.fp_rear) ||
        !std::isfinite(p.fp_half_width) || !std::isfinite(p.fp_margin) ||
        p.fp_front<0. || p.fp_rear<0. || p.fp_half_width<0. || p.fp_margin<0. ||
        !(p.fp_front>p.fp_rear))
        throw std::invalid_argument("invalid footprint parameters");
    // wall_lag_tau, wall_lag_hit 옵션은 장주원 담당
    if (!(p.wall_lag_tau>=0.)) throw std::invalid_argument("wall_lag_tau must be >= 0");
    if (p.wall_lag_hit<0 || p.wall_lag_hit>1) throw std::invalid_argument("wall_lag_hit must be 0 or 1");
    // st_cmd_brake, st_cmd_acc, st_cmd_look, st_cmd_steps 옵션은 장주원 담당
    if (!(p.st_cmd_brake>=0.) || !(p.st_cmd_acc>=0.) || p.st_cmd_look<1 || p.st_cmd_steps<0)
        throw std::invalid_argument("st_cmd_brake, st_cmd_acc >= 0, st_cmd_look >= 1, st_cmd_steps >= 0");
    // st_imu 옵션은 이주환 담당
    if (p.st_imu<0 || p.st_imu>1 || p.st_imu_acc_steps<0) throw std::invalid_argument("st_imu must be 0 or 1, st_imu_acc_steps >= 0");
    if (!(p.exploration_fraction>=0 && p.exploration_fraction<=1))
        throw std::invalid_argument("exploration_fraction must be in [0, 1]");
    // grp_extent_only, grp_extent_mem 옵션은 장주원 담당
    if (!(p.grp_extent_only>=0.))
        throw std::invalid_argument("grp_extent_only must be >= 0");
    if (p.grp_extent_mem<0)
        throw std::invalid_argument("grp_extent_mem must be >= 0");
    // under_slope, under_look 옵션은 장주원 담당
    if (!(p.under_slope>=0.) || !(p.under_look>0.))
        throw std::invalid_argument("under_slope must be >= 0 and under_look > 0");
    // grp_sliver_mppi 옵션은 장주원 담당
    if (!(p.grp_sliver_mppi>=0.))
        throw std::invalid_argument("grp_sliver_mppi must be >= 0");
    if (p.margin_squeeze && !(0. < p.squeeze_floor_d && p.squeeze_floor_d <= p.obs_margin_d))
        throw std::invalid_argument("margin_squeeze requires 0 < squeeze_floor_d <= obs_margin_d");
    for (std::size_t t=0;t<times.size();++t) times[t]=(t+1)*p.dt;
}
// interpolate_noise 함수는 이주환 담당
Noise MPPI::interpolate_noise(Noise knots,std::size_t tmax,double ss,double sa) {
    const auto [kmax,n,c]=knots.shape();
    if (!kmax || !n || c!=2) throw std::invalid_argument("invalid noise knots");
    Noise out({kmax,tmax,2});
    for (std::size_t k=0;k<kmax;++k) {
        for (std::size_t j=0;j<n;++j) {
            knots.at({k,j,0})*=ss;
            knots.at({k,j,1})*=sa;
        }
        for (std::size_t t=0;t<tmax;++t) {
            const double pos=tmax<=1 ? 0. : (t+1==tmax ? double(n-1) : t*(double(n-1)/(tmax-1)));
            const auto lo=n==1 ? 0 : std::min(std::size_t(pos),n-2);
            const auto hi=n==1 ? 0 : lo+1;
            const double frac=n==1 ? 1. : pos-lo;
            for (std::size_t channel=0;channel<2;++channel)
                out.at({k,t,channel})=k==0 ? 0. : knots.at({k,lo,channel})*(1.-frac)+knots.at({k,hi,channel})*frac;
        }
    }
    return out;
}
// sample_noise 함수는 이주환 담당
Noise MPPI::sample_noise(double scale,std::optional<double> ss,std::optional<double> sa) {
    const auto kmax=extent(params.samples), t=extent(params.horizon);
    if (noise_source) {
        auto result=noise_source({kmax,t,scale,ss,sa});
        if (result.shape()!=Noise::Shape{kmax,t,2}) throw std::invalid_argument("wrong replay noise shape");
        return result;
    }
    Noise knots({kmax,extent(params.noise_knots),2});
    for (std::size_t k=0;k<kmax;++k)
        for (std::size_t j=0;j<knots.shape()[1];++j)
            for (std::size_t c=0;c<2;++c) knots.at({k,j,c})=normal_(rng_);
    return interpolate_noise(std::move(knots),t,ss.value_or(params.sigma_steer)*scale,sa.value_or(params.sigma_accel));
}

// pp_steering_plan 함수는 이주환 담당
Array MPPI::pp_steering_plan(State state,double steer,int idx0,double offset,
                             const std::function<double(double)>& dref) const {
    const auto& tr=track.data();
    const auto& p=params;
    Array result(extent(p.horizon));
    const double ld=std::max(p.pp_ld_min,p.pp_ld_gain*state.v);
    const int ahead=forward_count(nearest_even(ld/tr.spacing));
    ModelBatch control({1,1,2});  // zero acceleration, fixed speed throughout the PP rollout
    int hint=idx0;
    for (double& cmd:result) {
        const int li=wrapped_index(static_cast<long long>(hint)+ahead,tr.n);
        double tx=tr.x[li],ty=tr.y[li];
        if (dref || offset!=0.) {
            const double requested=dref ? dref(wrapped_index(static_cast<long long>(li)-idx0,tr.n)*tr.spacing) : offset;
            const double off=clip(requested,-(tr.d_right[li]-p.half_width-.15),tr.d_left[li]-p.half_width-.15);
            tx-=tr.sin_psi[li]*off;
            ty+=tr.cos_psi[li]*off;
        }
        const double alpha=wrap_angle(std::atan2(ty-state.y,tx-state.x)-state.yaw);
        cmd=clip(std::atan2(2.*p.wheelbase*std::sin(alpha),ld),-p.steer_max,p.steer_max);
        control.at({0,0,0})=cmd;
        auto predicted=rollout_with_steering_lag(state,steer,control,p.dt,p.wheelbase,
                                                  p.v_max,p.steer_max,p.steer_rate_max);
        state.x=predicted.traj.at({0,1,0});
        state.y=predicted.traj.at({0,1,1});
        state.yaw=predicted.traj.at({0,1,2});
        steer=predicted.steer.at({0,0});
        hint=track.project(state.x,state.y,hint).idx;
    }
    return result;
}
// speed_profile 함수는 이주환 담당
double MPPI::speed_profile(int index) const {
    const auto& tr=track.data();
    const int n=forward_count(std::trunc(params.profile_dist/tr.spacing));
    double best=std::numeric_limits<double>::infinity();
    for (long long i=0;i<=n;++i) {
        const int idx=wrapped_index(index+i,tr.n);
        const double lat=std::sqrt(params.profile_a_lat/std::max(std::abs(tr.kappa[idx]),1e-3));
        if (std::isnan(lat)) return lat;
        const double lim=std::min(tr.vx[idx],lat);
        const double candidate=std::sqrt(lim*lim+2.*params.profile_a_dec*(i*tr.spacing));
        if (std::isnan(candidate)) return candidate;
        best=std::min(best,candidate);
    }
    return best;
}
// frenet 함수는 이주환 담당
Frenet MPPI::frenet(const ModelBatch& traj,int idx0) const {
    const auto [kmax,t1,c]=traj.shape();
    if (t1==0 || c!=4) throw std::invalid_argument("expected [K,T+1,4]");
    Frenet out{DenseArray<int,2>({kmax,t1-1}),costs::Field(costs::Shape{kmax,t1-1}),costs::Field(costs::Shape{kmax,t1-1})};
    for (std::size_t k=0;k<kmax;++k) {
        int hint=idx0;
        for (std::size_t t=0;t<t1-1;++t) {
            auto pos=track.project(traj.at({k,t+1,0}),traj.at({k,t+1,1}),hint);
            hint=pos.idx;
            out.idx.at({k,t})=hint;
            out.s.values[k*(t1-1)+t]=pos.s;
            out.d.values[k*(t1-1)+t]=pos.d;
        }
    }
    return out;
}
// command_accel 함수는 이주환 담당
ModelBatch MPPI::command_accel(const ModelBatch& controls) const {
    const auto& p=params;
    ModelBatch out=controls;
    const auto [kmax,t1,c]=controls.shape();
    if (t1==0 || c!=2) return out;
    const std::size_t look=std::size_t(p.st_cmd_look), n=std::min(t1,std::size_t(p.st_cmd_steps));
    for (std::size_t k=0;k<kmax;++k)
        for (std::size_t t=0;t<n;++t) {
            double change=0.;   // the speed the command adds: the plan's speed look steps ahead minus now
            for (std::size_t j=t;j<t+look;++j) change+=controls.at({k,std::min(j,t1-1),1});
            change*=p.dt;
            if (change<0.) out.at({k,t,1})=p.st_cmd_brake*change;
            else if (p.st_cmd_acc>0.) out.at({k,t,1})=p.st_cmd_acc*change;
        }
    return out;
}
// imu 함수는 이주환 담당
void MPPI::imu(double yaw_rate,double accel) {
    if (!std::isfinite(yaw_rate) || !std::isfinite(accel)) return;
    imu_r_sum_+=yaw_rate; imu_a_sum_+=accel; ++imu_n_; imu_t_=clock_();
}
// rollout 함수는 이주환 담당
ModelRollout MPPI::rollout(State state,double steer,const ModelBatch& controls,bool cmd_model) const {
    const auto& p=params;
    // st_cmd_brake 옵션은 장주원 담당, st_imu 옵션은 이주환 담당
    const bool cmd=p.st_cmd_brake>0. && p.st_cmd_steps>0, meas=imu_ok_ && p.st_imu_acc_steps>0;
    if (cmd_model && !obs_mode && p.model_st_substeps>0 && (cmd || meas)) {
        ModelBatch eff=cmd ? command_accel(controls) : controls;
        // st_imu_acc_steps 옵션은 이주환 담당
        if (meas) {   // st_imu_acc_steps: the braking (or speeding up) measured now goes on for these steps
            const auto [kmax,t1,c]=eff.shape();
            for (std::size_t k=0;k<kmax;++k)
                for (std::size_t t=0;t<std::min(t1,std::size_t(p.st_imu_acc_steps));++t) eff.at({k,t,1})=imu_a_;
        }
        return rollout(state,steer,eff,false);
    }
    // st_init_obs 옵션은 장주원 담당
    if (!obs_mode && p.model_st_substeps>0)
        return st_init_ ? rollout_st_fast(state,steer,controls,p.dt,p.v_max,p.steer_max,p.steer_rate_max,p.model_st_substeps,
                                          STParams{},st_init_->first,st_init_->second)
                        : rollout_st_fast(state,steer,controls,p.dt,p.v_max,p.steer_max,p.steer_rate_max,p.model_st_substeps);
    return rollout_with_steering_lag(state,steer,controls,p.dt,p.wheelbase,p.v_max,p.steer_max,
                                     p.steer_rate_max,obs_mode ? p.obs_yaw_understeer : p.yaw_understeer);
}

// update_side_memory 함수는 이주환 담당
void MPPI::update_side_memory(const std::vector<Obstacle>& obs) {
    const double now=clock_(), car_s=idx.value()*track.data().spacing;
    auto room=costs::side_room(obs,track.data(),params.bounds_margin);
    std::vector<bool> used(side_memory.size());
    std::vector<SideRecord> next;
    for (std::size_t k=0;k<obs.size();++k) {
        const auto& o=obs[k];
        double sign=room.left[k]>=room.right[k] ? 1. : -1.;
        for (std::size_t j=0;j<side_memory.size();++j) {
            const auto& old=side_memory[j].obs;
            if (!used[j] && std::abs(track.s_diff(.5*(old.s_start+old.s_end),.5*(o.s_start+o.s_end)))<.6
                && std::abs(.5*(old.d_lo+old.d_hi)-.5*(o.d_lo+o.d_hi))<.6) {
                used[j]=true;
                sign=side_memory[j].sign;
                if ((room.left[k]-room.right[k])*(-sign)>params.side_hyst) sign=-sign;
                break;
            }
        }
        next.push_back({o,sign,now});
    }
    for (std::size_t j=0;j<side_memory.size();++j) {
        const auto& record=side_memory[j];
        const bool passed=track.s_diff(car_s,record.obs.s_end)>2.;
        if (!used[j] && now-record.time<=params.side_keep_ttl && !passed) next.push_back(record);
    }
    side_memory=std::move(next);
}
}  // namespace mppi_racer
