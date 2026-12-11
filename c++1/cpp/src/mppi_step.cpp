#include "mppi.hpp"
#include "numeric.hpp"
#include "model.hpp"
#include <chrono>
#include <cmath>

namespace mppi_racer {
namespace {
// minimum 함수는 이주환 담당
double minimum(const Array& a) {
    double low=a.at(0);
    for (double v:a) {
        if (std::isnan(v)) return v;
        low=std::min(low,v);
    }
    return low;
}
// fraction_count 함수는 이주환 담당
int fraction_count(int samples,double fraction) {
    const double value=std::trunc(samples*fraction);
    if (!std::isfinite(value)) throw std::domain_error("nonfinite candidate count");
    return static_cast<int>(std::clamp(value,0.,double(std::numeric_limits<int>::max())));
}
}
// bind_group_planner 함수는 이주환 담당
void MPPI::bind_group_planner(GroupPlanner& planner,GroupEvaluator evaluate) {
    if (!evaluate) throw std::invalid_argument("group interpolation callback required");
    group_planner_=&planner;
    group_evaluator_=std::move(evaluate);
    group_started_=false;
    group.reset();
}

// make_candidates 함수는 이주환 담당
ModelBatch MPPI::make_candidates(const State& state,double steer,const Noise& noise,bool has_obstacles) const {
    const auto& p=params;
    ModelBatch cand(noise.shape());
    const auto horizon = u.shape()[0];
    for (int k = 0; k < p.samples; ++k) {
        for (std::size_t t = 0; t < horizon; ++t) {
            for (std::size_t c = 0; c < 2; ++c) {
                const Noise::Shape index{static_cast<std::size_t>(k), t, c};
                cand.at(index) = u.at({t, c}) + noise.at(index);
            }
        }
    }

    // Fresh replaces both channels. PP and offsets below replace only steering.
    const int fresh = std::min(p.samples - 1, fraction_count(p.samples, p.exploration_fraction));
    for (int k = p.samples - fresh; k < p.samples; ++k) {
        for (std::size_t t = 0; t < horizon; ++t) {
            for (std::size_t c = 0; c < 2; ++c) {
                const Noise::Shape index{static_cast<std::size_t>(k), t, c};
                cand.at(index) = noise.at(index);
            }
        }
    }

    auto apply_plan = [&](int begin, int end, const Array& plan) {
        for (int k = begin; k < end; ++k) {
            for (std::size_t t = 0; t < plan.size(); ++t) {
                const Noise::Shape index{static_cast<std::size_t>(k), t, 0};
                cand.at(index) = plan[t] + noise.at(index);
            }
        }
    };
    const int pp=std::min(p.samples-1,fraction_count(p.samples,p.pp_fraction));
    if (pp>0) {
        std::function<double(double)> dref;
        if (group) dref=[&](double s){
            auto result=group->evaluate_checked(costs::Field(s),"PP scalar");
            return result.values.at(0);
        };
        apply_plan(p.samples-pp,p.samples,pp_steering_plan(state,steer,*idx,0.,dref));
    }
    const int offsets=fraction_count(p.samples,p.offset_fraction);
    if (offsets>0 && p.offset_n>0 && (has_obstacles || !p.offset_only_obstacles)) {
        const int per=std::max(1,offsets/p.offset_n);
        for (int i=0;i<p.offset_n;++i) {
            const long long begin=1LL+static_cast<long long>(i)*per;
            if (begin>=p.samples) break;
            double offset=-p.offset_max;
            if (p.offset_n>1) offset=i==p.offset_n-1 ? p.offset_max :
                offset+i*((2.*p.offset_max)/(p.offset_n-1));
            apply_plan(begin,std::min<long long>(begin+per,p.samples),pp_steering_plan(state,steer,*idx,offset));
        }
    }
    for (std::size_t k=0;k<cand.shape()[0];++k)
        for (std::size_t t=0;t<cand.shape()[1];++t) {
            auto& delta=cand.at({k,t,0}); auto& accel=cand.at({k,t,1});
            delta=std::min(std::max(delta,-p.steer_max),p.steer_max);
            accel=std::min(std::max(accel,-p.a_max),p.a_max);
        }
    return cand;
}

// step 함수는 이주환 담당
MPPIResult MPPI::step(const State& s,const std::vector<Obstacle>& obs,bool shift,
                      std::optional<double> steer_now,Profile* profile) {
    return run_step(s,obs,shift,steer_now,profile,nullptr);
}
// step_traced 함수는 이주환 담당
MPPIResult MPPI::step_traced(StepTrace& trace,const State& s,const std::vector<Obstacle>& obs,bool shift,
                             std::optional<double> steer_now,Profile* profile) {
    return run_step(s,obs,shift,steer_now,profile,&trace);
}
// run_step 함수는 이주환 담당
MPPIResult MPPI::run_step(const State& state,const std::vector<Obstacle>& obs,bool shift,
                          std::optional<double> steer_now,Profile* profile,StepTrace* trace) {
    using Timer=std::chrono::steady_clock;
    Timer::time_point start,checkpoint;
    if (profile) { profile->clear(); start=checkpoint=Timer::now(); }
    auto mark=[&](const char* key) {
        if (!profile) return;
        auto now=Timer::now();
        (*profile)[key]=std::chrono::duration<double,std::milli>(now-checkpoint).count();
        checkpoint=now;
    };
    const auto& p=params;
    const int speed_idx=p.speed_step<0 ? p.horizon+1+p.speed_step : p.speed_step;
    if (p.samples<=0 || p.horizon<=0 || speed_idx<0 || speed_idx>p.horizon ||
        u.shape()!=DenseArray<double,2>::Shape{std::size_t(p.horizon),2})
        throw std::invalid_argument("invalid step dimensions or speed_step");
    if (p.grp_plan && !obs.empty() && !group_planner_)
        throw std::logic_error("grp_plan requires a bound GroupPlanner");
    const auto K=std::size_t(p.samples),T=std::size_t(p.horizon);
    const double steer=steer_now.value_or(prev_u.steer);
    // st_imu 옵션은 이주환 담당
    imu_ok_=false;
    if (p.st_imu && imu_n_>0 && imu_t_ && clock_()-*imu_t_<=.1) { imu_r_=imu_r_sum_/imu_n_; imu_a_=imu_a_sum_/imu_n_; imu_ok_=true; }
    imu_r_sum_=imu_a_sum_=0.; imu_n_=0;
    // st_init_obs 옵션은 장주원 담당
    st_init_.reset();
    if (p.st_init_obs && !obs_mode && p.model_st_substeps>0) {   // see st_init_obs
        const STParams sp{};
        const double now=clock_(), len=sp.lf+sp.lr, v=state.v;
        // st_imu 옵션은 이주환 담당, st_cmd_brake 옵션은 장주원 담당
        const double acc=imu_ok_ ? imu_a_ : (p.st_cmd_brake>0. && p.st_cmd_steps>0 && prev_cmd_ok_) ? prev_cmd_acc_ : prev_u.accel;
        double r=v*std::tan(steer)/len, b=std::atan(sp.lr*std::tan(steer)/len);
        if (st_obs_t_ && v>=.5 && now>*st_obs_t_ && now-*st_obs_t_<=.2) {
            r=st_obs_r_; b=st_obs_b_;
            const int n=std::max(1,int(std::ceil((now-*st_obs_t_)/.005)));
            const double h=(now-*st_obs_t_)/n;
            const double af=9.81*sp.lr-acc*sp.h, ar=9.81*sp.lf+acc*sp.h, k=sp.mu*sp.m/(sp.inertia*len);
            auto f=[&](double rr,double bb,double d) {
                return std::pair<double,double>{
                    -k/v*(sp.lf*sp.lf*sp.c_sf*af+sp.lr*sp.lr*sp.c_sr*ar)*rr+k*(sp.lr*sp.c_sr*ar-sp.lf*sp.c_sf*af)*bb+k*sp.lf*sp.c_sf*af*d,
                    (sp.mu/(v*v*len)*(sp.c_sr*ar*sp.lr-sp.c_sf*af*sp.lf)-1.)*rr-sp.mu/(v*len)*(sp.c_sr*ar+sp.c_sf*af)*bb
                        +sp.mu/(v*len)*sp.c_sf*af*d};
            };
            for (int i=0;i<n;++i) {
                const double d0=st_obs_d_+(steer-st_obs_d_)*i/n, d1=st_obs_d_+(steer-st_obs_d_)*(i+1)/n, dm=.5*(d0+d1);
                const auto k1=f(r,b,d0), k2=f(r+.5*h*k1.first,b+.5*h*k1.second,dm);
                const auto k3=f(r+.5*h*k2.first,b+.5*h*k2.second,dm), k4=f(r+h*k3.first,b+h*k3.second,d1);
                r+=h/6*(k1.first+2*k2.first+2*k3.first+k4.first);
                b+=h/6*(k1.second+2*k2.second+2*k3.second+k4.second);
            }
        }
        if (!std::isfinite(r) || !std::isfinite(b)) { r=v*std::tan(steer)/len; b=std::atan(sp.lr*std::tan(steer)/len); }
        // st_imu 옵션은 이주환 담당
        if (imu_ok_) r=imu_r_;   // st_imu: the measured yaw rate
        st_obs_t_=now; st_obs_d_=steer; st_obs_r_=r; st_obs_b_=b;
        if (v>=.5) st_init_=std::pair<double,double>{r,b};
    }
    auto pos=track.project(state.x,state.y,idx ? *idx : track.locate(state.x,state.y));
    // The projection only searches a few points around the last index. When the car is put down
    // somewhere else (/initialpose after a collision, or the PF drifted while the car sat crashed),
    // that window cannot reach the new place and s, d come out wrong. A pose more than 0.5 m outside
    // the track edges at the projected point cannot come from driving: search the whole track then.
    if (idx) {
        const auto& t=track.data();
        const double edge=pos.d>=0. ? t.d_left[pos.idx] : t.d_right[pos.idx];
        if (std::abs(pos.d)>edge+.5) pos=track.project(state.x,state.y,track.locate(state.x,state.y));
    }
    idx=pos.idx;
    group.reset();
    under_off_=false;
    std::vector<Obstacle> grown;   // grp_sliver_mppi: the obstacles the costs see (empty: obs as given)
    // grp_extent_mem, grp_extent_only 옵션은 장주원 담당
    std::vector<Obstacle> merged;   // grp_extent_mem: each box widened to what was seen of it
    if (p.grp_extent_mem>0) merged=merge_extents(extent_mem_,obs,p.grp_extent_mem,.45,p.grp_extent_only);
    const std::vector<Obstacle>& pobs=p.grp_extent_mem>0 ? merged : obs;
    if (p.grp_plan && !obs.empty()) {
        group_started_=true;
        auto plan=group_planner_->plan(pos.s,pos.d,state.v,pobs);
        if (plan) {
            plan->car_s=pos.s;
            // under_slope, under_look 옵션은 장주원 담당
            if (p.under_slope>0.) {
                const auto& ks=plan->knots_s; const auto& kd=plan->knots_d;
                for (std::size_t i=0;i+1<ks.size() && i+1<kd.size();++i) {
                    if (ks[i]>p.under_look || ks[i+1]-ks[i]<1e-6) continue;
                    if (std::abs(kd[i+1]-kd[i])>p.under_slope*(ks[i+1]-ks[i])) { under_off_=true; break; }
                }
            }
            // grp_sliver_mppi 옵션은 장주원 담당
            if (p.grp_sliver_mppi>0.) grown=grow_slivers(pobs,*plan,p.grp_sliver_mppi);
            group=GroupGuide{pos.s,[g=std::move(*plan),eval=group_evaluator_](const costs::Field& s){return eval(g,s);}};
        }
    } else if (p.grp_plan && group_started_) group_planner_->clear_memory();
    const std::vector<Obstacle>& cobs=grown.empty() ? pobs : grown;
    // plan_vref 옵션은 장주원 담당
    vref_cap_=std::numeric_limits<double>::infinity();
    if (p.plan_vref && group) {
        const double allow=std::max(group_planner_->speed_allow(),p.shield_speed);
        if (p.plan_vref!=2 || state.v>allow) vref_cap_=allow;   // 2: 느릴 때는 자르지 않는다(서 있는 계획에 갇히지 않게)
    }
    if (shift) {
        for (std::size_t t=0;t+1<T;++t)
            for (std::size_t c=0;c<2;++c) u.at({t,c})=u.at({t+1,c});
    }
    mark("prepare_ms");
    if (p.side_keep && p.side_pref_w>0.) update_side_memory(obs);
    obs_mode=p.obs_fallback && !obs.empty();
    double kloc=0.;
    if (!obs_mode && (p.sigma_curv_gain>0. || p.w_dsteer_curv>0.)) {
        const auto& tr=track.data();
        for (int i=0;i<25;++i) {
            const double v=std::abs(tr.kappa[(static_cast<std::size_t>(*idx)+i)%tr.n]);
            if (std::isnan(v)) {kloc=v; break;}
            kloc=std::max(kloc,v);
        }
    }
    auto noise=obs_mode ? sample_noise(1.,p.obs_sigma_steer,p.obs_sigma_accel)
                        : sample_noise(1./(1.+p.sigma_curv_gain*kloc));
    auto cand=make_candidates(state,steer,noise,!obs.empty());
    mark("sample_ms");
    auto paths=rollout(state,steer,cand);
    mark("rollout_ms");
    auto stages=stage_costs(paths.traj,paths.steer,*idx,cobs,trace ? &trace->components : nullptr);
    auto smooth=costs::smoothness_cost(cand,prev_u,p.w_dsteer*(1.+p.w_dsteer_curv*kloc),p.w_daccel);
    Array totals(K),weights(K);
    for (std::size_t k=0;k<K;++k) totals[k]=numpy_sum(stages.cost.values.data()+k*T,T)+smooth[k];
    mark("cost_ms");
    const double low=minimum(totals);
    for (std::size_t k=0;k<K;++k) weights[k]=std::exp(-(totals[k]-low)/p.lam);
    const double denom=numpy_sum(weights.data(),K);
    for (double& w:weights) w/=denom;
    DenseArray<double,2> mean({T,2});
    for (std::size_t k=0;k<K;++k)
        for (std::size_t t=0;t<T;++t)
            for (std::size_t c=0;c<2;++c) mean.at({t,c})+=weights[k]*cand.at({k,t,c});
    u=std::move(mean);
    prev_u={u.at({0,0}),u.at({0,1})};
    mark("update_ms");
    ModelBatch control({1,T,2});
    for (std::size_t t=0;t<T;++t)
        for (std::size_t c=0;c<2;++c) control.at({0,t,c})=u.at({t,c});
    auto best=rollout(state,steer,control);
    auto final=stage_costs(best.traj,best.steer,*idx,cobs,nullptr,"final costs");
    const double ttc=minimum(final.ttc.values);
    // st_cmd_brake 옵션은 장주원 담당
    if (p.st_cmd_brake>0. && p.st_cmd_steps>0) {   // st_cmd_brake: the last command's acceleration
        const double amax=STParams{}.a_max;
        prev_cmd_acc_=std::clamp(command_accel(control).at({0,0,1}),-amax,amax); prev_cmd_ok_=true;
    }
    // st_cmd_brake 옵션은 장주원 담당, st_imu_acc_steps 옵션은 이주환 담당
    if (((p.st_cmd_brake>0. && p.st_cmd_steps>0) || (imu_ok_ && p.st_imu_acc_steps>0)) && !obs_mode && p.model_st_substeps>0)
        best=rollout(state,steer,control,false);   // the speed command comes from the plan's own speeds
    const double speed=costs::shield_speed(best.traj.at({0,std::size_t(speed_idx),3}),ttc,p.ttc_floor,p.shield_speed);
    mark("final_ms");
    if (profile) (*profile)["total_ms"]=std::chrono::duration<double,std::milli>(Timer::now()-start).count();
    MPPIResult result{prev_u.steer,prev_u.accel,speed,Trajectory(T+1),Array(T),ttc,ttc<p.ttc_floor,low};
    for (std::size_t t=0;t<=T;++t) {
        for (std::size_t c=0;c<4;++c) result.traj[t][c]=best.traj.at({0,t,c});
        if (t<T) result.steer_plan[t]=best.steer.at({0,t});
    }
    if (trace) {
        trace->noise=std::move(noise); trace->candidates=std::move(cand);
        trace->stages=std::move(stages.cost); trace->ttc=std::move(stages.ttc);
        trace->smoothness=std::move(smooth); trace->totals=std::move(totals); trace->weights=std::move(weights);
    }
    return result;
}
}  // namespace mppi_racer
