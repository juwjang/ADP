#include "mppi.hpp"
#include <cmath>
#include <string>

namespace mppi_racer {
namespace {
// format_shape 함수는 이주환 담당
std::string format_shape(const costs::Shape& shape) {
    if (shape.empty()) return "{}";
    std::string result = "[";
    for (std::size_t i = 0; i < shape.size(); ++i) {
        if (i) result += ",";
        result += std::to_string(shape[i]);
    }
    return result + "]";
}
}

// evaluate_checked 함수는 이주환 담당
costs::Field GroupGuide::evaluate_checked(const costs::Field& request, const char* path) const {
    auto response = evaluate(request);
    if (response.shape != request.shape) {
        throw std::invalid_argument(std::string("group evaluator (") + path + "): expected shape " +
                                    format_shape(request.shape) + ", got " + format_shape(response.shape));
    }
    if (response.values.size() != request.values.size()) {
        throw std::invalid_argument(std::string("group evaluator (") + path + "): expected " +
                                    std::to_string(request.values.size()) + " elements, got " +
                                    std::to_string(response.values.size()));
    }
    return response;
}

// obstacle_margins 함수는 이주환 담당
costs::ObstacleMargins MPPI::obstacle_margins(const std::vector<Obstacle>& obs) const {
    auto room=costs::side_room(obs,track.data(),params.bounds_margin);
    auto margin=[&](Array& widths) {
        // footprint 옵션은 장주원 담당
        for (double& width:widths)
            width=std::clamp(width-2.*(params.footprint ? params.fp_half_width+params.fp_margin : params.half_width)-params.squeeze_slack,
                             params.squeeze_floor_d,params.obs_margin_d);
        return costs::Field({obs.size()},std::move(widths));
    };
    return {margin(room.right),margin(room.left)};
}

// stage_costs 함수는 이주환 담당
StageResult MPPI::stage_costs(const ModelBatch& traj,const DenseArray<double,2>& steer,int idx0,
                              const std::vector<Obstacle>& obs_in,StageTrace* trace,const char* evaluation_path) const {
    using namespace costs;
    const auto& p=params;
    const auto& tr=track.data();
    // gap_close 옵션은 장주원 담당
    std::vector<Obstacle> closed;
    if (p.gap_close>0.) closed=close_gaps(obs_in,tr,2.*p.half_width+p.gap_close);
    const auto& obs=p.gap_close>0. ? closed : obs_in;
    auto fr=frenet(traj,idx0);
    const auto [kmax,tmax]=fr.idx.shape();
    const auto& shape=fr.s.shape;
    if (steer.shape()!=fr.idx.shape()) throw std::invalid_argument("wrong stage steering shape");
    if (trace) *trace={};
    Field heading(shape),v(shape),previous_v(shape),angle(shape),vx(shape),kappa(shape),left(shape),right(shape);
    for (std::size_t k=0;k<kmax;++k) {
        for (std::size_t t=0;t<tmax;++t) {
            const auto i=k*tmax+t;
            const int idx=fr.idx.at({k,t});
            heading.values[i]=wrap_angle(traj.at({k,t+1,2})-tr.psi[idx]);
            v.values[i]=traj.at({k,t+1,3});
            previous_v.values[i]=traj.at({k,t,3});
            angle.values[i]=steer.at({k,t});
            // plan_vref 옵션은 장주원 담당
            vx.values[i]=std::min(tr.vx[idx],vref_cap_);
            kappa.values[i]=tr.kappa[idx];
            left.values[i]=tr.d_left[idx];
            right.values[i]=tr.d_right[idx];
        }
    }
    auto lateral=fr.d;
    if (group) {
        auto relative=fr.s;
        for (double& s:relative.values) s=track.s_diff(s,group->car_s);
        auto reference=group->evaluate_checked(relative,evaluation_path);
        for (std::size_t i=0;i<lateral.values.size();++i) lateral.values[i]-=reference.values[i];
    }
    auto cost=tracking_cost(lateral,heading,p.w_d,p.w_heading);
    if (trace) trace->terms.emplace("tracking_cost",cost);
    auto add=[&](const char* name,const Field& term) {
        if (term.shape!=shape) throw std::invalid_argument("wrong stage cost shape");
        for (std::size_t i=0;i<cost.values.size();++i) cost.values[i]+=term.values[i];
        if (trace) trace->terms.emplace(name,term);
    };
    if (p.w_terminal>0.) {
        if (!tmax) throw std::invalid_argument("terminal cost requires final step");
        Field terminal(shape);
        for (std::size_t k=0;k<kmax;++k) {
            const auto last=(k+1)*tmax-1;
            terminal.values[last]=p.w_terminal*cost.values[last];
            cost.values[last]+=terminal.values[last];
        }
        if (trace) trace->terms.emplace("terminal",std::move(terminal));
    }
    // under_slope 옵션은 장주원 담당
    add("speed_cost",speed_cost(v,vx,kappa,p.w_speed,p.a_lat_max,p.w_alat,
            p.w_speed_under>=0. && !under_off_ ? std::optional<double>(p.w_speed_under) : std::nullopt,p.vref_gain));
    add("lateral_accel_cost",lateral_accel_cost(previous_v,angle,p.wheelbase,p.a_lat_max,p.w_alat_car));
    // footprint 옵션은 장주원 담당
    std::optional<FootprintExtents> fp;
    if (p.footprint) fp=footprint_extents(heading,p.fp_front,p.fp_rear,p.fp_half_width,p.fp_margin);
    if (fp && p.footprint==2) {
        // footprint==2: each body corner reads the wall boundary at its own s (the wall can narrow ahead of the car).
        Field cb(shape),ch(shape);
        const double fx[2]={p.fp_front+p.fp_margin,p.fp_rear-p.fp_margin};
        const double fy[2]={p.fp_half_width+p.fp_margin,-(p.fp_half_width+p.fp_margin)};
        for (std::size_t k=0;k<kmax;++k) {
            for (std::size_t t=0;t<tmax;++t) {
                const auto i=k*tmax+t;
                const int idx=fr.idx.at({k,t});
                const double c=std::cos(heading.values[i]), sn=std::sin(heading.values[i]);
                double lv_max=-std::numeric_limits<double>::infinity(), rv_max=lv_max;
                for (double x:fx) for (double y:fy) {
                    const double ds=x*c-y*sn, dd=x*sn+y*c;
                    const long long off=std::llround(ds/tr.spacing);
                    const long long j=((idx+off)%tr.n+tr.n)%tr.n;
                    const double dc=fr.d.values[i]+dd;
                    lv_max=std::max(lv_max,dc-(tr.d_left[j]-p.bounds_margin));
                    rv_max=std::max(rv_max,-dc-(tr.d_right[j]-p.bounds_margin));
                }
                {const double ov=std::max(lv_max,0.)+std::max(rv_max,0.); cb.values[i]=p.w_bounds*ov*ov;}
                ch.values[i]=p.wall_hit_w*((lv_max>p.bounds_margin)||(rv_max>p.bounds_margin));
            }
        }
        add("bounds_cost",std::move(cb));
        if (p.wall_hit_w>0.) add("wall_hit_cost",std::move(ch));
    } else if (fp) {
        add("bounds_cost",footprint_bounds_cost(fr.d,left,right,*fp,p.bounds_margin,p.w_bounds,false));
        if (p.wall_hit_w>0.) add("wall_hit_cost",footprint_bounds_cost(fr.d,left,right,*fp,p.bounds_margin,p.wall_hit_w,true));
    } else if (p.wall_corner) {
        // wall_corner 옵션은 장주원 담당
        // 차 중심 기준 값과, 앞 모서리 두 곳이 있는 위치의 벽으로 잰 값 중 큰 쪽을 쓴다.
        // 벽 쪽으로 틀어져 있거나 앞에서 벽이 좁아지면 모서리가 중심보다 먼저 벽에 닿기 때문이다.
        Field cb(shape),ch(shape);
        const double ys[2]={p.half_width,-p.half_width};
        for (std::size_t k=0;k<kmax;++k) {
            for (std::size_t t=0;t<tmax;++t) {
                const auto i=k*tmax+t;
                const int idx=fr.idx.at({k,t});
                const double c=std::cos(heading.values[i]), sn=std::sin(heading.values[i]), d=fr.d.values[i];
                double lv=d-(left.values[i]-p.half_width-p.bounds_margin), rv=-d-(right.values[i]-p.half_width-p.bounds_margin);
                for (double y:ys) {
                    const double ds=p.half_length*c-y*sn, dc=d+p.half_length*sn+y*c;
                    const long long j=((idx+std::llround(ds/tr.spacing))%tr.n+tr.n)%tr.n;
                    lv=std::max(lv,dc-(tr.d_left[j]-p.bounds_margin));
                    rv=std::max(rv,-dc-(tr.d_right[j]-p.bounds_margin));
                }
                double lb=lv,rb=rv;
                // wall_lag_tau 옵션은 장주원 담당
                if (p.wall_lag_tau>0.) {   // the sideways distance covered during the delay, towards the wall the car heads for
                    const double drift=p.wall_lag_tau*v.values[i]*sn;
                    lb+=std::max(drift,0.);rb+=std::max(-drift,0.);}
                // wall_lag_hit 옵션은 장주원 담당
                {const double cl=p.wall_lag_hit ? lv : lb, cr=p.wall_lag_hit ? rv : rb;
                 const double ov=std::max(cl,0.)+std::max(cr,0.); cb.values[i]=p.w_bounds*ov*ov;}
                {const double hl=p.wall_lag_hit ? lb : lv, hr=p.wall_lag_hit ? rb : rv;
                 ch.values[i]=p.wall_hit_w*((hl>p.bounds_margin)||(hr>p.bounds_margin));}
            }
        }
        add("bounds_cost",std::move(cb));
        if (p.wall_hit_w>0.) add("wall_hit_cost",std::move(ch));
    } else {
        add("bounds_cost",bounds_cost(fr.d,left,right,p.half_width,p.bounds_margin,p.w_bounds));
        if (p.wall_hit_w>0.) add("wall_hit_cost",wall_hit_cost(fr.d,left,right,p.half_width,p.bounds_margin,p.wall_hit_w));
    }
    Field ttc(shape);
    std::fill(ttc.values.begin(),ttc.values.end(),std::numeric_limits<double>::infinity());
    auto gaps_for=[&](const auto& obstacles) {
        if (times.size()!=tmax && times.size()!=1) throw std::invalid_argument("time axis cannot broadcast to trajectory");
        // footprint 옵션은 장주원 담당
        if (fp) return footprint_obstacle_gaps(fr.s,fr.d,Field({times.size()},times),obstacles,track,*fp);
        return obstacle_gaps(fr.s,fr.d,Field({times.size()},times),obstacles,track,p.half_width,p.half_length);
    };
    auto add_side=[&](const auto& obstacles,const Gaps& gaps,const Field* signs,const ObstacleMargins* margins) {
        auto targets=side_targets(obstacles,tr,p.half_width,p.obs_margin_d,p.side_pref_extra,p.bounds_margin,signs,margins);
        std::optional<Field> lo,hi;
        if (p.side_pref_clip) {
            lo=right;
            hi=left;
            for (double& val:lo->values) val=-(val-p.half_width-p.bounds_margin);
            for (double& val:hi->values) val=val-p.half_width-p.bounds_margin;
        }
        auto side=side_pref_cost(gaps.ahead,gaps.behind,fr.d,targets.values,p.side_pref_window,p.side_pref_w,
                                 lo ? &*lo : nullptr,hi ? &*hi : nullptr);
        if (trace) {
            trace->side_active=side.has;
            trace->terms.emplace("side_raw",side.cost);
        }
        for (std::size_t i=0;i<side.cost.values.size();++i) {
            const double d=fr.d.values[i];
            side.cost.values[i]-=std::min(p.side_pref_w,p.w_d)*(d*d)*side.has[i];
        }
        add("side_net",side.cost);
    };
    if (!obs.empty()) {
        auto gaps=gaps_for(obs);
        std::optional<ObstacleMargins> margins;
        auto obstacle_term=[&](const auto& md) {
            return obstacle_cost(gaps.ahead,gaps.behind,gaps.gap_d,p.obs_margin_s,md,
                                 p.w_collision,p.w_near,p.obs_inflate);
        };
        if (p.margin_squeeze) {
            margins=obstacle_margins(obs);
            add("obstacle_cost",obstacle_term(sample_margins(fr.d,obs,*margins)));
        } else {
            add("obstacle_cost",obstacle_term(p.obs_margin_d));
        }
        Array vs;
        for (const auto& o:obs) vs.push_back(o.vs);
        ttc=time_to_collision(gaps.ahead,gaps.gap_d,v,Field({obs.size()},vs),&gaps.behind);
        if (p.side_pref_w>0. && !p.side_keep) add_side(obs,gaps,nullptr,margins ? &*margins : nullptr);
        add("ttc_cost",ttc_cost(ttc,p.ttc_threshold,p.w_ttc));
    }
    if (p.side_pref_w>0. && p.side_keep && !side_memory.empty()) {
        std::vector<Obstacle> remembered;
        Field signs(Shape{side_memory.size()});
        for (const auto& item:side_memory) {
            signs.values[remembered.size()]=item.sign;
            remembered.push_back(item.obs);
        }
        std::optional<ObstacleMargins> margins;
        if (p.margin_squeeze) margins=obstacle_margins(remembered);
        add_side(remembered,gaps_for(remembered),&signs,margins ? &*margins : nullptr);
    }
    if (trace) trace->projection=std::move(fr);
    return {std::move(cost),std::move(ttc)};
}
}  // namespace mppi_racer
