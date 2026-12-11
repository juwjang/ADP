#include "costs.hpp"
#include "numeric.hpp"
#include <cmath>
#include <cstdint>
#include <functional>
#include <utility>

namespace mppi_racer::costs {
namespace {
// size_of 함수는 이주환 담당
std::size_t size_of(const Shape& s) {
    if (std::find(s.begin(),s.end(),0) != s.end()) return 0;
    std::size_t count = 1;
    for (auto n : s) {
        if (count > std::numeric_limits<std::size_t>::max()/n) throw std::length_error("cost field size overflow");
        count *= n;
    }
    return count;
}

// broadcast 함수는 이주환 담당
Shape broadcast(const Shape& a, const Shape& b) {
    Shape out(std::max(a.size(),b.size()),1);
    for (const auto* s : {&a,&b}) {
        for (std::size_t i=0; i<s->size(); ++i) {
            auto& n = out[out.size()-s->size()+i];
            if (n == 1) n = (*s)[i];
            if ((*s)[i] != 1 && (*s)[i] != n) throw std::invalid_argument("incompatible cost shapes");
        }
    }
    return out;
}

// Pointwise operations align trailing axes. A singleton advances by zero.
// elementwise 함수는 이주환 담당
template<class Fn, class... Args>
Field elementwise(Fn fn, const Args&... args) {
    Shape shape;
    ((shape = broadcast(shape,args.shape)), ...);
    Field out(shape);
    auto value = [&](const Field& f, std::size_t i) {
        if (f.values.size()==1) return f.values[0];
        if (f.shape==shape) return f.values[i];
        std::size_t index=0, stride=1;
        for (std::size_t k=0;k<f.shape.size();++k) {
            auto extent=f.shape[f.shape.size()-1-k], axis=shape[shape.size()-1-k];
            if (extent!=1) index += (i%axis)*stride;
            i /= axis;
            stride *= extent;
        }
        return f.values[index];
    };
    for (std::size_t i=0;i<out.values.size();++i) out.values[i]=fn(value(args,i)...);
    return out;
}

// sq 함수는 이주환 담당
double sq(double x) { return x*x; }
// maximum 함수는 이주환 담당
double maximum(double a,double b) { return std::isnan(a) || a>b ? a : b; }
// minimum 함수는 이주환 담당
double minimum(double a,double b) { return std::isnan(a) || a<b ? a : b; }
// clip 함수는 이주환 담당
double clip(double x,double lo,double hi) { return minimum(maximum(x,lo),hi); }

// reduce_last 함수는 이주환 담당
template<class Fn>
Field reduce_last(const Field& f, Fn fn) {
    if (f.shape.empty()) return Field(fn(f.values.data(),1));
    const auto m=f.shape.back();
    Field out(Shape(f.shape.begin(),f.shape.end()-1));
    for (std::size_t i=0;i<out.values.size();++i)
        out.values[i]=fn(m ? f.values.data()+i*m : nullptr,m);
    return out;
}

// column 함수는 이주환 담당
Field column(const std::vector<Obstacle>& obs,double Obstacle::*member) {
    Field field(Shape{obs.size()});
    for (std::size_t i=0;i<obs.size();++i) field.values[i]=obs[i].*member;
    return field;
}

// expand_last 함수는 이주환 담당
Field expand_last(Field a) { a.shape.push_back(1); return a; }

// midpoint_index 함수는 이주환 담당
int midpoint_index(const Obstacle& o,const Track& track) {
    const double i=nearest_even((0.5*(o.s_start+o.s_end))/track.spacing);
    // NumPy float64 -> int64 maps out-of-range and nonfinite values to INT64_MIN.
    const auto raw=(i>=-0x1p63 && i<0x1p63) ? static_cast<std::int64_t>(i) : INT64_MIN;
    return modulo(static_cast<int>(raw%track.n),track.n);
}
}  // namespace

// Field 함수는 이주환 담당
Field::Field(Shape s,Array data) : shape(std::move(s)),values(std::move(data)) {
    if (size_of(shape)!=values.size()) throw std::invalid_argument("wrong cost buffer length");
}
// Field 함수는 이주환 담당
Field::Field(Shape s) : shape(std::move(s)), values(size_of(shape)) {}

// tracking_cost 함수는 이주환 담당
Field tracking_cost(const Field& d,const Field& heading,double wd,double wh) {
    return elementwise([=](double x,double h){return wd*sq(x)+wh*sq(h);},d,heading);
}
// speed_cost 함수는 이주환 담당
Field speed_cost(const Field& v,const Field& ref,const Field& k,double w,double limit,double wa,
                 std::optional<double> under,double gain) {
    return elementwise([=](double speed,double r,double curvature){
        const double target=r*gain, over=maximum(sq(speed)*std::abs(curvature)-limit,0.);
        return (speed<target ? under.value_or(w) : w)*sq(speed-target)+wa*sq(over);
    },v,ref,k);
}
// bounds_cost 함수는 이주환 담당
Field bounds_cost(const Field& d,const Field& l,const Field& r,double hw,double margin,double w) {
    return elementwise([=](double x,double left,double right){
        return w*sq(maximum(x-(left-hw-margin),0.)+maximum(-x-(right-hw-margin),0.));
    },d,l,r);
}
// wall_hit_cost 함수는 이주환 담당
Field wall_hit_cost(const Field& d,const Field& l,const Field& r,double hw,double margin,double w) {
    return elementwise([=](double x,double left,double right){
        return w*((x-(left-hw-margin)>margin) || (-x-(right-hw-margin)>margin));
    },d,l,r);
}
FootprintExtents footprint_extents(const Field& heading,double front,double rear,double hw,double margin) {
    FootprintExtents out{Field(heading.shape),Field(heading.shape),Field(heading.shape),Field(heading.shape)};
    const double xs[2]={front+margin,rear-margin}, ys[2]={hw+margin,-hw-margin};
    for (std::size_t i=0;i<heading.values.size();++i) {
        const double c=std::cos(heading.values[i]), sn=std::sin(heading.values[i]);
        double smin=std::numeric_limits<double>::infinity(), smax=-smin, dmin=smin, dmax=-smin;
        for (double x:xs) for (double y:ys) {
            const double ds=x*c-y*sn, dd=x*sn+y*c;
            smin=std::min(smin,ds); smax=std::max(smax,ds);
            dmin=std::min(dmin,dd); dmax=std::max(dmax,dd);
        }
        out.s_min.values[i]=smin; out.s_max.values[i]=smax;
        out.d_min.values[i]=dmin; out.d_max.values[i]=dmax;
    }
    return out;
}
Field footprint_bounds_cost(const Field& d,const Field& l,const Field& r,
                            const FootprintExtents& e,double margin,double w,bool hit) {
    return elementwise([=](double x,double left,double right,double lo,double hi) {
        const double lv=x+hi-(left-margin), rv=-(x+lo)-(right-margin);
        return hit ? w*((lv>margin)||(rv>margin)) : w*sq(maximum(lv,0.)+maximum(rv,0.));
    },d,l,r,e.d_min,e.d_max);
}
Gaps footprint_obstacle_gaps(const Field& s,const Field& d,const Field& t,
                             const std::vector<Obstacle>& obs,const TrackGeometry& track,
                             const FootprintExtents& e) {
    if (s.shape.size()!=2 || d.shape!=s.shape || e.s_min.shape!=s.shape ||
        e.s_max.shape!=s.shape || e.d_min.shape!=s.shape || e.d_max.shape!=s.shape ||
        t.shape.size()!=1 || (t.shape[0]!=1 && t.shape[0]!=s.shape[1]))
        throw std::invalid_argument("wrong footprint gap shapes");
    const std::size_t horizon=s.shape[1];
    const Shape shape{s.shape[0],horizon,obs.size()};
    Gaps out{Field(shape),Field(shape),Field(shape)};
    for (std::size_t k=0;k<s.shape[0];++k) for (std::size_t h=0;h<horizon;++h) {
        const std::size_t i=k*horizon+h;
        for (std::size_t j=0;j<obs.size();++j) {
            const auto& o=obs[j]; const double time=t.values[t.shape[0]==1 ? 0 : h];
            const double shift_s=o.vs*time, shift_d=o.vd*time;
            const std::size_t q=i*obs.size()+j;
            out.ahead.values[q]=track.s_diff(o.s_start+shift_s,s.values[i])-e.s_max.values[i];
            out.behind.values[q]=-track.s_diff(o.s_end+shift_s,s.values[i])+e.s_min.values[i];
            out.gap_d.values[q]=maximum(o.d_lo+shift_d-(d.values[i]+e.d_max.values[i]),
                                        d.values[i]+e.d_min.values[i]-(o.d_hi+shift_d));
        }
    }
    return out;
}
// lateral_accel_cost 함수는 이주환 담당
Field lateral_accel_cost(const Field& v,const Field& steer,double length,double limit,double w) {
    return elementwise([=](double speed,double angle){
        return w*sq(maximum(sq(speed)*std::abs(std::tan(angle))/length-limit,0.));
    },v,steer);
}
// obstacle_gaps 함수는 이주환 담당
Gaps obstacle_gaps(const Field& s,const Field& d,const Field& t,const std::vector<Obstacle>& obs,
                   const TrackGeometry& track,double hw,double hl) {
    if (s.shape.size()==2 && d.shape==s.shape && t.shape.size()==1 && t.shape[0]==s.shape[1]) {
        const auto horizon = s.shape[1];
        const Shape shape{s.shape[0], horizon, obs.size()};
        Gaps result{Field(shape), Field(shape), Field(shape)};
        if (result.ahead.values.empty()) return result;

        // All candidates use the same obstacle positions at each prediction time.
        struct Bounds { double start, end, lo, hi; };
        std::vector<Bounds> predicted;
        predicted.reserve(horizon * obs.size());
        for (std::size_t step = 0; step < horizon; ++step) {
            for (const auto& o : obs) {
                const double ds = o.vs * t.values[step], dd = o.vd * t.values[step];
                predicted.push_back({o.s_start + ds, o.s_end + ds, o.d_lo + dd, o.d_hi + dd});
            }
        }
        std::size_t index = 0;
        for (std::size_t k = 0; k < s.shape[0]; ++k) {
            for (std::size_t step = 0; step < horizon; ++step) {
                const auto point = k * horizon + step;
                const double car_s = s.values[point], car_d = d.values[point];
                const auto* bounds = predicted.data() + step * obs.size();
                for (std::size_t m = 0; m < obs.size(); ++m, ++index) {
                    result.ahead.values[index] = track.s_diff(bounds[m].start, car_s) - hl;
                    result.behind.values[index] = -track.s_diff(bounds[m].end, car_s) - hl;
                    result.gap_d.values[index] = maximum(bounds[m].lo - car_d, car_d - bounds[m].hi) - hw;
                }
            }
        }
        return result;
    }
    const auto ds=elementwise(std::multiplies<double>{},column(obs,&Obstacle::vs),expand_last(t));
    const auto dd=elementwise(std::multiplies<double>{},column(obs,&Obstacle::vd),expand_last(t));
    const auto car_s=expand_last(s);
    return {
        elementwise([&](double start,double shift,double car){return track.s_diff(start+shift,car)-hl;},
                    column(obs,&Obstacle::s_start),ds,car_s),
        elementwise([&](double end,double shift,double car){return -track.s_diff(end+shift,car)-hl;},
                    column(obs,&Obstacle::s_end),ds,car_s),
        elementwise([=](double lo,double hi,double shift,double car){return maximum(lo+shift-car,car-(hi+shift))-hw;},
                    column(obs,&Obstacle::d_lo),column(obs,&Obstacle::d_hi),dd,expand_last(d))
    };
}
namespace {
// obstacle_penalty 함수는 이주환 담당
double obstacle_penalty(double a,double b,double d,double ms,double md,double wc,double wn,double inflate) {
    const double s=maximum(a,b);
    return (s<ms ? wn*sq(clip(1.-d/md,0.,1.)) : 0.)+wc*((s<inflate)&&(d<inflate));
}
}

// obstacle_cost 함수는 이주환 담당
Field obstacle_cost(const Field& ahead,const Field& behind,const Field& gd,double ms,double md,
                    double wc,double wn,double inflate) {
    // Fast path for [samples, horizon, obstacles]: the same terms and the same numpy_sum, without the generic broadcast.
    if (ahead.shape.size()==3 && ahead.shape[2]>0 && behind.shape==ahead.shape && gd.shape==ahead.shape) {
        const std::size_t m=ahead.shape[2], P=ahead.shape[0]*ahead.shape[1];
        Field out(Shape{ahead.shape[0],ahead.shape[1]});
        std::vector<double> row(m);
        for (std::size_t i=0;i<P;++i) {
            for (std::size_t j=0;j<m;++j) {
                const std::size_t q=i*m+j;
                row[j]=obstacle_penalty(ahead.values[q],behind.values[q],gd.values[q],ms,md,wc,wn,inflate);
            }
            out.values[i]=numpy_sum(row.data(),m);
        }
        return out;
    }
    auto terms=elementwise([=](double a,double b,double d){
        return obstacle_penalty(a,b,d,ms,md,wc,wn,inflate);
    },ahead,behind,gd);
    return reduce_last(terms,numpy_sum);
}
// obstacle_cost 함수는 이주환 담당
Field obstacle_cost(const Field& ahead,const Field& behind,const Field& gd,double ms,const Field& md,
                    double wc,double wn,double inflate) {
    if (ahead.shape.size()==3 && ahead.shape[2]>0 && behind.shape==ahead.shape && gd.shape==ahead.shape && md.shape==ahead.shape) {
        const std::size_t m=ahead.shape[2], P=ahead.shape[0]*ahead.shape[1];
        Field out(Shape{ahead.shape[0],ahead.shape[1]});
        std::vector<double> row(m);
        for (std::size_t i=0;i<P;++i) {
            for (std::size_t j=0;j<m;++j) {
                const std::size_t q=i*m+j;
                row[j]=obstacle_penalty(ahead.values[q],behind.values[q],gd.values[q],ms,md.values[q],wc,wn,inflate);
            }
            out.values[i]=numpy_sum(row.data(),m);
        }
        return out;
    }
    auto terms=elementwise([=](double a,double b,double d,double margin){
        return obstacle_penalty(a,b,d,ms,margin,wc,wn,inflate);
    },ahead,behind,gd,md);
    return reduce_last(terms,numpy_sum);
}

// sample_margins 함수는 이주환 담당
Field sample_margins(const Field& d,const std::vector<Obstacle>& obs,const ObstacleMargins& margins) {
    Field center(Shape{obs.size()});
    for (std::size_t j=0;j<obs.size();++j) center.values[j]=(obs[j].d_lo+obs[j].d_hi)/2.;
    const std::size_t m=obs.size();
    if (d.shape.size()==2 && m>0 && margins.right.shape==Shape{m} && margins.left.shape==Shape{m}) {
        const std::size_t P=d.shape[0]*d.shape[1];
        Field out(Shape{d.shape[0],d.shape[1],m});
        for (std::size_t i=0;i<P;++i)
            for (std::size_t j=0;j<m;++j)
                out.values[i*m+j]=d.values[i]<center.values[j] ? margins.right.values[j] : margins.left.values[j];
        return out;
    }
    return elementwise([](double sample,double mid,double right,double left){
        return sample<mid ? right : left;
    },expand_last(d),center,margins.right,margins.left);
}

// time_to_collision 함수는 이주환 담당
Field time_to_collision(const Field& ahead,const Field& gd,const Field& v,const Field& vs,const Field* behind) {
    const double inf=std::numeric_limits<double>::infinity();
    // Fast path for [samples, horizon, obstacles] with v [samples, horizon] and vs [obstacles]: the same tests in the
    // same order, the minimum over obstacles taken from inf with the same minimum().
    if (ahead.shape.size()==3 && ahead.shape[2]>0 && gd.shape==ahead.shape && (!behind || behind->shape==ahead.shape) &&
        v.shape==Shape{ahead.shape[0],ahead.shape[1]} && vs.shape==Shape{ahead.shape[2]}) {
        const std::size_t m=ahead.shape[2], P=ahead.shape[0]*ahead.shape[1];
        Field out(Shape{ahead.shape[0],ahead.shape[1]});
        for (std::size_t i=0;i<P;++i) {
            double best=inf;
            for (std::size_t j=0;j<m;++j) {
                const std::size_t q=i*m+j;
                const double a=ahead.values[q], d=gd.values[q], c=v.values[i]-vs.values[j];
                double time=a>0. && d<0. && c>1e-3 ? a/c : inf;
                if (behind) time=a<=0. && behind->values[q]<=0. && d<0. ? 0. : time;
                best=minimum(best,time);
            }
            out.values[i]=best;
        }
        return out;
    }
    auto closing=elementwise(std::minus<double>{},expand_last(v),vs);
    auto times=elementwise([=](double a,double d,double c){
        return a>0. && d<0. && c>1e-3 ? a/c : inf;
    },ahead,gd,closing);
    if (behind) times=elementwise([](double time,double a,double b,double d){
        return a<=0. && b<=0. && d<0. ? 0. : time;
    },times,ahead,*behind,gd);
    return reduce_last(times,[=](const double* row,std::size_t n){
        double best=inf;
        for (std::size_t i=0;i<n;++i) best=minimum(best,row[i]);
        return best;
    });
}
// ttc_cost 함수는 이주환 담당
Field ttc_cost(const Field& t,double threshold,double w) {
    return elementwise([=](double x){return w*sq(clip(1.-x/threshold,0.,1.));},t);
}
// smoothness_cost 함수는 이주환 담당
Array smoothness_cost(const ModelBatch& u,Control previous,double ws,double wa) {
    const auto [k,t,c]=u.shape();
    if (c!=2) throw std::invalid_argument("expected two control channels");
    Array out(k),terms(t);
    for (std::size_t i=0;i<k;++i) {
        Control prev=previous;
        for (std::size_t j=0;j<t;++j) {
            Control next{u.at({i,j,0}),u.at({i,j,1})};
            terms[j]=ws*sq(next.steer-prev.steer)+wa*sq(next.accel-prev.accel);
            prev=next;
        }
        out[i]=numpy_sum(terms.data(),t);
    }
    return out;
}
// shield_speed 함수는 이주환 담당
double shield_speed(double speed,double ttc,double floor,double safe) {
    return ttc<floor ? std::min(speed,safe) : speed;
}
// shield_command 함수는 이주환 담당
double shield_command(double v,double plan,double safe,int fix) {
    if (fix && v<safe) return std::min(safe,std::max(v,plan));
    return std::min(v,safe);
}
// side_room 함수는 이주환 담당
SideRoom side_room(const std::vector<Obstacle>& obs,const Track& tr,double margin) {
    SideRoom room;
    for (const auto& o:obs) {
        int i=midpoint_index(o,tr);
        room.left.push_back((tr.d_left.at(i)-margin)-o.d_hi);
        room.right.push_back(o.d_lo+(tr.d_right.at(i)-margin));
    }
    return room;
}
std::vector<Obstacle> close_gaps(const std::vector<Obstacle>& obs,const Track& tr,double need) {
    // 인식 상자는 실제보다 작게 들어올 때가 많아 장애물과 벽 사이가 넓어 보인다.
    // 차가 지나갈 수 없는 폭(need 미만)이면 그 쪽은 벽 너머까지 장애물로 본다.
    auto out=obs;
    for (auto& o:out) {
        const int i=midpoint_index(o,tr);
        const double left=tr.d_left.at(i),right=tr.d_right.at(i);
        if (left-o.d_hi<need) o.d_hi=left+1.;
        if (o.d_lo+right<need) o.d_lo=-(right+1.);
    }
    return out;
}
// side_targets 함수는 이주환 담당
Field side_targets(const std::vector<Obstacle>& obs,const Track& tr,double hw,double md,double extra,
                   double margin,const Field* sign,const ObstacleMargins* margins) {
    const Shape shape{obs.size()};
    Field direction(shape),lo(shape),hi(shape);
    auto room=side_room(obs,tr,margin);
    for (std::size_t j=0;j<obs.size();++j) {
        const int i=midpoint_index(obs[j],tr);
        direction.values[j]=room.left[j]>=room.right[j];
        lo.values[j]=-(tr.d_right[i]-hw-margin);
        hi.values[j]=tr.d_left[i]-hw-margin;
    }
    if (margins) {
        auto target=elementwise([=](double s,double left,double right,double mr,double ml){
            const double off=hw+(s>0. ? ml : mr)+extra;
            return s>0. ? left+off : right-off;
        },sign ? *sign : direction,column(obs,&Obstacle::d_hi),column(obs,&Obstacle::d_lo),
          margins->right,margins->left);
        return elementwise(clip,target,lo,hi);
    }
    const double off=hw+md+extra;
    auto target=elementwise([=](double s,double left,double right){return s>0. ? left+off : right-off;},
                            sign ? *sign : direction,column(obs,&Obstacle::d_hi),column(obs,&Obstacle::d_lo));
    return elementwise(clip,target,lo,hi);
}
// side_pref_cost 함수는 이주환 담당
SidePreference side_pref_cost(const Field& ahead,const Field& behind,const Field& d,const Array& targets,
                             double window,double w,const Field* lo,const Field* hi) {
    auto masked=elementwise([=](double a,double b){
        return a<window && b<0. ? a : std::numeric_limits<double>::infinity();
    },ahead,behind);
    if (masked.shape.empty() || masked.shape.back()==0) throw std::invalid_argument("argmin of empty axis");
    const auto m=masked.shape.back();
    Shape shape(masked.shape.begin(),masked.shape.end()-1);
    Field target(shape), active(shape);
    std::vector<bool> has(active.values.size());
    for (std::size_t i=0;i<has.size();++i) {
        auto first=masked.values.begin()+i*m;
        auto best=std::min_element(first,first+m);
        has[i]=std::isfinite(*best);
        active.values[i]=has[i];
        target.values[i]=targets.at(best-first);
    }
    if (lo && hi) target=elementwise(clip,target,*lo,*hi);
    else if (lo) target=elementwise(maximum,target,*lo);
    return {elementwise([=](double x,double y,double h){return w*sq(x-y)*h;},d,target,active),
            std::move(shape),std::move(has)};
}
}  // namespace mppi_racer::costs
