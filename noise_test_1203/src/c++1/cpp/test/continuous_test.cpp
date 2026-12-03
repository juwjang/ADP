#include "group_replay.hpp"
#include "mppi.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>

namespace {
using namespace mppi_racer;
using vectors::Json;
using costs::Field;
using costs::Shape;

MPPIParams read_params(const Json& j) {
    MPPIParams p;
#include "load_phase1_params.inc"
    return p;
}

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

std::string coordinate(Shape shape, std::size_t flat) {
    for (std::size_t i=shape.size(); i>0; --i) {
        auto extent=shape[i-1];
        shape[i-1]=flat%extent;
        flat/=extent;
    }
    return Json(shape).dump();
}

struct Maximum {
    double error=-1.;
    int callback=0;
    std::string index;
};

struct Report {
    int callback=0;
    std::map<std::string, Maximum> maxima;
    void compare(const std::string& key, const double* values, const Field& reference, bool exact=false) {
        auto& maximum=maxima[key];
        for (std::size_t i=0; i<reference.values.size(); ++i) {
            const double a=values[i], b=reference.values[i];
            const bool match=exact ? a==b : matches_reference(a,b);
            if (!match) {
                std::ostringstream msg;
                msg << std::setprecision(17) << "callback " << callback << " " << key
                    << coordinate(reference.shape,i) << " expected " << b << " actual " << a;
                throw std::runtime_error(msg.str());
            }
            const double error=std::isfinite(b) ? std::abs(a-b) : 0.;
            if (error>maximum.error) maximum={error,callback,coordinate(reference.shape,i)};
        }
    }
    void scalar(const std::string& key, double a, double b) { compare(key,&a,Field(b)); }
};

Field json_field(const Json& json, const Shape& shape) {
    vectors::require_shape(json,shape);
    Array data;
    auto visit=[&](const auto& self,const Json& j)->void {
        if (j.is_array()) for (const auto& v:j) self(self,v);
        else data.push_back(vectors::number(j));
    };
    visit(visit,json);
    return Field(shape,std::move(data));
}

class Fixture {
public:
    Json original=vectors::load(CONTINUOUS_VECTOR);
    Json supplement=vectors::load(CONTINUOUS_FIXTURE);
    std::ifstream file{std::filesystem::path(CONTINUOUS_FIXTURE).replace_extension("bin"),std::ios::binary};
    MPPIParams params=read_params(original.at("params"));
    TrackGeometry track{supplement.at("x"),supplement.at("y"),supplement.at("speed"),
                        supplement.at("wall"),supplement.at("wall")};

    Field read(const Json& desc) {
        Field result(desc.at("shape").get<Shape>());
        file.seekg(desc.at("offset").get<std::streamoff>()*sizeof(double));
        file.read(reinterpret_cast<char*>(result.values.data()),result.values.size()*sizeof(double));
        require(bool(file),"incomplete continuous reference file");
        return result;
    }
    void compare(Report& report,const std::string& key,const double* values,
                 const Shape& shape,const Json& desc) {
        auto expected=read(desc);
        require(expected.shape==shape,"shape mismatch for "+key);
        report.compare(key,values,expected);
    }
};

Array box_values(const Obstacle& o) {
    return {o.s_start,o.s_end,o.d_lo,o.d_hi,o.vs,o.vd};
}

struct Inputs {
    State state;
    std::vector<Obstacle> obstacles;
    Noise noise;
    double time, steer_now;
    bool shift;
    std::optional<GroupPlan> group;
    std::vector<std::pair<Field,Field>> queries;
    Inputs(Fixture& f, std::size_t i) : noise({std::size_t(f.params.samples),std::size_t(f.params.horizon),2}) {
        const auto& row=f.original.at("steps").at(i);
        const auto& py=f.supplement.at("steps").at(i);
        auto s=json_field(row.at("state"),{4}).values;
        state={s[0],s[1],s[2],s[3]};
        for (const auto& o:row.at("obstacles")) {
            auto v=json_field(o,{6}).values;
            obstacles.push_back({v[0],v[1],v[2],v[3],v[4],v[5]});
        }
        const auto shape=noise.shape();
        auto samples=json_field(f.original.at("noise").at(i),{shape[0],shape[1],shape[2]});
        std::copy(samples.values.begin(),samples.values.end(),&noise.at({0,0,0}));
        time=i*.025;
        shift=i>0 && i%2==0;
        steer_now=0.;
        require(shift==py.at("shift").get<bool>() && matches_reference(time,py.at("time")) &&
                matches_reference(steer_now,py.at("steer_now")),"generator input schedule mismatch");
        const auto& g=row.at("group");
        if (!g.is_null()) group=GroupPlan{g.at("knots_s"),g.at("knots_d"),g.at("sides"),
                                         g.at("cost"),g.at("n"),g.at("car_s")};
        for (const auto& q:py.at("queries")) queries.emplace_back(f.read(q.at(0)),f.read(q.at(1)));
    }
};

// Only the Python group boundary is replayed. This object has no planner algorithm.
struct Replay : test::ReplayPlanner {
    const Inputs* frame=nullptr;
    const Json* oracle=nullptr;
    Report* report=nullptr;
    std::size_t query=0;
    void begin(const Inputs& in,const Json& py) {
        frame=&in; oracle=&py; calls=clears=0; query=0;
        recorded=in.group;
        if (recorded) recorded->car_s=0.; // A must fill car_s from its own projection.
    }
    std::optional<GroupPlan> plan(double s,double d,double v,const std::vector<Obstacle>& obs) override {
        if (report) {
            double arguments[]{s,d,v};
            report->compare("group_arguments",arguments,json_field(oracle->at("arguments"),{3}));
            const auto& boxes=oracle->at("obstacles");
            require(obs.size()==boxes.size(),"group obstacle count");
            for (std::size_t i=0;i<obs.size();++i)
                report->compare("group_obstacle",box_values(obs[i]).data(),json_field(boxes.at(i),{6}));
        }
        return test::ReplayPlanner::plan(s,d,v,obs);
    }
    Field evaluate(const GroupPlan& plan,const Field& s) {
        const auto& q=frame->queries.at(query++);
        if (report) {
            const auto& g=frame->group.value();
            require(plan.sides==g.sides && plan.n==g.n && plan.knots_s.size()==g.knots_s.size() &&
                    plan.knots_d.size()==g.knots_d.size(),"group plan dimensions or side order");
            report->scalar("group_car_s",plan.car_s,g.car_s);
            report->scalar("group_cost",plan.cost,g.cost);
            report->compare("knots_s",plan.knots_s.data(),Field({g.knots_s.size()},g.knots_s));
            report->compare("knots_d",plan.knots_d.data(),Field({g.knots_d.size()},g.knots_d));
            require(s.shape==q.first.shape && s.shape==q.second.shape,"group query shape");
            if (s.shape.empty()) {
                report->scalar("group_pp_relative_s",s.values.front(),q.first.values.front());
            } else {
                const auto key=s.shape.front()==1 ? "group_final_relative_s" : "group_batch_relative_s";
                report->compare(key,s.values.data(),q.first);
            }
        }
        return q.second;
    }
};

Shape shape_of(const Noise& array) { return {array.shape().begin(),array.shape().end()}; }

void replay_sequence(Fixture& f, const std::vector<Inputs>& frames, Report* report, Array* durations) {
    const auto K=std::size_t(f.params.samples), T=std::size_t(f.params.horizon);
    const Shape batch{K,T,2}, controls{T,2};
    double now=0.;
    int clock_calls=0, draws=0;
    Replay replay;
    replay.report=report;
    MPPI planner(f.track,f.params,2026,[&]{++clock_calls; return now;});
    planner.bind_group_planner(replay,[&](const GroupPlan& g,const Field& s){return replay.evaluate(g,s);});
    planner.noise_source=[&](const NoiseRequest& req) {
        require(req.samples==K && req.horizon==T,"noise request shape");
        ++draws;
        return replay.frame->noise;
    };

    const auto& rows=f.original.at("steps");
    require(rows.size()==30 && f.original.at("noise").size()==30 && K==1024 && T==30 &&
            matches_reference(planner.params.dt,.05),"continuous vector contract");
    for (std::size_t i=0;i<rows.size();++i) {
        const auto& row=rows[i];
        const auto& py=f.supplement.at("steps").at(i);
        const auto& frame=frames.at(i);
        now=frame.time;
        replay.begin(frame,py);
        if (!report) {
            auto start=std::chrono::steady_clock::now();
            auto result=planner.step(frame.state,frame.obstacles,frame.shift,frame.steer_now);
            auto stop=std::chrono::steady_clock::now();
            if (durations) durations->push_back(std::chrono::duration<double,std::milli>(stop-start).count());
            continue;
        }

        report->callback=int(i+1);
        SCOPED_TRACE("callback "+std::to_string(i+1));
        require(planner.u.shape()==DenseArray<double,2>::Shape{T,2},"warm plan shape");
        // Read-only checks. The sole writer of u/prev_u/idx is the planner itself.
        const auto before=i ? json_field(rows[i-1].at("mean_controls"),controls) : Field(controls);
        report->compare("u_before",planner.u.data(),before);
        double old[]{planner.prev_u.steer,planner.prev_u.accel};
        report->compare("prev_before",old,json_field(row.at("prev_u"),{2}));
        ASSERT_EQ(planner.idx.has_value(),!py.at("idx_before").is_null());
        if (planner.idx) ASSERT_EQ(*planner.idx,py.at("idx_before").get<int>());
        for (int c=0;c<2;++c) if (i)
            ASSERT_TRUE(matches_reference(old[c],rows[i-1].at("next_prev_u").at(c)));
        StepTrace trace;
        auto result=planner.step_traced(trace,frame.state,frame.obstacles,frame.shift,frame.steer_now);
        ASSERT_EQ(draws,int(i+1));
        ASSERT_EQ(shape_of(trace.noise),batch);
        report->compare("noise",trace.noise.data(),json_field(f.original.at("noise").at(i),batch),true);
        f.compare(*report,"candidates",trace.candidates.data(),shape_of(trace.candidates),py.at("candidates"));
        Field shifted(controls);
        for (std::size_t t=0;t<T;++t) {
            const auto source=frame.shift ? std::min(t+1,T-1) : t;
            for (std::size_t c=0;c<2;++c) {
                const double limit=c==0 ? f.params.steer_max : f.params.a_max;
                shifted.values[t*2+c]=std::clamp(before.values[source*2+c],-limit,limit);
            }
        }
        report->compare("shift_candidate_zero",trace.candidates.data(),shifted);
        const auto& indices=trace.components.projection.value().idx;
        ASSERT_EQ(indices.shape(),(DenseArray<int,2>::Shape{K,T}));
        auto expected_indices=f.read(py.at("indices"));
        ASSERT_EQ(expected_indices.shape,(Shape{K,T}));
        for (std::size_t n=0;n<K*T;++n)
            if (indices.data()[n]!=expected_indices.values[n])
                FAIL()<<"projection "<<coordinate({K,T},n)<<" expected "<<expected_indices.values[n]
                      <<" actual "<<indices.data()[n];
        ASSERT_EQ(trace.components.terms.size(),py.at("parts").size());
        for (const auto& [key,field]:trace.components.terms)
            f.compare(*report,key,field.values.data(),field.shape,py.at("parts").at(key));
        ASSERT_TRUE(trace.components.side_active.empty());
        f.compare(*report,"stage",trace.stages.values.data(),trace.stages.shape,py.at("stage"));
        f.compare(*report,"ttc",trace.ttc.values.data(),trace.ttc.shape,py.at("ttc"));
        f.compare(*report,"smooth",trace.smoothness.data(),{trace.smoothness.size()},py.at("smooth"));
        f.compare(*report,"totals",trace.totals.data(),{trace.totals.size()},py.at("totals"));
        f.compare(*report,"weights",trace.weights.data(),{trace.weights.size()},py.at("weights"));
        ASSERT_EQ(planner.u.shape(),(DenseArray<double,2>::Shape{T,2}));
        const auto expected_mean=json_field(row.at("mean_controls"),controls);
        report->compare("mean_controls",planner.u.data(),expected_mean);
        double next[]{planner.prev_u.steer,planner.prev_u.accel};
        report->compare("prev_after",next,json_field(row.at("next_prev_u"),{2}));
        report->compare("prev_from_mean",next,Field({2},{planner.u.at({0,0}),planner.u.at({0,1})}));
        ASSERT_EQ(result.traj.size(),T+1);
        report->compare("state_input",result.traj.at(0).data(),json_field(row.at("state"),{4}));
        Array trajectory;
        for (const auto& state:result.traj) trajectory.insert(trajectory.end(),state.begin(),state.end());
        report->compare("trajectory",trajectory.data(),json_field(row.at("trajectory"),{T+1,4}));
        f.compare(*report,"steer_plan",result.steer_plan.data(),{result.steer_plan.size()},py.at("steer_plan"));
        report->scalar("steer",result.steer,row.at("steer"));
        report->scalar("accel",result.accel,row.at("accel"));
        report->scalar("speed",result.speed,py.at("speed"));
        report->scalar("cost",result.cost,row.at("cost"));
        report->scalar("min_ttc",result.min_ttc,vectors::number(row.at("min_ttc")));
        ASSERT_EQ(result.shield,row.at("shield").get<bool>());
        ASSERT_EQ(planner.idx.value(),row.at("projection_index").get<int>());
        ASSERT_EQ(planner.obs_mode,py.at("obs_mode").get<bool>());
        ASSERT_TRUE(py.at("side_memory").empty());
        ASSERT_TRUE(planner.side_memory.empty());
        ASSERT_EQ(planner.group.has_value(),frame.group.has_value());
        ASSERT_EQ(replay.calls,int(py.contains("arguments")));
        ASSERT_EQ(replay.clears,int(py.at("clear").get<bool>()));
        ASSERT_EQ(replay.query,frame.queries.size());
        if (i+1==rows.size()) {
            report->compare("last_u",planner.u.data(),expected_mean);
            report->compare("last_prev",next,json_field(row.at("next_prev_u"),{2}));
            std::cout<<std::setprecision(17)<<"final prev=["<<next[0]<<","<<next[1]
                     <<"] cost="<<result.cost<<" speed="<<result.speed<<" ttc="<<result.min_ttc<<"\n";
        }
        std::cout<<"callback "<<i+1<<" pass idx="<<*planner.idx<<" shield="<<result.shield
                 <<" shift="<<frame.shift<<" group_calls="<<replay.calls<<" clears="<<replay.clears<<"\n";
    }
    if (report) {
        ASSERT_EQ(clock_calls,0); // side_keep is off in the archived parameters.
        planner.noise_source={};
        MPPI fresh(f.track,f.params,2026);
        auto actual=planner.sample_noise(), expected=fresh.sample_noise();
        ASSERT_EQ(shape_of(actual),shape_of(expected));
        report->compare("rng_after",actual.data(),Field(batch,Array(expected.data(),expected.data()+K*T*2)),true);
    }
}

TEST(Continuous, MissingObservationsReleaseShieldAndExpireMemory) {
    const auto ref=vectors::load(CONTINUOUS_FIXTURE);
    const auto& extra=ref.at("transition");
    TrackGeometry track(ref.at("x"),ref.at("y"),ref.at("speed"),ref.at("wall"),ref.at("wall"));
    double now=0.;
    int ticks=0;
    MPPI planner(track,read_params(extra.at("params")),2026,[&]{++ticks; return now;});
    // The supplemental Python sequence uses a GroupPlanner returning None.
    test::ReplayPlanner boundary;
    planner.bind_group_planner(boundary,[](const GroupPlan&,const Field&) -> Field {
        throw std::logic_error("unexpected dref request for empty plan");
    });
    planner.noise_source=[](const NoiseRequest& r){ return Noise({r.samples,r.horizon,2}); };
    auto s=extra.at("state").get<Array>();
    Report report;
    for (const auto& row:extra.at("steps")) {
        ++report.callback;
        SCOPED_TRACE(report.callback);
        now=row.at("time");
        std::vector<Obstacle> observations;
        for (const auto& o:row.at("obstacles")) observations.push_back({o[0],o[1],o[2],o[3],o[4],o[5]});
        const auto calls=boundary.calls, clears=boundary.clears;
        auto result=planner.step({s[0],s[1],s[2],s[3]},observations,false,0.);
        ASSERT_EQ(boundary.calls-calls,row.at("calls").get<int>());
        ASSERT_EQ(boundary.clears-clears,int(row.at("clear").get<bool>()));
        ASSERT_EQ(result.shield,row.at("shield").get<bool>());
        ASSERT_EQ(planner.obs_mode,row.at("obs_mode").get<bool>());
        ASSERT_EQ(ticks,report.callback);
        ASSERT_EQ(planner.side_memory.size(),row.at("side").size());
        for (std::size_t j=0;j<planner.side_memory.size();++j) {
            const auto& m=planner.side_memory[j];
            auto values=box_values(m.obs);
            values.push_back(m.sign); values.push_back(m.time);
            report.compare("side_record",values.data(),json_field(row.at("side").at(j),{8}));
        }
    }
}

TEST(Continuous, ThirtyCallbacks) {
    Fixture f;
    Report report;
    std::vector<Inputs> frames;
    for (std::size_t i=0;i<f.original.at("steps").size();++i) frames.emplace_back(f,i);
    replay_sequence(f,frames,&report,nullptr);
    ASSERT_FALSE(HasFatalFailure());
    for (const auto& [key,m]:report.maxima)
        std::cout<<key<<" "<<std::setprecision(10)<<m.error<<" @"<<m.callback<<" "<<m.index<<"\n";
    if (std::getenv("MPPI_MEASURE_CONTINUOUS")) {
        replay_sequence(f,frames,nullptr,nullptr); // one independent 30-callback warm-up
        Array times;
        for (int run=0;run<3;++run) replay_sequence(f,frames,nullptr,&times);
        std::sort(times.begin(),times.end());
        auto percentile=[&](double p){return times.at(std::size_t(std::ceil(times.size()*p))-1);};
        std::cout<<"plain step ms n="<<times.size()<<" mean="<<std::accumulate(times.begin(),times.end(),0.)/times.size()
                 <<" p50="<<percentile(.5)<<" p95="<<percentile(.95)<<" p99="<<percentile(.99)
                 <<" max="<<times.back()<<"\n";
    }
}
} // namespace
