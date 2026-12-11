// Offline observer of the fixed A library. No ROS endpoints or simulation.
#include "track.hpp"
#include "mppi.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <fstream>
#include <iostream>
using namespace mppi_racer;
using json=nlohmann::json;

int main(int argc,char** argv) {
    if (argc!=3) return 2;
    json source, queries, result;
    std::ifstream(argv[1]) >> source;
    std::ifstream(argv[2]) >> queries;
    Array x,y,v,l,r;
    for (const auto& w:source.at("global_traj_wpnts_iqp").at("wpnts")) {
        x.push_back(w.at("x_m")); y.push_back(w.at("y_m")); v.push_back(w.at("vx_mps"));
        l.push_back(w.at("d_left")); r.push_back(w.at("d_right"));
    }
    if (std::hypot(x.front()-x.back(),y.front()-y.back())<1e-3) {
        for (auto a:{&x,&y,&v,&l,&r}) a->pop_back();
    }
    result["input"]= {x,y,v,l,r};
    TrackGeometry geometry(x,y,v,l,r);
    PeriodicSpline spline(x,y);
    const auto& tr=geometry.data();
    result["knots"]=spline.knots(); result["length"]=tr.length; result["spacing"]=tr.spacing;
    result["n"]=tr.n; result["s"]=tr.s; result["x"]=tr.x; result["y"]=tr.y;
    result["yaw"]=tr.psi; result["curvature"]=tr.kappa; result["speed"]=tr.vx;
    result["left"]=tr.d_left; result["right"]=tr.d_right;
    for (double s:queries.at("spline_s")) result["xy_between"].push_back(spline.evaluate(s).position);
    for (const auto& q:queries.at("points")) {
        const double px=q[0],py=q[1]; const int hint=q[2];
        const auto p=geometry.project(px,py,hint);
        result["locate"].push_back(geometry.locate(px,py)); result["project_idx"].push_back(p.idx);
        result["project_s"].push_back(p.s); result["project_d"].push_back(p.d);
    }
    for (const auto& q:queries.at("diff_fractions"))
        result["s_diff"].push_back(geometry.s_diff(q[0].get<double>()*tr.length,q[1].get<double>()*tr.length));
    MPPI m(geometry,MPPIParams{},2026);
    for (const auto& q:queries.at("pp")) {
        State state{q[0],q[1],q[2],q[3]}; const int idx=q[4];
        result["pp_steer"].push_back(m.pp_steering_plan(state,0.,idx));
        std::vector<int> targets;
        auto guide=[&](double relative_s) {
            int j=(idx+int(std::llround(relative_s/tr.spacing)))%tr.n;
            targets.push_back(j);
            return 0.;
        };
        result["pp_guided_steer"].push_back(m.pp_steering_plan(state,0.,idx,0.,guide));
        result["pp_target_idx"].push_back(targets);
        for (int j:targets) result["pp_target_xy"].push_back({tr.x[j],tr.y[j]});
    }
    for (auto& speed:v) speed*=.7;
    m.apply_speed_profile(geometry.prepare_speed_profile(v));
    result["updated_speed"]=tr.vx; result["updated_x"]=tr.x;result["updated_y"]=tr.y;
    std::cout<<result;
}
