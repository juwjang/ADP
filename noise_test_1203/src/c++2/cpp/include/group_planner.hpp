#pragma once
#include <limits>
#include <cmath>
#include "mppi_racer/interfaces.hpp"
namespace mppi_racer::b {
struct Options {
 double half_width=.15, range=9, gap=4, c_pref=.25, c_min=.1, kappa_max=1.1,
 shift_ay=6, release=3, w_clear=2, kappa_hard=1.35, clip_margin=.1,
 switch_margin=2, switch_lock=0, cl_thr=.15, cl_w=1000;
 int clip=0, switching=0, clearance=0, cl_release=0, force_side=0;
 int merge=0, ramp_k=0, diag=0, real=0, alt_diag=0;
 double hw_real=.1016, front=.435, rear=.105, err_shift=.62, err_speed=0, err_cap=0;
 double pair_w=0.0;
 double lock_override=std::numeric_limits<double>::infinity();
 double force_s0=0, force_s1=0;
 double os=0.0;
};
struct SearchSideDiag {
 double cost=1e300, clearance_cost=0, min_clearance=0, min_s=0;
 double real_clearance=0, err_margin=0, release_clearance=0;
 double body_clearance=0, directional_error=0, corridor_width=0;
 double applied_error=0; bool error_capped=false;
 unsigned complete=0, no_target=0, force=0, fixed=0, clip_ramp=0, curvature=0;
};
struct AltDiag {bool run=false, complete=false; int dir=0,reach=-1; double cost=NAN,cl_cost=NAN,min_clear=NAN,min_s=NAN,dd=NAN,L=NAN,kshift=NAN,cmem=NAN,ms=NAN;};
struct GroupDiag { bool active=false, free_run=false, real_active=false; SearchSideDiag search[2][2]; };
struct Corridor {double lo,hi,wall_lo,wall_hi,obs_lo,obs_hi;};
Corridor corridor_at(const Track&, double s, double d, const std::vector<Obstacle>&,
                     const std::vector<int>& sides, double half_width, double front, double rear);
double dref(const Array&, const Array&, double);
class GroupPlanner final : public mppi_racer::GroupPlanner {
 friend struct GroupPlannerTestAccess;
 const Track& tr_; Options p_;
 struct Memory {double s,d; int side;};
 std::vector<Memory> mem_;
 double diff(double,double) const;
 std::size_t index(double) const;
 std::pair<double,double> limits(double) const;
 double ramp(double,double,double,double,double,double) const;
public:
 GroupPlanner(const Track&, Options);
 void clear_memory() override {mem_.clear();}
 std::optional<GroupPlan> plan(double,double,double,const std::vector<Obstacle>&) override;
 const std::optional<GroupPlan>& last_plan() const {return last_;}
private:
 std::optional<GroupPlan> plan_impl(double,double,double,const std::vector<Obstacle>&);
 std::optional<GroupPlan> last_;
 double alt_[2]={1e300,1e300};
public:
 double alt_cost(int side_index) const {return alt_[side_index];}
 const GroupDiag& diag() const {return diag_;}
private:
 GroupDiag diag_; AltDiag ad_; int diag_force_first_=0; bool diag_first_remembered_=false; double diag_fixed_cost_=NAN;
public: const AltDiag& alt_diag() const {return ad_;}
};
}
