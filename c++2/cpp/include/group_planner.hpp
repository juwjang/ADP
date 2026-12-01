#pragma once
#include <limits>
#include "mppi_racer/interfaces.hpp"
namespace mppi_racer::b {
struct Options {
 double half_width=.15, range=9, gap=4, c_pref=.25, c_min=.1, kappa_max=1.1,
 shift_ay=6, release=3, w_clear=2, kappa_hard=1.35, clip_margin=.1,
 switch_margin=2, switch_lock=0, cl_thr=.15, cl_w=1000;
 int clip=0, switching=0, clearance=0;
 int merge=0, ramp_k=0;
 double pair_w=0.0;
 double lock_override=std::numeric_limits<double>::infinity();
};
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
};
}
