#pragma once
#include <limits>
#include <cmath>
#include "mppi_racer/interfaces.hpp"
namespace mppi_racer::b {
struct Options {
 double half_width=.15, range=9, gap=4, c_pref=.25, c_min=.1, kappa_max=1.1,
 shift_ay=6, release=3, w_clear=2, kappa_hard=1.35, clip_margin=.1,
 switch_margin=2, switch_lock=0, cl_thr=.15, cl_w=1000;
 // clip: 1/2 = clip the ramp and targets to the walls (1 also rejects), 3 = only delay a ramp start that would cut a wall,
 // 4 = as 3, but only the wall the ramp moves toward counts.
 // force_side (unit tests only, not a node parameter): every obstacle is passed on this side (1 left, -1 right).
 int clip=0, switching=0, clearance=0, cl_release=0, force_side=0;
 // One-time re-choice when an obstacle not in memory joins a locked group (0 = off):
 // new_margin: switch only if the free combination is cheaper by this much;
 // new_front: for that comparison only, measure wall clearance including the wall this far ahead (m);
 // new_move: skip the re-choice once the car has moved laterally more than this since the side was chosen (m).
 double new_margin=0, new_front=0, new_move=0;
 // commit 1: keep a locked side whose target vanished when the other side is out of reach;
 // commit 2: also keep a locked combination that only fails the curvature limit.
 // commit 3: as 2, also before the lock distance (only the reach check decides).
 int commit=0;
 // merge_cap 1: in a merged same-side run, an obstacle whose gap is narrower than the preferred clearance keeps its own target (the middle of its gap).
 int merge_cap=0;
 // tight_thr >0: for a same-side run of 2+ obstacles the car is already on that side of, lower the wall clearance threshold to this.
 double tight_thr=0;
 // tight_body 1: tight_thr only applies while the car body is already clear of the first obstacle on that side.
 int tight_body=0;
 // cl_each 1 (clearance only): every obstacle row pays cl_w*max(cl_thr-c,0) on its own (c after the merge shift), summed,
 // and the walls pay cl_w*max(thr-w,0) for the smallest wall clearance w along the path (thr lowered by tight_thr as before),
 // instead of a single cl_w*max(thr-min(obstacles,walls),0). A narrow gap then counts even when a wall is narrower still.
 int cl_each=0;
 // keep_line 1: for an obstacle that is alone in its group, the pass target never lies beyond the racing line (d 0).
 // The target is "c_pref beside the obstacle"; for an obstacle far from the line that point is past the line, on the
 // obstacle side, and the plan would pull the car toward an obstacle it clears anyway. Passing on the right the target
 // is at most 0, on the left at least 0. In a group of several the targets stay: they also place the car for the next one.
 // keep_line 2: the same, but the limit is the line or the car, whichever is nearer to the obstacle: a car already out
 // toward the obstacle is not pulled back to the line either.
 int keep_line=0;
 // tight_all 1 (with tight_thr and tight_body): the lowered wall threshold of a same-side run needs the car body to be
 // on that side of every obstacle of the run already, not only of the first. A first obstacle far on the other side
 // (the car is beside it anywhere) no longer discounts a squeeze past the later obstacles.
 int tight_all=0;
 // sliver_w >0: a box narrower in d than sliver_w (a sliver of a box not fully seen yet) is measured per side as grown
 // to sliver_w towards that side. A side that this closes (below 2*c_min) is dropped when the other side stays open
 // with the grown box and its target can be reached in the distance left. Targets keep the box as seen.
 double sliver_w=0;
 // sliver_geo 1: the side the grown sliver closes is also dropped when the other side is out of reach at the present
 // speed but within the steering limit (the ramp to it, ending 0.3 m before the box, plus the track curvature there).
 // sliver_geo 2: as 1, and the ramp at the profile speed (its least vx along the ramp, at most the present speed) keeps
 // its lateral acceleration (ramp curvature * speed^2) within shift_ay.
 int sliver_geo=0;
 // lock_roomier 1: inside the lock distance a cheaper free choice still replaces the held one when every obstacle whose side
 // changes keeps at least the clearance it had and one gains, each new side can be reached in the distance left (the shift
 // acceleration limit of the search) and it is no zigzag. The lock otherwise keeps the first look at an obstacle that came into view at the lock distance.
 int lock_roomier=0;
 // switch_reach 1: a switch outside the lock distance also needs every changed side reachable in the distance left
 // (the check of lock_roomier); the lock distance is fixed, so at speed a far switch can already be out of reach.
 int switch_reach=0;
 // keep_release 1: when the car centre passes the end of the last obstacle the plan has no rows left, while the car is
 // still beside it and the release ramp back to the line is not driven yet. Keep the rest of the last plan made with
 // obstacles, measured from the car (no sides), until the car reaches its end.
 int keep_release=0;
 // exit_reach 1: the room of a side also counts the walls past the box end. The car stays out until its rear clears the box
 // end plus exit_ms (the MPPI s margin): those walls count as if beside the box. Then, over the release length, it comes
 // back no faster than the shift limit of the search: a wall y m on counts plus shift_ay*y^2/(pi^2 v^2).
 // exit_reach 2: the same, the way back counted at the fastest speed of the applied profile over it (the car drives
 // there at the profile speed; the speed now is only for the ramp in front of the box).
 // exit_reach 3: as 1, but the walls past the box narrow a side only when the other side keeps the full clearance
 // (c_pref) with its walls past the box: they steer toward a roomy side. When both are tight, the walls beside the box.
 int exit_reach=0;double exit_ms=.4;
 // roomy_margin >0: far switch margin while every locked obstacle keeps c_pref on its held side (a tight held side keeps switch_margin).
 double roomy_margin=0;
 // commit_fit 1: the commit fallback target is only made while the car fits through the remaining gap.
 int commit_fit=0;
 // switch_hold >1: a far side switch happens only after the same other combination wins this many planning cycles in a row.
 int switch_hold=0;
 double allow_dec=4.;         // braking assumed when working out speed_allow (m/s^2)
 // kappa_soft 1: a path curvature between kappa_max and kappa_hard is penalised instead of rejected; only above kappa_hard is it rejected.
 int kappa_soft=0;
 // switch_prog >0: no far switch to a tighter side once the car is this fraction of the way to the nearest locked target.
 double switch_prog=0;
 // lock_break >0: inside the lock distance, a held combination with a side change sharper than kappa_hard (a zigzag)
 // is dropped for a free choice without one that costs this much less.
 double lock_break=0;
 // no_zigzag 1: a chosen combination (held or free) with a zigzag is replaced by the cheapest one without,
 // whatever the cost, when every changed side can still be reached. 2: as 1, the shift measured over the ramp
 // the search draws (the gap less 0.3 m off each box) instead of the whole gap.
 // no_zigzag 3: a zigzag is a body shift between neighbouring boxes (box edges and the half width, no clearance)
 // larger than two full-lock arcs (radius 1/kappa_hard) make in the gap between them; none for a gap of 2/kappa_hard or more.
 // A box narrower than sliver_w (not fully seen yet) is taken as reaching sliver_w toward the side passed.
 // no_zigzag 4: as 3, with c_min (the clearance the search keeps) added on each side of the shift.
 int no_zigzag=0;
 // reach_geo 1: lock_roomier and no_zigzag leave a held side only for sides whose cosine ramp (ending 0.3 m before
 // the box) stays within the steering limit the road leaves (kappa_hard less the largest road curvature on the way).
 // 2: also skip, in the search, a first ramp toward a new obstacle that somewhere needs more curvature (road at the offset
 // plus ramp) than both the steering limit and the offset alone (searched again without, if none is left).
 // 3: also, when the first ramp of the chosen (held) combination needs that much, the free choice within the limit
 // (held rows checked too) replaces it; with none within the limit the choice stays.
 // 4: as 3, but not when a changed obstacle would lose target clearance (no move into a tighter gap).
 // 5: as 4, but the search does not check the first ramp when it first picks a side for a new obstacle: only the
 // replacement of a held choice (3, 4) uses the steering limit.
 int reach_geo=0;
 // geo_grade >0 (with reach_geo 3-5): the replacement of a held combination measures every shift of a plan (not the
 // way back to the line), not only the first. A candidate with every shift within the limit is taken as before (the
 // cheapest); with none, the one needing the least curvature past the limit replaces the held combination when it
 // needs less than (1-geo_grade) times as much (0<=geo_grade<1) and no more than kappa_hard past the limit.
 double geo_grade=0;
 // between_fit 1: the shared target of between is the middle of the car-centre range (half width + c_min clear) that
 // every box of the two same-side runs leaves; with no such range only the two boxes of the gap take the gap middle.
 int between_fit=0;
 // merge_stage 1 (with merge): a same-side run whose target is set by a later box ramps once to that target, ending
 // before the box that sets it, instead of ending before the first box of the run, when along the ramp every box
 // before it keeps its own target. Not with clip 1/2.
 int merge_stage=0;
 // reach_grade >0 (with switch_reach): a far switch switch_reach blocks is still made when the plan's worst shift
 // (length the shift needs at shift_ay over the length it has) is below (1-reach_grade) times the held plan's.
 double reach_grade=0;
 // between 1: two neighbouring boxes passed on the two sides of the gap between them (above the lower one, below the
 // upper one) closer along s than the car body (front+rear) share one target, the middle of the gap between them, with
 // each clearance taken at it; such a pair is no zigzag for lock_break and lock_roomier.
 int between=0;
 // exit_hold 1: with commit, a locked side whose target the walls past the box (exit_reach) took away is kept, aimed at
 // the walls beside the box, while the other side is out of reach (the commit fallback otherwise measures the narrowed walls).
 // exit_hold 2: as 1, and exit_reach 3 narrows a held side only when the other side keeps 2*c_pref+0.05 past the box
 // (a 0.05 m hysteresis: box extents jitter by about a centimetre).
 int exit_hold=0;
 int merge=0, ramp_k=0, diag=0, real=0, alt_diag=0;
 double hw_real=.1016, front=.435, rear=.105, err_shift=.62, err_speed=0, err_cap=0;
 double pair_w=0.0;
 double lock_override=std::numeric_limits<double>::infinity();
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
 struct Memory {double s,d; int side; double at=0;};   // at: car lateral position when the side was chosen
 std::vector<Memory> mem_;
 double diff(double,double) const;
 std::size_t index(double) const;
 std::pair<double,double> limits(double) const;
 double ramp(double,double,double,double,double,double) const;
public:
 GroupPlanner(const Track&, Options);
 void clear_memory() override {mem_.clear();keep_.reset();}
 std::optional<GroupPlan> plan(double,double,double,const std::vector<Obstacle>&) override;
 const std::optional<GroupPlan>& last_plan() const {return last_;}
 // grp_forget: no obstacle in view, so the last plan no longer describes anything: drop it (and what was derived
 // from it); the side memory and the keep_release plan stay
 // GroupPlanner::forget_plan 함수는 장주원 담당
 void forget_plan() {last_.reset();tight_.reset();roomy_=false;allow_=std::numeric_limits<double>::infinity();hold_n_=0;hold_sides_.clear();}
 // true while the last plan passes every obstacle with the preferred clearance (no squeezed pass)
 bool roomy() const {return last_.has_value() && roomy_;}
 // the first obstacle of the plan whose chosen side keeps less than c_pref: {distance, gap target d, clearance}
 std::optional<std::array<double,3>> tight_next() const {return last_.has_value()?tight_:std::nullopt;}
 // the speed the car may have now so that every shift of the last plan can still be driven at the lateral
 // acceleration limit (braking at allow_dec until the shift starts); infinity without a plan
 double speed_allow() const {return last_.has_value()?allow_:std::numeric_limits<double>::infinity();}
private:
 std::optional<GroupPlan> plan_impl(double,double,double,const std::vector<Obstacle>&);
 std::optional<GroupPlan> last_;
 std::optional<GroupPlan> keep_;double keep_cs_=0;   // keep_release: the last plan made with obstacles and the car s then
 std::optional<std::array<double,3>> tight_;
 bool roomy_=false;double allow_=std::numeric_limits<double>::infinity();
 std::vector<int> hold_sides_;int hold_n_=0;   // switch_hold: the pending other combination and its consecutive wins
 double alt_[2]={1e300,1e300};
public:
 double alt_cost(int side_index) const {return alt_[side_index];}
 const GroupDiag& diag() const {return diag_;}
private:
 GroupDiag diag_; AltDiag ad_; int diag_force_first_=0; bool diag_first_remembered_=false; double diag_fixed_cost_=NAN;
public: const AltDiag& alt_diag() const {return ad_;}
};
}
