#pragma once
#include "mppi_racer/track_geometry.hpp"
#include "mppi_racer/types.hpp"
#include <cmath>
#include <optional>
#include <utility>
#include <vector>
namespace mppi_racer::b {
// arc_escape (12/6): a car standing at a box can often still drive round it, but the MPPI keeps choosing to stand
// (its soft margins cost more than standing, and a standing rollout sees only a few cm). This looks for two
// constant-curvature arcs from the standing pose past the boxes ahead, with the real body and a margin.
// 12/6 fx105: the steering turns at a finite rate (krate, curvature per metre, from kappa0), so a way that needs the
// wheels thrown over at once is not taken; cap > 0 stops preferring more room above margin + cap and then keeps to the
// turn of k1_pref (the way already being driven), so the way chosen tick after tick does not flip.
struct ArcEscapeOptions {
 double kappa_max=1.35,front=.435,rear=.105,half_width=.1016,margin=.03,step=.05,first_max=1.5,second_max=2.5,
        goal_extra=.3,look=3.,behind=1.,min_box=.25,heading_max=.8;
 int kappas=13;
 double kappa0=NAN,krate=0,cap=0,k1_pref=NAN,pref_w=.02;
 // fx107: goal_link > 0 puts the goal behind the first group of boxes ahead (boxes within goal_link m of each other),
 // not behind the farthest box in view (12/6 test, lap 6: 4 s at 1 m/s past a second box the MPPI would take at 3-4 m/s)
 double goal_link=0;
 bool first_only=false;   // any way at all will do (the guard asks only whether there is one)
};
struct ArcEscape {
 double k1=0,l1=0,k2=0,clearance=0,goal_ds=0;   // goal_ds 0: no box ahead, nothing to drive round
};
// Pose in Frenet terms: s, d and heading relative to the track. The free path with the largest clearance, or none.
std::optional<ArcEscape> find_arc_escape(const TrackGeometry& tr,double s,double d,double heading,
                                         const std::vector<Obstacle>& obs,const ArcEscapeOptions& o);
// Clearance of one pose (body to the nearest box or wall, negative when touching); boxes as find_arc_escape grows them.
double arc_escape_clearance(const TrackGeometry& tr,double s0,double d0,double s,double d,double heading,
                            const std::vector<Obstacle>& obs,const ArcEscapeOptions& o);
// Guard: drive dist metres on curvature k (ramped from kappa0 at krate) and ask whether a way past the boxes ahead
// is left from there. True too when nothing is ahead; false when the drive itself touches.
// fx106 memory: a box seen edge-on or through a gap shrinks to a sliver for a few ticks (12/6 test, lap 6: 28 cm -> 1 cm,
// and the sliver grown away from the car put the box on the wrong side). Each box seen now is merged into a remembered
// box it overlaps (within near m in s and d) as the union of both; boxes not seen for keep s are dropped. Returns the
// remembered boxes (the boxes do not move within a lap).
using ArcEscapeMemory=std::vector<std::pair<Obstacle,double>>;
std::vector<Obstacle> arc_escape_remember(const TrackGeometry& tr,ArcEscapeMemory& mem,const std::vector<Obstacle>& seen,
                                          double now,double keep,double near=.2);
bool arc_escape_way_after(const TrackGeometry& tr,double s,double d,double heading,double k,double dist,
                          const std::vector<Obstacle>& obs,const ArcEscapeOptions& o);
}
