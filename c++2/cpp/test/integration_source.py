"""Build-directory-only adaptation of A's unchanged continuous assertions."""
from pathlib import Path
import sys
src=Path(sys.argv[1]).read_text()
src='#include "group_evaluator.hpp"\n'+src
src=src.replace('struct Replay : test::ReplayPlanner {','''struct Replay : test::ReplayPlanner {
    b::GroupPlanner actual;
    Replay(const Track& t,const MPPIParams& p):actual(t,options(p)) {}
    static b::Options options(const MPPIParams& p) {
        b::Options o;
        o.half_width=p.half_width;
        o.range=p.grp_range; o.gap=p.grp_gap;
        o.c_pref=p.grp_c_pref; o.c_min=p.grp_c_min;
        o.kappa_max=p.grp_kappa_max; o.shift_ay=p.grp_shift_ay;
        o.release=p.grp_release; o.clip=p.grp_clip;
        o.clip_margin=p.grp_clip_margin; o.switching=p.grp_switch;
        o.switch_margin=p.grp_switch_margin; o.switch_lock=p.grp_switch_lock;
        o.clearance=p.grp_clearance; o.cl_thr=p.grp_cl_thr; o.cl_w=p.grp_cl_w;
        return o;
    }
    void clear_memory() override { ++clears; actual.clear_memory(); }
''')
src=src.replace('return test::ReplayPlanner::plan(s,d,v,obs);','++calls; return actual.plan(s,d,v,obs);')
src=src.replace('return q.second;','''auto result=b::evaluate(plan,s);
        if(report)report->compare("actual_dref",result.values.data(),q.second);
        return result;''')
src=src.replace('Replay replay;','Replay replay(f.track.data(),f.params);')
Path(sys.argv[2]).write_text(src)

if len(sys.argv)>3:
 step=Path(sys.argv[3]).read_text()
 options=src[src.index("    static b::Options options"):src.index("    void clear_memory() override")]
 boundary="""struct ActualBoundary : test::ReplayPlanner {
 b::GroupPlanner actual;
 ActualBoundary(const Track& t,const MPPIParams& p):actual(t,options(p)) {}
 OPTIONS
 std::optional<GroupPlan> plan(double s,double d,double v,const std::vector<Obstacle>& obs) override {
  test::ReplayPlanner::plan(s,d,v,obs); return actual.plan(s,d,v,obs);
 }
 void clear_memory() override {++clears;actual.clear_memory();}
};
""".replace("OPTIONS",options)
 step='#include "group_evaluator.hpp"\n'+step
 step=step.replace('using test::ReplayPlanner;', 'using test::ReplayPlanner;\n'+boundary)
 step=step.replace('ReplayPlanner replay;','ActualBoundary replay(tr.data(),p);')
 step=step.replace('return refs;', 'return b::evaluate(plan,distances);')
 Path(sys.argv[4]).write_text(step)
