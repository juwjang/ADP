"""Read concrete planner parameters and emit one receipt per successful H3 combination."""
import json
import os
import shlex
import subprocess
from pathlib import Path

out = Path(os.environ["OUT"])
base = Path(os.environ["BASE"])
work = out/"core-probe"
work.mkdir()
build = out/"release2"
entry, = [e for e in json.loads((build/"compile_commands.json").read_text()) if e["file"].endswith("/control_core_test.cpp")]
src = Path(entry["file"]).read_text()
key = "struct ControlCoreTestAccess {"
assert src.count(key) == 1
src = '#include "mppi.hpp"\n'+src.replace(key,key+'''
 static const MPPI* actual(const ControlCore& c){ return dynamic_cast<const MPPI*>(c.planner_.get()); }
''')
key = "  const int before=calls;"
assert src.count(key)==1
src = src.replace(key, '''  std::cout << "injection reached stage=" << stage << " fault=" << fault
            << " hits=" << failures << " stop=" << result->stop << " latched=" << c.faulted() << "\\n";
'''+key)
src += '''
TEST(Inspection, ConcretePlannerValues) {
 for (bool y:{false,true}) {
  MPPIParams p; b::NodeConfig c;
  if(y){p.grp_plan=1;p.grp_clearance=1;p.margin_squeeze=1;p.squeeze_floor_d=.05;
        p.bounds_margin=.08;p.grp_cl_w=50.;p.grp_c_min=.05;c.grp_merge=1;c.grp_ramp_k=1;}
  b::ControlCore core(p,c);Fixture fixture;ASSERT_TRUE(fixture.load(core));
  auto* planner=b::ControlCoreTestAccess::actual(core);ASSERT_NE(planner,nullptr);
  const auto& v=planner->params;
  EXPECT_EQ(v.grp_plan,int(y));EXPECT_EQ(v.margin_squeeze,int(y));
  EXPECT_EQ(v.squeeze_floor_d,y?.05:.10);EXPECT_EQ(v.squeeze_slack,.04);
  EXPECT_EQ(v.bounds_margin,y?.08:.10);
  auto group=b::GroupPlannerTestAccess::options(*core.group());
  EXPECT_EQ(group.merge,int(y));EXPECT_EQ(group.ramp_k,int(y));EXPECT_EQ(group.pair_w,0.);
  EXPECT_EQ(group.clearance,int(y));EXPECT_EQ(group.cl_w,y?50.:1000.);
  EXPECT_EQ(group.c_min,y?.05:.10);EXPECT_EQ(group.clip,0);EXPECT_EQ(group.clip_margin,.10);
 }
}
'''
source = work/"core_probe.cpp"; source.write_text(src)
cmd = shlex.split(entry["command"])
old_obj = cmd[cmd.index("-o")+1]
cmd[cmd.index("-o")+1] = str(work/"probe.o")
cmd[cmd.index(entry["file"])] = str(source)
cmd.insert(1,"-I"+str(base/"a2/c++1/cpp/src"))
subprocess.run(cmd,cwd=build,check=True)
link = shlex.split((build/"CMakeFiles/control_core_tests.dir/link.txt").read_text())
link[link.index(old_obj)] = str(work/"probe.o")
exe = work/"probe"
link[link.index("-o")+1] = str(exe)
subprocess.run(link,cwd=build,check=True)
subprocess.run([exe,"--gtest_filter=Inspection.*:Control.H3MalformedResponseMatrixKeepsStopLatched"],check=True)
