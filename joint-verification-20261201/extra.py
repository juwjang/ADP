"""Add test observers to copies of the pinned trace drivers and reuse fresh Release libraries."""
import os
import shlex
import subprocess
from pathlib import Path

out = Path(os.environ["OUT"])
base = Path(os.environ["BASE"])
scripts = Path(__file__).resolve().parent
src = base/"b2/c++2/cpp/test"
work = out/"observer-build"
work.mkdir()


def insert(source, key, replacement):
    assert source.count(key) == 1, key
    return source.replace(key, replacement)


cpp = (src/"phase2_trace.cpp").read_text()
cpp = insert(cpp, ' out.put("candidates"', '''
 if (!observe::final_ttc) throw std::runtime_error("missing final TTC");
 const auto& final=*observe::final_ttc;
 out.put("final_ttc",final.values.data(),final.values.size(),final.shape);
 observe::final_ttc.reset();
 const auto& indices=trace.components.projection.value().idx;
 Array ix(indices.data(),indices.data()+K*T);
 out.put("projection_idx",ix.data(),ix.size(),{K,T});
 Array side;
 for (const auto& rec:planner.side_memory) {
     const auto& ob=rec.obs;
     side.insert(side.end(),{ob.s_start,ob.s_end,ob.d_lo,ob.d_hi,ob.vs,ob.vd,rec.sign,rec.time});
 }
 out.put("side_memory",side.data(),side.size(),{planner.side_memory.size(),8});
 out.scalar("idx",planner.idx.value());
 out.scalar("obs_mode",planner.obs_mode);
 out.scalar("group_present",planner.group.has_value());
 out.put("candidates"''')
(work/"observed.cpp").write_text('#include "observe.hpp"\n'+cpp)

for n in (1, 2):
    a = base/f"a{n}/c++1/cpp"
    b = base/f"b{n}/c++2/cpp"
    build = out/f"release{n}"
    nm = subprocess.check_output(["nm", "-u", build/"a/CMakeFiles/mppi_core.dir/src/mppi_step.cpp.o"], text=True)
    symbol, = [line.split()[-1] for line in nm.splitlines() if "MPPI11stage_costs" in line]
    cmd = ["g++", "-std=gnu++17", "-O3", "-DNDEBUG", "-fno-fast-math", "-ffp-contract=off",
           f'-DSTAGE_SYMBOL="{symbol}"', *(["-DADP_PHASE2_TRACE"] if n == 2 else []),
           *["-I"+str(p) for p in (scripts, src, a/"src", a/"include", b/"include", b/"adapter")],
           str(work/"observed.cpp"), str(build/"libmppi_group.a"), str(build/"a/libmppi_core.a"),
           "-Wl,--wrap="+symbol, "-o", str(work/f"observed{n}")]
    print(shlex.join(cmd), flush=True)
    subprocess.run(cmd, check=True)

py = (src/"phase2_joint.py").read_text()
py = insert(py, '  def record_rollout', '''  frenet=ctrl._frenet
  def record_frenet(traj,idx):
   result=frenet(traj,idx)
   if len(traj)==p.samples:w.put('projection_idx',result[0])
   return result
  def record_rollout''')
py = insert(py, '   return c,ttc', '''   if len(traj)==1:
    assert ttc.shape==(1,p.horizon) and 'final_ttc' not in w.frame
    w.put('final_ttc',ttc)
   return c,ttc''')
py = insert(py, "[(ctrl,'_sample_noise'", "[(ctrl,'_frenet',record_frenet),(ctrl,'_sample_noise'")
py = insert(py, "  w.put('mean_controls'", """  w.put('idx',ctrl._idx);w.put('obs_mode',ctrl._obs_mode);w.put('group_present',ctrl._grp is not None)
  w.put('side_memory',np.asarray([list(m['obs'])+[m['sign'],m['t']] for m in ctrl._side_mem]).reshape(-1,8))
  w.put('mean_controls'""")
(work/"observed.py").write_text(py)
