#include <cmath>
#include "raw_confirm.hpp"
#include "cond_decel.hpp"
#include "escape_track.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
using namespace mppi_racer;
volatile double sink=0;
template<class F> void bench(const char* label,int n,F fn) {
 for(int i=0;i<100;++i)fn(i);
 Array times;
 for(int i=0;i<2000;++i) {
 auto a=std::chrono::steady_clock::now();fn(i+100);
 times.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-a).count());
 }
 std::sort(times.begin(),times.end());
 std::cout<<label<<","<<n<<","<<times[999]<<","<<times[1899]<<","<<times[1979]<<","<<times.back()<<"\n";
}
int main() {
 Array x,y;
 for(int i=0;i<120;++i){double a=2*3.14159265358979323846*i/120;x.push_back(10*cos(a));y.push_back(10*sin(a));}
 TrackGeometry tr(x,y,Array(120,4),Array(120,2),Array(120,2));
 auto project=b::projector(tr);auto& t=tr.data();
 std::cout<<"module,obstacles,p50_us,p95_us,p99_us,max_us\n";
 for(int n:{0,1,3,5}) {
 std::vector<Obstacle> obs;std::vector<std::array<double,4>> det;
 for(int i=0;i<n;++i){double s=1+i;obs.push_back({s,s+.3,-.2,.2,0,0});det.push_back({s,s+.3,-.2,.2});}
 b::RawConfirmer raw(t);
 bench("raw_update",n,[&](int i){raw.update(i*.025,det);sink=raw.candidates().size();});
 bench("merge",n,[&](int){sink=b::merge_obstacles(obs,obs,t).size();});
 bench("cond",n,[&](int){sink=b::cond_decel_cap(t,0,0,obs,.155,.29);});
 b::ShieldStuckRelease inactive({},.155,.29,.25,.33,1.5,.5);
 bench("escape_inactive",n,[&](int i){sink=inactive.consider(i*.025,{10,0,1.5707963267948966,0},0,0,0,false,1,.2,obs,t,project).value_or(0);});
 b::EscapeConfig c;c.hold_s=.001;
 b::ShieldStuckRelease active(c,.155,.29,.25,.33,1.5,.5);active.observe(0);
 bench("escape_probe",n,[&](int i){sink=active.consider(i*.025,{10,0,1.5707963267948966,0},0,0,0,true,1,.2,obs,t,project).value_or(0);});
 }
}
