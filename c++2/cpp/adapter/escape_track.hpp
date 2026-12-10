#pragma once
#include "stuck_release.hpp"
#include "mppi_racer/track_geometry.hpp"
namespace mppi_racer::b {
// TrackGeometry must outlive this callable. No geometry is copied or reimplemented.
// projector 함수는 주성호 담당
inline Projector projector(const TrackGeometry& track) {
 return [&track](double x,double y,int hint) {
  auto p=track.project(x,y,hint);return ProbeProjection{p.idx,p.s,p.d};
 };
}
}
