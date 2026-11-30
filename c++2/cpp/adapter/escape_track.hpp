#pragma once
#include "stuck_release.hpp"
#include "track.hpp"
namespace mppi_racer::b {
// TrackGeometry must outlive this callable. No geometry is copied or reimplemented.
inline Projector projector(const TrackGeometry& track) {
 return [&track](double x,double y,int hint) {
  auto p=track.project(x,y,hint);return ProbeProjection{p.idx,p.s,p.d};
 };
}
}
