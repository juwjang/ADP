#pragma once

#include "mppi_racer/array.hpp"
#include "mppi_racer/types.hpp"
#include <initializer_list>
#include <utility>

namespace mppi_racer {
// Distance visible along the track centerline from each sampled point.
Array sight_distance(const Track& track, double max_dist = 15.0, int k_step = 5);

class TrackGeometry;

// Valid for the originating geometry's lifetime. Apply once from the serialized waypoint callback.
class PreparedSpeedProfile {
public:
    // PreparedSpeedProfile 함수는 이주환 담당
    PreparedSpeedProfile(PreparedSpeedProfile&& other) noexcept
        : owner_(std::exchange(other.owner_, nullptr)), values_(std::move(other.values_)) {}
private:
    friend class TrackGeometry;
    friend class MPPI;
    // PreparedSpeedProfile 함수는 이주환 담당
    PreparedSpeedProfile(TrackGeometry& owner, Array values) : owner_(&owner), values_(std::move(values)) {}
    TrackGeometry* owner_;
    Array values_;
};

struct Projection { int idx; double s, d; };

template<std::size_t Rank>
struct ProjectionBatch {
    DenseArray<int, Rank> idx;
    DenseArray<double, Rank> s, d;
};

class TrackGeometry {
public:
    TrackGeometry(const Array& x, const Array& y, const Array& vx,
                  const Array& left, const Array& right, double spacing = 0.1);
    TrackGeometry(const TrackGeometry&) = delete;
    TrackGeometry& operator=(const TrackGeometry&) = delete;
    // Original waypoint order, with the duplicated closing waypoint removed.
    PreparedSpeedProfile prepare_speed_profile(const Array& waypoint_vx);
    // 웨이포인트 속도를 재표본 점에 선형 보간한 값(prepare_speed_profile이 적용할 값과 같고, 적용하지는 않는다).
    Array resample_speed(const Array& waypoint_vx) const;
    // 곡률 규칙 속도 프로파일(재표본 점마다): min(v_top, sqrt(a_lat/|kappa|), cap[i])에서 시작해 고리를 따라
    // 앞 방향 가속(a_acc)·뒤 방향 감속(a_dec) 한도로 전파한다. cap은 비우거나(상한 없음) 재표본 점 수만큼 0 이상 값으로 준다
    // (무한대 = 그 점 상한 없음). 웨이포인트 속도는 cap으로 넘긴 만큼만 쓴다.
    PreparedSpeedProfile prepare_rule_profile(double a_lat, double a_acc, double a_dec, double v_top, const Array& cap = {});
    // data 함수는 이주환 담당
    const Track& data() const { return track_; }
    int locate(double x, double y) const;
    Projection project(double x, double y, int hint, int back = 3, int fwd = 12) const;
    double s_diff(double a, double b) const;

    // s_diff 함수는 이주환 담당
    template<std::size_t Rank>
    DenseArray<double, Rank> s_diff(const DenseArray<double, Rank>& a,
                                    const DenseArray<double, Rank>& b) const {
        const auto shape = broadcast_shape<Rank>({a.shape(), b.shape()});
        DenseArray<double, Rank> out(shape);
        for_each_index(shape, [&](const auto& index) {
            out.at(index) = s_diff(broadcast_at(a,index), broadcast_at(b,index));
        });
        return out;
    }

    // project 함수는 이주환 담당
    template<std::size_t Rank>
    ProjectionBatch<Rank> project(const DenseArray<double, Rank>& x,
                                  const DenseArray<double, Rank>& y,
                                  const DenseArray<int, Rank>& hint,
                                  int back = 3, int fwd = 12) const {
        const auto shape = broadcast_shape<Rank>({x.shape(), y.shape(), hint.shape()});
        ProjectionBatch<Rank> out{DenseArray<int, Rank>(shape),
                                  DenseArray<double, Rank>(shape), DenseArray<double, Rank>(shape)};
        for_each_index(shape, [&](const auto& index) {
            auto p = project(broadcast_at(x,index), broadcast_at(y,index),
                             broadcast_at(hint,index), back, fwd);
            out.idx.at(index) = p.idx;
            out.s.at(index) = p.s;
            out.d.at(index) = p.d;
        });
        return out;
    }

private:
    template<std::size_t Rank>
    using Shape = std::array<std::size_t, Rank>;

    // broadcast_shape 함수는 이주환 담당
    template<std::size_t Rank>
    static Shape<Rank> broadcast_shape(std::initializer_list<Shape<Rank>> inputs) {
        Shape<Rank> result;
        result.fill(1);
        for (const auto& shape : inputs) {
            for (std::size_t axis = 0; axis < Rank; ++axis) {
                if (result[axis] == 1) result[axis] = shape[axis];
                if (shape[axis] != 1 && shape[axis] != result[axis])
                    throw std::invalid_argument("incompatible track query shapes");
            }
        }
        return result;
    }

    // broadcast_at 함수는 이주환 담당
    template<class T, std::size_t Rank>
    static T broadcast_at(const DenseArray<T, Rank>& array, Shape<Rank> index) {
        for (std::size_t axis = 0; axis < Rank; ++axis)
            if (array.shape()[axis] == 1) index[axis] = 0;
        return array.at(index);
    }

    // for_each_index 함수는 이주환 담당
    template<std::size_t Rank, class Function>
    static void for_each_index(const Shape<Rank>& shape, Function visit) {
        if (std::find(shape.begin(), shape.end(), 0) != shape.end()) return;
        Shape<Rank> index{};
        while (true) {
            visit(index);
            std::size_t axis = Rank;
            while (axis > 0) {
                if (++index[axis-1] < shape[axis-1]) break;
                index[--axis] = 0;
            }
            if (axis == 0) return;
        }
    }

    friend class MPPI;
    Track track_{};
    Array waypoint_knots_;
    std::vector<std::array<int, 16>> candidates_;
};

}  // namespace mppi_racer
