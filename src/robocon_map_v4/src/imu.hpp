#pragma once
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <array>
#include <cmath>
#include <deque>

namespace field {
namespace py = pybind11;
using Triple = std::array<double,3>;
using Quaternion = std::array<double,4>;

// Keep calibration samples native during 100 Hz operation. Python receives the
// window only at initialization so the original summation and bias are retained.
class QuietWindow {
    struct Sample { double t; Quaternion q; Triple acc; };
    std::deque<Sample> samples;
    static double norm(const Triple &a, double around, double limit) {
        double d=std::hypot(a[0],a[1],a[2]);
        if (std::abs(std::abs(d-around)-limit)<1e-13)
            return py::cast<double>(py::module_::import("math").attr("hypot")(a[0],a[1],a[2]));
        return d;
    }
public:
    void clear() { samples.clear(); }
    py::list contents() const {
        py::list out;
        for (const auto &s:samples) out.append(py::make_tuple(s.t,s.q,s.acc));
        return out;
    }
    std::pair<bool,bool> observe(double t, const Quaternion &q, const Triple &a,
                                 const Triple &gyro, double seconds) {
        bool quiet=norm(gyro,0.,.035)<.035 && std::abs(norm(a,9.81,.24)-9.81)<.24;
        if (quiet) {
            if (!samples.empty()) {
                const auto &b=samples.front().acc;
                if (norm({a[0]-b[0],a[1]-b[1],a[2]-b[2]},0.,.22)>.22) clear();
            }
            if (samples.size()==500) samples.pop_front();
            samples.push_back({t,q,a});
            while (samples.size()>1 && t-samples[1].t>=seconds) samples.pop_front();
        } else clear();
        return {samples.size()>=5 && t-samples.front().t>=seconds,quiet};
    }
};
}
