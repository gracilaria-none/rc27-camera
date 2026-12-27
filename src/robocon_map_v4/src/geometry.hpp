#pragma once
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <Eigen/Core>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace field {
namespace py = pybind11;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Point = std::array<double, 2>;

// Keep the same 9 x 3 rays and monotone-chain hull as the original display.
// Deletion always uses all five 3-D planes, never this drawing.
class Frustum {
    Vec origin;
    Mat rotation;
    Eigen::Matrix<double,5,3> normals, absolute;
    double fx, fy, cx, cy, near, far, clearance;
    double left, right, up, down;


    static void append(std::vector<Point>& out, size_t start, const Point& p) {
        while (out.size() >= start+2) {
            const auto &a=out[out.size()-2], &b=out.back();
            if ((b[0]-a[0])*(p[1]-a[1]) > (b[1]-a[1])*(p[0]-a[0])) break;
            out.pop_back();
        }
        out.push_back(p);
    }
public:
    Frustum(const Vec &o, const Mat &r, int w, int h,
            double fx_, double fy_, double cx_, double cy_,
            double margin, double near_, double far_, double clearance_):
        origin(o), rotation(r), fx(fx_), fy(fy_), cx(cx_), cy(cy_),
        near(near_), far(far_), clearance(clearance_) {
        const Mat err = (r.transpose()*r - Mat::Identity()).cwiseAbs();
        if (!o.allFinite() || !err.allFinite() ||
            (err.array() > (Mat::Ones()+Mat::Identity()).array()*1e-5).any() ||
            !(fx>0 && fy>0 && std::isfinite(fx) && std::isfinite(fy) &&
              cx>=0 && cy>=0 && cx<w && cy<h && margin>=0 &&
              2*margin<std::min(w,h)-1 && near>0 && near<far &&
              std::isfinite(far) && clearance>=0 && std::isfinite(clearance)))
            throw std::invalid_argument("invalid camera calibration");
        left=(margin-cx)/fx; right=(w-1-margin-cx)/fx;
        up=(margin-cy)/fy; down=(h-1-margin-cy)/fy;
        Eigen::Matrix<double,5,3> planes;
        planes << 1,0,-left, -1,0,right, 0,1,-up, 0,-1,down, 0,0,1;
        normals=planes*r.transpose();
        absolute=normals.cwiseAbs();
    }
    std::vector<Point> polygon() const {
        std::array<Point,54> corners;
        size_t k=0;
        for (int i=0;i<=8;i++) {
            double u=i==8 ? right : left+i*((right-left)/8);
            for (double v: {up, std::clamp(0.,up,down), down}) {
                Vec ray(u,v,1.), world=rotation*ray;
                for (double d: {near,far/std::sqrt((u*u+v*v)+1.)})
                    corners[k++]={world.x()*d+origin.x(),world.y()*d+origin.y()};
            }
        }
        std::sort(corners.begin(),corners.end());
        std::vector<Point> out;
        out.reserve(32);
        for (const auto &p: corners) append(out,0,p);
        out.pop_back();
        const auto start=out.size();
        for (auto it=corners.rbegin();it!=corners.rend();++it) append(out,start,*it);
        out.pop_back();
        return out;
    }
    py::object patch(double x, double y, double z, const std::string &kind,
                     const std::vector<std::array<double,5>> &boxes) const {
        Vec centre=Vec(x,y,z)-origin;
        if (!centre.allFinite()) return py::none();
        double half=kind=="cap" ? .1 : .175;
        double height=kind=="stack" ? .35 : kind=="tower" ? .45 :
            (kind=="cube" || kind=="cap") ? half : .50;
        if (kind=="tower") centre.z()-=.05;
        const Vec extent(half,half,height);
        const Eigen::Matrix<double,5,1> gaps=normals*centre-absolute*extent;
        if (gaps[4]<near || gaps.head<4>().minCoeff()<0 ||
            (centre.cwiseAbs()+extent).norm()>far) return py::none();
        const Vec p=rotation.transpose()*centre;
        double u=cx+fx*p.x()/p.z(), v=cy+fy*p.y()/p.z();
        double du=fx*half*.33/p.z(), dv=fy*half*.33/p.z();
        for (const auto &[distance,l,t,r,b]: boxes)
            if (distance<=p.z()+clearance && l<=u+du && r>=u-du &&
                t<=v+dv && b>=v-dv) return py::none();
        return py::make_tuple(u-du,u+du,v-dv,v+dv,p.z()+clearance,std::max(10.,2*far));
    }
};

class Sites {
    std::vector<Point> sites;
    std::vector<py::str> names;
    double size, tolerance;
    py::dict widths;
    py::object round = py::module_::import("builtins").attr("round");
    py::str inside{"inside"}, overlap{"overlap"}, outside{"outside"}, unknown{"unknown"}, empty{""};
    py::str placement{"placement"}, site{"site"}, margin{"margin_m"}, estimated{"estimated"};
public:
    Sites(std::vector<Point> s, std::vector<py::str> n, double side, double tol, py::dict widths_):
        sites(std::move(s)), names(std::move(n)), size(side), tolerance(tol), widths(std::move(widths_)) {
        if (sites.empty() || sites.size()!=names.size()) throw std::invalid_argument("invalid sites");
    }
    void annotate(py::dict &out, double x, double y, const py::handle &kind) const {
        out[estimated]=py::bool_(true);
        if (!widths.contains(kind) || !std::isfinite(x) || !std::isfinite(y)) {
            out[placement]=unknown; out[site]=empty; out[margin]=py::none();
            return;
        }
        double width=py::cast<double>(widths[kind]);
        auto [i,d]=closest(x,y);
        // Match Python round at both contact boundaries, including ties.
        auto value=round((size-width)/2-d,10);
        double m=py::cast<double>(value);
        out[placement]=m<=-width ? outside : m>=-tolerance ? inside : overlap;
        out[site]=m<=-width ? empty : names[i];
        out[margin]=value;
    }
    py::dict evaluate(double x, double y, const py::object &kind) const {
        py::dict out;
        annotate(out,x,y,kind);
        return out;
    }
    std::pair<size_t,double> closest(double x, double y) const {
        double best=std::numeric_limits<double>::infinity();
        size_t at=0;
        for (size_t i=0;i<sites.size();++i) {
            double d=std::max(std::abs(x-sites[i][0]),std::abs(y-sites[i][1]));
            if (d<best) { best=d; at=i; }
        }
        return {at,best};
    }
};

// Raw depth is a retained, strided view of the ROS buffer. The 7 x 7 grid
// follows linspace (including exact endpoints), nearest-even rounding, and
// the float32 comparison used by the full-frame NumPy implementation.
inline bool clear_patch(const py::array &raw, double scale, const std::array<double,6> &patch) {
    if (raw.ndim()!=2 || raw.shape(0)<1 || raw.shape(1)<1) return false;
    bool shorts = raw.dtype().kind()=='u' && raw.itemsize()==2;
    if (!shorts && !(raw.dtype().kind()=='f' && raw.itemsize()==4)) return false;
    bool swap = !py::cast<bool>(raw.dtype().attr("isnative"));
    auto [x0,x1,y0,y1,lower,upper]=patch;
    const double dx=(x1-x0)/6., dy=(y1-y0)/6.;
    int count=0;
    for (int i=0;i<7;++i) {
        double y=std::nearbyint(i==6 ? y1 : y0+i*dy);
        if (!(y>=0 && y<raw.shape(0))) return false;
        const auto *row=static_cast<const char *>(raw.data())+static_cast<py::ssize_t>(y)*raw.strides(0);
        for (int j=0;j<7;++j) {
            double x=std::nearbyint(j==6 ? x1 : x0+j*dx);
            if (!(x>=0 && x<raw.shape(1))) return false;
            const auto *addr=row+static_cast<py::ssize_t>(x)*raw.strides(1);
            float z;
            if (shorts) {
                uint16_t d;
                std::memcpy(&d,addr,sizeof(d));
                if (swap) d=__builtin_bswap16(d);
                if (d==65535) continue;
                z=d;
            } else {
                uint32_t d;
                std::memcpy(&d,addr,sizeof(d));
                if (swap) d=__builtin_bswap32(d);
                std::memcpy(&z,&d,sizeof(z));
            }
            z*=static_cast<float>(scale);
            if (z>static_cast<float>(lower) && z<static_cast<float>(upper)) ++count;
        }
    }
    return count>=45;
}

inline void bind_geometry(py::module_ &m) {
    m.def("clear_patch",&clear_patch);
    py::class_<Frustum>(m,"Frustum",py::module_local())
        .def(py::init<const Vec&,const Eigen::Ref<const Mat>&,int,int,double,double,double,double,
                      double,double,double,double>())
        .def("polygon",&Frustum::polygon)
        .def("patch",&Frustum::patch);
    py::class_<Sites>(m,"Sites",py::module_local())
         .def(py::init<std::vector<Point>,std::vector<py::str>,double,double,py::dict>())
        .def("evaluate",&Sites::evaluate);
}
}  // namespace field
