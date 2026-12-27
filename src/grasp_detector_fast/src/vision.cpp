#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace py = pybind11;
namespace {
using Pixel = cv::Vec3b;
using HSV = std::array<double, 6>;

struct Masks {
    cv::Mat1b red, blue;
    int nr = 0, nb = 0;
    explicit Masks(cv::Size size) : red(size), blue(size) {}
};

inline int label(Pixel hsv, const HSV &cfg) {
    if (hsv[1] < cfg[4] || hsv[2] < cfg[5]) return 0;
    if (hsv[0] <= cfg[0] || hsv[0] >= cfg[1]) return 1;
    return hsv[0] >= cfg[2] && hsv[0] <= cfg[3] ? 2 : 0;
}

// Run-length encoding is useful for flat surfaces. Compare every BGR byte,
// and switch to the dense path as soon as the run budget is exhausted.
bool runs(const cv::Mat3b &src, const HSV &cfg, Masks &m) {
    struct Run { int y, x, length; };
    std::vector<Run> spans;
    std::vector<Pixel> colors;
    const size_t limit = src.total()/32;
    for (int y=0; y<src.rows; ++y) {
        const Pixel *p=src[y];
        for (int x=0; x<src.cols;) {
            if (spans.size() >= limit || spans.size() > size_t(y+1)*32) return false;
            int end=x+1;
            // Equality with the preceding pixel implies equality to the run head.
            while (end+32<=src.cols && !std::memcmp(p+end-1,p+end,32*sizeof(Pixel))) end+=32;
            while (end<src.cols && p[end]==p[x]) ++end;
            spans.push_back({y,x,end-x});
            colors.push_back(p[x]);
            x=end;
        }
    }
    cv::Mat3b hsv;
    cv::cvtColor(cv::Mat(colors).reshape(3,1),hsv,cv::COLOR_BGR2HSV);
    for (size_t i=0; i<spans.size(); ++i) {
        auto [y,x,n]=spans[i];
        int c=label(hsv[0][i],cfg);
        std::memset(m.red[y]+x,c==1,n);
        std::memset(m.blue[y]+x,c==2,n);
        m.nr+=(c==1)*n;
        m.nb+=(c==2)*n;
    }
    return true;
}

void classify(const cv::Mat3b &src, const HSV &cfg, Masks &m) {
    if (runs(src,cfg,m)) return;
    // Convert and classify in small tiles to keep the HSV scratch space local.
    std::vector<cv::Vec2i> counts(src.rows);
    cv::parallel_for_(cv::Range(0,src.rows),[&](const cv::Range &r) {
        cv::Mat3b hsv;
        cv::cvtColor(src.rowRange(r.start,r.end),hsv,cv::COLOR_BGR2HSV);
        for (int y=r.start; y<r.end; ++y) {
            const Pixel *pixels=hsv[y-r.start];
            auto red=m.red[y], blue=m.blue[y];
            int nr=0, nb=0;
            for (int x=0; x<src.cols; ++x) {
                int c=label(pixels[x],cfg);
                nr+=(red[x]=c==1);
                nb+=(blue[x]=c==2);
            }
            counts[y]={nr,nb};
        }
    }, 16);
    for (auto row : counts) { m.nr+=row[0]; m.nb+=row[1]; }
}

// A single touching span per row proves 8-connectivity. For holes,
// disconnected spans or ties use OpenCV's original component ordering.
cv::Vec3d blob(const cv::Mat1b &mask, int count) {
    if (count==int(mask.total())) return {1.,(mask.cols-1)*.5/mask.cols,(mask.rows-1)*.5/mask.rows};
    cv::Mat1b clean;
    cv::morphologyEx(mask,clean,cv::MORPH_OPEN,cv::Mat());
    int last=-2, lo=0, hi=0, area=0;
    double sx=0, sy=0;
    for (int y=0; y<clean.rows; ++y) {
        const auto row=clean[y];
        auto start=static_cast<const uchar*>(std::memchr(row,1,clean.cols));
        if (!start) continue;
        int a=start-row;
        auto stop=static_cast<const uchar*>(std::memchr(start,0,clean.cols-a));
        int b=stop ? int(stop-row) : clean.cols;
        if ((stop && std::memchr(stop,1,clean.cols-b)) ||
            (area && (last+1!=y || a>hi || b<lo))) {
            cv::Mat labels, stats, centers;
            int n=cv::connectedComponentsWithStats(clean,labels,stats,centers,8);
            int best=1;
            for (int i=2;i<n;++i)
                if (stats.at<int>(i,4)>stats.at<int>(best,4)) best=i;
            return {double(stats.at<int>(best,4))/count,
                    centers.at<double>(best,0)/mask.cols,centers.at<double>(best,1)/mask.rows};
        }
        area+=b-a;
        sx+=(double(a)+b-1)*(b-a)*.5;
        sy+=double(y)*(b-a);
        last=y; lo=a; hi=b;
    }
    if (!area) return {0,0,0};
    return {double(area)/count, sx/area/mask.cols, sy/area/mask.rows};
}

struct Depth {
    int valid=0, near=0, far=0, joint=0;
    float median=std::numeric_limits<float>::quiet_NaN();
};

template<typename T>
Depth depth_stats(const cv::Mat_<T> &z, const cv::Mat1b &target,
                  float low, float high, float far, double min_valid) {
    Depth out;
    constexpr bool mm=std::is_same_v<T,uint16_t>;
    const auto valid=[](T v) { return v>0 && (mm ? v!=65535 : std::isfinite(v)); };
    const auto meters=[](T v) { return mm ? float(v)/1000.f : float(v); };
    const auto bytes=size_t(z.cols)*sizeof(T);
    bool uniform=!std::memcmp(z[0],z[0]+1,bytes-sizeof(T));
    for (int y=1; uniform && y<z.rows; ++y) uniform=!std::memcmp(z[0],z[y],bytes);
    if (uniform) {
        if (valid(z(0,0))) {
            out.valid=int(z.total());
            out.median=meters(z(0,0));
            if (out.median>=low && out.median<=high) {
                out.near=out.valid;
                out.joint=cv::countNonZero(target);
            }
            if (out.median>=far) out.far=out.valid;
            // Match NumPy's float32 addition for an even number of samples.
            if (out.valid%2==0) out.median=(out.median+out.median)*.5f;
        }
        return out;
    }
    // Many depth sensors quantise even their 32FC1 output. Count distinct
    // *exact* samples per stripe, without rounding or binning float values.
    // A collision triggers the general selection algorithm below.
    constexpr int buckets=1024;
    struct Stripe {
        Depth stats;
        std::array<int,buckets> counts{};
        std::array<T,buckets> keys{};
        bool collision=false;
    };
    int n=std::min(8,1+int(z.total()/12288));
    std::vector<Stripe> parts(n);
    cv::parallel_for_(cv::Range(0,n),[&](const cv::Range &range) {
        for (int i=range.start; i<range.end; ++i) {
            auto &part=parts[i];
            auto &d=part.stats;
            for (int y=i*z.rows/n; y<(i+1)*z.rows/n; ++y) {
                const auto row=z[y];
                const auto mask=target[y];
                for (int x=0; x<z.cols; ++x) {
                    const T v=row[x];
                    if (!valid(v)) continue;
                    ++d.valid;
                    float f=meters(v);
                    bool near=f>=low && f<=high;
                    d.near+=near;
                    d.far+=f>=far;
                    d.joint+=near & bool(mask[x]);
                    if (part.collision) continue;
                    uint32_t key=0;
                    std::memcpy(&key,&v,sizeof(v));
                    auto slot=(key*2654435761u)>>22;
                    if (!part.counts[slot]) part.keys[slot]=v;
                    else if (part.keys[slot]!=v) part.collision=true;
                    ++part.counts[slot];
                }
            }
        }
    });
    bool collision=false;
    for (auto &part:parts) {
        out.valid+=part.stats.valid; out.joint+=part.stats.joint;
        out.near+=part.stats.near; out.far+=part.stats.far;
        collision|=part.collision;
    }
    if (!out.valid || double(out.valid)/z.total()<min_valid) return out;
    int mid=out.valid/2;
    float a=0,b=0;
    if (!collision) {
        std::vector<std::pair<T,int>> frequencies;
        for (const auto &part:parts)
            for (int i=0; i<buckets; ++i)
                if (part.counts[i]) frequencies.emplace_back(part.keys[i],part.counts[i]);
        std::sort(frequencies.begin(),frequencies.end());
        int cumulative=0;
        for (auto [v,count]:frequencies) {
            cumulative+=count;
            if (cumulative>(out.valid-1)/2 && !a) a=meters(v);
            if (cumulative>mid) { b=meters(v); break; }
        }
    } else if constexpr (mm) {
        std::vector<int> bins(65536);
        for (int y=0; y<z.rows; ++y) {
            const auto row=z[y];
            for (int x=0; x<z.cols; ++x) ++bins[row[x]];
        }
        int cumulative=0;
        for (int i=1; i<65535; ++i) {
            cumulative+=bins[i];
            if (cumulative>(out.valid-1)/2 && !a) a=meters(i);
            if (cumulative>mid) { b=meters(i); break; }
        }
    } else {
        std::vector<float> values;
        values.reserve(out.valid);
        for (int y=0; y<z.rows; ++y) {
            const auto row=z[y];
            for (int x=0; x<z.cols; ++x)
                if (valid(row[x])) values.push_back(row[x]);
        }
        auto half=values.begin()+mid;
        std::nth_element(values.begin(),half,values.end());
        b=*half;
        a=out.valid%2 ? b : *std::max_element(values.begin(),half);
    }
    out.median=out.valid%2 ? b : (a+b)*.5f;
    return out;
}

py::tuple measure(py::array_t<uchar,0> color, py::array depth, HSV cfg,
                  double coverage, double share, double fraction, double separation,
                  float low, float high, float far, double min_valid) {
    if (color.ndim()!=3 || color.shape(2)!=3 || color.strides(2)!=1 ||
        color.strides(1)!=3 || color.strides(0)<3*color.shape(1) ||
        depth.ndim()!=2 || depth.shape(0)!=color.shape(0) || depth.shape(1)!=color.shape(1) ||
        depth.size()>INT_MAX || depth.size()<1 || depth.strides(1)!=depth.itemsize() ||
        depth.strides(0)<depth.shape(1)*depth.itemsize() || depth.strides(0)%depth.itemsize() ||
        reinterpret_cast<uintptr_t>(depth.data())%depth.itemsize())
        throw py::value_error("Invalid registered image layout");
    int h=depth.shape(0), w=depth.shape(1);
    cv::Mat3b bgr(h,w,(Pixel*)color.data(),color.strides(0));
    bool mm=py::array_t<uint16_t>::check_(depth);
    if (!mm && !py::array_t<float>::check_(depth)) throw py::value_error("Invalid depth type");
    void *data=const_cast<void*>(depth.data());
    size_t step=depth.strides(0);
    const char *name="UNKNOWN";
    double r,b;
    Depth stats;
    {
        py::gil_scoped_release release;
        Masks masks(bgr.size());
        classify(bgr,cfg,masks);
        r=double(masks.nr)/bgr.total(); b=double(masks.nb)/bgr.total();
        cv::Mat1b target;
        if (r>=coverage && blob(masks.red,masks.nr)[0]>=fraction) {
            name="RED"; target=masks.red;
        } else if (b>=coverage && blob(masks.blue,masks.nb)[0]>=fraction) {
            name="BLUE"; target=masks.blue;
        } else {
            if (std::min(r,b)>=share && r+b>=coverage) {
                auto red=blob(masks.red,masks.nr), blue=blob(masks.blue,masks.nb);
                double dx=red[1]-blue[1], dy=red[2]-blue[2];
                if (std::min(red[0],blue[0])>=fraction && std::sqrt(dx*dx+dy*dy)>=separation)
                    name="RED_BLUE";
            }
            cv::bitwise_or(masks.red,masks.blue,target);
        }
        if (mm) stats=depth_stats(cv::Mat1w(h,w,(uint16_t*)data,step),target,low,high,far,min_valid);
        else stats=depth_stats(cv::Mat1f(h,w,(float*)data,step),target,low,high,far,min_valid);
    }
    return py::make_tuple(name,r,b,stats.valid,stats.near,stats.far,stats.joint,stats.median);
}
} // namespace

PYBIND11_MODULE(_grasp_vision,m) {
    m.def("measure",&measure);
}
