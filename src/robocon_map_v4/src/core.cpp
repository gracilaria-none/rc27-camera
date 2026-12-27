#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/eigen.h>
#include <Eigen/Geometry>
#include "geometry.hpp"
#include "packets.hpp"
#include "detections.hpp"
#include "imu.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <vector>

namespace py = pybind11;
using V = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
using Row = std::vector<double>;
using Rows = std::vector<Row>;
constexpr double rad = 3.141592653589793 / 180;

Q rz(double yaw) { return Q(Eigen::AngleAxisd(yaw, V::UnitZ())); }
Q rpy(const V &degrees) {
    return rz(degrees.z()*rad) * Eigen::AngleAxisd(degrees.y()*rad,V::UnitY())
        * Eigen::AngleAxisd(degrees.x()*rad,V::UnitX());
}
Q quaternion(const std::array<double,4> &q) {
    return Q(q[3],q[0],q[1],q[2]).normalized();
}
double heading(const Q &q) {
    V forward = q*V::UnitX();
    return std::atan2(forward.y(),forward.x());
}
struct Pose {
    double t = 0;
    V p = V::Zero();
    Q q = Q::Identity();
};
struct Track {
    int id, code, hits;
    V pos;
    double quality, last;
    // Optional shape, bottom and middle color IDs follow their own detection.
    std::array<double, 3> detail;
    int pending_code = -1, votes = 0;
    std::array<double, 3> pending_detail{};
    int frame = 0;
    py::dict record{};
    bool relabel=true, moved=true;
};

class Engine {
    Q mount, align;
    V bias = V::Zero(), gravity = V::Zero(), velocity = V::Zero(), prev = V::Zero();
    std::deque<Pose> history;
    Pose current;
    std::vector<Track> tracks;
    double gate;
    int required, serial = 0, frame = 0;
    // Reuse keyed metadata, but always return a distinct dictionary for a
    // snapshot. A pre-lift selection must not mutate with the next frame.
    const py::str key_x{"x"}, key_y{"y"}, key_z{"z"}, key_kind{"kind"}, key_hits{"hits"},
        key_confirmed{"confirmed"}, key_age{"age"}, key_current{"current"},
        key_last{"last_seen"}, key_confidence{"confidence"}, key_placement{"placement"};

    void save() {
        history.push_back(current);
        while (history.size()>2 && history[1].t<current.t-1.) history.pop_front();
    }
    Pose at(double t) const {
        if (history.empty() || t < history.front().t || t>current.t+.025)
            throw std::out_of_range("pose unavailable");
        auto it = std::lower_bound(history.begin(),history.end(),t,
            [](const Pose &p,double v){return p.t<v;});
        if (it==history.end()) return current;
        if (it==history.begin()) return *it;
        const auto &a = *(it-1);
        double f = (t-a.t)/(it->t-a.t);
        return {t, a.p+f*(it->p-a.p), a.q.slerp(f,it->q)};
    }
public:
    Engine(const V &mount_deg,double merge,int hits):
        mount(rpy(mount_deg)),gate(merge),required(hits) {}
    void clear_tracks() {
        tracks.clear();
        serial = 0;
    }
    void reset(bool clear) {
        history.clear();
        current = {};
        velocity.setZero();
        prev.setZero();
        if (clear) clear_tracks();
        else for (auto &obj: tracks) obj.quality *= .65;
    }
    void begin(double t,const V &pos,double yaw,const std::array<double,4> &q,const V &avg) {
        Q raw = quaternion(q)*mount.inverse();
        align = rz(yaw-heading(raw));
        current = {t,pos,align*raw};
        // Accept either signed gravity convention. Start on a level platform.
        double sign = (current.q*mount*avg).z()<0 ? -1. : 1.;
        gravity = V(0,0,sign*9.80665);
        bias = avg - (current.q*mount).inverse()*gravity;
        resume(t);
    }
    void resume(double t) {
        current.t=t;
        history.clear();
        velocity.setZero();
        prev.setZero();
        save();
    }
    void step(double t,const std::array<double,4> &q,const V &acc,bool stopped) {
        const double dt=t-current.t;
        if (dt<=0) return;
        current.q=align*quaternion(q)*mount.inverse();
        V a=current.q*mount*(acc-bias)-gravity;
        a.z()=0;  // XY dead reckoning only. Elevation comes from start/correction.
        if (stopped) { velocity.setZero(); a.setZero(); }
        else {
            V change=.5*(prev+a)*dt;
            current.p+=(velocity+.5*change)*dt;
            velocity+=change;
        }
        current.t=t;
        prev=a;
        save();
    }
    field::QuietWindow window;
    py::tuple sample(double t, const field::Quaternion &q, field::Triple acc, const field::Triple &gyro,
                     double sign, double duration, bool running, bool zupt, bool stopped) {
        for (auto &v:acc) v*=sign;
        auto [ready,quiet]=window.observe(t,q,acc,gyro,duration);
        if (running) step(t,q,V(acc.data()),stopped || (ready && zupt));
        return py::make_tuple(ready,quiet,current.p.x(),current.p.y());
    }
    // Called only in the running state for a fresh, ordered timestamp.
    // Delegate invalid and borderline samples before any state mutation.
    py::object running_sample(double t, double x, double y, double z, double w,
                              double ax, double ay, double az, double gx, double gy, double gz,
                              double sign, double duration, bool zupt, bool stopped) {
        double norm2 = x*x + y*y + z*z + w*w;
        if (!(norm2 > .640000000001 && norm2 < 1.439999999999) ||
            !std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az) ||
            !std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz)) return py::none();
        return sample(t,{x,y,z,w},{ax,ay,az},{gx,gy,gz},sign,duration,true,zupt,stopped);
    }
    void correct(double stamp,const V &pos,double yaw) {
        auto old=at(stamp);
        auto turn=rz(yaw-heading(old.q));
        current.p=pos+turn*(current.p-old.p);
        current.q=turn*current.q;
        align=turn*align;
        velocity=turn*velocity;
        prev=turn*prev;
        history.clear();
        save();
    }
    Row pose() const {
        auto &a=current.p;
        return {a.x(),a.y(),a.z(),heading(current.q),velocity.x(),velocity.y()};
    }
    std::pair<V, Eigen::Matrix3d> camera_frame(double t, const V &offset, const V &degrees) const {
        auto robot = at(t);
        Eigen::Matrix3d optical;
        optical << 0,0,1, -1,0,0, 0,-1,0;
        return {robot.p+robot.q*offset, (robot.q*rpy(degrees)).toRotationMatrix()*optical};
    }
    Rows project(double t,const Rows &rows,const V &offset,const V &degrees) const {
        auto [origin, camera] = camera_frame(t, offset, degrees);
        return transform(rows,origin,camera);
    }
    py::tuple project_frame(double t, const Rows &rows, const std::array<double,3> &offset,
                            const std::array<double,3> &degrees) const {
        const auto [origin,camera] = camera_frame(t, V(offset.data()), V(degrees.data()));
        return py::make_tuple(transform(rows,origin,camera), origin, camera);
    }
    py::tuple project_batch(double t, field::Measurements &batch, const std::array<double,3> &offset,
                            const std::array<double,3> &degrees) const {
        const auto [origin,camera]=camera_frame(t,V(offset.data()),V(degrees.data()));
        // Measurements belong to this callback. Compact invalid projections
        // in place and retain the layer metadata in each row.
        auto &rows=batch.rows;
        size_t accepted=0;
        for (size_t i=0; i<rows.size(); ++i) {
            auto &r=rows[i];
            if (r.size()!=5 && r.size()!=8) continue;
            V p=origin+camera*V(r[1],r[2],r[3]);
            if (!p.allFinite()) continue;
            r[1]=p.x(); r[2]=p.y(); r[3]=p.z();
            if (accepted!=i) rows[accepted]=std::move(r);
            ++accepted;
        }
        rows.resize(accepted);
        return py::make_tuple(origin,camera);
    }
    static Rows transform(const Rows &rows, const V &origin, const Eigen::Matrix3d &camera) {
        Rows result;
        result.reserve(rows.size());
        for (const auto &r: rows) {
            if (r.size()!=5 && r.size()!=8) continue;
            // ROS optical (right, down, forward) -> body (forward, left, up)
            V p=origin+camera*V(r[1],r[2],r[3]);
            // Preserve off-field detections: the UI should flag them, not lose them.
            if (!p.allFinite()) continue;
            result.push_back(r);
            auto &out = result.back();
            out[1]=p.x(); out[2]=p.y(); out[3]=p.z();
        }
        return result;
    }
    bool erase_track(int id) {
        auto it=std::find_if(tracks.begin(), tracks.end(), [id](const Track &a){return a.id==id;});
        if (it==tracks.end()) return false;
        tracks.erase(it);
        return true;
    }
    bool set_layers(int id, int code, double z, const std::array<double,3> &detail) {
        for (auto &a: tracks) if (a.id==id) {
            a.code=code;
            a.pos.z()=z;
            a.relabel=true;
            a.detail=detail;
            a.votes=0;
            // A pick is not a camera sighting. Keep the last observation time.
            return true;
        }
        return false;
    }
    void interrupt() {
        for (auto &a: tracks) a.votes=0;
    }
    void update(double t, const Rows &rows, int change_frames=1, double gap=.35) {
        ++frame;
        tracks.erase(std::remove_if(tracks.begin(),tracks.end(),[&](const Track &a){
            return a.hits<required && t-a.last>.6;
        }),tracks.end());

        // Resolve the closest pairs first. A changed color at the same location
        // is a new observation of that location, not a second permanent track.
        struct Pair { double dist; size_t row, track; };
        std::vector<Pair> pairs;
        pairs.reserve(rows.size());
        std::vector<int> matches(rows.size(),-1);
        std::vector<bool> taken(tracks.size(),false);
        bool conflict=false;
        for (size_t i=0; i<rows.size(); ++i) {
            const auto &r=rows[i];
            if (r.size()!=5 && r.size()!=8) continue;
            for (size_t j=0; j<tracks.size(); ++j) {
                const auto &a=tracks[j];
                if (a.last>=t || std::abs(r[3]-a.pos.z())>.45) continue;
                double dx=a.pos.x()-r[1], dy=a.pos.y()-r[2];
                if (std::abs(dx)>=gate || std::abs(dy)>=gate) continue;
                double d=std::hypot(dx,dy);
                if (d<gate) {
                    if (matches[i]>=0 || taken[j]) conflict=true;
                    matches[i]=static_cast<int>(j);
                    taken[j]=true;
                    pairs.push_back({d,i,j});
                }
            }
        }
        // Disjoint candidates have a unique assignment. For any conflict
        // restart the original stable distance ordering, including all ties.
        if (conflict) {
            std::stable_sort(pairs.begin(), pairs.end(), [](const Pair &a, const Pair &b){
                return a.dist<b.dist;
            });
            std::fill(matches.begin(),matches.end(),-1);
            std::fill(taken.begin(),taken.end(),false);
            for (const auto &pair: pairs) {
                if (taken[pair.track] || matches[pair.row]>=0) continue;
                matches[pair.row]=static_cast<int>(pair.track);
                taken[pair.track]=true;
            }
        }
        for (size_t i=0; i<rows.size(); ++i) {
            const auto &r=rows[i];
            if (r.size()!=5 && r.size()!=8) continue;
            int code=static_cast<int>(r[0]);
            V p(r[1],r[2],r[3]);
            std::array<double,3> detail{};
            if (r.size()==8) std::copy_n(r.begin()+5,3,detail.begin());
            if (matches[i]<0) {
                if (tracks.size()<256) {
                    tracks.push_back({++serial,code,1,p,r[4],t,detail});
                    tracks.back().frame=frame;
                }
                continue;
            }
            auto &a=tracks[matches[i]];
            bool consecutive = a.frame+1==frame && t-a.last<=gap;
            bool changed = a.code!=code || a.detail!=detail;
            if (a.hits<required) {
                if (!consecutive || changed) a.hits=0;
                a.code=code;
                a.detail=detail;
            } else if (changed) {
                if (!consecutive || code!=a.pending_code || detail!=a.pending_detail)
                    a.votes=0;
                a.pending_code=code;
                a.pending_detail=detail;
                if (++a.votes>=change_frames) {
                    a.code=code;
                    a.detail=detail;
                    a.pos.z()=p.z();
                    a.votes=0;
                }
            } else a.votes=0;
            if (changed && a.votes==0) a.relabel=true;
            double k=std::clamp(.45*r[4],.12,.45);
            if (a.votes) p.z()=a.pos.z();
            if (a.pos.x()!=p.x() || a.pos.y()!=p.y()) a.moved=true;
            a.pos+=k*(p-a.pos);
            a.quality=.75*a.quality+.25*r[4];
            a.frame=frame;
            a.last=t;
            ++a.hits;
        }
    }
    py::tuple snapshot(double t, bool active, const field::Sites &sites, const py::function &describe,
                       bool confirmed_only=false) {
        using namespace pybind11::literals;
        py::list result;
        py::dict counts("inside"_a=0,"overlap"_a=0,"outside"_a=0,"unknown"_a=0);
        for (auto &a:tracks) {
            double age=std::max(0.,t-a.last);
            bool confirmed=a.hits>=required;
            if (!confirmed && (confirmed_only || age>.6)) continue;
            if (a.relabel) {
                auto info=describe(a.code,a.detail[0],a.detail[1],a.detail[2]).cast<py::tuple>();
                a.record=py::dict("id"_a=a.id,"code"_a=a.code,"kind"_a=info[0],
                                  "name"_a=info[1],"layers"_a=info[2]);
                a.moved=true;
                a.relabel=false;
            }
            if (a.moved) {
                a.record[key_x]=a.pos.x();
                a.record[key_y]=a.pos.y();
                sites.annotate(a.record,a.pos.x(),a.pos.y(),a.record[key_kind]);
                a.moved=false;
            }
            auto row=py::reinterpret_steal<py::dict>(PyDict_Copy(a.record.ptr()));
            if (!row) throw py::error_already_set();
            bool current=active && confirmed && age<=.6;
            row[key_z]=a.pos.z();
            row[key_confidence]=a.quality*std::exp(-age/45.);
            row[key_age]=age; row[key_last]=t-age; row[key_hits]=a.hits;
            row[key_confirmed]=confirmed; row[key_current]=current;
            if (current && !confirmed_only) {
                auto label=row[key_placement];
                counts[label]=counts[label].cast<int>()+1;
            }
            result.append(row);
        }
        return py::make_tuple(result,counts);
    }
    Rows objects(double t) const {
        Rows out;
        out.reserve(tracks.size());
        for (auto &a: tracks) {
            double age=std::max(0.,t-a.last);
            if (a.hits<required && age>.6) continue;
            out.push_back({double(a.id),double(a.code),a.pos.x(),a.pos.y(),a.pos.z(),
                a.quality*std::exp(-age/45.),age,a.detail[0],a.detail[1],a.detail[2],
                double(a.hits),double(a.hits>=required)});
        }
        return out;
    }
};

PYBIND11_MODULE(_field_core_v4,m) {
    field::bind_geometry(m);
    field::bind_detections(m);
    py::class_<field::Writer>(m,"Writer",py::module_local())
        .def(py::init<>()).def("encode",&field::Writer::encode).def("packets",&field::Writer::packets);
    py::class_<Engine>(m,"Engine",py::module_local())
        .def(py::init<const V &,double,int>())
        .def("clear_tracks",&Engine::clear_tracks)
        .def("reset",&Engine::reset).def("begin",&Engine::begin)
        .def("sample",&Engine::sample)
        .def("running_sample",&Engine::running_sample)
        .def("quiet_samples",[](Engine &e){return e.window.contents();})
        .def("clear_window",[](Engine &e){e.window.clear();})
        .def("step",&Engine::step).def("resume",&Engine::resume)
        .def("correct",&Engine::correct).def("pose",&Engine::pose)
        .def("project_batch",&Engine::project_batch)
        .def("update_batch",[](Engine &e,double t,const field::Measurements &batch,int changes,double gap) {
            e.update(t,batch.rows,changes,gap);
        })
        .def("project_frame",&Engine::project_frame)
        .def("camera_frame",&Engine::camera_frame).def("project",&Engine::project)
        .def("erase_track",&Engine::erase_track).def("set_layers",&Engine::set_layers)
        .def("interrupt",&Engine::interrupt)
        .def("update",&Engine::update,py::arg("time"),py::arg("rows"),
             py::arg("change_frames")=1,py::arg("gap")=.35)
        .def("snapshot",&Engine::snapshot,py::arg("time"),py::arg("active"),
             py::arg("sites"),py::arg("describe"),py::arg("confirmed_only")=false)
        .def("objects",&Engine::objects);
}
