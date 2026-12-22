#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/eigen.h>
#include <Eigen/Geometry>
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
};

class Engine {
    Q mount, align;
    V bias = V::Zero(), gravity = V::Zero(), velocity = V::Zero(), prev = V::Zero();
    std::deque<Pose> history;
    Pose current;
    std::vector<Track> tracks;
    double gate;
    int required, serial = 0;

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
    void reset(bool clear) {
        history.clear();
        current = {};
        velocity.setZero();
        prev.setZero();
        if (clear) { tracks.clear(); serial=0; }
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
    Rows project(double t,const Rows &rows,const V &offset,const V &degrees) const {
        auto robot=at(t);
        Q camera=robot.q*rpy(degrees);
        V origin=robot.p+robot.q*offset;
        Rows result;
        for (const auto &r: rows) {
            if (r.size()!=5) continue;
            // ROS optical (right, down, forward) -> body (forward, left, up)
            V p=origin+camera*V(r[3],-r[1],-r[2]);
            if (p.allFinite() && p.x()>=0 && p.x()<=11 && p.y()>=0 && p.y()<=11)
                result.push_back({r[0],p.x(),p.y(),p.z(),r[4]});
        }
        return result;
    }
    void update(double t,const Rows &rows) {
        tracks.erase(std::remove_if(tracks.begin(),tracks.end(),[&](const Track &a){
            return a.hits<required && t-a.last>.6;
        }),tracks.end());
        for (const auto &r: rows) {
            if (r.size()!=5) continue;
            int code=static_cast<int>(r[0]);
            V p(r[1],r[2],r[3]);
            double best=gate;
            Track *match=nullptr;
            for (auto &a: tracks) {
                if (a.last>=t) continue; // one association per observation frame
                if (a.code && code && a.code!=code && a.code<20 && code<20) continue;
                if (std::abs(p.z()-a.pos.z())>.45) continue;
                double d=(a.pos-p).head<2>().norm();
                if (d<best) { best=d; match=&a; }
            }
            if (match) {
                double k=std::clamp(.45*r[4],.12,.45);
                match->pos+=k*(p-match->pos);
                match->quality=.75*match->quality+.25*r[4];
                match->last=t;
                match->hits++;
                if (code) match->code=code;
            } else if (tracks.size()<256) {
                tracks.push_back({++serial,code,1,p,r[4],t});
            }
        }
    }
    Rows objects(double t) const {
        Rows out;
        for (auto &a: tracks) {
            double age=std::max(0.,t-a.last);
            if (a.hits<required && age>.6) continue;
            out.push_back({double(a.id),double(a.code),a.pos.x(),a.pos.y(),a.pos.z(),
                a.quality*std::exp(-age/45.),age,double(a.hits),double(a.hits>=required)});
        }
        return out;
    }
};

PYBIND11_MODULE(_field_core,m) {
    py::class_<Engine>(m,"Engine")
        .def(py::init<const V &,double,int>())
        .def("reset",&Engine::reset).def("begin",&Engine::begin)
        .def("step",&Engine::step).def("resume",&Engine::resume)
        .def("correct",&Engine::correct).def("pose",&Engine::pose)
        .def("project",&Engine::project).def("update",&Engine::update)
        .def("objects",&Engine::objects);
}
