// Batch paint the live glyphs with the same Qt paint engine used by PyQt5.
// Preserve subpixel positions and font metrics. No bitmap snapping of objects.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <QPainter>
#include <QFontMetrics>
#include <QHash>
#include <algorithm>
#include <array>
#include <vector>

namespace py = pybind11;
namespace {
using Rect = std::array<double,4>;
struct Target {
    QPointF pos;
    QRectF label;
    QString text;
    std::string verdict, kind;
    QColor ink;
    std::vector<std::string> layers;
    int index;
    bool selected, current, confirmed;
};

void layer(QPainter &p,double width,double top,double height,const std::string &color) {
    static const QColor red("#e53d4a"),blue("#2067dc"),grey("#8a97aa");
    if (color=="mixed") {
        p.fillRect(QRectF(-width/2,top,width/2,height),red);
        p.fillRect(QRectF(0,top,width/2,height),blue);
    } else p.fillRect(QRectF(-width/2,top,width,height),color=="red"?red:color=="blue"?blue:grey);
    p.fillRect(QRectF(-width/2,top,width,2.5),QColor(255,255,255,78));
    p.fillRect(QRectF(width/2-4,top,4,height),QColor(12,25,55,55));
}

void draw(QPainter &p,const Target &t) {
    p.save();
    p.translate(t.pos);
    if (t.selected) {
        p.setBrush(QColor(255,255,255,145));
        p.setPen(QPen(QColor("#162b45"),3,Qt::DashLine));
        p.drawEllipse(QPointF(0,0),38,38);
    } else if (!t.current) p.setOpacity(p.opacity()*.48);
    p.setPen(QPen(t.ink,4,t.confirmed?Qt::SolidLine:Qt::DashLine));
    p.setBrush(Qt::white);
    p.drawRoundedRect(QRectF(-22,-22,44,44),7,7);
    const auto &c=t.layers;
    if (t.kind=="tower" && c.size()>=3) {
        layer(p,30,6,11,c[0]); layer(p,30,-7,11,c[1]); layer(p,18,-17,8,c[2]);
    } else if (t.kind=="stack" && c.size()>=2) {
        layer(p,30,1.5,14,c[0]); layer(p,30,-15.5,14,c[1]);
    } else if ((t.kind=="cube" || t.kind=="cap") && !c.empty()) {
        double w=t.kind=="cap"?21:29;
        layer(p,w,-w/2,w,c[0]);
    } else {
        p.setPen(t.ink);
        p.drawText(QRectF(-18,-18,36,36),Qt::AlignCenter,"?");
    }
    p.setPen(QPen(Qt::white,2.4));
    p.setBrush(t.ink);
    p.drawEllipse(QPointF(23,-21),13.5,13.5);
    p.setPen(QPen(Qt::white,3.4,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    if (t.verdict=="inside") {
        const QPointF check[]={{16.8,-21},{21,-16.8},{29.5,-26}};
        p.drawPolyline(check,3);
    } else if (t.verdict=="unknown") p.drawText(QRectF(10,-36,26,29),Qt::AlignCenter,"?");
    else { p.drawLine(18,-26,28,-16); p.drawLine(28,-26,18,-16); }
    p.restore();
}

class Overlay {
    std::vector<Target> targets;
    std::vector<QRectF> sites;
    QFont font{"Noto Sans CJK SC"};
    QHash<QString,int> widths;
    py::object painterType=py::module_::import("PyQt5.QtGui").attr("QPainter");
    py::object unwrap=py::module_::import("PyQt5.sip").attr("unwrapinstance");
public:
    explicit Overlay(const std::vector<Rect> &reserved) {
        font.setPixelSize(19);
        font.setWeight(QFont::DemiBold);
        for (auto &r:reserved) sites.emplace_back(r[0],r[1],r[2],r[3]);
    }
    py::tuple layout(const py::list &objects, int selected, const py::dict &verdicts) {
        QFontMetrics metrics(font);
        auto reserved=sites;
        QRectF area;
        targets.clear();
        targets.reserve(objects.size());
        int i=0;
        for (const auto &o:objects) {
            const auto id=o["id"].cast<int>();
            const double x=o["x"].cast<double>(), y=o["y"].cast<double>();
            auto status=verdicts[o["placement"]].cast<py::tuple>();
            Target t;
            t.index=i++;
            t.current=o["current"].cast<bool>();
            t.confirmed=o["confirmed"].cast<bool>();
            t.selected=id==selected;
            t.pos={std::clamp(x*100.,26.,1061.),std::clamp((11.-y)*100.,37.,1074.)};
            t.kind=o["kind"].cast<std::string>();
            t.verdict=o["placement"].cast<std::string>();
            t.layers=o["layers"].cast<std::vector<std::string>>();
            t.ink=QColor(QString::fromStdString(status[1].cast<std::string>()));
            t.text=QString("#%1 ").arg(id,2,10,QChar('0'))+QString::fromStdString(o["name"].cast<std::string>());
            if (x<0 || x>11 || y<0 || y>11) t.text+=" · 场外";
            else if (t.verdict=="outside" || t.verdict=="overlap")
                t.text+=" · "+QString::fromStdString(status[0].cast<std::string>());
            targets.push_back(std::move(t));
        }
        std::stable_sort(targets.begin(),targets.end(),[](const auto &a,const auto &b) {
            return std::tie(a.selected,a.current)<std::tie(b.selected,b.current);
        });
        py::list hits;
        for (auto &t:targets) {
            double x=t.pos.x(),y=t.pos.y();
            reserved.emplace_back(x-25,y-35,62,60);
            hits.append(py::make_tuple(t.index,x-25,y-35));
            area=area.united(QRectF(x-42,y-42,84,84));
        }
        for (auto it=targets.rbegin();it!=targets.rend();++it) {
            auto &t=*it;
            if (widths.size()>=512) widths.clear();
            if (!widths.contains(t.text)) widths.insert(t.text,metrics.horizontalAdvance(t.text)+16);
            double w=widths[t.text];
            const QPointF offsets[]={{0,43},{0,-55},{-w/2-30,0},{w/2+41,0},{0,76},{0,-88}};
            QRectF box;
            bool found=false;
            for (auto &delta:offsets) {
                auto pt=t.pos+delta;
                box=QRectF(std::max(3.,std::min(1097-w,pt.x()-w/2)),pt.y()-15,w,30);
                if (box.y()>2 && box.bottom()<1098 && std::none_of(reserved.begin(),reserved.end(),
                        [&](const auto &r){return box.intersects(r);})) { found=true; break; }
            }
            if (!found && !t.selected) continue;
            if (!found) box.moveTop(std::clamp(t.pos.y()+28,3.,1067.));
            reserved.push_back(box);
            area=area.united(box);
            t.label=box;
        }
        return py::make_tuple(hits,Rect{area.x(),area.y(),area.width(),area.height()});
    }
    void paint(const py::object &painter) const {
        // Use only an active PyQt5 QPainter, owned by this paint event.
        // SIP borrows the native instance synchronously. No pointer is retained.
        if (!py::isinstance(painter,painterType) || !painter.attr("isActive")().cast<bool>())
            throw py::type_error("active PyQt5 painter required");
        auto ptr=unwrap(painter).cast<uintptr_t>();
        if (!ptr) throw py::value_error("invalid QPainter");
        auto &p=*reinterpret_cast<QPainter *>(ptr);
        p.setFont(font);
        for (auto &t:targets) draw(p,t);
        for (auto it=targets.rbegin();it!=targets.rend();++it) {
            if (it->label.isEmpty()) continue;
            p.save();
            if (!it->current && !it->selected) p.setOpacity(p.opacity()*.55);
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(255,255,255,237));
            p.drawRoundedRect(it->label,6,6);
            p.setPen(it->verdict=="inside"?QColor("#192e49"):it->ink);
            p.drawText(it->label,Qt::AlignCenter,it->text);
            p.restore();
        }
    }
};
}

PYBIND11_MODULE(_field_paint_v4,m) {
    py::class_<Overlay>(m,"Overlay",py::module_local())
        .def(py::init<const std::vector<Rect>&>())
        .def("layout",&Overlay::layout).def("paint",&Overlay::paint);
}
