#include "detections.hpp"
#include <pybind11/stl.h>
#include <simdjson.h>
#include <cmath>
#include <string>
#include <unordered_map>

namespace field {
namespace py = pybind11;
namespace json = simdjson::dom;
using namespace pybind11::literals;
using Codes = std::unordered_map<std::string,int>;

static std::string text(json::object obj, const char *key) {
    auto element = obj[key];
    if (element.error() == simdjson::NO_SUCH_FIELD) return {};
    return std::string(element.get_string().value());
}

// The Python decoder is the compatibility path for unusual schemas.
// In particular it implements last-key-wins for repeated JSON keys.
static bool unique(json::object obj) {
    std::string_view keys[24];
    size_t count = 0;
    for (auto entry : obj) {
        if (count == std::size(keys)) return false;
        for (size_t i=0; i<count; ++i) if (entry.key == keys[i]) return false;
        keys[count++] = entry.key;
    }
    return true;
}

class Decoder {
    Codes tags, colors;
    std::string frame;
    double range;
    json::parser parser;

    int color(const std::string &s) const {
        auto it=colors.find(s);
        return it==colors.end() ? 0 : it->second;
    }

    bool rows(json::array objects, Measurements &batch) const {
        batch.rows.reserve(objects.size());
        for (auto item:objects) {
            auto obj=item.get_object().value();
            auto xyz=obj["centroid"].get_array().value();
            if (xyz.size()!=3 || !unique(obj)) return false;
            auto it=xyz.begin();
            double x=(*it).get_double().value(); ++it;
            double y=(*it).get_double().value(); ++it;
            double z=(*it).get_double().value(), score=obj["confidence"].get_double().value();
            if (!(z>0 && score>=.1 && score<=1.)) continue;
            double d=std::hypot(x,y,z);
            if (std::abs(d-range)<=1.e-12*range) return false;
            if (!(d<=range)) continue;
            auto stack=obj["stack"];
            std::string tag;
            if (!stack.error() && !stack.is_null()) {
                auto part=stack.get_object().value();
                if (!unique(part)) return false;
                tag=text(part,"type");
            }
            int code=tag.empty() ? color(text(obj,"color")) : tags.at(tag);
            if (!code) return false;
            batch.rows.push_back({double(code),x,y,z,score});
            if (code==24 || code==25) {
                auto layers=stack["layers"];
                if (layers.error()) continue;
                auto a=layers.get_array().value();
                if (!a.size()) continue;
                double bottom=color(std::string(a.at(0).get_string().value()));
                double middle=a.size()>1 ? color(std::string(a.at(1).get_string().value())) : 0;
                batch.rows.back().insert(batch.rows.back().end(),{4.,bottom,middle});
            }
        }
        return true;
    }
public:
    Decoder(Codes t, Codes c, std::string f, double r):
        tags(std::move(t)), colors(std::move(c)), frame(std::move(f)), range(r) {}

    py::object decode(const py::str &payload) {
        Py_ssize_t size;
        const char *data=PyUnicode_AsUTF8AndSize(payload.ptr(), &size);
        if (!data) throw py::error_already_set();
        try {
            // The parser owns the padded scratch buffer. No DOM references escape.
            auto doc=parser.parse(data,size).get_object().value();
            if (!unique(doc) || text(doc,"status")!="ok" || !doc["unknown_objects"].error())
                return py::none();
            std::string camera=text(doc,"frame_id");
            if (!frame.empty() && frame!=camera) return py::none();
            auto stamp=doc["stamp"].get_object().value();
            double t=stamp["sec"].get_double().value()+stamp["nanosec"].get_double().value()*1e-9;
            auto k=doc["intrinsics"].get_object().value();
            if (!std::isfinite(t) || !unique(stamp) || !unique(k)) return py::none();
            auto w=k["width"].get_int64().value(), h=k["height"].get_int64().value();
            if (w<=0 || h<=0 || w>INT_MAX || h>INT_MAX) return py::none();
            auto image=doc["image"];
            if (!image.error()) {
                auto dims=image.get_object().value();
                if (!unique(dims) || dims["width"].get_int64().value()!=w ||
                    dims["height"].get_int64().value()!=h) return py::none();
            }
            Measurements batch;
            if (!rows(doc["objects"].get_array().value(),batch)) return py::none();
            py::dict intr("width"_a=w,"height"_a=h,"fx"_a=k["fx"].get_double().value(),
                          "fy"_a=k["fy"].get_double().value(),"cx"_a=k["cx"].get_double().value(),
                          "cy"_a=k["cy"].get_double().value());
            return py::make_tuple(t,std::move(batch),py::dict("intrinsics"_a=intr,"status"_a="ok",
                                  "frame_id"_a=camera,"_source"_a=payload));
        } catch (const simdjson::simdjson_error &) {
            return py::none();
        } catch (const std::out_of_range &) {
            return py::none();
        }
    }
};

void bind_detections(py::module_ &m) {
    py::class_<Measurements>(m,"Measurements",py::module_local())
        .def_readonly("rows",&Measurements::rows);
    py::class_<Decoder>(m,"Decoder",py::module_local())
        .def(py::init<Codes,Codes,std::string,double>()).def("decode",&Decoder::decode);
}
} // namespace field
