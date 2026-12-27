#pragma once
#include <pybind11/pybind11.h>
#include <charconv>
#include <cmath>
#include <string>

namespace field {
namespace py = pybind11;

// The node's outgoing ROS strings contain only scalar values, lists and
// dictionaries with string keys. Emit UTF-8 and round-trip doubles. Construct
// shared sections once, including the subset of confirmed tracks.
class Writer {
    std::string out;
    void quoted(PyObject *obj) {
        Py_ssize_t n;
        const char *s=PyUnicode_AsUTF8AndSize(obj,&n);
        if (!s) throw py::error_already_set();
        static constexpr char digits[]="0123456789abcdef";
        out+='"';
        const char *first=s, *end=s+n;
        for (;s!=end;++s) {
            auto ch=static_cast<unsigned char>(*s);
            if (ch>=32 && ch!='"' && ch!='\\') continue;
            out.append(first,s);
            first=s+1;
            if (ch<32) {
                out+="\\u00";
                out+=digits[ch>>4];
                out+=digits[ch&15];
            } else {
                out+='\\';
                out+=*s;
            }
        }
        out.append(first,end);
        out+='"';
    }
    void value(PyObject *obj, unsigned depth) {
        if (depth>64) throw py::value_error("nested ROS payload");
        if (obj==Py_None) out+="null";
        else if (obj==Py_True) out+="true";
        else if (obj==Py_False) out+="false";
        else if (PyUnicode_Check(obj)) quoted(obj);
        else if (PyFloat_Check(obj)) {
            double d=PyFloat_AS_DOUBLE(obj);
            if (!std::isfinite(d)) throw py::value_error("non-finite JSON number");
            char buf[64];
            auto result=std::to_chars(buf,buf+sizeof(buf),d,std::chars_format::general);
            if (result.ec!=std::errc{}) throw py::value_error("float conversion");
            out.append(buf,result.ptr);
            if (std::find_if(buf,result.ptr,[](char c){return c=='.' || c=='e';})==result.ptr)
                out+=".0";
        } else if (PyLong_Check(obj)) {
            long long v=PyLong_AsLongLong(obj);
            if (PyErr_Occurred()) throw py::error_already_set();
            char buf[32];
            out.append(buf,std::to_chars(buf,buf+sizeof(buf),v).ptr);
        } else if (PyList_Check(obj) || PyTuple_Check(obj)) {
            out+='[';
            for (Py_ssize_t i=0;i<PySequence_Fast_GET_SIZE(obj);++i) {
                if (i) out+=',';
                value(PySequence_Fast_GET_ITEM(obj,i),depth+1);
            }
            out+=']';
        } else if (PyDict_Check(obj)) {
            PyObject *key,*item;
            Py_ssize_t pos=0;
            out+='{';
            bool first=true;
            while (PyDict_Next(obj,&pos,&key,&item)) {
                if (!PyUnicode_Check(key)) throw py::type_error("expected a string key");
                if (!first) out+=',';
                first=false;
                quoted(key);
                out+=':';
                value(item,depth+1);
            }
            out+='}';
        } else throw py::type_error("unexpected ROS payload");
    }
public:
    std::string encode(const py::handle &obj) {
        out.clear();
        value(obj.ptr(),0);
        return out;
    }
    py::tuple packets(const py::dict &common, const py::dict &state, const py::dict &summary,
                      const py::list &targets) {
        auto base=encode(common);
        base.pop_back();
        auto start=[&](const py::dict &extra) {
            auto suffix=encode(extra);
            suffix[0]=',';
            suffix.pop_back();
            return base+suffix+",\"objects\":[";
        };
        auto a=start(state), b=start(summary);
        for (const auto &obj:targets) {
            out.clear();
            value(obj.ptr(),0);
            if (a.back()!='[') a+=',';
            a+=out;
            if (obj["confirmed"].ptr()==Py_True) {
                if (b.back()!='[') b+=',';
                b+=out;
            }
        }
        a+="]}";
        b+="]}";
        return py::make_tuple(a,b);
    }
};
} // namespace field
