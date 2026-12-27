#pragma once
#include <pybind11/pybind11.h>
#include <vector>

namespace field {
// Keep the optical rows in C++ through projection and nearest-neighbour
// association. Only a rare pick guard needs Python access to individual rows.
struct Measurements {
    std::vector<std::vector<double>> rows;
};
void bind_detections(pybind11::module_ &);
}
