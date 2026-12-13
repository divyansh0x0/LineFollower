#include <pybind11/pybind11.h>
#include "lf_core/filter.hpp"
#include "lf_core/pid.hpp"

namespace py = pybind11;

PYBIND11_MODULE(lf_core_py, m) {
    m.doc() = "STM32 Line Follower C++ Core";

    m.def("clampf", &lf::clampf,
          py::arg("val"), py::arg("min_val"), py::arg("max_val"));
    m.def("map_rangef", &lf::mapRangef,
          py::arg("val"), py::arg("in_min"), py::arg("in_max"),
          py::arg("out_min"), py::arg("out_max"));

    py::class_<lf::LowPassFilter>(m, "LowPassFilter")
        .def(py::init<>())
        .def(py::init<float>(), py::arg("alpha"))
        .def("set_alpha", &lf::LowPassFilter::setAlpha, py::arg("alpha"))
        .def("set_cutoff", &lf::LowPassFilter::setCutoff,
             py::arg("cutoff_hz"), py::arg("dt_sec"))
        .def("reset", &lf::LowPassFilter::reset)
        .def("update", &lf::LowPassFilter::update, py::arg("sample"))
        .def_property_readonly("alpha", &lf::LowPassFilter::alpha)
        .def_property_readonly("value", &lf::LowPassFilter::value)
        .def_property_readonly("is_initialized", &lf::LowPassFilter::isInitialized);

    py::class_<lf::PIDConfig>(m, "PIDConfig")
        .def(py::init<>())
        .def_readwrite("kp", &lf::PIDConfig::kp)
        .def_readwrite("ki", &lf::PIDConfig::ki)
        .def_readwrite("kd", &lf::PIDConfig::kd)
        .def_readwrite("out_min", &lf::PIDConfig::out_min)
        .def_readwrite("out_max", &lf::PIDConfig::out_max)
        .def_readwrite("integral_min", &lf::PIDConfig::integral_min)
        .def_readwrite("integral_max", &lf::PIDConfig::integral_max)
        .def_readwrite("d_lpf_alpha", &lf::PIDConfig::d_lpf_alpha)
        .def_readwrite("deriv_on_meas", &lf::PIDConfig::deriv_on_meas);

    py::class_<lf::PIDController>(m, "PIDController")
        .def(py::init<>())
        .def(py::init<const lf::PIDConfig&>(), py::arg("cfg"))
        .def("configure", &lf::PIDController::configure, py::arg("cfg"))
        .def("set_gains", &lf::PIDController::setGains,
             py::arg("kp"), py::arg("ki"), py::arg("kd"))
        .def("set_derivative_alpha", &lf::PIDController::setDerivativeAlpha,
             py::arg("alpha"))
        .def("set_limits", &lf::PIDController::setLimits,
             py::arg("out_min"), py::arg("out_max"),
             py::arg("integral_min"), py::arg("integral_max"))
        .def("reset", &lf::PIDController::reset)
        .def("compute", &lf::PIDController::compute,
             py::arg("setpoint"), py::arg("measurement"), py::arg("dt_sec"))
        .def_property_readonly("config", &lf::PIDController::config)
        .def_property_readonly("last_output", &lf::PIDController::lastOutput);
}
