#include <array>
#include <optional>

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "bindings/bindings.h"
#include "hardware/sensors/gport/GPort.h"
#include "hardware/sensors/ir/IRFit.h"
#include "strategy/BallApproach.h"
#include "strategy/SonarPosition.h"
#include "strategy/filters/MovingAverage.h"
#include "strategy/filters/StateEstimator.h"

namespace py = pybind11;

namespace {

using Frame = std::array<uint16_t, GPort::SENSORS>;
using Sides = std::array<float, SONAR_SIDES>;
using SideFlags = std::array<bool, SONAR_SIDES>;

template <std::size_t N>
py::array_t<float> to_numpy(const Math::Vector<N>& v) {
    return py::array_t<float>(N, v.v);
}

template <std::size_t N>
py::array_t<float> to_numpy(const Math::Matrix<N, N>& m) {
    return py::array_t<float>({N, N}, &m.m[0][0]);
}

std::pair<float, float> to_pair(const Geometry::Point p) { return {p.x, p.y}; }

template <std::size_t N>
void bind_average(py::module_& m, const char* name) {
    using Average = MovingAverage<N>;
    py::class_<Average>(m, name).def(py::init<>())
        .def("add", &Average::add).def("reset", &Average::reset).def("average", &Average::average);
}

void bind_ir_fit(py::module_& m) {
    py::class_<IRFitConfig>(m, "IRFitConfig").def(py::init<>())
        .def_readwrite("sensors", &IRFitConfig::sensors)
        .def_readwrite("baselineCode", &IRFitConfig::baselineCode)
        .def_readwrite("k", &IRFitConfig::k)
        .def_readwrite("saturationCode", &IRFitConfig::saturationCode)
        .def_readwrite("mountRadiusCm", &IRFitConfig::mountRadiusCm)
        .def_readwrite("heightCm", &IRFitConfig::heightCm)
        .def_readwrite("tiltRad", &IRFitConfig::tiltRad)
        .def_readwrite("sigmaHorizontalRad", &IRFitConfig::sigmaHorizontalRad)
        .def_readwrite("sigmaVerticalRad", &IRFitConfig::sigmaVerticalRad)
        .def_readwrite("minAmp", &IRFitConfig::minAmp)
        .def_readwrite("noiseCode", &IRFitConfig::noiseCode)
        .def_readwrite("maxIterations", &IRFitConfig::maxIterations)
        .def_readwrite("minSensors", &IRFitConfig::minSensors)
        .def_readwrite("maxCm", &IRFitConfig::maxCm);
    py::class_<BallGuess>(m, "BallGuess")
        .def(py::init([](const float angle, const float distance) { return BallGuess{angle, distance}; }),
             py::arg("angle"), py::arg("distanceCm"))
        .def_readwrite("angle", &BallGuess::angle).def_readwrite("distanceCm", &BallGuess::distanceCm);
    py::class_<BallFit>(m, "BallFit").def(py::init<>())
        .def_readwrite("valid", &BallFit::valid)
        .def_readwrite("angle", &BallFit::angle).def_readwrite("distanceCm", &BallFit::distanceCm)
        .def_readwrite("varAngle", &BallFit::varAngle).def_readwrite("varDistance", &BallFit::varDistance)
        .def_readwrite("covAngleDistance", &BallFit::covAngleDistance)
        .def_readwrite("residualVariance", &BallFit::residualVariance)
        .def_readwrite("sensorsUsed", &BallFit::sensorsUsed)
        .def_readwrite("iterations", &BallFit::iterations);
    m.def("predict_sensor", &predict_sensor, py::arg("sensor"), py::arg("angle"), py::arg("distanceCm"),
          py::arg("config") = IRFitConfig{});
    m.def("estimate_strongest_sensor", [](const Frame& frame, const IRFitConfig& cfg) {
        return estimate_strongest_sensor(frame.data(), cfg);
    }, py::arg("frame"), py::arg("config") = IRFitConfig{});
    m.def("fit_ball", [](const Frame& frame, const IRFitConfig& cfg, const std::optional<BallGuess>& guess) {
        return fit_ball(frame.data(), cfg, guess ? &*guess : nullptr);
    }, py::arg("frame"), py::arg("config") = IRFitConfig{}, py::arg("guess") = py::none());
}

void bind_sonar_position(py::module_& m) {
    py::enum_<SonarSide>(m, "SonarSide")
        .value("FRONT", SONAR_FRONT).value("RIGHT", SONAR_RIGHT)
        .value("BACK", SONAR_BACK).value("LEFT", SONAR_LEFT);
    py::enum_<SonarResult>(m, "SonarResult")
        .value("Accepted", SonarResult::Accepted).value("Opponent", SonarResult::Opponent)
        .value("MissedEcho", SonarResult::MissedEcho).value("Skipped", SonarResult::Skipped);
    py::class_<SonarGeometry>(m, "SonarGeometry").def(py::init<>())
        .def_readwrite("mountRadiusCm", &SonarGeometry::mountRadiusCm)
        .def_readwrite("beamHalfAngleRad", &SonarGeometry::beamHalfAngleRad)
        .def_readwrite("sumToleranceCm", &SonarGeometry::sumToleranceCm)
        .def_readwrite("seesGoals", &SonarGeometry::seesGoals);
    py::class_<SonarPosition>(m, "SonarPosition")
        .def_readonly("x", &SonarPosition::x).def_readonly("y", &SonarPosition::y)
        .def_readonly("xValid", &SonarPosition::xValid).def_readonly("yValid", &SonarPosition::yValid);
    m.def("compute_sonar_position", [](const Sides& d, const SideFlags& ok, const float psi, const SonarGeometry& g) {
        return compute_sonar_position(d.data(), ok.data(), psi, g);
    }, py::arg("distance"), py::arg("valid"), py::arg("psi"), py::arg("geometry") = SonarGeometry{});
    m.def("locate_opponent", [](const SonarSide side, const float d, const float psi, const float x, const float y,
                                const SonarGeometry& g) { return to_pair(locate_opponent(side, d, psi, {x, y}, g)); },
          py::arg("side"), py::arg("distance"), py::arg("psi"), py::arg("x"), py::arg("y"),
          py::arg("geometry") = SonarGeometry{});
}

void bind_filters(py::module_& m) {
    m.attr("GATE_ONE_VALUE") = GATE_ONE_VALUE;
    m.attr("GATE_TWO_VALUES") = GATE_TWO_VALUES;
    m.def("is_measurement_valid", &is_measurement_valid, py::arg("d2"), py::arg("gate"));
    bind_average<5>(m, "MovingAverage5");
    bind_average<50>(m, "MovingAverage50");

    py::class_<HeadingFilterConfig>(m, "HeadingFilterConfig").def(py::init<>())
        .def_readwrite("processVariance", &HeadingFilterConfig::processVariance)
        .def_readwrite("compassVariance", &HeadingFilterConfig::compassVariance);
    py::class_<HeadingFilter>(m, "HeadingFilter")
        .def(py::init<const HeadingFilterConfig&>(), py::arg("config") = HeadingFilterConfig{})
        .def("init", &HeadingFilter::init).def("predict", &HeadingFilter::predict)
        .def("update", &HeadingFilter::update).def("getHeading", &HeadingFilter::getHeading)
        .def("getVariance", &HeadingFilter::getVariance).def("getLastD2", &HeadingFilter::getLastD2);

    py::class_<PositionFilterConfig>(m, "PositionFilterConfig").def(py::init<>())
        .def_readwrite("accelStd", &PositionFilterConfig::accelStd)
        .def_readwrite("sonarStd", &PositionFilterConfig::sonarStd)
        .def_readwrite("sonarScale", &PositionFilterConfig::sonarScale)
        .def_readwrite("initPositionStd", &PositionFilterConfig::initPositionStd)
        .def_readwrite("initSpeedStd", &PositionFilterConfig::initSpeedStd)
        .def_readwrite("gate", &PositionFilterConfig::gate)
        .def_readwrite("maxHeadingRad", &PositionFilterConfig::maxHeadingRad)
        .def_readwrite("restartRejects", &PositionFilterConfig::restartRejects)
        .def_readwrite("restartSonars", &PositionFilterConfig::restartSonars)
        .def_readwrite("geometry", &PositionFilterConfig::geometry);
    py::class_<PositionFilter>(m, "PositionFilter")
        .def(py::init<const PositionFilterConfig&>(), py::arg("config") = PositionFilterConfig{})
        .def("init", &PositionFilter::init)
        .def("initFromSonars", [](PositionFilter& f, const Sides& d, const SideFlags& ok, const float psi) {
            return f.initFromSonars(d.data(), ok.data(), psi);
        })
        .def("predict", &PositionFilter::predict).def("update", &PositionFilter::update)
        .def("predictSonar", &PositionFilter::predictSonar)
        .def("getState", [](const PositionFilter& f) { return to_numpy(f.getState()); })
        .def("getCovariance", [](const PositionFilter& f) { return to_numpy(f.getCovariance()); })
        .def("getLastD2", &PositionFilter::getLastD2).def("getRestarts", &PositionFilter::getRestarts)
        .def("hasOpponent", &PositionFilter::hasOpponent)
        .def("getOpponent", [](const PositionFilter& f) { return to_pair(f.getOpponent()); });

    py::class_<BallFilterConfig>(m, "BallFilterConfig").def(py::init<>())
        .def_readwrite("ballAccelStd", &BallFilterConfig::ballAccelStd)
        .def_readwrite("initPositionStd", &BallFilterConfig::initPositionStd)
        .def_readwrite("initSpeedStd", &BallFilterConfig::initSpeedStd)
        .def_readwrite("lostStd", &BallFilterConfig::lostStd)
        .def_readwrite("gate", &BallFilterConfig::gate)
        .def_readwrite("modelAngleStd", &BallFilterConfig::modelAngleStd)
        .def_readwrite("modelDistanceRel", &BallFilterConfig::modelDistanceRel)
        .def_readwrite("restartRejects", &BallFilterConfig::restartRejects);
    py::class_<BallFilter>(m, "BallFilter")
        .def(py::init<const BallFilterConfig&>(), py::arg("config") = BallFilterConfig{})
        .def("reset", &BallFilter::reset).def("predict", &BallFilter::predict).def("update", &BallFilter::update)
        .def("isInitialized", &BallFilter::isInitialized).def("isLost", &BallFilter::isLost)
        .def("predictFit", &BallFilter::predictFit)
        .def("getState", [](const BallFilter& f) { return to_numpy(f.getState()); })
        .def("getCovariance", [](const BallFilter& f) { return to_numpy(f.getCovariance()); })
        .def("getLastD2", &BallFilter::getLastD2).def("getRestarts", &BallFilter::getRestarts);

    const auto ref = py::return_value_policy::reference_internal;
    py::class_<StateEstimatorConfig>(m, "StateEstimatorConfig").def(py::init<>())
        .def_readwrite("heading", &StateEstimatorConfig::heading)
        .def_readwrite("position", &StateEstimatorConfig::position)
        .def_readwrite("ball", &StateEstimatorConfig::ball)
        .def_readwrite("ir", &StateEstimatorConfig::ir)
        .def_readwrite("accelOffsetRightG", &StateEstimatorConfig::accelOffsetRightG)
        .def_readwrite("accelOffsetFrontG", &StateEstimatorConfig::accelOffsetFrontG)
        .def_readwrite("initHeadingStd", &StateEstimatorConfig::initHeadingStd);
    py::class_<StateEstimator>(m, "StateEstimator")
        .def(py::init<const StateEstimatorConfig&>(), py::arg("config") = StateEstimatorConfig{})
        .def("init", &StateEstimator::init)
        .def("initFromSonars", [](StateEstimator& e, const Sides& d, const SideFlags& ok, const float psi) {
            return e.initFromSonars(d.data(), ok.data(), psi);
        })
        .def("setKicking", &StateEstimator::setKicking).def("updateCompass", &StateEstimator::updateCompass)
        .def("updateAccelerometer", &StateEstimator::updateAccelerometer)
        .def("updateSonar", &StateEstimator::updateSonar)
        .def("updateIR", [](StateEstimator& e, const Frame& frame, const float dt) {
            return e.updateIR(frame.data(), dt);
        })
        .def("heading", &StateEstimator::heading, ref).def("position", &StateEstimator::position, ref)
        .def("ball", &StateEstimator::ball, ref).def("fit", &StateEstimator::fit, ref);
}

}

namespace bucky_bindings {

void bind_estimation(py::module_& m) {
    bind_ir_fit(m);
    bind_sonar_position(m);
    bind_filters(m);
    m.def("find_approach_point", [](const float x, const float y, const float behind) {
        return to_pair(find_approach_point({x, y}, behind));
    }, py::arg("ballX"), py::arg("ballY"), py::arg("behindCm") = BEHIND_BALL_CM);
}

}
