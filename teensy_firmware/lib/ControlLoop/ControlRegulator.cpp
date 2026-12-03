#include <ControlRegulator.h>

ControlRegulator::ControlRegulator(double cycle, double min, double max)
    : cycle(cycle), minLimit(min), maxLimit(max) {}

ControlRegulator::~ControlRegulator() {}

void ControlRegulator::setGain(GainParams gain) {
    this->gain = gain;
}

void ControlRegulator::setLimits(double min, double max) {
    this->minLimit = min;
    this->maxLimit = max;
}

void ControlRegulator::setDerivativeFilter(double coeff) {
    this->lowPassFilterCoefficient = coeff;
}

double ControlRegulator::compute(double error) {
    const double error_change = error - pre_error;
    const double error_derivative = cycle > 0 ? error_change / cycle : 0.0;
    filtered_derivative_ +=
        (error_derivative - filtered_derivative_) / lowPassFilterCoefficient;
    const double derivative_change =
        filtered_derivative_ - previous_filtered_derivative_;

    output += gain.Kp * error_change + gain.Ki * error * cycle +
              gain.Kd * derivative_change;

    if (output > maxLimit || output < minLimit) output -= gain.Ki * error * cycle;

    pre_error = error;
    previous_filtered_derivative_ = filtered_derivative_;

    return saturate(output, minLimit, maxLimit);
}

double ControlRegulator::saturate(double value, double min, double max) {
    if (value > max) return max;
    if (value < min) return min;
    return value;
}
