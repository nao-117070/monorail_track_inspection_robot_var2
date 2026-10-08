#ifndef CONTROLREGULATOR_H
#define CONTROLREGULATOR_H

#include <algorithm>

typedef struct {
    float Kp;
    float Ki;
    float Kd;
} GainParams;

class ControlRegulator {
  private:
    GainParams gain = {0.0, 0.0, 0.0};
    double cycle;
    double minLimit, maxLimit;
    double pre_error = 0;
    double filtered_derivative_ = 0;
    double previous_filtered_derivative_ = 0;
    double output = 0;
    double lowPassFilterCoefficient = 8;

  public:
    ControlRegulator(): cycle(0), minLimit(0), maxLimit(0) {}
    ControlRegulator(double cycle, double min, double max);
    ~ControlRegulator();

    void setGain(GainParams gain);
    void setLimits(double min, double max);
    void setDerivativeFilter(double coeff);
    double compute(double error);
    double saturate(double value, double min, double max);
};

#endif
