#ifndef BUCKY_VALIDATION_H
#define BUCKY_VALIDATION_H

constexpr float GATE_ONE_VALUE = 9.0f;
constexpr float GATE_TWO_VALUES = 9.21f;

// PWS 8.1: the normalised innovation squared must fall inside the chi-squared gate.
inline bool is_measurement_valid(const float d2, const float gate)
{
    return d2 <= gate;
}

#endif
