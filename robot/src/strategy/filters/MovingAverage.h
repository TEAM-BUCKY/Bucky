#ifndef BUCKY_MOVINGAVERAGE_H
#define BUCKY_MOVINGAVERAGE_H

#include <cstddef>

template <std::size_t N>
class MovingAverage
{
    float samples[N] = {};
    std::size_t next = 0;
    std::size_t count = 0;

public:
    void add(const float sample)
    {
        samples[next] = sample;
        next = (next + 1) % N;
        if (count < N) count++;
    }

    void reset() { next = count = 0; }

    [[nodiscard]] float average() const
    {
        if (count == 0) return 0.0f;
        float sum = 0.0f;
        for (std::size_t i = 0; i < count; i++) sum += samples[i];
        return sum / static_cast<float>(count);
    }
};

#endif
