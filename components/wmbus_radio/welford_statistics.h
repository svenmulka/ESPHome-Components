/******************************************************************************
 * welford_statistics.h
 * 
 * Online mean and standard deviation using Welford's algorithm.
 ******************************************************************************
 */

#pragma once

#include <cmath>
#include <cstdint>

/******************************************************************************
 * Accumulates statistics without storing individual samples.
 */
struct WelfordStatistics
{
    uint32_t count = 0;
    float mean = 0.0f;
    float m2 = 0.0f;

    /**
     * Adds a new sample to the running statistics.
     */
    void add(float value)
    {
        ++count;

        const float delta = value - mean;

        mean += delta / static_cast<float>(count);

        const float delta2 = value - mean;

        m2 += delta * delta2;
    }

    /**
     * Returns the population standard deviation.
     */
    float deviation() const
    {
        if (count == 0)
        {
            return 0.0f;
        }

        return std::sqrt(m2 / static_cast<float>(count));
    }

    /**
     * Resets all accumulated statistics.
     */
    void reset()
    {
        count = 0;
        mean = 0.0f;
        m2 = 0.0f;
    }
};

//*****************************************************************************
