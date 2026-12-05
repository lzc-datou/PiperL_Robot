// Single-frame domain-transform smoothing on a 1/32-pixel disparity image.
// Compare adjacent input disparities before combining with the running output.
#include <cmath>
#include <cstddef>

static void sweep(float* p, int length, int stride, float alpha, float delta) {
    float previous = *p, state = *p;
    for (int i = 1; i < length; ++i) {
        p += stride;
        float current = *p;
        if (previous > 0 && current > 0 && std::abs(current - previous) < delta)
            *p = alpha * current + (1.f - alpha) * state;
        previous = current;
        state = *p;
    }
}

extern "C" void smooth_disparity(float* data, int width, int height, float alpha,
                                 float delta, int iterations) {
    for (int i = 0; i < iterations; ++i) {
        for (int y = 0; y < height; ++y) {
            float* row = data + static_cast<std::size_t>(y) * width;
            sweep(row, width, 1, alpha, delta);
            sweep(row + width - 1, width, -1, alpha, delta);
        }
        for (int x = 0; x < width; ++x) {
            sweep(data + x, height, width, alpha, delta);
            sweep(data + x + static_cast<std::size_t>(height-1)*width, height, -width, alpha, delta);
        }
    }
}
