// Tiny-Viewer: Tiny But Powerful Graphic Entity And Object Visualization
// Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
// https://github.com/Unsigned-Long/tiny-viewer.git
//
// Author: Shuolong Chen (shlchen@whu.edu.cn)
// GitHub: https://github.com/Unsigned-Long
//  ORCID: 0000-0002-5283-9057
//
// Purpose: See .h/.hpp file.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * The names of its contributors can not be
//   used to endorse or promote products derived from this software without
//   specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef TINY_VIEWER_COLOUR_H
#define TINY_VIEWER_COLOUR_H

#include "cmath"
#include "limits"
#include "stdexcept"

namespace ns_viewer {
/**
 * RGBA colour (components in [0, 1]). Layout and accessors match the former 'pangolin::Colour'
 * (red/green/blue/alpha, r/g/b/a and c[4] alias the same storage), so existing code and the
 * cereal format ("red", "green", "blue", "alpha") are unchanged.
 */
struct Colour {
    inline static Colour White() { return {1.0f, 1.0f, 1.0f, 1.0f}; }

    inline static Colour Black() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    inline static Colour Red() { return {1.0f, 0.0f, 0.0f, 1.0f}; }

    inline static Colour Green() { return {0.0f, 1.0f, 0.0f, 1.0f}; }

    inline static Colour Blue() { return {0.0f, 0.0f, 1.0f, 1.0f}; }

    inline static Colour Unspecified() {
        constexpr float nan = std::numeric_limits<float>::quiet_NaN();
        return {nan, nan, nan, nan};
    }

    inline Colour()
        : red(1.0f),
          green(1.0f),
          blue(1.0f),
          alpha(1.0f) {}

    inline Colour(const float red, const float green, const float blue, const float alpha = 1.0f)
        : red(red),
          green(green),
          blue(blue),
          alpha(alpha) {}

    inline explicit Colour(const float rgba[4])
        : red(rgba[0]),
          green(rgba[1]),
          blue(rgba[2]),
          alpha(rgba[3]) {}

    inline float *Get() { return c; }

    [[nodiscard]] inline const float *Get() const { return c; }

    [[nodiscard]] inline Colour WithAlpha(const float newAlpha) const {
        return {r, g, b, newAlpha};
    }

    static inline Colour Hsv(const float hue,
                             const float sat = 1.0f,
                             const float val = 1.0f,
                             const float alpha = 1.0f) {
        const float h = 6.0f * hue;
        const int i = static_cast<int>(std::floor(h));
        const float f = (i % 2 == 0) ? 1 - (h - static_cast<float>(i)) : h - static_cast<float>(i);
        const float m = val * (1 - sat);
        const float n = val * (1 - sat * f);
        switch (i) {
            case 0:
                return {val, n, m, alpha};
            case 1:
                return {n, val, m, alpha};
            case 2:
                return {m, val, n, alpha};
            case 3:
                return {m, n, val, alpha};
            case 4:
                return {n, m, val, alpha};
            case 5:
                return {val, m, n, alpha};
            default:
                throw std::runtime_error("Found extra colour in rainbow.");
        }
    }

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#endif
    union {
        struct {
            float red;
            float green;
            float blue;
            float alpha;
        };

        struct {
            float r;
            float g;
            float b;
            float a;
        };

        float c[4];
    };
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
};

/**
 * Generates well separated colours by stepping the hue with the golden ratio
 * (same sequence as the former 'pangolin::ColourWheel').
 */
class ColourWheel {
public:
    inline explicit ColourWheel(float saturation = 0.5f, float value = 1.0f, float alpha = 1.0f)
        : unique_colours(0),
          sat(saturation),
          val(value),
          alpha(alpha) {}

    [[nodiscard]] inline Colour GetColourBin(int i) const {
        // the golden-ratio step is evaluated in double precision, exactly like Pangolin did (its
        // unqualified 'sqrt(5.0f)' resolved to the C double 'sqrt'), so the colours are identical
        float hue = static_cast<float>(static_cast<float>(i) * 0.5f * (3.0f - std::sqrt(5.0)));
        hue = static_cast<float>(hue - std::floor(static_cast<double>(hue)));
        return Colour::Hsv(hue, sat, val, alpha);
    }

    inline Colour GetUniqueColour() { return GetColourBin(unique_colours++); }

    inline void Reset() { unique_colours = 0; }

protected:
    int unique_colours;
    float sat;
    float val;
    float alpha;
};
}  // namespace ns_viewer

#endif  // TINY_VIEWER_COLOUR_H
