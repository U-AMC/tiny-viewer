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

// Built with the backend flags (no -march=native), see src/CMakeLists.txt.

#include "algorithm"
#include "cmath"
#include "tiny-viewer/entity/utils.h"
#include "pcl/common/colors.h"
#include "glk/colormap.hpp"

namespace ns_viewer {

namespace {
// same conversion as vtkMath::HSVToRGB (hue in [0, 1], 1 wraps to red)
Colour HSVToRGB(double h, double s, double v) {
    const double onethird = 1.0 / 3.0, onesixth = 1.0 / 6.0, twothird = 2.0 / 3.0,
                 fivesixth = 5.0 / 6.0;
    double r, g, b;
    if (h > onesixth && h <= onethird) {  // green/red
        g = 1.0, r = (onethird - h) / onesixth, b = 0.0;
    } else if (h > onethird && h <= 0.5) {  // green/blue
        g = 1.0, b = (h - onethird) / onesixth, r = 0.0;
    } else if (h > 0.5 && h <= twothird) {  // blue/green
        b = 1.0, g = (twothird - h) / onesixth, r = 0.0;
    } else if (h > twothird && h <= fivesixth) {  // blue/red
        b = 1.0, r = (h - twothird) / onesixth, g = 0.0;
    } else if (h > fivesixth && h <= 1.0) {  // red/blue
        r = 1.0, b = (1.0 - h) / onesixth, g = 0.0;
    } else {  // red/green
        r = 1.0, g = h / onesixth, b = 0.0;
    }
    // add saturation and value
    r = (s * r + (1.0 - s)) * v;
    g = (s * g + (1.0 - s)) * v;
    b = (s * b + (1.0 - s)) * v;
    return {static_cast<float>(r), static_cast<float>(g), static_cast<float>(b), 1.0f};
}

// index of 'value' in a 256-entry table spanning [min, max] (vtkLookupTable semantics)
int TableIndex(double value, const double minmax[2]) {
    const double range = minmax[1] - minmax[0];
    if (!(range > 0.0)) {
        return 0;
    }
    const double t = (value - minmax[0]) / range;
    return std::clamp(static_cast<int>(std::floor(t * 256.0)), 0, 255);
}

Colour HueRamp(double hueBeg, double hueEnd, int idx) {
    return HSVToRGB(hueBeg + (hueEnd - hueBeg) * idx / 255.0, 1.0, 1.0);
}
}  // namespace

Colour ColormapColour(IntensityMode mode, double value, const double minmax[2]) {
    const int idx = TableIndex(value, minmax);
    switch (mode) {
        case IntensityMode::PCL_VISUALIZER_LUT_JET:
            return HueRamp(0.0, 0.667, idx);
        case IntensityMode::PCL_VISUALIZER_LUT_JET_INVERSE:
            return HueRamp(0.667, 0.0, idx);
        case IntensityMode::PCL_VISUALIZER_LUT_HSV:
            return HueRamp(0.0, 1.0, idx);
        case IntensityMode::PCL_VISUALIZER_LUT_HSV_INVERSE:
            return HueRamp(1.0, 0.0, idx);
        case IntensityMode::PCL_VISUALIZER_LUT_GREY: {
            const auto v = static_cast<float>(idx / 255.0);
            return {v, v, v, 1.0f};
        }
        case IntensityMode::PCL_VISUALIZER_LUT_BLUE2RED: {
            // blue -> white -> red, as the former VTK table
            if (idx < 128) {
                const auto w = static_cast<float>(idx / 128.0);
                return {w, w, 1.0f, 1.0f};
            } else {
                const auto w = static_cast<float>((idx - 128.0) / 128.0);
                return {1.0f, 1.0f - w, 1.0f - w, 1.0f};
            }
        }
        case IntensityMode::PCL_VISUALIZER_LUT_VIRIDIS: {
            const auto n = static_cast<int>(pcl::ViridisLUT::size());
            const pcl::RGB c = pcl::ViridisLUT::at(std::min(n - 1, idx * n / 256));
            return {c.r / 255.0f, c.g / 255.0f, c.b / 255.0f, 1.0f};
        }
        case IntensityMode::PCL_VISUALIZER_LUT_RANGE_AUTO:
            // not a colormap in PCL either; VTK fell back to its default (jet-like) table
            return HueRamp(0.0, 0.667, idx);
        default: {
            const int glkType = static_cast<int>(mode) - static_cast<int>(IntensityMode::TURBO);
            const Eigen::Vector4f c =
                glk::colormapf(static_cast<glk::COLORMAP>(glkType), static_cast<float>(idx) / 255.0f);
            return {c[0], c[1], c[2], 1.0f};
        }
    }
}

}  // namespace ns_viewer
