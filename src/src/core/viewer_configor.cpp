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

#include "tiny-viewer/core/viewer_configor.h"
#include "algorithm"
#include "cmath"

namespace ns_viewer {

// -------
// CamView
// -------
CamView::GlMatrix CamView::ProjectionMatrix(
    int w, int h, double fx, double fy, double cx, double cy, double near, double far) {
    // same as 'pangolin::ProjectionMatrix' (RUB, bottom-left origin), column-major
    const double L = -cx * near / fx;
    const double R = (w - cx) * near / fx;
    const double T = cy * near / fy;
    const double B = -(h - cy) * near / fy;
    GlMatrix P;
    std::fill(P.m.begin(), P.m.end(), 0.0);
    P.m[0 * 4 + 0] = 2 * near / (R - L);
    P.m[1 * 4 + 1] = 2 * near / (T - B);
    P.m[2 * 4 + 2] = -(far + near) / (far - near);
    P.m[2 * 4 + 0] = (R + L) / (R - L);
    P.m[2 * 4 + 1] = (T + B) / (T - B);
    P.m[2 * 4 + 3] = -1.0;
    P.m[3 * 4 + 2] = -(2 * far * near) / (far - near);
    return P;
}

CamView::GlMatrix CamView::ModelViewLookAt(const std::array<double, 3> &eye,
                                           const std::array<double, 3> &target,
                                           const std::array<double, 3> &up) {
    // same as 'pangolin::ModelViewLookAt' (RUB: x right, y up, z back), column-major
    auto cross = [](const std::array<double, 3> &a, const std::array<double, 3> &b) {
        return std::array<double, 3>{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                                     a[0] * b[1] - a[1] * b[0]};
    };
    auto normalize = [](std::array<double, 3> v) {
        const double n = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (n > 0.0) {
            v[0] /= n, v[1] /= n, v[2] /= n;
        }
        return v;
    };
    auto dot = [](const std::array<double, 3> &a, const std::array<double, 3> &b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    const std::array<double, 3> z =
        normalize({eye[0] - target[0], eye[1] - target[1], eye[2] - target[2]});
    std::array<double, 3> x = cross(up, z);
    if (dot(x, x) < 1E-12) {
        // 'look' and 'up' are parallel: pick any perpendicular axis instead of failing
        x = cross(std::abs(z[0]) < 0.9 ? std::array<double, 3>{1, 0, 0}
                                       : std::array<double, 3>{0, 1, 0},
                  z);
    }
    x = normalize(x);
    const std::array<double, 3> y = normalize(cross(z, x));
    GlMatrix M;
    for (int i = 0; i < 3; ++i) {
        M.m[i * 4 + 0] = x[i];
        M.m[i * 4 + 1] = y[i];
        M.m[i * 4 + 2] = z[i];
        M.m[i * 4 + 3] = 0.0;
    }
    M.m[12] = -dot(x, eye);
    M.m[13] = -dot(y, eye);
    M.m[14] = -dot(z, eye);
    M.m[15] = 1.0;
    return M;
}

CamView CamView::FromConfig(int w,
                            int h,
                            double fx,
                            double fy,
                            double cx,
                            double cy,
                            double near,
                            double far,
                            const std::array<double, 3> &eye,
                            const std::array<double, 3> &target,
                            const std::array<double, 3> &up) {
    CamView view;
    view.projection = ProjectionMatrix(w, h, fx, fy, cx, cy, near, far);
    view.modelView = ModelViewLookAt(eye, target, up);
    return view;
}

// --------------
// ViewerConfigor
// --------------
ViewerConfigor::ViewerConfigor(const std::string &winName)
    : render(ObjRenderMode::NORMAL) {
    window.name = winName;
}

ViewerConfigor ViewerConfigor::LoadConfigure(const std::string &filename) {
    std::ifstream file(filename);
    ViewerConfigor configor;
    cereal::JSONInputArchive archive(file);
    archive(cereal::make_nvp("Configor", configor));
    return configor;
}

bool ViewerConfigor::SaveConfigure(const std::string &filename) {
    std::ofstream file(filename);
    cereal::JSONOutputArchive archive(file);
    archive(cereal::make_nvp("Configor", *this));
    return true;
}

ViewerConfigor &ViewerConfigor::WithWinName(const std::string &winName) {
    window.name = winName;
    return *this;
}

ViewerConfigor &ViewerConfigor::WithScreenShotSaveDir(const std::string &dir) {
    output.dataOutputPath = dir;
    return *this;
}

// -------------------
// MultiViewerConfigor
// -------------------

MultiViewerConfigor::MultiViewerConfigor(const std::vector<std::string> &subWinNames,
                                         const std::string &winName)
    : subWinNames(subWinNames),
      render(ObjRenderMode::NORMAL) {
    window.name = winName;
    for (const auto &name : this->subWinNames) {
        camera.insert({name, {}});
        grid.insert({name, {}});
    }
    window.width = static_cast<int>(window.width * 2.0 * 0.8);
    window.height = static_cast<int>(window.height * 0.8);
}

MultiViewerConfigor MultiViewerConfigor::LoadConfigure(const std::string &filename) {
    std::ifstream file(filename);
    MultiViewerConfigor configor({});
    cereal::JSONInputArchive archive(file);
    archive(cereal::make_nvp("Configor", configor));
    return configor;
}

bool MultiViewerConfigor::SaveConfigure(const std::string &filename) {
    std::ofstream file(filename);
    cereal::JSONOutputArchive archive(file);
    archive(cereal::make_nvp("Configor", *this));
    return true;
}

MultiViewerConfigor &MultiViewerConfigor::WithWinName(const std::string &winName) {
    window.name = winName;
    return *this;
}

MultiViewerConfigor &MultiViewerConfigor::WithScreenShotSaveDir(const std::string &dir) {
    output.dataOutputPath = dir;
    return *this;
}

}  // namespace ns_viewer
