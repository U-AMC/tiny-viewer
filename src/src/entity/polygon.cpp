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

#include "tiny-viewer/entity/polygon.h"

namespace ns_viewer {

Polygon::Polygon(const std::vector<Eigen::Vector3f> &verts, bool lineMode, const Colour &color)
    : Entity(),
      verts(verts),
      lineMode(lineMode),
      color(color) {}

Polygon::~Polygon() = default;

Polygon::Ptr Polygon::Create(const std::vector<Eigen::Vector3f> &verts,
                             bool lineMode,
                             const Colour &color) {
    return std::make_shared<Polygon>(verts, lineMode, color);
}

void Polygon::Draw(Painter &p) const {
    p.Color(ExpandColor(color));
    if (lineMode) {
        p.PointSize(DefaultPointSize);
        p.Begin(Painter::POINTS);
        for (const auto &v : verts) {
            p.Vertex(ExpandVec3(v));
        }
        p.End();
        p.LineWidth(DefaultLineSize);
        p.Begin(Painter::LINE_LOOP);
        for (const auto &v : verts) {
            p.Vertex(ExpandVec3(v));
        }
        p.End();
    } else {
        p.Begin(Painter::POLYGON);
        for (const auto &v : verts) {
            p.Vertex(ExpandVec3(v));
        }
        p.End();
    }
}
}  // namespace ns_viewer