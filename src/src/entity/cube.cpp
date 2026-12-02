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

#include "tiny-viewer/entity/cube.h"
#include "tiny-viewer/core/pose.hpp"
#include "array"

namespace ns_viewer {

Cube::Cube(
    const Posef &pose, bool lineMode, float xWidth, float yWidth, float zWidth, const Colour &color)
    : Entity(),
      lineMode(lineMode),
      color(color) {
    Eigen::Vector3f p = pose.translation;
    Eigen::Vector3f x = pose.rotation.col(0) * xWidth * 0.5f;
    Eigen::Vector3f y = pose.rotation.col(1) * yWidth * 0.5f;
    Eigen::Vector3f z = pose.rotation.col(2) * zWidth * 0.5f;

    v1 = p + x + y + z;
    v2 = p + x - y + z;
    v3 = p + x + y - z;
    v4 = p + x - y - z;

    v5 = p - x + y + z;
    v6 = p - x - y + z;
    v7 = p - x + y - z;
    v8 = p - x - y - z;
}

Cube::Cube(
    const Posef &pose, bool lineMode, const Colour &color, float xWidth, float yWidth, float zWidth)
    : Cube(pose, lineMode, xWidth, yWidth, zWidth, color) {}

Cube::~Cube() = default;

void Cube::Draw(Painter &p) const {
    p.Color(ExpandColor(color));

    if (lineMode) {
        p.LineWidth(DefaultLineSize);
        p.DrawLine(ExpandVec3(v1), ExpandVec3(v2));
        p.DrawLine(ExpandVec3(v3), ExpandVec3(v4));
        p.DrawLine(ExpandVec3(v1), ExpandVec3(v3));
        p.DrawLine(ExpandVec3(v2), ExpandVec3(v4));

        p.DrawLine(ExpandVec3(v5), ExpandVec3(v6));
        p.DrawLine(ExpandVec3(v7), ExpandVec3(v8));
        p.DrawLine(ExpandVec3(v5), ExpandVec3(v7));
        p.DrawLine(ExpandVec3(v6), ExpandVec3(v8));

        p.DrawLine(ExpandVec3(v1), ExpandVec3(v5));
        p.DrawLine(ExpandVec3(v2), ExpandVec3(v6));
        p.DrawLine(ExpandVec3(v3), ExpandVec3(v7));
        p.DrawLine(ExpandVec3(v4), ExpandVec3(v8));

    } else {
        // six faces as triangle strips: front, back, left, right, top, bottom
        const std::array<std::array<const Eigen::Vector3f *, 4>, 6> faces = {{
            {&v1, &v2, &v3, &v4},
            {&v5, &v6, &v7, &v8},
            {&v1, &v3, &v5, &v7},
            {&v2, &v4, &v6, &v8},
            {&v1, &v2, &v5, &v6},
            {&v3, &v4, &v7, &v8},
        }};
        for (const auto &face : faces) {
            p.Begin(Painter::TRIANGLE_STRIP);
            for (const Eigen::Vector3f *v : face) {
                p.Vertex(*v);
            }
            p.End();
        }
    }

    p.PointSize(DefaultPointSize);
    p.Begin(Painter::POINTS);
    p.Vertex(ExpandVec3(v1));
    p.Vertex(ExpandVec3(v2));
    p.Vertex(ExpandVec3(v3));
    p.Vertex(ExpandVec3(v4));
    p.Vertex(ExpandVec3(v5));
    p.Vertex(ExpandVec3(v6));
    p.Vertex(ExpandVec3(v7));
    p.Vertex(ExpandVec3(v8));
    p.End();
}

Cube::Ptr Cube::Create(const Posef &pose,
                       bool lineMode,
                       float xWidth,
                       float yWidth,
                       float zWidth,
                       const Colour &color) {
    return std::make_shared<Cube>(pose, lineMode, xWidth, yWidth, zWidth, color);
}

Cube::Ptr Cube::Create(const Posef &pose,
                       bool lineMode,
                       const Colour &color,
                       float xWidth,
                       float yWidth,
                       float zWidth) {
    return std::make_shared<Cube>(pose, lineMode, xWidth, yWidth, zWidth, color);
}

std::array<Eigen::Vector3f, 8> Cube::GetVertices() const {
    return {v1, v2, v3, v4, v5, v6, v7, v8};
}

Eigen::Vector3f Cube::GetCenter() const { return (v1 + v2 + v7 + v8) * 0.25f; }
}  // namespace ns_viewer