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

#include "tiny-viewer/core/painter.h"

namespace ns_viewer {

bool Painter::Batch::Transparent() const {
    for (std::size_t i = 3; i < rgba.size(); i += 4) {
        if (rgba[i] < 0.999f) {
            return true;
        }
    }
    return false;
}

void Painter::Batch::Append(const Painter::Batch &other) {
    xyz.insert(xyz.end(), other.xyz.cbegin(), other.xyz.cend());
    rgba.insert(rgba.end(), other.rgba.cbegin(), other.rgba.cend());
}

void Painter::Begin(Painter::Mode mode) {
    if (_inPrimitive) {
        // a missing 'End()' would silently drop geometry, flush what we have instead
        End();
    }
    _mode = mode;
    _inPrimitive = true;
    _vXYZ.clear();
    _vRGBA.clear();
}

void Painter::EmitSegment(Painter::Batch &batch, int i, int j) {
    batch.xyz.insert(batch.xyz.end(), _vXYZ.begin() + i * 3, _vXYZ.begin() + i * 3 + 3);
    batch.xyz.insert(batch.xyz.end(), _vXYZ.begin() + j * 3, _vXYZ.begin() + j * 3 + 3);
    batch.rgba.insert(batch.rgba.end(), _vRGBA.begin() + i * 4, _vRGBA.begin() + i * 4 + 4);
    batch.rgba.insert(batch.rgba.end(), _vRGBA.begin() + j * 4, _vRGBA.begin() + j * 4 + 4);
}

void Painter::EmitTriangle(int i, int j, int k) {
    for (int idx : {i, j, k}) {
        triangles.xyz.insert(triangles.xyz.end(), _vXYZ.begin() + idx * 3,
                             _vXYZ.begin() + idx * 3 + 3);
        triangles.rgba.insert(triangles.rgba.end(), _vRGBA.begin() + idx * 4,
                              _vRGBA.begin() + idx * 4 + 4);
    }
}

void Painter::End() {
    if (!_inPrimitive) {
        return;
    }
    _inPrimitive = false;
    const int n = static_cast<int>(_vXYZ.size() / 3);
    if (n == 0) {
        return;
    }
    switch (_mode) {
        case POINTS: {
            auto &batch = points[_pointSize];
            batch.xyz.insert(batch.xyz.end(), _vXYZ.cbegin(), _vXYZ.cend());
            batch.rgba.insert(batch.rgba.end(), _vRGBA.cbegin(), _vRGBA.cend());
        } break;
        case LINES: {
            auto &batch = lines[_lineWidth];
            for (int i = 0; i + 1 < n; i += 2) {
                EmitSegment(batch, i, i + 1);
            }
        } break;
        case LINE_STRIP:
        case LINE_LOOP: {
            auto &batch = lines[_lineWidth];
            for (int i = 0; i + 1 < n; ++i) {
                EmitSegment(batch, i, i + 1);
            }
            if (_mode == LINE_LOOP && n > 2) {
                EmitSegment(batch, n - 1, 0);
            }
        } break;
        case TRIANGLES: {
            for (int i = 0; i + 2 < n; i += 3) {
                EmitTriangle(i, i + 1, i + 2);
            }
        } break;
        case TRIANGLE_STRIP: {
            for (int i = 0; i + 2 < n; ++i) {
                // keep a consistent winding like OpenGL does
                if (i % 2 == 0) {
                    EmitTriangle(i, i + 1, i + 2);
                } else {
                    EmitTriangle(i + 1, i, i + 2);
                }
            }
        } break;
        case TRIANGLE_FAN:
        case POLYGON: {
            for (int i = 1; i + 1 < n; ++i) {
                EmitTriangle(0, i, i + 1);
            }
        } break;
        case QUADS: {
            for (int i = 0; i + 3 < n; i += 4) {
                EmitTriangle(i, i + 1, i + 2);
                EmitTriangle(i, i + 2, i + 3);
            }
        } break;
    }
    _vXYZ.clear();
    _vRGBA.clear();
}

void Painter::DrawLine(float x1, float y1, float z1, float x2, float y2, float z2) {
    // same as 'pangolin::glDrawLine': one GL_LINES segment with the current colour
    Begin(LINES);
    Vertex(x1, y1, z1);
    Vertex(x2, y2, z2);
    End();
}

void Painter::DrawAxis(const float *T, float size) {
    // same as 'pangolin::glDrawAxis(T, s)': x red, y green, z blue, colour state is not kept
    const float ox = T[12], oy = T[13], oz = T[14];
    float backup[4] = {_color[0], _color[1], _color[2], _color[3]};
    for (int axis = 0; axis < 3; ++axis) {
        const float ex = ox + T[axis * 4 + 0] * size;
        const float ey = oy + T[axis * 4 + 1] * size;
        const float ez = oz + T[axis * 4 + 2] * size;
        Color(axis == 0 ? 1.0f : 0.0f, axis == 1 ? 1.0f : 0.0f, axis == 2 ? 1.0f : 0.0f, 1.0f);
        DrawLine(ox, oy, oz, ex, ey, ez);
    }
    Color(backup[0], backup[1], backup[2], backup[3]);
}

bool Painter::Empty() const { return VertexCount() == 0; }

std::size_t Painter::VertexCount() const {
    std::size_t count = triangles.Size();
    for (const auto &[w, b] : lines) {
        count += b.Size();
    }
    for (const auto &[s, b] : points) {
        count += b.Size();
    }
    return count;
}

void Painter::Append(const Painter &other) {
    for (const auto &[w, b] : other.lines) {
        lines[w].Append(b);
    }
    for (const auto &[s, b] : other.points) {
        points[s].Append(b);
    }
    triangles.Append(other.triangles);
}

void Painter::Clear() {
    lines.clear();
    points.clear();
    triangles = Batch();
    _vXYZ.clear();
    _vRGBA.clear();
    _inPrimitive = false;
}

}  // namespace ns_viewer
