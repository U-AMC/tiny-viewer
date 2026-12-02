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

#ifndef TINY_VIEWER_PAINTER_H
#define TINY_VIEWER_PAINTER_H

#include "map"
#include "vector"
#include "Eigen/Core"
#include "tiny-viewer/core/colour.h"

namespace ns_viewer {

/**
 * CPU-side geometry recorder that replaces the immediate-mode OpenGL calls the entities used to
 * make (glBegin/glVertex/glColor/glLineWidth/glPointSize/glEnd). An entity's 'Draw(Painter&)'
 * records primitives into a Painter; the viewer turns the recorded geometry into Iridescence
 * drawables (glk::ThinLines, glk::PointCloudBuffer, glk::Mesh) on the GUI thread. Recording does
 * not touch OpenGL, so it is safe from any thread.
 *
 * Geometry is stored as plain float arrays (xyz / rgba) on purpose: the rendering backend is built
 * with the compiler flags Iridescence was built with, and plain floats keep that boundary free of
 * Eigen alignment differences.
 */
class Painter {
public:
    enum Mode {
        POINTS = 0,
        LINES,
        LINE_STRIP,
        LINE_LOOP,
        TRIANGLES,
        TRIANGLE_STRIP,
        TRIANGLE_FAN,
        QUADS,
        POLYGON
    };

    struct Batch {
        std::vector<float> xyz;
        std::vector<float> rgba;

        [[nodiscard]] std::size_t Size() const { return xyz.size() / 3; }

        [[nodiscard]] bool Empty() const { return xyz.empty(); }

        [[nodiscard]] bool Transparent() const;

        void Append(const Batch &other);
    };

    // line segments (vertex pairs), keyed by line width in pixels
    std::map<float, Batch> lines;
    // points, keyed by point size in pixels
    std::map<float, Batch> points;
    // triangles (vertex triples)
    Batch triangles;

protected:
    float _color[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    float _lineWidth = 1.0f;
    float _pointSize = 1.0f;
    Mode _mode = POINTS;
    bool _inPrimitive = false;
    // vertices of the current Begin/End block
    std::vector<float> _vXYZ, _vRGBA;

public:
    Painter() = default;

    // ------------------
    // state (glColor4f, glLineWidth, glPointSize)
    // ------------------
    void Color(float r, float g, float b, float a = 1.0f) {
        _color[0] = r, _color[1] = g, _color[2] = b, _color[3] = a;
    }

    void Color(const Colour &c) { Color(c.r, c.g, c.b, c.a); }

    void LineWidth(float width) { _lineWidth = width; }

    void PointSize(float size) { _pointSize = size; }

    [[nodiscard]] const float *CurrentColor() const { return _color; }

    // ------------------
    // primitives (glBegin/glVertex3f/glEnd)
    // ------------------
    void Begin(Mode mode);

    void Vertex(float x, float y, float z) {
        _vXYZ.push_back(x), _vXYZ.push_back(y), _vXYZ.push_back(z);
        _vRGBA.insert(_vRGBA.end(), _color, _color + 4);
    }

    template <typename Derived>
    void Vertex(const Eigen::MatrixBase<Derived> &v) {
        Vertex(static_cast<float>(v(0)), static_cast<float>(v(1)), static_cast<float>(v(2)));
    }

    void End();

    // reserve space for 'count' upcoming vertices of the current block
    void Reserve(std::size_t count) {
        _vXYZ.reserve(_vXYZ.size() + count * 3);
        _vRGBA.reserve(_vRGBA.size() + count * 4);
    }

    // ------------------
    // helpers (pangolin::glDrawLine, pangolin::glDrawAxis)
    // ------------------
    void DrawLine(float x1, float y1, float z1, float x2, float y2, float z2);

    template <typename D1, typename D2>
    void DrawLine(const Eigen::MatrixBase<D1> &s, const Eigen::MatrixBase<D2> &e) {
        DrawLine(static_cast<float>(s(0)), static_cast<float>(s(1)), static_cast<float>(s(2)),
                 static_cast<float>(e(0)), static_cast<float>(e(1)), static_cast<float>(e(2)));
    }

    // red/green/blue axes of the frame 'T' (4x4 column-major, like pangolin::glDrawAxis)
    void DrawAxis(const float *T, float size);

    template <typename Derived>
    void DrawAxis(const Eigen::MatrixBase<Derived> &T, float size) {
        float m[16];
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 4; ++i) {
                m[j * 4 + i] = static_cast<float>(T(i, j));
            }
        }
        DrawAxis(m, size);
    }

    // ------------------
    // results
    // ------------------
    [[nodiscard]] bool Empty() const;

    // number of recorded vertices (points + line vertices + triangle vertices)
    [[nodiscard]] std::size_t VertexCount() const;

    // merges the recorded geometry of 'other' into this painter
    void Append(const Painter &other);

    void Clear();

protected:
    void EmitTriangle(int i, int j, int k);

    void EmitSegment(Batch &batch, int i, int j);
};

}  // namespace ns_viewer

#endif  // TINY_VIEWER_PAINTER_H
