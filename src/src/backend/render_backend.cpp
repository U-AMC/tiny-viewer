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

// Iridescence back end of tiny-viewer. This translation unit is compiled with the flags Iridescence
// was built with (no '-march=native', see src/CMakeLists.txt) because it subclasses Iridescence
// classes and exchanges Eigen objects with them. Camera math is done on plain doubles.

#include "render_backend.h"

#include "algorithm"
#include "atomic"
#include "cctype"
#include "cmath"
#include "cstdlib"
#include "fstream"
#include "iostream"
#include "map"
#include "mutex"
#include "set"
#include "sstream"

#include "imgui.h"
#include "glk/mesh.hpp"
#include "glk/thin_lines.hpp"
#include "glk/pointcloud_buffer.hpp"
#include "glk/io/mesh_io.hpp"
#include "guik/camera/camera_control.hpp"
#include "guik/camera/projection_control.hpp"
#include "guik/viewer/light_viewer.hpp"

namespace ns_viewer::backend {

namespace {

// ----------------------------------------------------------------------------------------------
// small vector math on doubles
// ----------------------------------------------------------------------------------------------
using V3 = std::array<double, 3>;

V3 Add(const V3 &a, const V3 &b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }

V3 Sub(const V3 &a, const V3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

V3 Mul(const V3 &a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }

double Dot(const V3 &a, const V3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

V3 Cross(const V3 &a, const V3 &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

V3 Normalized(const V3 &a) {
    const double n = std::sqrt(Dot(a, a));
    return n > 1E-15 ? Mul(a, 1.0 / n) : a;
}

// Rodrigues rotation of 'v' about the unit axis 'k'
V3 Rotate(const V3 &v, const V3 &k, double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    return Add(Add(Mul(v, c), Mul(Cross(k, v), s)), Mul(k, Dot(k, v) * (1.0 - c)));
}

std::mutex &WindowMutex() {
    // Iridescence's LightViewer is a process-wide singleton: one tiny-viewer window at a time
    static std::mutex mutex;
    return mutex;
}

// ----------------------------------------------------------------------------------------------
// camera control: orbit / pan / zoom like pangolin::Handler3D with the world z axis up
// ----------------------------------------------------------------------------------------------
class TinyCameraControl : public guik::CameraControl {
private:
    mutable std::mutex _mutex;
    V3 _eye{6.0, 6.0, 6.0};
    V3 _fwd{0.0, 0.0, -1.0};
    V3 _up{0.0, 1.0, 0.0};
    double _dist = 1.0;
    // the matrix last set, returned unchanged until the user moves the camera (so a saved view
    // round-trips exactly)
    CamView::GlMatrix _mv;
    bool _exact = true;
    double _near, _far;
    // focal length in pixels (pan speed), from the configured intrinsics
    double _focal;
    std::array<float, 2> _last{0.0f, 0.0f};

public:
    TinyCameraControl(const CamView::GlMatrix &modelView,
                      double focus,
                      double near,
                      double far,
                      double focal)
        : _near(near),
          _far(far),
          _focal(focal > 1.0 ? focal : 420.0) {
        SetModelView(modelView, focus);
    }

    void SetModelView(const CamView::GlMatrix &mv, double focus) {
        std::lock_guard<std::mutex> lock(_mutex);
        _mv = mv;
        _exact = true;
        const auto &m = mv.m;
        const V3 x{m[0], m[4], m[8]}, y{m[1], m[5], m[9]}, z{m[2], m[6], m[10]};
        // eye = -R^T * t
        _eye = Mul(Add(Add(Mul(x, m[12]), Mul(y, m[13])), Mul(z, m[14])), -1.0);
        _fwd = Normalized(Mul(z, -1.0));
        _up = Normalized(y);
        if (focus > 0.0) {
            _dist = focus;
        }
    }

    [[nodiscard]] CamView::GlMatrix ModelView() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return ModelViewNoLock();
    }

    void mouse(const Eigen::Vector2f &p, int, bool down) override {
        if (down) {
            std::lock_guard<std::mutex> lock(_mutex);
            _last = {p[0], p[1]};
        }
    }

    void drag(const Eigen::Vector2f &p, int button) override {
        std::lock_guard<std::mutex> lock(_mutex);
        const double dx = p[0] - _last[0], dy = p[1] - _last[1];
        _last = {p[0], p[1]};
        if (dx == 0.0 && dy == 0.0) {
            return;
        }
        _exact = false;
        if (button == 0) {
            // orbit about the focus point: yaw around world z, pitch around the camera x axis
            constexpr double RadPerPixel = 0.005;
            const V3 pivot = Add(_eye, Mul(_fwd, _dist));
            V3 offset = Sub(_eye, pivot);
            const V3 zAxis{0.0, 0.0, 1.0};
            const double yaw = -dx * RadPerPixel;
            offset = Rotate(offset, zAxis, yaw);
            _fwd = Rotate(_fwd, zAxis, yaw);
            _up = Rotate(_up, zAxis, yaw);
            const V3 right = Normalized(Cross(_fwd, _up));
            const double pitch = -dy * RadPerPixel;
            offset = Rotate(offset, right, pitch);
            _fwd = Normalized(Rotate(_fwd, right, pitch));
            _up = Normalized(Rotate(_up, right, pitch));
            _eye = Add(pivot, offset);
        } else {
            // pan in the image plane, at the depth of the focus point
            const V3 right = Normalized(Cross(_fwd, _up));
            const double s = _dist / _focal;
            _eye = Add(_eye, Add(Mul(right, -dx * s), Mul(_up, dy * s)));
        }
    }

    void scroll(const Eigen::Vector2f &rel) override {
        if (rel[1] == 0.0f) {
            return;
        }
        std::lock_guard<std::mutex> lock(_mutex);
        // note: Iridescence forwards the wheel once per mouse button (3x a frame)
        _exact = false;
        const V3 pivot = Add(_eye, Mul(_fwd, _dist));
        _dist = std::max(_near * 2.0, _dist * std::pow(0.95, rel[1]));
        _eye = Sub(pivot, Mul(_fwd, _dist));
    }

    void lookat(const Eigen::Vector3f &pt) override {
        std::lock_guard<std::mutex> lock(_mutex);
        _exact = false;
        const V3 pivot{pt[0], pt[1], pt[2]};
        _eye = Sub(pivot, Mul(_fwd, _dist));
    }

    [[nodiscard]] Eigen::Vector2f depth_range() const override {
        return {static_cast<float>(_near), static_cast<float>(_far)};
    }

    [[nodiscard]] Eigen::Matrix4f view_matrix() const override {
        const CamView::GlMatrix mv = ModelView();
        Eigen::Matrix4f m;
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) {
                m(r, c) = static_cast<float>(mv.m[c * 4 + r]);
            }
        }
        return m;
    }

    [[nodiscard]] std::string name() const override { return "TinyViewerCameraControl"; }

private:
    [[nodiscard]] CamView::GlMatrix ModelViewNoLock() const {
        if (_exact) {
            return _mv;
        }
        return CamView::ModelViewLookAt(_eye, Add(_eye, _fwd), _up);
    }
};

// ----------------------------------------------------------------------------------------------
// projection control: fixed pin-hole projection from the configured intrinsics; if the canvas
// aspect differs from the camera's, the horizontal field of view is widened/narrowed
// ----------------------------------------------------------------------------------------------
class TinyProjectionControl : public guik::ProjectionControl {
private:
    mutable std::mutex _mutex;
    CamView::GlMatrix _proj;
    double _aspect;
    int _width = 1, _height = 1;

public:
    TinyProjectionControl(const CamView::GlMatrix &proj, int camWidth, int camHeight)
        : _proj(proj),
          _aspect(static_cast<double>(camWidth) / std::max(1, camHeight)) {}

    void SetProjection(const CamView::GlMatrix &proj) {
        std::lock_guard<std::mutex> lock(_mutex);
        _proj = proj;
    }

    [[nodiscard]] CamView::GlMatrix Projection() const {
        std::lock_guard<std::mutex> lock(_mutex);
        return _proj;
    }

    void set_size(const Eigen::Vector2i &size) override {
        std::lock_guard<std::mutex> lock(_mutex);
        _width = std::max(1, size[0]);
        _height = std::max(1, size[1]);
    }

    void set_depth_range(const Eigen::Vector2f &) override {}

    [[nodiscard]] Eigen::Matrix4f projection_matrix() const override {
        std::lock_guard<std::mutex> lock(_mutex);
        const double k = _aspect / (static_cast<double>(_width) / _height);
        Eigen::Matrix4f m;
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) {
                double v = _proj.m[c * 4 + r];
                if (r == 0 && c < 3) {
                    v *= k;
                }
                m(r, c) = static_cast<float>(v);
            }
        }
        return m;
    }

    [[nodiscard]] std::string name() const override { return "TinyViewerProjectionControl"; }
};

// ----------------------------------------------------------------------------------------------
// minimal '.obj' reader (v / vn / f), coloured like Pangolin's model shader modes
// ----------------------------------------------------------------------------------------------
std::shared_ptr<glk::Drawable> LoadObjMesh(const std::string &filename, ObjRenderMode mode) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        return nullptr;
    }
    std::vector<V3> positions, normals;
    std::vector<float> xyz, nxyz, rgba;
    auto index = [](const std::string &tok, std::size_t count) -> long {
        if (tok.empty()) {
            return -1;
        }
        const long i = std::stol(tok);
        return i < 0 ? static_cast<long>(count) + i : i - 1;
    };
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream ss(line);
        std::string type;
        ss >> type;
        if (type == "v") {
            V3 v{};
            ss >> v[0] >> v[1] >> v[2];
            positions.push_back(v);
        } else if (type == "vn") {
            V3 n{};
            ss >> n[0] >> n[1] >> n[2];
            normals.push_back(Normalized(n));
        } else if (type == "f") {
            std::vector<std::pair<long, long>> corners;
            std::string tok;
            while (ss >> tok) {
                // v, v/vt, v//vn, v/vt/vn
                const auto s1 = tok.find('/');
                const std::string vs = tok.substr(0, s1);
                std::string ns;
                if (s1 != std::string::npos) {
                    const auto s2 = tok.find('/', s1 + 1);
                    if (s2 != std::string::npos) {
                        ns = tok.substr(s2 + 1);
                    }
                }
                corners.emplace_back(index(vs, positions.size()), index(ns, normals.size()));
            }
            for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
                const std::array<std::pair<long, long>, 3> tri{corners[0], corners[i],
                                                               corners[i + 1]};
                bool valid = true;
                for (const auto &c : tri) {
                    valid = valid && c.first >= 0 && c.first < static_cast<long>(positions.size());
                }
                if (!valid) {
                    continue;
                }
                const V3 faceNormal =
                    Normalized(Cross(Sub(positions[tri[1].first], positions[tri[0].first]),
                                     Sub(positions[tri[2].first], positions[tri[0].first])));
                for (const auto &c : tri) {
                    const V3 &p = positions[c.first];
                    const V3 n = (c.second >= 0 && c.second < static_cast<long>(normals.size()))
                                     ? normals[c.second]
                                     : faceNormal;
                    for (int k = 0; k < 3; ++k) {
                        xyz.push_back(static_cast<float>(p[k]));
                        nxyz.push_back(static_cast<float>(n[k]));
                    }
                    if (mode == ObjRenderMode::COLOR || mode == ObjRenderMode::VERTEX) {
                        // plain grey, shaded by the normal's z so the shape stays readable
                        const auto g = static_cast<float>(0.55 + 0.35 * std::abs(n[2]));
                        rgba.insert(rgba.end(), {g, g, g, 1.0f});
                    } else {
                        // NORMAL (and the texture/uv/matcap modes, which have no data here)
                        for (int k = 0; k < 3; ++k) {
                            rgba.push_back(static_cast<float>(n[k] * 0.5 + 0.5));
                        }
                        rgba.push_back(1.0f);
                    }
                }
            }
        }
    }
    const int count = static_cast<int>(xyz.size() / 3);
    if (count == 0) {
        return nullptr;
    }
    std::vector<unsigned int> indices(count);
    for (int i = 0; i < count; ++i) {
        indices[i] = i;
    }
    return std::make_shared<glk::Mesh>(xyz.data(), sizeof(float) * 3, nxyz.data(),
                                       sizeof(float) * 3, rgba.data(), sizeof(float) * 4, count,
                                       indices.data(), count);
}

// tiny-viewer key code -> ImGui key (+ ctrl)
bool DecodeKey(int code, ImGuiKey &key, bool &ctrl) {
    ctrl = false;
    if (code >= 'a' && code <= 'z') {
        key = static_cast<ImGuiKey>(ImGuiKey_A + (code - 'a'));
        return true;
    }
    if (code >= 'A' && code <= 'Z') {
        key = static_cast<ImGuiKey>(ImGuiKey_A + (code - 'A'));
        return true;
    }
    if (code >= '0' && code <= '9') {
        key = static_cast<ImGuiKey>(ImGuiKey_0 + (code - '0'));
        return true;
    }
    if (code - KEY_CTRL >= 'a' && code - KEY_CTRL <= 'z') {
        ctrl = true;
        key = static_cast<ImGuiKey>(ImGuiKey_A + (code - KEY_CTRL - 'a'));
        return true;
    }
    switch (code) {
        case ' ':
            key = ImGuiKey_Space;
            return true;
        case '-':
            key = ImGuiKey_Minus;
            return true;
        case '=':
            key = ImGuiKey_Equal;
            return true;
        case ',':
            key = ImGuiKey_Comma;
            return true;
        case '.':
            key = ImGuiKey_Period;
            return true;
        case '/':
            key = ImGuiKey_Slash;
            return true;
        default:
            return false;
    }
}

struct ShotRequest {
    std::string prefix;
    std::function<void(const std::string &, bool)> onSaved;
};

}  // namespace

// ----------------------------------------------------------------------------------------------
// Backend::Impl
// ----------------------------------------------------------------------------------------------
struct Backend::Impl {
    struct View {
        ViewSpec spec;
        std::shared_ptr<TinyCameraControl> cam;
        std::shared_ptr<TinyProjectionControl> proj;
        // guarded by 'mutex'
        std::map<std::string, GeometryPtr> geometry;
        std::map<std::string, std::string> meshes;
        // GUI thread only
        guik::LightViewerContext *ctx = nullptr;
        std::map<std::string, std::vector<std::string>> drawables;
        std::array<int, 4> rect{0, 0, 0, 0};
    };

    WindowSpec window;
    std::vector<std::string> order;
    // the map itself is never modified after construction
    std::map<std::string, View> views;

    mutable std::mutex mutex;
    // non-null while the window is up (guarded by 'mutex')
    guik::LightViewer *lv = nullptr;
    std::atomic<bool> closeRequested{false};
    std::vector<ShotRequest> shots;

    // GUI thread only
    std::map<std::string, std::shared_ptr<glk::Drawable>> meshCache;

    View &At(const std::string &view) {
        auto iter = views.find(view);
        if (iter == views.end()) {
            throw std::out_of_range("[tiny-viewer] there is no view named '" + view + "'");
        }
        return iter->second;
    }

    [[nodiscard]] const View &At(const std::string &view) const {
        return const_cast<Impl *>(this)->At(view);
    }

    // ---------------- GUI thread ----------------
    void DropGeometry(View &v, const std::string &key) {
        auto iter = v.drawables.find(key);
        if (iter == v.drawables.end()) {
            return;
        }
        for (const auto &name : iter->second) {
            v.ctx->remove_drawable(name);
        }
        v.drawables.erase(iter);
    }

    void UploadGeometry(View &v, const std::string &key, const GeometryPtr &geo) {
        DropGeometry(v, key);
        if (geo == nullptr) {
            return;
        }
        std::vector<std::string> names;
        int idx = 0;
        for (const auto &[width, batch] : geo->lines) {
            if (batch.Empty()) {
                continue;
            }
            auto lines = std::make_shared<glk::ThinLines>(batch.xyz.data(), batch.rgba.data(),
                                                          static_cast<int>(batch.Size()), false,
                                                          width);
            guik::ShaderSetting setting = guik::VertexColor();
            if (batch.Transparent()) {
                setting.make_transparent();
            }
            names.push_back(key + "/l" + std::to_string(idx++));
            v.ctx->update_drawable(names.back(), lines, setting);
        }
        idx = 0;
        for (const auto &[size, batch] : geo->points) {
            if (batch.Empty()) {
                continue;
            }
            auto points = std::make_shared<glk::PointCloudBuffer>(
                batch.xyz.data(), sizeof(float) * 3, static_cast<int>(batch.Size()));
            points->add_color(batch.rgba.data(), sizeof(float) * 4,
                              static_cast<int>(batch.Size()));
            // constant size in pixels, like glPointSize: gl_PointSize = scale * size * (1 - z) +
            // offset with scale = 0 in screen-space mode. The modes are added as plain ints: in
            // Iridescence 1.1.3 'set_point_scale_screenspace()' & co. store the enum type, which
            // ShaderParameter does not support (the parameter ends up invalid and is ignored).
            guik::ShaderSetting setting = guik::VertexColor();
            setting.add("point_scale_mode", static_cast<int>(guik::PointScaleMode::SCREENSPACE));
            setting.add("point_shape_mode", static_cast<int>(guik::PointShapeMode::RECTANGLE));
            setting.add("point_size", size);
            setting.set_point_scale(0.0f);
            setting.add("point_size_offset", size);
            if (batch.Transparent()) {
                setting.make_transparent();
            }
            names.push_back(key + "/p" + std::to_string(idx++));
            v.ctx->update_drawable(names.back(), points, setting);
        }
        if (!geo->triangles.Empty()) {
            const auto &tri = geo->triangles;
            const bool transparent = tri.Transparent();
            const int count = static_cast<int>(tri.Size());
            // Iridescence culls back faces in its transparent pass: draw transparent triangles
            // with both windings so they stay visible from both sides, as before
            std::vector<unsigned int> indices;
            indices.reserve(transparent ? count * 2 : count);
            for (int i = 0; i < count; ++i) {
                indices.push_back(i);
            }
            if (transparent) {
                for (int i = 0; i + 2 < count; i += 3) {
                    indices.push_back(i), indices.push_back(i + 2), indices.push_back(i + 1);
                }
            }
            auto mesh = std::make_shared<glk::Mesh>(
                tri.xyz.data(), sizeof(float) * 3, nullptr, 0, tri.rgba.data(), sizeof(float) * 4,
                count, indices.data(), static_cast<int>(indices.size()));
            guik::ShaderSetting setting = guik::VertexColor();
            if (transparent) {
                setting.make_transparent();
            }
            names.push_back(key + "/t");
            v.ctx->update_drawable(names.back(), mesh, setting);
        }
        v.drawables[key] = std::move(names);
    }

    void DropMesh(View &v, const std::string &key) { v.ctx->remove_drawable("mesh/" + key); }

    void UploadMesh(View &v, const std::string &key, const std::string &filename) {
        auto iter = meshCache.find(filename);
        if (iter == meshCache.end()) {
            std::shared_ptr<glk::Drawable> drawable;
            std::string ext = filename.substr(filename.find_last_of('.') + 1);
            std::transform(ext.begin(), ext.end(), ext.begin(),
                           [](unsigned char c) { return std::tolower(c); });
            if (ext == "obj") {
                drawable = LoadObjMesh(filename, static_cast<ObjRenderMode>(window.objRenderMode));
            } else {
                drawable = glk::load_mesh_model(filename);
            }
            if (drawable == nullptr) {
                std::cerr << "\033[93m[tiny-viewer] failed to load the model '" << filename << "'"
                          << "\033[0m" << std::endl;
            }
            iter = meshCache.insert({filename, drawable}).first;
        }
        if (iter->second != nullptr) {
            guik::ShaderSetting setting = guik::VertexColor();
            v.ctx->update_drawable("mesh/" + key, iter->second, setting);
        }
    }

    // places the sub views (multi view mode), called every frame before they are drawn
    void LayoutViews() {
        const ImVec2 disp = ImGui::GetIO().DisplaySize;
        const int W = std::max(1, static_cast<int>(disp.x));
        const int H = std::max(1, static_cast<int>(disp.y));
        const int n = static_cast<int>(order.size());
        if (n == 0) {
            return;
        }
        const View &first = views.at(order.front());
        const double aspect =
            static_cast<double>(first.spec.width) / std::max(1, first.spec.height);

        int cols = 1, rows = 1;
        switch (window.layout) {
            case LayoutOverlay:
                cols = rows = 1;
                break;
            case LayoutVertical:
            case LayoutEqualVertical:
                cols = 1, rows = n;
                break;
            case LayoutHorizontal:
            case LayoutEqualHorizontal:
                cols = n, rows = 1;
                break;
            case LayoutEqual:
            default: {
                // the grid that gives the views the largest area (like pangolin's LayoutEqual)
                double bestArea = -1.0;
                for (int c = 1; c <= n; ++c) {
                    const int r = (n + c - 1) / c;
                    const double cw = static_cast<double>(W) / c, ch = static_cast<double>(H) / r;
                    const double vw = std::min(cw, ch * aspect);
                    const double area = vw * (vw / aspect);
                    if (area > bestArea + 1E-6) {
                        bestArea = area, cols = c, rows = r;
                    }
                }
            } break;
        }
        const double cw = static_cast<double>(W) / cols, ch = static_cast<double>(H) / rows;
        const int vw = std::max(1, static_cast<int>(std::min(cw, ch * aspect)));
        const int vh = std::max(1, static_cast<int>(vw / aspect));
        const int ox = (W - vw * cols) / 2, oy = (H - vh * rows) / 2;

        const ImGuiWindowFlags flags =
            ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
            ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoBringToFrontOnFocus |
            ImGuiWindowFlags_NoDocking;
        for (int i = 0; i < n; ++i) {
            View &v = views.at(order.at(i));
            const int x = window.layout == LayoutOverlay ? ox : ox + (i % cols) * vw;
            const int y = window.layout == LayoutOverlay ? oy : oy + (i / cols) * vh;
            if (v.rect[2] != vw || v.rect[3] != vh) {
                v.ctx->set_size(Eigen::Vector2i(vw, vh));
                v.proj->set_size(Eigen::Vector2i(vw, vh));
            }
            v.rect = {x, y, vw, vh};
            // the first 'Begin' of a window in a frame decides its flags and padding
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::SetNextWindowPos(ImVec2(static_cast<float>(x), static_cast<float>(y)),
                                    ImGuiCond_Always);
            ImGui::Begin(v.spec.name.c_str(), nullptr, flags);
            ImGui::End();
            ImGui::PopStyleVar(3);
        }
    }
};

namespace {
std::mutex &RegistryMutex() {
    static std::mutex mutex;
    return mutex;
}

std::set<Backend::Impl *> &Registry() {
    static std::set<Backend::Impl *> registry;
    return registry;
}
}  // namespace

// ----------------------------------------------------------------------------------------------
// Backend
// ----------------------------------------------------------------------------------------------
Backend::Backend(const WindowSpec &window, const std::vector<ViewSpec> &views)
    : _impl(std::make_unique<Impl>()) {
    _impl->window = window;
    for (const auto &spec : views) {
        Impl::View v;
        v.spec = spec;
        // focal length in pixels from the projection: P(1,1) = 2 fy / h
        const double focal = spec.camView.projection.m[5] * spec.height * 0.5;
        v.cam = std::make_shared<TinyCameraControl>(spec.camView.modelView, spec.focus, spec.near,
                                                    spec.far, focal);
        v.proj = std::make_shared<TinyProjectionControl>(spec.camView.projection, spec.width,
                                                         spec.height);
        _impl->order.push_back(spec.name);
        _impl->views.insert({spec.name, std::move(v)});
    }
    std::lock_guard<std::mutex> lock(RegistryMutex());
    Registry().insert(_impl.get());
}

Backend::~Backend() {
    std::lock_guard<std::mutex> lock(RegistryMutex());
    Registry().erase(_impl.get());
}

void Backend::SetGeometry(const std::string &view, const std::string &key, GeometryPtr geometry) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto &v = _impl->At(view);
    v.geometry[key] = geometry;
    if (_impl->lv != nullptr) {
        Impl *impl = _impl.get();
        _impl->lv->invoke([impl, view, key, geometry]() {
            impl->UploadGeometry(impl->views.at(view), key, geometry);
        });
    }
}

void Backend::RemoveGeometry(const std::string &view, const std::string &key) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto &v = _impl->At(view);
    if (v.geometry.erase(key) == 0) {
        return;
    }
    if (_impl->lv != nullptr) {
        Impl *impl = _impl.get();
        _impl->lv->invoke([impl, view, key]() { impl->DropGeometry(impl->views.at(view), key); });
    }
}

void Backend::ClearGeometry(const std::string &view) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto &v = _impl->At(view);
    v.geometry.clear();
    if (_impl->lv != nullptr) {
        Impl *impl = _impl.get();
        _impl->lv->invoke([impl, view]() {
            auto &gv = impl->views.at(view);
            std::vector<std::string> keys;
            for (const auto &[key, names] : gv.drawables) {
                keys.push_back(key);
            }
            for (const auto &key : keys) {
                impl->DropGeometry(gv, key);
            }
        });
    }
}

void Backend::SetMesh(const std::string &view, const std::string &key, const std::string &filename) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto &v = _impl->At(view);
    v.meshes[key] = filename;
    if (_impl->lv != nullptr) {
        Impl *impl = _impl.get();
        _impl->lv->invoke([impl, view, key, filename]() {
            impl->UploadMesh(impl->views.at(view), key, filename);
        });
    }
}

void Backend::RemoveMesh(const std::string &view, const std::string &key) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    auto &v = _impl->At(view);
    if (v.meshes.erase(key) == 0) {
        return;
    }
    if (_impl->lv != nullptr) {
        Impl *impl = _impl.get();
        _impl->lv->invoke([impl, view, key]() { impl->DropMesh(impl->views.at(view), key); });
    }
}

void Backend::SetCamView(const std::string &view, const CamView &camView) {
    auto &v = _impl->At(view);
    v.proj->SetProjection(camView.projection);
    v.cam->SetModelView(camView.modelView, -1.0);
}

void Backend::SetModelView(const std::string &view,
                           const CamView::GlMatrix &modelView,
                           double focus) {
    _impl->At(view).cam->SetModelView(modelView, focus);
}

CamView Backend::GetCamView(const std::string &view) const {
    const auto &v = _impl->At(view);
    CamView camView;
    camView.projection = v.proj->Projection();
    camView.modelView = v.cam->ModelView();
    return camView;
}

void Backend::RequestScreenShot(const std::string &prefix,
                                const std::function<void(const std::string &, bool)> &onSaved) {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    _impl->shots.push_back({prefix, onSaved});
}

void Backend::RequestClose() { _impl->closeRequested = true; }

bool Backend::IsRunning() const {
    std::lock_guard<std::mutex> lock(_impl->mutex);
    return _impl->lv != nullptr;
}

bool Backend::Run(const std::function<void()> &onStarted,
                  const std::vector<std::pair<int, std::function<void()>>> &keyCallbacks) {
    std::unique_lock<std::mutex> windowLock(WindowMutex(), std::defer_lock);
    if (!windowLock.try_lock()) {
        std::cout << "\033[93m[tiny-viewer] another viewer window is open, '"
                  << _impl->window.title << "' opens after it is closed.\033[0m" << std::endl;
        windowLock.lock();
    }
    const char *x11 = std::getenv("DISPLAY");
    const char *wayland = std::getenv("WAYLAND_DISPLAY");
    if ((x11 == nullptr || *x11 == '\0') && (wayland == nullptr || *wayland == '\0')) {
        std::cerr << "\033[91m[tiny-viewer] no display available (DISPLAY is not set), the window '"
                  << _impl->window.title << "' is not opened.\033[0m" << std::endl;
        return false;
    }
    _impl->closeRequested = false;

    Impl &impl = *_impl;
    const auto &w = impl.window;
    guik::LightViewer *lv =
        guik::LightViewer::instance(Eigen::Vector2i(w.width, w.height), false, w.title);
    // do not leave an 'imgui.ini' in the working directory
    ImGui::GetIO().IniFilename = nullptr;

    const Eigen::Vector4f bg(w.background[0], w.background[1], w.background[2], w.background[3]);
    lv->set_clear_color(bg);
    lv->disable_xy_grid();

    if (w.singleView) {
        auto &v = impl.views.at(impl.order.front());
        v.ctx = lv;
        lv->set_camera_control(v.cam);
        lv->set_projection_control(v.proj);
        v.proj->set_size(lv->canvas_size());
    } else {
        for (const auto &name : impl.order) {
            auto &v = impl.views.at(name);
            auto ctx = lv->sub_viewer(name, Eigen::Vector2i(v.spec.width, v.spec.height));
            ctx->set_clear_color(bg);
            ctx->disable_xy_grid();
            ctx->set_camera_control(v.cam);
            ctx->set_projection_control(v.proj);
            v.proj->set_size(ctx->canvas_size());
            v.rect = {0, 0, v.spec.width, v.spec.height};
            v.ctx = ctx.get();
        }
    }

    // decoded key callbacks
    struct Key {
        ImGuiKey key;
        bool ctrl;
        std::function<void()> func;
    };
    std::vector<Key> keys;
    for (const auto &[code, func] : keyCallbacks) {
        Key k{ImGuiKey_None, false, func};
        if (DecodeKey(code, k.key, k.ctrl)) {
            keys.push_back(k);
        } else {
            std::cerr << "\033[93m[tiny-viewer] key code " << code
                      << " is not supported, its callback is ignored.\033[0m" << std::endl;
        }
    }

    lv->register_ui_callback("tiny-viewer", [&impl, lv, keys]() {
        if (!impl.window.singleView) {
            impl.LayoutViews();
        }
        // key callbacks
        const ImGuiIO &io = ImGui::GetIO();
        if (!io.WantTextInput) {
            for (const auto &k : keys) {
                if (ImGui::IsKeyPressed(k.key, false) && io.KeyCtrl == k.ctrl) {
                    try {
                        k.func();
                    } catch (const std::exception &e) {
                        std::cerr << "\033[91m[tiny-viewer] key callback failed: " << e.what()
                                  << "\033[0m" << std::endl;
                    }
                }
            }
        }
        // screenshots, taken once the frame is rendered
        std::vector<ShotRequest> shots;
        {
            std::lock_guard<std::mutex> lock(impl.mutex);
            shots.swap(impl.shots);
        }
        if (!shots.empty()) {
            lv->invoke_after_rendering([&impl, shots]() {
                for (const auto &shot : shots) {
                    for (const auto &name : impl.order) {
                        const std::string file = impl.window.singleView
                                                     ? shot.prefix + ".png"
                                                     : shot.prefix + "_" + name + ".png";
                        const bool ok = impl.views.at(name).ctx->save_color_buffer(file);
                        if (shot.onSaved) {
                            shot.onSaved(file, ok);
                        }
                    }
                }
            });
        }
    });

    // upload what was added before the window existed, then go live
    {
        std::lock_guard<std::mutex> lock(impl.mutex);
        for (const auto &name : impl.order) {
            auto &v = impl.views.at(name);
            for (const auto &[key, geo] : v.geometry) {
                impl.UploadGeometry(v, key, geo);
            }
            for (const auto &[key, filename] : v.meshes) {
                impl.UploadMesh(v, key, filename);
            }
        }
        impl.lv = lv;
    }

    if (onStarted) {
        onStarted();
    }

    while (lv->spin_once()) {
        if (impl.closeRequested) {
            lv->close();
        }
    }

    {
        std::lock_guard<std::mutex> lock(impl.mutex);
        impl.lv = nullptr;
        // GL objects must go while the context exists
        for (auto &[name, v] : impl.views) {
            v.ctx = nullptr;
            v.drawables.clear();
            v.rect = {0, 0, 0, 0};
        }
        impl.meshCache.clear();
        guik::LightViewer::destroy();
    }
    impl.closeRequested = false;
    return true;
}

void CloseAll() {
    std::lock_guard<std::mutex> lock(RegistryMutex());
    for (auto *impl : Registry()) {
        impl->closeRequested = true;
    }
}

}  // namespace ns_viewer::backend
