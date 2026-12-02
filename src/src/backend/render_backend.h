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

#ifndef TINY_VIEWER_RENDER_BACKEND_H
#define TINY_VIEWER_RENDER_BACKEND_H

// Private header (not installed). Interface between the viewer front end (compiled like its
// consumers, '-march=native') and the Iridescence back end (compiled like Iridescence). Only plain
// types cross it (strings, floats, std::array<double, 16>, Painter's float arrays), so the two
// sides cannot disagree on Eigen's alignment.

#include "array"
#include "functional"
#include "memory"
#include "string"
#include "vector"
#include "tiny-viewer/core/painter.h"
#include "tiny-viewer/core/viewer_configor.h"

namespace ns_viewer::backend {

struct WindowSpec {
    std::string title;
    int width = 1280;
    int height = 960;
    std::array<float, 4> background{1.0f, 1.0f, 1.0f, 1.0f};
    int layout = LayoutEqual;
    // true: one view drawn on the whole window ('Viewer'); false: named sub views ('MultiViewer')
    bool singleView = false;
    int objRenderMode = static_cast<int>(ObjRenderMode::NORMAL);
};

struct ViewSpec {
    std::string name;
    // size of the configured camera image (aspect of the view)
    int width = 640;
    int height = 480;
    double near = 0.01;
    double far = 100.0;
    // focus distance used to orbit when the camera is set from a pose
    double focus = 1.0;
    CamView camView;
};

class Backend {
public:
    using Ptr = std::shared_ptr<Backend>;
    using GeometryPtr = std::shared_ptr<const Painter>;

    struct Impl;

private:
    std::unique_ptr<Impl> _impl;

public:
    Backend(const WindowSpec &window, const std::vector<ViewSpec> &views);

    ~Backend();

    Backend(const Backend &) = delete;

    Backend &operator=(const Backend &) = delete;

    // ------------------------------------------------------------
    // thread safe: may be called from any thread, before or while 'Run' runs
    // ------------------------------------------------------------

    // add or replace the geometry stored under 'key' in 'view'
    void SetGeometry(const std::string &view, const std::string &key, GeometryPtr geometry);

    void RemoveGeometry(const std::string &view, const std::string &key);

    void ClearGeometry(const std::string &view);

    // add or replace a mesh model (an '.obj' file, other formats through assimp)
    void SetMesh(const std::string &view, const std::string &key, const std::string &filename);

    void RemoveMesh(const std::string &view, const std::string &key);

    void SetCamView(const std::string &view, const CamView &camView);

    // model view (world to camera, OpenGL convention), keeping the projection; 'focus' is the
    // distance of the orbit centre in front of the camera (<= 0 keeps the current one)
    void SetModelView(const std::string &view, const CamView::GlMatrix &modelView, double focus);

    [[nodiscard]] CamView GetCamView(const std::string &view) const;

    // saves the colour buffer of every view (async, done by the GUI thread after the next frame):
    // single view: '<prefix>.png'; multi view: '<prefix>_<view>.png'. 'onSaved' gets each file.
    void RequestScreenShot(const std::string &prefix,
                           const std::function<void(const std::string &, bool)> &onSaved = {});

    // asks the GUI thread to close the window ('Run' then returns)
    void RequestClose();

    [[nodiscard]] bool IsRunning() const;

    // ------------------------------------------------------------
    // GUI thread
    // ------------------------------------------------------------

    /**
     * Opens the window and renders until it is closed. 'onStarted' is called once the window is up.
     * 'keyCallbacks' maps tiny-viewer key codes ('c' or KEY_CTRL + 'c') to callbacks that run on
     * the GUI thread. Only one window exists per process (Iridescence's LightViewer is a singleton):
     * if another viewer is running, this call waits until it is closed. Returns false if no window
     * could be opened.
     */
    bool Run(const std::function<void()> &onStarted,
             const std::vector<std::pair<int, std::function<void()>>> &keyCallbacks);
};

// close every running tiny-viewer window (replacement for 'pangolin::QuitAll()')
void CloseAll();

}  // namespace ns_viewer::backend

#endif  // TINY_VIEWER_RENDER_BACKEND_H
