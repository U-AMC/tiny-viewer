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


#ifndef TINY_VIEWER_VIEWER_H
#define TINY_VIEWER_VIEWER_H

#include "atomic"
#include "iostream"
#include "map"
#include "memory"
#include "mutex"
#include "thread"
#include "tiny-viewer/core/viewer_configor.h"

namespace ns_viewer {

#define LOCKER_VIEWER std::unique_lock<std::mutex> viewerLock(Viewer::MUTEX);

struct Entity;
using EntityPtr = std::shared_ptr<Entity>;
template <class ScalarType>
struct Pose;
using Posef = Pose<float>;

namespace detail {
class ViewerCore;
}

/**
 * A window with one view, rendered with Iridescence. The window is owned
 * by the thread that calls 'Run*' (the GUI thread); every other method is thread safe. Entities are
 * recorded on the calling thread and handed to the GUI thread through 'guik::LightViewer::invoke'.
 *
 * Lifetime is as before: 'RunInSingleThread' returns when the window is closed, and the destructor of
 * a viewer started with 'RunInMultiThread' waits until the window is closed.
 */
class Viewer {
public:
    using Ptr = std::shared_ptr<Viewer>;

protected:
    ViewerConfigor _configor;
    std::shared_ptr<std::thread> _thread;

public:
    static std::mutex MUTEX;

protected:
    std::unordered_map<std::size_t, EntityPtr> _entities;
    // camera; refreshed from the live camera when saving
    mutable CamView _camView;
    std::atomic<bool> _isActive;
    std::atomic<bool> _runFinished;
    // model id -> file
    std::map<std::size_t, std::string> _objEntities;
    std::shared_ptr<detail::ViewerCore> _core;

public:
    explicit Viewer(ViewerConfigor configor = ViewerConfigor());

    explicit Viewer(const std::string &configPath);

    static Ptr Create(const ViewerConfigor &configor = ViewerConfigor());

    static Ptr Create(const std::string &configPath);

    // for 'Load': an empty viewer whose members are deserialized afterwards
    explicit Viewer(char);

    virtual ~Viewer();

    // runs the window in this thread, returns when it is closed
    void RunInSingleThread();

    // runs the window in a new thread (joined by the destructor)
    void RunInMultiThread();

    std::size_t AddEntity(const EntityPtr &entity);

    // adds a mesh model ('.obj', e.g. iKalibr's 'model/ikalibr.obj'), returns its id
    std::size_t AddObjEntity(const std::string &filename);

    void RemoveObjEntity(std::size_t id);

    std::vector<std::size_t> AddEntity(const std::vector<EntityPtr> &entities);

    bool RemoveEntity(std::size_t id);

    bool RemoveEntity(const std::vector<std::size_t> &ids);

    bool RemoveEntity();

    // projection and model view (replaces the former 'pangolin::OpenGlRenderState' overload)
    void SetCamView(const CamView &camView);

    // reads a camera saved with [ctrl+'c'] (or a single serialized 'CamView')
    void SetCamView(const std::string &filename);

    // camera pose (camera to world, x right, y down, z forward)
    void SetCamView(Posef T_CamToWorld);

    [[nodiscard]] CamView GetCamView() const;

    void Save(const std::string &filename, bool binaryMode = true) const;

    static Ptr Load(const std::string &filename, bool binaryMode = true);

    ViewerConfigor &GetConfigor();

    [[nodiscard]] bool IsActive() const;

    // waits until the window is up; false on timeout (> 0 ms) or if the window could not open
    bool WaitForActive(double waitTimeMs = -1.0) const;

    // closes the window
    void Quit();

    // saves '<dataOutputPath>/<timestamp>.png', as [ctrl+'s'] does
    void SaveScreenShot() const;

    // saves '<prefix>.png' after the next frame
    void SaveScreenShot(const std::string &prefix) const;

protected:
    void InitViewer(bool initCamViewFromConfigor);

    void Run();

    void SaveScreenShotCallBack() const;

    void SaveCameraCallBack() const;

    void SaveViewerCallBack() const;

    void VideoRecordCallBack() const;

    void SyncCamViewFromWindow() const;

public:
    template <class Archive>
    void serialize(Archive &archive) {
        archive(cereal::make_nvp("configor", _configor), cereal::make_nvp("entities", _entities),
                cereal::make_nvp("camera_view", _camView));
    }
};

// closes every open tiny-viewer window (replacement for 'pangolin::QuitAll()')
void QuitAll();

}  // namespace ns_viewer

#endif  // TINY_VIEWER_VIEWER_H
