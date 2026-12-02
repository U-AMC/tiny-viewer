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


#include "tiny-viewer/core/viewer.h"
#include "chrono"
#include "filesystem"
#include "tiny-viewer/entity/coordinate.h"
#include "tiny-viewer/entity/line.h"
#include "tiny-viewer/core/pose.hpp"
#include "viewer_core.h"

namespace ns_viewer {

namespace {
// the only view of a 'Viewer'
const std::string MainView = "main";

std::int64_t TimeStamp() { return std::chrono::system_clock::now().time_since_epoch().count(); }
}  // namespace

std::mutex Viewer::MUTEX = {};

Viewer::Viewer(ViewerConfigor configor)
    : _configor(std::move(configor)),
      _thread(nullptr),
      _isActive(false),
      _runFinished(false) {
    InitViewer(true);
}

Viewer::Viewer(char)
    : _thread(nullptr),
      _isActive(false),
      _runFinished(false) {}

Viewer::Viewer(const std::string &configPath)
    : Viewer(ViewerConfigor::LoadConfigure(configPath)) {}

Viewer::Ptr Viewer::Create(const ViewerConfigor &configor) {
    return std::make_shared<Viewer>(configor);
}

Viewer::Ptr Viewer::Create(const std::string &configPath) {
    return std::make_shared<Viewer>(configPath);
}

Viewer::~Viewer() {
    // as before: wait for the user to close the window
    if (_thread != nullptr && _thread->joinable()) {
        _thread->join();
    }
}

void Viewer::RunInSingleThread() { Run(); }

void Viewer::RunInMultiThread() {
    this->_thread = std::make_shared<std::thread>([this]() { Run(); });
}

void Viewer::InitViewer(bool initCamViewFromConfigor) {
    backend::WindowSpec window;
    window.title = _configor.window.name;
    window.width = _configor.window.width;
    window.height = _configor.window.height;
    const auto &bg = _configor.window.backGroundColor;
    window.background = {bg.r, bg.g, bg.b, bg.a};
    window.layout = _configor.window.layout;
    window.singleView = true;
    window.objRenderMode = static_cast<int>(_configor.render);

    const auto &c = _configor.camera;
    const std::array<double, 3> eye{ExpandStdVec3(c.initPos)};
    const std::array<double, 3> target{ExpandStdVec3(c.initViewPoint)};
    if (initCamViewFromConfigor) {
        _camView = CamView::FromConfig(c.width, c.height, c.fx, c.fy, c.cx, c.cy, c.near, c.far,
                                       eye, target);
    }
    backend::ViewSpec spec;
    spec.name = MainView;
    spec.width = c.width, spec.height = c.height;
    spec.near = c.near, spec.far = c.far;
    spec.camView = _camView;
    spec.focus = detail::FocusDistance(spec.camView.modelView, target, 1.0);
    _core = std::make_shared<detail::ViewerCore>(
        std::make_shared<backend::Backend>(window, std::vector<backend::ViewSpec>{spec}));

    if (initCamViewFromConfigor) {
        const auto &grid = _configor.grid;
        if (grid.showIdentityCoord) {
            AddEntity(Coordinate::Create(Posef()));
        }
        if (grid.showGrid) {
            Eigen::Vector3f v1, v2;
            switch (grid.planePos % 3) {
                case 1:
                    v1 = {0.0f, 1.0f, 0.0f};
                    v2 = {0.0f, 0.0f, 1.0f};
                    break;
                case 2:
                    v1 = {0.0f, 0.0f, 1.0f};
                    v2 = {1.0f, 0.0f, 0.0f};
                    break;
                case 0:
                default:
                    v1 = {1.0f, 0.0f, 0.0f};
                    v2 = {0.0f, 1.0f, 0.0f};
            }
            v1 *= grid.cellSize;
            v2 *= grid.cellSize;
            Eigen::Vector3f s1 = -v1 * grid.cellCount * 0.5;
            Eigen::Vector3f s2 = -v2 * grid.cellCount * 0.5;
            Eigen::Vector3f s3 = s1 + s2;
            std::vector<Entity::Ptr> lines;
            for (int i = 0; i < grid.cellCount + 1; ++i) {
                Eigen::Vector3f p1 = s3 + i * v1;
                Eigen::Vector3f p2 = p1 + grid.cellCount * v2;
                lines.push_back(Line::Create(p1, p2, DefaultLineSize, grid.color));
            }
            for (int i = 0; i < grid.cellCount + 1; ++i) {
                Eigen::Vector3f p1 = s3 + i * v2;
                Eigen::Vector3f p2 = p1 + grid.cellCount * v1;
                lines.push_back(Line::Create(p1, p2, DefaultLineSize, grid.color));
            }
            AddEntity(lines);
        }
    } else {
        // entities restored by 'Load'
        LOCKER_VIEWER
        std::vector<Entity::Ptr> ents;
        for (const auto &[id, entity] : _entities) {
            ents.push_back(entity);
        }
        _core->AddGroup(MainView, ents);
    }
}

void Viewer::Run() {
    _runFinished = false;
    const bool canSave = std::filesystem::exists(_configor.output.dataOutputPath);

    std::vector<std::pair<int, std::function<void()>>> keys;
    if (canSave) {
        keys.emplace_back(KEY_CTRL + 's', [this] { SaveScreenShotCallBack(); });
        keys.emplace_back(KEY_CTRL + 'c', [this] { SaveCameraCallBack(); });
        keys.emplace_back(KEY_CTRL + 'v', [this] { SaveViewerCallBack(); });
        keys.emplace_back(KEY_CTRL + 'r', [this] { VideoRecordCallBack(); });
        detail::PrintNote("Viewer",
                          "press [ctrl+'s'] to save the current scene, [ctrl+'c'] for camera view, "
                          "and [ctrl+'v'] for total viewer.");
    }
    for (const auto &[key, func] : _configor.callBacks) {
        if (canSave) {
            if (key == KEY_CTRL + 's') {
                throw std::runtime_error(
                    "KEY_CTRL + 's' has been registered as 'SaveScreenShotCallBack'!");
            }
            if (key == KEY_CTRL + 'c') {
                throw std::runtime_error(
                    "KEY_CTRL + 'c' has been registered as 'SaveCameraCallBack'!");
            }
            if (key == KEY_CTRL + 'v') {
                throw std::runtime_error(
                    "KEY_CTRL + 'v' has been registered as 'SaveViewerCallBack'!");
            }
            if (key == KEY_CTRL + 'r') {
                throw std::runtime_error(
                    "KEY_CTRL + 'r' has been registered as 'VideoRecordCallBack'!");
            }
        }
        keys.emplace_back(key, func);
    }

    _core->GetBackend()->Run([this]() { _isActive = true; }, keys);

    _isActive = false;
    _runFinished = true;
}

void Viewer::SaveScreenShot(const std::string &prefix) const {
    _core->GetBackend()->RequestScreenShot(prefix, [](const std::string &file, bool ok) {
        if (ok) {
            detail::PrintNote("Viewer", "the scene shot is saved to path: '" + file + "'");
        } else {
            std::cerr << "[Viewer] failed to save the scene shot '" << file << "'" << std::endl;
        }
    });
}

void Viewer::SaveScreenShot() const {
    SaveScreenShot(_configor.output.dataOutputPath + "/" + std::to_string(TimeStamp()));
}

void Viewer::SaveScreenShotCallBack() const { SaveScreenShot(); }

void Viewer::SyncCamViewFromWindow() const { _camView = _core->GetBackend()->GetCamView(MainView); }

void Viewer::SaveCameraCallBack() const {
    const std::string filename =
        _configor.output.dataOutputPath + "/" + std::to_string(TimeStamp()) + ".cam";
    {
        LOCKER_VIEWER
        SyncCamViewFromWindow();
        std::ofstream file(filename);
        cereal::JSONOutputArchive ar(file);
        ar(cereal::make_nvp("cam_view", this->_camView));
    }
    detail::PrintNote("Viewer", "the camera view is saved to path: '" + filename + "'");
}

void Viewer::SaveViewerCallBack() const {
    const std::string filename =
        _configor.output.dataOutputPath + "/" + std::to_string(TimeStamp()) + ".view";
    this->Save(filename, true);
    detail::PrintNote("Viewer", "the viewer is saved to path: '" + filename + "'");
}

void Viewer::VideoRecordCallBack() const {
    // not implemented (it was not in the former implementation either)
}

std::size_t Viewer::AddEntity(const Entity::Ptr &entity) {
    return AddEntity(std::vector<Entity::Ptr>{entity}).front();
}

std::vector<std::size_t> Viewer::AddEntity(const std::vector<Entity::Ptr> &entities) {
    auto recorded = detail::ViewerCore::Record(entities);
    LOCKER_VIEWER
    std::vector<std::size_t> ids(entities.size());
    std::vector<Entity::Ptr> fresh;
    fresh.reserve(entities.size());
    for (int i = 0; i < static_cast<int>(entities.size()); ++i) {
        const Entity::Ptr &entity = entities.at(i);
        if (_entities.insert({entity->GetId(), entity}).second) {
            fresh.push_back(entity);
        }
        ids.at(i) = entity->GetId();
    }
    if (fresh.size() == entities.size()) {
        _core->AddGroup(MainView, fresh, recorded);
    } else {
        _core->AddGroup(MainView, fresh);
    }
    return ids;
}

bool Viewer::RemoveEntity(std::size_t id) {
    LOCKER_VIEWER
    const bool erased = _entities.erase(id) == 1;
    _core->Remove(MainView, {id});
    return erased;
}

bool Viewer::RemoveEntity(const std::vector<std::size_t> &ids) {
    LOCKER_VIEWER
    bool b = false;
    for (const auto &id : ids) {
        // same (always false) result as the former implementation
        b = (_entities.erase(id) == 1) && b;
    }
    _core->Remove(MainView, ids);
    return b;
}

bool Viewer::RemoveEntity() {
    LOCKER_VIEWER
    _entities.clear();
    _core->ClearView(MainView);
    return true;
}

std::size_t Viewer::AddObjEntity(const std::string &filename) {
    LOCKER_VIEWER
    const std::size_t id = _core->AddMesh(MainView, filename);
    _objEntities[id] = filename;
    return id;
}

void Viewer::RemoveObjEntity(std::size_t id) {
    LOCKER_VIEWER
    _objEntities.erase(id);
    _core->RemoveMesh(MainView, id);
}

void Viewer::Save(const std::string &filename, bool binaryMode) const {
    std::ofstream file(filename);
    if (binaryMode) {
        cereal::BinaryOutputArchive ar(file);
        LOCKER_VIEWER
        SyncCamViewFromWindow();
        ar(*this);
    } else {
        cereal::JSONOutputArchive ar(file);
        LOCKER_VIEWER
        SyncCamViewFromWindow();
        ar(*this);
    }
}

Viewer::Ptr Viewer::Load(const std::string &filename, bool binaryMode) {
    auto viewer = std::make_shared<Viewer>('2');
    std::ifstream file(filename);
    if (binaryMode) {
        cereal::BinaryInputArchive ar(file);
        ar(*viewer);
    } else {
        cereal::JSONInputArchive ar(file);
        ar(*viewer);
    }
    viewer->InitViewer(false);
    return viewer;
}

void Viewer::SetCamView(const CamView &camView) {
    LOCKER_VIEWER
    _camView = camView;
    _core->GetBackend()->SetCamView(MainView, camView);
}

void Viewer::SetCamView(const std::string &filename) {
    CamView camView;
    try {
        // a file written by [ctrl+'c']: {"cam_view": {...}}
        std::ifstream file(filename);
        cereal::JSONInputArchive ar(file);
        ar(cereal::make_nvp("cam_view", camView));
    } catch (const std::exception &) {
        // a single serialized camera (the format the former implementation read)
        std::ifstream file(filename);
        cereal::JSONInputArchive ar(file);
        ar(camView);
    }
    SetCamView(camView);
}

void Viewer::SetCamView(Posef T_CamToWorld) {
    // same as before: look along the camera z axis with -y up
    const Eigen::Vector3f t = T_CamToWorld.translation;
    const Eigen::Vector3f vp(T_CamToWorld.translation + T_CamToWorld.rotation.col(2));
    const Eigen::Vector3f up(-T_CamToWorld.rotation.col(1));
    const auto mv = CamView::ModelViewLookAt({ExpandVec3(t)}, {ExpandVec3(vp)}, {ExpandVec3(up)});
    LOCKER_VIEWER
    _camView.modelView = mv;
    const double fallback = std::max(1.0, static_cast<double>(t.norm()));
    _core->GetBackend()->SetModelView(MainView, mv,
                                      detail::FocusDistance(mv, {0.0, 0.0, 0.0}, fallback));
}

CamView Viewer::GetCamView() const { return _core->GetBackend()->GetCamView(MainView); }

ViewerConfigor &Viewer::GetConfigor() { return _configor; }

bool Viewer::IsActive() const { return _isActive; }

bool Viewer::WaitForActive(double waitTimeMs) const {
    auto startTime = std::chrono::steady_clock::now();
    while (!this->IsActive()) {
        if (_runFinished) {
            // the window could not be opened (or was closed already)
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::chrono::duration<double, std::milli> curWaitTime =
            std::chrono::steady_clock::now() - startTime;
        if (waitTimeMs > 0.0 && curWaitTime.count() > waitTimeMs) {
            return false;
        }
    }
    return true;
}

void Viewer::Quit() { _core->GetBackend()->RequestClose(); }

}  // namespace ns_viewer
