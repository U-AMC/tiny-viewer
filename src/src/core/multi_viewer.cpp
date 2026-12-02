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


#include "tiny-viewer/core/multi_viewer.h"
#include "chrono"
#include "filesystem"
#include "tiny-viewer/entity/coordinate.h"
#include "tiny-viewer/entity/line.h"
#include "tiny-viewer/core/pose.hpp"
#include "viewer_core.h"

namespace ns_viewer {

namespace {
// grid lines of a view, like the former viewer added them
std::vector<Entity::Ptr> GridEntities(const Grid &grid) {
    std::vector<Entity::Ptr> lines;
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
    return lines;
}

std::int64_t TimeStamp() { return std::chrono::system_clock::now().time_since_epoch().count(); }
}  // namespace

// -----------
// MultiViewer
// -----------

std::mutex MultiViewer::MUTEX = {};

// --------------
// public methods
// --------------
MultiViewer::MultiViewer(MultiViewerConfigor configor)
    : _configor(std::move(configor)),
      _thread(nullptr),
      _isActive(false),
      _runFinished(false) {
    InitMultiViewer(true);
}

MultiViewer::MultiViewer(char)
    : _configor({}),
      _thread(nullptr),
      _isActive(false),
      _runFinished(false) {}

MultiViewer::Ptr MultiViewer::Create(const MultiViewerConfigor &configor) {
    return std::make_shared<MultiViewer>(configor);
}

MultiViewer::Ptr MultiViewer::Create(const std::string &configPath) {
    return std::make_shared<MultiViewer>(configPath);
}

MultiViewer::MultiViewer(const std::string &configPath)
    : MultiViewer(MultiViewerConfigor::LoadConfigure(configPath)) {}

MultiViewer::~MultiViewer() {
    // as before: wait for the user to close the window
    if (_thread != nullptr && _thread->joinable()) {
        _thread->join();
    }
}

void MultiViewer::RunInSingleThread() { Run(); }

void MultiViewer::RunInMultiThread() {
    this->_thread = std::make_shared<std::thread>([this]() { Run(); });
}

void MultiViewer::InitMultiViewer(bool initCamViewFromConfigor) {
    // window and views
    backend::WindowSpec window;
    window.title = _configor.window.name;
    window.width = _configor.window.width;
    window.height = _configor.window.height;
    const auto &bg = _configor.window.backGroundColor;
    window.background = {bg.r, bg.g, bg.b, bg.a};
    window.layout = _configor.window.layout;
    window.singleView = false;
    window.objRenderMode = static_cast<int>(_configor.render);

    std::vector<backend::ViewSpec> views;
    for (const auto &name : _configor.subWinNames) {
        const auto &c = _configor.camera.at(name);
        const std::array<double, 3> eye{ExpandStdVec3(c.initPos)};
        const std::array<double, 3> target{ExpandStdVec3(c.initViewPoint)};
        if (initCamViewFromConfigor || _camView.count(name) == 0) {
            _camView[name] = CamView::FromConfig(c.width, c.height, c.fx, c.fy, c.cx, c.cy, c.near,
                                                 c.far, eye, target);
        }
        backend::ViewSpec spec;
        spec.name = name;
        spec.width = c.width, spec.height = c.height;
        spec.near = c.near, spec.far = c.far;
        spec.camView = _camView.at(name);
        spec.focus = detail::FocusDistance(spec.camView.modelView, target, 1.0);
        views.push_back(spec);
        _entities.insert({name, std::unordered_map<std::size_t, Entity::Ptr>{}});
    }
    _core = std::make_shared<detail::ViewerCore>(std::make_shared<backend::Backend>(window, views));

    if (initCamViewFromConfigor) {
        for (const auto &name : _configor.subWinNames) {
            const auto &grid = _configor.grid.at(name);
            if (grid.showIdentityCoord) {
                AddEntity(Coordinate::Create(Posef()), name);
            }
            if (grid.showGrid) {
                AddEntity(GridEntities(grid), name);
            }
        }
    } else {
        // entities restored by 'Load'
        LOCKER_MULTI_VIEWER
        for (const auto &[name, entities] : _entities) {
            if (_configor.camera.count(name) == 0) {
                continue;
            }
            std::vector<Entity::Ptr> ents;
            for (const auto &[id, entity] : entities) {
                ents.push_back(entity);
            }
            _core->AddGroup(name, ents);
        }
    }
}

void MultiViewer::Run() {
    _runFinished = false;
    const bool canSave = std::filesystem::exists(_configor.output.dataOutputPath);

    std::vector<std::pair<int, std::function<void()>>> keys;
    if (canSave) {
        keys.emplace_back(KEY_CTRL + 's', [this] { SaveScreenShotCallBack(); });
        keys.emplace_back(KEY_CTRL + 'c', [this] { SaveCameraCallBack(); });
        keys.emplace_back(KEY_CTRL + 'v', [this] { SaveMultiViewerCallBack(); });
        keys.emplace_back(KEY_CTRL + 'r', [this] { VideoRecordCallBack(); });
        detail::PrintNote("MultiViewer",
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

void MultiViewer::SaveScreenShot(const std::string &prefix) const {
    _core->GetBackend()->RequestScreenShot(prefix, [](const std::string &file, bool ok) {
        if (ok) {
            detail::PrintNote("MultiViewer", "the scene shot is saved to path: '" + file + "'");
        } else {
            std::cerr << "[MultiViewer] failed to save the scene shot '" << file << "'"
                      << std::endl;
        }
    });
}

void MultiViewer::SaveScreenShot() const {
    SaveScreenShot(_configor.output.dataOutputPath + "/" + std::to_string(TimeStamp()));
}

void MultiViewer::SaveScreenShotCallBack() const { SaveScreenShot(); }

void MultiViewer::SyncCamViewFromWindow() const {
    for (const auto &name : _configor.subWinNames) {
        _camView[name] = _core->GetBackend()->GetCamView(name);
    }
}

void MultiViewer::SaveCameraCallBack() const {
    const std::string filename =
        _configor.output.dataOutputPath + "/" + std::to_string(TimeStamp()) + ".cam";
    {
        LOCKER_MULTI_VIEWER
        SyncCamViewFromWindow();
        std::ofstream file(filename);
        cereal::JSONOutputArchive ar(file);
        ar(cereal::make_nvp("cam_view", this->_camView));
    }
    detail::PrintNote("MultiViewer", "the camera view is saved to path: '" + filename + "'");
}

void MultiViewer::SaveMultiViewerCallBack() const {
    const std::string filename =
        _configor.output.dataOutputPath + "/" + std::to_string(TimeStamp()) + ".view";
    this->Save(filename, true);
    detail::PrintNote("MultiViewer", "the viewer is saved to path: '" + filename + "'");
}

std::size_t MultiViewer::AddEntity(const Entity::Ptr &entity, const std::string &subWinName) {
    return AddEntity(std::vector<Entity::Ptr>{entity}, subWinName).front();
}

bool MultiViewer::RemoveEntity(std::size_t id, const std::string &subWinName) {
    LOCKER_MULTI_VIEWER
    const bool erased = _entities.at(subWinName).erase(id) == 1;
    _core->Remove(subWinName, {id});
    return erased;
}

std::vector<std::size_t> MultiViewer::AddEntity(const std::vector<Entity::Ptr> &entities,
                                                const std::string &subWinName) {
    // record outside the lock (may be large), keep it unless some entity is already shown
    auto recorded = detail::ViewerCore::Record(entities);
    LOCKER_MULTI_VIEWER
    auto &viewEntities = _entities.at(subWinName);
    std::vector<std::size_t> ids(entities.size());
    std::vector<Entity::Ptr> fresh;
    fresh.reserve(entities.size());
    for (int i = 0; i < static_cast<int>(entities.size()); ++i) {
        const Entity::Ptr &entity = entities.at(i);
        if (viewEntities.insert({entity->GetId(), entity}).second) {
            fresh.push_back(entity);
        }
        ids.at(i) = entity->GetId();
    }
    if (fresh.size() == entities.size()) {
        _core->AddGroup(subWinName, fresh, recorded);
    } else {
        _core->AddGroup(subWinName, fresh);
    }
    return ids;
}

bool MultiViewer::RemoveEntity(const std::vector<std::size_t> &ids, const std::string &subWinName) {
    LOCKER_MULTI_VIEWER
    bool b = false;
    auto &viewEntities = _entities.at(subWinName);
    for (const auto &id : ids) {
        // same (always false) result as the former implementation
        b = (viewEntities.erase(id) == 1) && b;
    }
    _core->Remove(subWinName, ids);
    return b;
}

bool MultiViewer::RemoveEntity(const std::string &subWinName) {
    LOCKER_MULTI_VIEWER
    _entities.at(subWinName).clear();
    _core->ClearView(subWinName);
    return true;
}

bool MultiViewer::RemoveEntity() {
    LOCKER_MULTI_VIEWER
    for (auto &[name, entities] : _entities) {
        entities.clear();
        _core->ClearView(name);
    }
    return true;
}

void MultiViewer::Save(const std::string &filename, bool binaryMode) const {
    std::ofstream file(filename);
    if (binaryMode) {
        cereal::BinaryOutputArchive ar(file);
        LOCKER_MULTI_VIEWER
        SyncCamViewFromWindow();
        ar(*this);
    } else {
        cereal::JSONOutputArchive ar(file);
        LOCKER_MULTI_VIEWER
        SyncCamViewFromWindow();
        ar(*this);
    }
}

MultiViewer::Ptr MultiViewer::Load(const std::string &filename, bool binaryMode) {
    auto viewer = std::make_shared<MultiViewer>('2');
    std::ifstream file(filename);
    if (binaryMode) {
        cereal::BinaryInputArchive ar(file);
        ar(*viewer);
    } else {
        cereal::JSONInputArchive ar(file);
        ar(*viewer);
    }
    viewer->InitMultiViewer(false);
    return viewer;
}

void MultiViewer::SetCamView(const CamView &camView, const std::string &subWinName) {
    LOCKER_MULTI_VIEWER
    _camView.at(subWinName) = camView;
    _core->GetBackend()->SetCamView(subWinName, camView);
}

void MultiViewer::SetCamView(const std::string &filename, const std::string &subWinName) {
    CamView camView;
    try {
        // a file written by [ctrl+'c']: {"cam_view": {"<view>": {...}, ...}}
        std::ifstream file(filename);
        cereal::JSONInputArchive ar(file);
        std::unordered_map<std::string, CamView> views;
        ar(cereal::make_nvp("cam_view", views));
        camView = views.at(subWinName);
    } catch (const std::exception &) {
        // a single serialized camera (the format the former implementation read)
        std::ifstream file(filename);
        cereal::JSONInputArchive ar(file);
        ar(camView);
    }
    SetCamView(camView, subWinName);
}

CamView MultiViewer::GetCamView(const std::string &subWinName) const {
    return _core->GetBackend()->GetCamView(subWinName);
}

void MultiViewer::VideoRecordCallBack() const {
    // not implemented (it was not in the former implementation either)
}

MultiViewerConfigor &MultiViewer::GetConfigor() { return _configor; }

void MultiViewer::SetCamView(Posef T_CamToWorld, const std::string &subWinName) {
    // same as before: look along the camera z axis with -y up
    const Eigen::Vector3f t = T_CamToWorld.translation;
    const Eigen::Vector3f vp(T_CamToWorld.translation + T_CamToWorld.rotation.col(2));
    const Eigen::Vector3f up(-T_CamToWorld.rotation.col(1));
    const auto mv = CamView::ModelViewLookAt({ExpandVec3(t)}, {ExpandVec3(vp)}, {ExpandVec3(up)});
    LOCKER_MULTI_VIEWER
    _camView.at(subWinName).modelView = mv;
    const double fallback = std::max(1.0, static_cast<double>(t.norm()));
    _core->GetBackend()->SetModelView(subWinName, mv,
                                      detail::FocusDistance(mv, {0.0, 0.0, 0.0}, fallback));
}

bool MultiViewer::IsActive() const { return _isActive; }

std::size_t MultiViewer::AddObjEntity(const std::string &filename, const std::string &subWinName) {
    LOCKER_MULTI_VIEWER
    if (_entities.count(subWinName) == 0) {
        throw std::out_of_range("[MultiViewer] there is no view named '" + subWinName + "'");
    }
    const std::size_t id = _core->AddMesh(subWinName, filename);
    _objEntities[subWinName][id] = filename;
    return id;
}

void MultiViewer::RemoveObjEntity(std::size_t id, const std::string &subWinName) {
    LOCKER_MULTI_VIEWER
    _objEntities[subWinName].erase(id);
    _core->RemoveMesh(subWinName, id);
}

bool MultiViewer::WaitForActive(double waitTimeMs) const {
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

void MultiViewer::Quit() { _core->GetBackend()->RequestClose(); }

void QuitAll() { backend::CloseAll(); }

}  // namespace ns_viewer
