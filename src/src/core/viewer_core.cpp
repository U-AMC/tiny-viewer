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

#include "viewer_core.h"
#include "algorithm"
#include "cmath"
#include "iostream"

namespace ns_viewer::detail {

ViewerCore::ViewerCore(backend::Backend::Ptr backend)
    : _backend(std::move(backend)) {}

std::shared_ptr<Painter> ViewerCore::Record(const std::vector<Entity::Ptr> &entities) {
    auto painter = std::make_shared<Painter>();
    for (const auto &entity : entities) {
        if (entity != nullptr) {
            entity->Draw(*painter);
            // close a block an entity left open
            painter->End();
        }
    }
    return painter;
}

void ViewerCore::AddGroup(const std::string &view,
                          const std::vector<Entity::Ptr> &entities,
                          std::shared_ptr<const Painter> recorded) {
    if (entities.empty()) {
        return;
    }
    if (recorded == nullptr) {
        recorded = Record(entities);
    }
    const std::size_t gid = _groupCounter++;
    auto &entityGroup = _entityGroup[view];
    for (const auto &entity : entities) {
        entityGroup[entity->GetId()] = gid;
    }
    _groups.insert({gid, Group{view, entities}});
    _backend->SetGeometry(view, GroupKey(gid), std::move(recorded));
}

void ViewerCore::Remove(const std::string &view, const std::vector<std::size_t> &ids) {
    auto viewIter = _entityGroup.find(view);
    if (viewIter == _entityGroup.end()) {
        return;
    }
    auto &entityGroup = viewIter->second;
    // group id -> ids to drop
    std::unordered_map<std::size_t, std::vector<std::size_t>> touched;
    for (const auto &id : ids) {
        auto iter = entityGroup.find(id);
        if (iter != entityGroup.end()) {
            touched[iter->second].push_back(id);
            entityGroup.erase(iter);
        }
    }
    for (const auto &[gid, dropped] : touched) {
        auto &group = _groups.at(gid);
        auto &ents = group.entities;
        ents.erase(std::remove_if(ents.begin(), ents.end(),
                                  [&dropped](const Entity::Ptr &e) {
                                      return std::find(dropped.cbegin(), dropped.cend(),
                                                       e->GetId()) != dropped.cend();
                                  }),
                   ents.end());
        if (ents.empty()) {
            _backend->RemoveGeometry(view, GroupKey(gid));
            _groups.erase(gid);
        } else {
            _backend->SetGeometry(view, GroupKey(gid), Record(ents));
        }
    }
}

void ViewerCore::ClearView(const std::string &view) {
    for (auto iter = _groups.begin(); iter != _groups.end();) {
        if (iter->second.view == view) {
            iter = _groups.erase(iter);
        } else {
            ++iter;
        }
    }
    _entityGroup.erase(view);
    _backend->ClearGeometry(view);
}

std::size_t ViewerCore::AddMesh(const std::string &view, const std::string &filename) {
    const std::size_t id = ++_meshCounter;
    _backend->SetMesh(view, MeshKey(id), filename);
    return id;
}

void ViewerCore::RemoveMesh(const std::string &view, std::size_t id) {
    _backend->RemoveMesh(view, MeshKey(id));
}

double FocusDistance(const CamView::GlMatrix &mv,
                     const std::array<double, 3> &target,
                     double fallback) {
    const auto &m = mv.m;
    // camera centre: -R^T t, forward: -(third row of R)
    std::array<double, 3> eye{}, fwd{-m[2], -m[6], -m[10]};
    for (int i = 0; i < 3; ++i) {
        eye[i] = -(m[i * 4 + 0] * m[12] + m[i * 4 + 1] * m[13] + m[i * 4 + 2] * m[14]);
    }
    const double depth = (target[0] - eye[0]) * fwd[0] + (target[1] - eye[1]) * fwd[1] +
                         (target[2] - eye[2]) * fwd[2];
    return depth > 1E-3 ? depth : fallback;
}

void PrintNote(const std::string &tag, const std::string &msg) {
    std::cout << "\033[92m\033[3m[" << tag << "] " << msg << "\033[0m" << std::endl;
}

}  // namespace ns_viewer::detail
