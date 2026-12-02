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

#ifndef TINY_VIEWER_VIEWER_CORE_H
#define TINY_VIEWER_VIEWER_CORE_H

// Private header (not installed): entity bookkeeping shared by 'Viewer' and 'MultiViewer'.

#include "memory"
#include "string"
#include "unordered_map"
#include "vector"
#include "tiny-viewer/entity/entity.h"
#include "tiny-viewer/core/viewer_configor.h"
#include "../backend/render_backend.h"

namespace ns_viewer::detail {

/**
 * Every 'AddEntity' call becomes one group: the geometry of all its entities is merged into one set
 * of Iridescence drawables (one per line width / point size, plus one mesh), which keeps the number
 * of draw calls small when thousands of entities are added at once. Removing some entities of a
 * group re-records the remaining ones. Not thread safe: callers hold the viewer's mutex.
 */
class ViewerCore {
public:
    using Ptr = std::shared_ptr<ViewerCore>;

private:
    struct Group {
        std::string view;
        std::vector<Entity::Ptr> entities;
    };

    backend::Backend::Ptr _backend;
    std::unordered_map<std::size_t, Group> _groups;
    // view -> (entity id -> group id)
    std::unordered_map<std::string, std::unordered_map<std::size_t, std::size_t>> _entityGroup;
    std::size_t _groupCounter = 0;
    std::size_t _meshCounter = 0;

public:
    explicit ViewerCore(backend::Backend::Ptr backend);

    [[nodiscard]] const backend::Backend::Ptr &GetBackend() const { return _backend; }

    // records 'entities' (Draw) into one painter
    static std::shared_ptr<Painter> Record(const std::vector<Entity::Ptr> &entities);

    // 'entities' must not be in 'view' yet; 'recorded' is their geometry if already recorded
    void AddGroup(const std::string &view,
                  const std::vector<Entity::Ptr> &entities,
                  std::shared_ptr<const Painter> recorded = nullptr);

    void Remove(const std::string &view, const std::vector<std::size_t> &ids);

    void ClearView(const std::string &view);

    std::size_t AddMesh(const std::string &view, const std::string &filename);

    void RemoveMesh(const std::string &view, std::size_t id);

    [[nodiscard]] static std::string MeshKey(std::size_t id) { return "obj" + std::to_string(id); }

    [[nodiscard]] static std::string GroupKey(std::size_t id) { return "g" + std::to_string(id); }
};

// distance in front of the camera to orbit around: the depth of 'target' if it is in front,
// otherwise 'fallback'
double FocusDistance(const CamView::GlMatrix &modelView,
                     const std::array<double, 3> &target,
                     double fallback);

// "\033[92m\033[3m[<tag>] ...\033[0m" console note, like the former viewer output
void PrintNote(const std::string &tag, const std::string &msg);

}  // namespace ns_viewer::detail

#endif  // TINY_VIEWER_VIEWER_CORE_H
