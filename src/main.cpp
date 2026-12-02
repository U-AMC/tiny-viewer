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


// Smoke test of tiny-viewer on Iridescence: a window with three named views showing every entity
// type and coloured point clouds; a worker thread adds and removes entities while the window runs,
// a screenshot of every view is saved, and the program closes itself after a few seconds.
//
//   tiny-viewer_prog [output-dir] [model.obj] [seconds]

#include "atomic"
#include "chrono"
#include "filesystem"
#include "iostream"
#include "thread"
#include "tiny-viewer/core/multi_viewer.h"
#include "tiny-viewer/core/pose.hpp"
#include "tiny-viewer/entity/arrow.h"
#include "tiny-viewer/entity/cone.h"
#include "tiny-viewer/entity/coordinate.h"
#include "tiny-viewer/entity/cube.h"
#include "tiny-viewer/entity/cylinder.h"
#include "tiny-viewer/entity/line.h"
#include "tiny-viewer/entity/path.h"
#include "tiny-viewer/entity/point_cloud.hpp"
#include "tiny-viewer/entity/polygon.h"
#include "tiny-viewer/object/aligned_cloud.hpp"
#include "tiny-viewer/object/camera.h"
#include "tiny-viewer/object/imu.h"
#include "tiny-viewer/object/landmark.h"
#include "tiny-viewer/object/lidar.h"
#include "tiny-viewer/object/plane.h"
#include "tiny-viewer/object/radar.h"
#include "tiny-viewer/object/surfel.h"

using namespace ns_viewer;

namespace {
Posef PoseAt(float x, float y, float z, float yaw = 0.0f) {
    return Posef(Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix(), {x, y, z});
}

// a coloured (rgb) point cloud: a small sinusoidal surface
pcl::PointCloud<pcl::PointXYZRGB>::Ptr WaveCloud() {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    for (int i = 0; i < 80; ++i) {
        for (int j = 0; j < 80; ++j) {
            pcl::PointXYZRGB p;
            p.x = -2.0f + 0.05f * i, p.y = -2.0f + 0.05f * j;
            p.z = 0.4f * std::sin(p.x * 2.0f) * std::cos(p.y * 2.0f) + 0.5f;
            p.r = static_cast<std::uint8_t>(255.0f * i / 80.0f);
            p.g = static_cast<std::uint8_t>(255.0f * j / 80.0f);
            p.b = 200;
            cloud->push_back(p);
        }
    }
    return cloud;
}
}  // namespace

int main(int argc, char **argv) {
    const std::string outDir = argc > 1 ? argv[1] : std::string("../output");
    const std::string objPath = argc > 2 ? argv[2] : std::string();
    const double seconds = argc > 3 ? std::stod(argv[3]) : 4.0;
    std::filesystem::create_directories(outDir);

    const std::string SENSORS = "SENSORS", CLOUDS = "CLOUDS", SHAPES = "SHAPES";
    MultiViewerConfigor config({SENSORS, CLOUDS, SHAPES}, "tiny-viewer smoke test");
    config.WithScreenShotSaveDir(outDir);
    config.window.width = 1920, config.window.height = 540;
    config.grid.at(SENSORS).showGrid = false;
    config.camera.at(SENSORS).initPos = {2.5f, 2.0f, 2.0f};
    config.camera.at(CLOUDS).initPos = {5.0f, 4.0f, 4.0f};
    config.camera.at(SHAPES).initPos = {7.0f, 5.0f, 5.0f};
    config.callBacks.insert({'p', []() { std::cout << "[smoke] key 'p' pressed" << std::endl; }});

    MultiViewer viewer(config);

    // sensors
    viewer.AddEntity({IMU::Create(PoseAt(0.0f, 0.0f, 0.0f)),
                      Camera::Create(PoseAt(0.8f, 0.0f, 0.0f, 0.5f)),
                      CubeCamera::Create(PoseAt(0.0f, 0.8f, 0.0f, -0.5f)),
                      LiDAR::Create(PoseAt(-0.8f, 0.0f, 0.0f)),
                      LivoxLiDAR::Create(PoseAt(0.0f, -0.8f, 0.0f)),
                      Radar::Create(PoseAt(0.8f, 0.8f, 0.3f, 0.8f))},
                     SENSORS);
    if (!objPath.empty() && std::filesystem::exists(objPath)) {
        viewer.AddObjEntity(objPath, SENSORS);
    }

    // clouds: rgb, intensity (colormap), direction aligned, landmarks
    viewer.AddEntity(Cloud<pcl::PointXYZRGB>::Create(WaveCloud(), 3.0f), CLOUDS);
    viewer.AddEntity(Cloud<pcl::PointXYZI>::Random(1.0f, 3000, {2.5f, 2.5f, 1.0f}), CLOUDS);
    viewer.AddEntity(
        AlignedCloud<pcl::PointXYZ>::Random(1.0f, 3000, {-2.5f, 2.5f, 1.0f}, {0.0f, 0.0f, -1.0f}),
        CLOUDS);
    viewer.AddEntity(Cloud<Landmark>::Random(0.8f, 30, {2.5f, -2.5f, 1.0f}), CLOUDS);

    // shapes
    std::vector<Entity::Ptr> shapes{
        Arrow::Create({-3.0f, -3.0f, 0.0f}, {-3.0f, -3.0f, 2.0f}, Colour::Red()),
        Cone::Create(PoseAt(-1.0f, -3.0f, 0.0f), 1.5f, 0.4f, Colour::Blue()),
        Cube::Create(PoseAt(1.0f, -3.0f, 0.5f), false, Colour(1.0f, 0.5f, 0.0f, 0.6f), 1.0f, 1.0f,
                     1.0f),
        Cube::Create(PoseAt(3.0f, -3.0f, 0.5f), true, Colour::Black(), 1.0f, 1.0f, 1.0f),
        Cylinder::Create(PoseAt(-3.0f, 0.0f, 0.0f), 1.5f, 0.5f, Colour::Green()),
        Line::Create({-1.5f, 0.0f, 0.0f}, {-0.5f, 1.0f, 1.5f}, Colour(0.6f, 0.0f, 0.6f), 3.0f),
        Path::Create("M 0.5 0.5 0 l 0 0 1 s 0 0 0.5 0.5 0 0 0.5 0 0 l 0 0 -1", Colour(0.2f, 0.4f, 0.8f), 3.0f),
        Polygon::Create({{2.5f, 1.0f, 0.2f}, {3.5f, 1.2f, 0.2f}, {3.2f, 2.2f, 0.2f}, {2.4f, 2.0f, 0.2f}},
                        false, Colour(0.0f, 0.7f, 0.7f, 0.7f)),
        Plane::Create(PoseAt(0.0f, 3.0f, 0.8f), 1.5f, 1.0f, false, Colour(0.9f, 0.9f, 0.2f, 0.5f)),
        Surfel::Create({0.0f, 0.0f, 1.0f, -1.0f},
                       Cube(PoseAt(-3.0f, 3.0f, 1.0f), true, Colour::Black(), 1.0f, 1.0f, 1.0f),
                       false, true, Colour(0.8f, 0.2f, 0.2f, 0.6f))};
    viewer.AddEntity(shapes, SHAPES);

    viewer.RunInMultiThread();
    if (!viewer.WaitForActive(10000.0)) {
        std::cerr << "[smoke] the viewer did not start (is DISPLAY set?)" << std::endl;
        return 1;
    }
    std::cout << "[smoke] viewer is active" << std::endl;

    // worker thread: a growing trajectory of coordinates (single adds) and a rotating batch that is
    // replaced (vector add + vector remove) while the window runs
    std::atomic<bool> stop{false};
    std::size_t added = 0, removed = 0;
    std::thread worker([&]() {
        std::vector<std::size_t> batch;
        for (int i = 0; !stop; ++i) {
            const float t = 0.2f * static_cast<float>(i);
            viewer.AddEntity(
                Coordinate::Create(PoseAt(1.2f * std::cos(t), 1.2f * std::sin(t), 0.6f, t), 0.15f),
                SENSORS);
            ++added;
            if (!batch.empty()) {
                viewer.RemoveEntity(batch, CLOUDS);
                removed += batch.size();
            }
            std::vector<Entity::Ptr> ring;
            for (int k = 0; k < 6; ++k) {
                const float a = t + static_cast<float>(k) * 1.047f;
                ring.push_back(Landmark::Create({2.0f * std::cos(a), 2.0f * std::sin(a), 2.0f}, 0.1f,
                                                Colour::Red()));
            }
            batch = viewer.AddEntity(ring, CLOUDS);
            added += ring.size();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    });

    std::this_thread::sleep_for(std::chrono::duration<double>(seconds * 0.6));
    const std::string shotPrefix = outDir + "/smoke";
    viewer.SaveScreenShot(shotPrefix);
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds * 0.4));

    stop = true;
    worker.join();

    // the scene can be stored and restored as before
    viewer.Save(outDir + "/smoke.view", false);
    auto restored = MultiViewer::Load(outDir + "/smoke.view", false);

    std::cout << "[smoke] worker added " << added << " and removed " << removed
              << " entities; closing the window" << std::endl;
    viewer.Quit();
    // the destructor joins the GUI thread, as before
    return 0;
}
