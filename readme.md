# Tiny-Viewer

## 1. Overview

Try to draw sample but beautiful entities & objects in the scene viewer!

This branch renders with [Iridescence](https://github.com/koide3/iridescence) (OpenGL 4.3 core) instead of Pangolin; VTK / `pcl_visualization` is no longer needed.

**Dependencies:** Eigen3, PCL (`common` only), cereal and Iridescence (>= 1.1.3, found as CMake package `iridescence`). The installed `tiny-viewer` package config `find_dependency`s all of them, so `find_package(tiny-viewer)` + linking `tiny-viewer` is enough for consumers.

```bash
cmake -S tiny-viewer -B tiny-viewer-build -DCMAKE_INSTALL_PREFIX=$PWD/tiny-viewer-install
cmake --build tiny-viewer-build -j && cmake --install tiny-viewer-build
# smoke test: three named views, a worker thread adding/removing entities, screenshots, self-closing
./tiny-viewer-build/tiny-viewer_prog <out-dir> [model.obj] [seconds]
```

**How it works:** entities record their geometry into a `ns_viewer::Painter` (`Draw(Painter &)`, the former immediate-mode `glBegin/glVertex/glEnd` calls) and every `AddEntity` call becomes a few batched Iridescence drawables (`glk::ThinLines`, `glk::PointCloudBuffer`, `glk::Mesh`). The GUI thread owns the `guik::LightViewer`; `AddEntity`/`RemoveEntity`/`SetCamView`/... may be called from any thread and reach it through `LightViewer::invoke`. Only one viewer window can be open per process at a time (Iridescence's viewer is a singleton); a second `Run` waits until the first window is closed.

**Controls:** left drag rotates around the focus point, right/middle drag pans, wheel zooms. With an output directory set (`WithScreenShotSaveDir`): `ctrl+s` saves a screenshot (`<timestamp>.png`, or `<timestamp>_<view>.png` per view of a `MultiViewer`), `ctrl+c` the camera views, `ctrl+v` the whole scene. `ctrl+m` shows Iridescence's own viewer menu.

**API changes from the Pangolin version:** `Entity::Draw()` became `Draw(Painter &) const`; `pangolin::OpenGlRenderState` became `ns_viewer::CamView` (same serialized fields: `projection_mat`, `model_view_mat`); `pangolin::Layout`, `pangolin::AxisDirection` and `PANGO_CTRL` became `ns_viewer::Layout*`, `ns_viewer::Axis*` and `ns_viewer::KEY_CTRL`; `IntensityMode` is an `enum class` of its own (the former PCL LUT names plus Iridescence colormaps); `Viewer::GetViewport` is gone; new: `Quit`, `ns_viewer::QuitAll`, `SaveScreenShot`, `GetCamView`. Saved files (`.cam`, `.view`, configs) keep their format.



## 2. Examples

  <div align=center>
           <a href="https://github.com/Unsigned-Long/River">
      <img src="img/example/scene1.png" alt="River" width='100%'/>
  </a>
        <a href="https://github.com/Unsigned-Long/MI-Calib">
      <img src="img/example/scene2.png" alt="MI-Calib" width='49%'/>
  </a>
      <a href="https://github.com/Unsigned-Long/RIs-Calib">
      <img src="img/example/scene3.png" alt="RIs-Calib" width='49%'/>
  </a>
            <a href="https://github.com/Unsigned-Long/iKalibr">
      <img src="img/example/scene4.png" alt="iKalibr" width='49%'/>
  </a>
                  <a href="https://github.com/Unsigned-Long/iKalibr">
      <img src="img/example/scene5.png" alt="iKalibr" width='49%'/>
  </a>
                  <a href="https://github.com/Unsigned-Long/iKalibr">
      <img src="img/example/scene6.png" alt="iKalibr" width='100%'/>
  </a>
  </div>

## 3. Why

<img src="img/1.png">
<img src="img/2.png">
<img src="img/3.png">
<img src="img/4.png">
