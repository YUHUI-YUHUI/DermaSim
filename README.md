# DermaSim

C++17 XPBD 皮肤/软组织弹性形变求解器与 Blender 4.3 应变驱动材质插件。

核心求解器采用 SoA 内存布局与图着色并行 Gauss-Seidel（常驻无锁派发线程池）编译为原生动态库，通过零拷贝 C ABI 与 Blender 实时耦合；逐帧计算每个三角形的 2D 形变梯度主拉伸张量，将拉伸、压缩与切向滑移写入 Mesh Color Attribute，实时驱动皮肤微褶皱法线、粗糙度与次表面散射（SSS）变化。

## 核心特性

- **C++17 原生 XPBD 求解器**：
  - 边拉伸约束（含物理柔度与拉格朗日乘子累计）
  - 三角形面积保持约束（泊松效应，防止拉扯塌陷）
  - 各向异性皮下附着约束（法向高刚度防脱离 + 切向低刚度允许表皮滑动回弹）
  - 胶囊体碰撞约束与交互式软抓点拉扯
- **图着色并行调度**：
  - 离线对边/三角形约束执行贪心图着色（规则网格 7 色），消除同色约束的顶点写冲突
  - 常驻无锁派发 `WorkerPool` 避免帧内线程创建与条件变量开销
- **连续介质主应变场**：
  - 基于每三角形参考帧 $D_m^{-1}$ 计算 $F = D_s D_m^{-1}$ 及右 Cauchy-Green 张量 $C = F^T F$ 的特征值 $(\sigma_{\max}, \sigma_{\min})$
  - 按面积加权汇聚至顶点，输出 `DermaStrain`（R=拉伸、G=压缩、B=切向滑移、A=血色偏置）
- **Blender 4.3 插件与着色器联动**：
  - 一键绑定当前网格到 C++ 求解器并生成 `DermaSim_Skin_Mat` 节点树
  - 压缩区动态浮现微褶皱法线与折痕阴影；拉伸区展平毛孔、提升 SSS 权重并微调血色与粗糙度
  - 支持在 PBR 皮肤视图与应变热力图之间一键切换

## 渲染预览

| 静息皮肤（Rest） | 捏拉形变 + 应变驱动 PBR | 物理应变热力图（红=拉伸 / 蓝=压缩 / 绿=滑移） |
| :---: | :---: | :---: |
| ![Rest](renders/01_rest_skin.png) | ![Stretched PBR](renders/02_stretched_skin_pbr.png) | ![Strain Heatmap](renders/03_strain_heatmap.png) |

## 构建与测试

依赖：CMake >= 3.24、C++17 编译器（Clang / GCC / MSVC）、Ninja（可选）、Blender 4.3+。

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/test_dermasim
./build/bench_dermasim
```

构建完成后会自动将原生动态库复制到 `blender_addon/dermasim/` 目录下。

### 在 Blender 中运行演示脚本

```bash
/Applications/Blender.app/Contents/MacOS/Blender --background --python blender_addon/dermasim/demo_scene.py
```

### 安装为 Blender 插件

将 `blender_addon/dermasim` 打包为 `.zip` 后，在 Blender `Edit -> Preferences -> Add-ons -> Install from Disk` 安装并启用，即可在 3D 视口右侧 `N` 面板看到 **DermaSim** 工具栏。

## 性能实测（Apple M5, Release `-O3 -ffast-math`, 6 substeps × 4 iters）

### Pure Python vs C++17 提速对比

| 网格规模 | Pure Python（仅边约束） | DermaSim C++17（全约束 + 主应变场） | 加速比 |
| :--- | :---: | :---: | :---: |
| 30×30（900 verts, 2,581 edges） | 168.60 ms | 0.525 ms | **321.1×** |
| 50×50（2,500 verts, 7,301 edges） | 503.34 ms | 1.380 ms | **364.8×** |

### C++17 多线程扩展（图着色并行）

| 网格规模 | 1 线程 | 4 线程 | 8 线程 |
| :--- | :---: | :---: | :---: |
| 50×50（2,500 verts, 4,802 tris） | 1.449 ms (690 FPS) | 1.504 ms (665 FPS) | 1.470 ms (680 FPS) |
| 100×100（10,000 verts, 19,602 tris） | 7.991 ms (125 FPS) | **6.389 ms (156 FPS)** | 6.908 ms (145 FPS) |
| 200×200（40,000 verts, 79,202 tris） | 32.074 ms (31 FPS) | 25.412 ms (39 FPS) | **25.110 ms (40 FPS)** |

## 目录结构

```text
DermaSim/
├── CMakeLists.txt
├── cpp/
│   ├── include/dermasim/    # CAPI.h, Solver.hpp, WorkerPool.hpp
│   └── src/                 # Solver.cpp, CAPI.cpp
├── tests/                   # C++ 单元测试
├── bench/                   # C++ 与 Python 对比压测
├── blender_addon/dermasim/  # Blender 4.3 插件、ctypes 桥接、材质节点构建与演示脚本
└── renders/                 # Cycles 对比渲染图
```
