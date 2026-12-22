# DermaSim

C++17 XPBD 皮肤/软组织弹性形变求解器与 Blender 4.3 应变驱动材质插件。

核心求解器采用 SoA 内存布局与图着色并行 Gauss-Seidel（常驻无锁派发线程池）编译为原生动态库，通过零拷贝 C ABI 与 Blender 实时耦合；逐帧基于每个三角形的 2D 形变梯度 $F = D_s D_m^{-1}$ 与右 Cauchy-Green 张量 $C = F^T F$ 求解主拉伸特征值及主压缩特征向量，将拉伸、压缩、切向滑移与压缩主轴方向写入 Mesh Color Attribute，实时驱动**垂直于压缩主轴的各向异性微褶皱法线**、粗糙度与次表面散射（SSS）变化。

## 核心特性

- **C++17 原生 XPBD 求解器**：
  - 边拉伸约束（XPBD 柔度 $\alpha$ 与拉格朗日乘子累计，时间步长无关刚度）
  - 三角形面积保持约束（泊松效应，防止拉扯塌陷）
  - 共享内边对顶点抗弯约束（无 $\arccos/\sin$ 奇异点的 XPBD 抗弯，避免折痕自折叠尖刺）
  - 各向异性皮下附着约束（法向高刚度防脱离 + 切向低刚度允许表皮滑动回弹）
  - 骨骼胶囊体碰撞约束（支持跟随 LBS 骨骼弯曲防穿插）与高斯平滑抓点拉扯
- **图着色并行调度**：
  - 离线对边、三角形面积与抗弯约束执行贪心图着色，消除同色约束的顶点写冲突
  - 常驻无锁派发 `WorkerPool`（ARM64 `yield` 短自旋 + 原子代际计数器）避免帧内线程创建开销
- **连续介质主应变场与各向异性方向**：
  - 从 $C = F^T F$ 解析求解 $(\sigma_{\max}, \sigma_{\min})$ 与最小拉伸特征向量 $\mathbf{v}_{\min}$，前推至 3D 表面切空间 $\mathbf{d}_{\text{comp}} = F \mathbf{v}_{\min}$
  - 顶点汇聚采用向列符号对齐平均（避免 $\pm\mathbf{d}$ 相消），输出 `DermaStrain` 与 `DermaCompDir` 两组 Attribute
- **Blender 4.3 插件与着色器联动**：
  - 一键绑定网格到 C++ 求解器并构建 `DermaSim_Skin_Mat` 节点树
  - 着色器按 $\sin(\mathbf{P}\cdot\mathbf{d}_{\text{comp}}\cdot f + \text{noise})$ 沿压缩主轴垂直生成动态微褶皱；拉伸区展平毛孔、提升 SSS 权重并微调血色与粗糙度
  - 支持在 PBR 皮肤视图与应变热力图之间一键切换

## 渲染预览

### 1. 皮肤捏拉与拉伸（Cheek / Forearm Patch）

| 静息皮肤（Rest） | 捏拉形变 + 应变驱动各向异性 PBR | 物理应变热力图（红=拉伸 / 蓝=压缩 / 绿=滑移） |
| :---: | :---: | :---: |
| ![Rest](renders/01_rest_skin.png) | ![Stretched PBR](renders/02_stretched_skin_pbr.png) | ![Strain Heatmap](renders/03_strain_heatmap.png) |

### 2. 骨骼关节弯曲 + 内部骨骼胶囊体碰撞（68° Elbow Bend）

| 关节弯曲 PBR（内侧起皱 / 外侧紧绷 SSS） | 关节弯曲应变热力图 |
| :---: | :---: |
| ![Joint Bent PBR](renders/04_joint_bent_pbr.png) | ![Joint Bent Heatmap](renders/05_joint_bent_heatmap.png) |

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

| 网格规模 | Pure Python（仅边约束） | DermaSim C++17（全约束含抗弯 + 主应变张量） | 加速比 |
| :--- | :---: | :---: | :---: |
| 30×30（900 verts, 2,581 edges） | 188.16 ms | 0.655 ms | **287.2×** |
| 50×50（2,500 verts, 7,301 edges） | 544.13 ms | 1.958 ms | **277.9×** |

### C++17 多线程扩展（图着色并行，含拉伸 + 面积 + 抗弯全约束）

| 网格规模 | 1 线程 | 4 线程 | 8 线程 |
| :--- | :---: | :---: | :---: |
| 50×50（2,500 verts, 4,802 tris） | **1.870 ms (535 FPS)** | 2.058 ms (486 FPS) | 1.897 ms (527 FPS) |
| 100×100（10,000 verts, 19,602 tris） | 10.536 ms (95 FPS) | **9.864 ms (101 FPS)** | 10.397 ms (96 FPS) |
| 200×200（40,000 verts, 79,202 tris） | 42.888 ms (23 FPS) | 35.612 ms (28 FPS) | **30.858 ms (32 FPS)** |

## 目录结构

```text
DermaSim/
├── CMakeLists.txt
├── cpp/
│   ├── include/dermasim/    # CAPI.h, Solver.hpp, WorkerPool.hpp
│   └── src/                 # Solver.cpp, CAPI.cpp
├── tests/                   # C++ 单元测试（静息平衡、应变场、胶囊体碰撞、抗弯与主压缩方向）
├── bench/                   # C++ 多线程与 Python 对比压测
├── blender_addon/dermasim/  # Blender 4.3 插件、ctypes 桥接、各向异性材质节点与双场景演示
└── renders/                 # Cycles 对比渲染图
```
