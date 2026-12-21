# SurfaceSlicer

SurfaceSlicer 是一个面向曲面层 3D 打印的混合场切片系统，包含热场与四面体求解、等值面切片、打印路径规划、G-code/KRL 导出、KUKA 机械臂运动学与碰撞检查，以及曲面层悬垂角分析。

## 主要功能

- 计算模型表面及四面体网格中的混合场
- 使用四面体场提取等值面
- 在等值面上生成墙线、填充、空走和预挤出流量校准路径
- 查看路径体积、预计打印时间和逐层机器指令
- 导出 Bambu 风格 G-code 或 KUKA KRL 机器指令
- KUKA KR 10 R1100-2 逆解、关节跳变诊断、碰撞检查和关节优化
- 检查等值面轮廓的悬垂角，并用渐变色显示在轮廓线上
- 模型平移、旋转和缩放，以及操作轴输入

## 环境要求

- Python 3.9 或更高版本
- Node.js 18 或更高版本
- 支持 WebGL 2 的现代浏览器
- Python 依赖：
  - `numpy>=1.26,<3`
  - `scipy>=1.11,<2`
  - `gmsh>=4.15,<5`
  - `triangle>=20230923,<20250101`

`triangle` 在部分平台需要 C/C++ 编译工具。如果安装失败，请先安装对应平台的编译工具链。

## 安装与运行

### macOS / Linux

```bash
cd program

python3 -m venv .venv
source .venv/bin/activate

python -m pip install --upgrade pip
python -m pip install \
  "numpy>=1.26,<3" \
  "scipy>=1.11,<2" \
  "gmsh>=4.15,<5" \
  "triangle>=20230923,<20250101"

npm install
npm start
```

### Windows PowerShell

```powershell
cd program

py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1

python -m pip install --upgrade pip
python -m pip install "numpy>=1.26,<3" "scipy>=1.11,<2" "gmsh>=4.15,<5" "triangle>=20230923,<20250101"

npm install
npm start
```

`npm start` 会通过 `server.mjs` 启动本地服务，并自动使用 `program/.venv` 中的 Python 环境。

## 直接启动 Python 服务

也可以不使用 `npm start`，直接运行后端：

```bash
cd program
.venv/bin/python server.py
```

指定端口：

```bash
cd program
.venv/bin/python server.py --port 8002
```

Windows：

```powershell
cd program
.\.venv\Scripts\python.exe server.py --port 8002
```

启动后访问：

```text
http://127.0.0.1:8000/
```

如果指定了 `8002` 端口，则访问：

```text
http://127.0.0.1:8002/
```

## 项目结构

```text
.
├── program/
│   ├── frontend/          # 网页、样式、路径和机械臂前端组件
│   ├── slicing/           # 混合场、等值面、四面体网格和悬垂分析
│   ├── toolpath/          # 路径规划、挤出计算和 G-code/KRL 导出
│   ├── robot/             # KUKA 运动学、碰撞检测和关节优化
│   ├── assets/robot/      # 机械臂模型资源
│   ├── server.py          # Python HTTP 服务
│   └── server.mjs         # Node.js 启动入口
├── input/                 # 示例输入模型
├── 工具头/                # 挤出头模型
└── 参考/                  # KRL 参考文件
```

## 基本使用流程

1. 在“导入”页选择 OBJ 模型，或使用内置示例。
2. 进入“切片”页，设置首层高度、加热高度、切片间距和悬垂阈值。
3. 点击“计算场”，系统会提取等值面并生成悬垂检查结果。
4. 调整打印参数，点击“生成路径”。
5. 在“切片结果”或“路径预览”中检查路径、悬垂线和碰撞结果。
6. 选择普通打印机或 KUKA，并在“导出”页下载 G-code、KRL 或切片 JSON。
