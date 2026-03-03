# ArUco Marker 批量 SVG 生成器

基于 OpenCV 的 ArUco 标记批量 SVG 生成工具，参考 [https://chev.me/arucogen/](https://chev.me/arucogen/)。

## 安装依赖

```bash
pip install -r requirements.txt
```

## 支持的字典 (`--dict`)

| 类别 | 可选值 |
|------|--------|
| **4×4** | `4x4_50`, `4x4_100`, `4x4_250`, `4x4_1000` |
| **5×5** | `5x5_50`, `5x5_100`, `5x5_250`, `5x5_1000` |
| **6×6** | `6x6_50`, `6x6_100`, `6x6_250`, `6x6_1000` |
| **7×7** | `7x7_50`, `7x7_100`, `7x7_250`, `7x7_1000` |
| **AprilTag** | `apriltag_16h5`, `apriltag_25h9`, `apriltag_36h10`, `apriltag_36h11` |
| **MIP** | `aruco_mip_36h12` |

## 参数说明

| 参数 | 说明 |
|------|------|
| `--dict` / `-d` | 字典名称（必填） |
| `--ids` / `-i` | Marker ID，支持 `0-9`、`0,5,10`、`0-4,10,20-22` 等格式（必填） |
| `--size` / `-s` | 标记物理尺寸，单位 mm（必填） |
| `--output` / `-o` | 输出目录，默认 `./aruco_markers` |
| `--no-label` | 不在标记下方显示字典/ID/尺寸标签 |

## 用法示例

```bash
# 生成 4x4_100 字典中 ID 0~9 的标记，尺寸 50mm
python3 generate_aruco_svg.py --dict 4x4_100 --ids 0-9 --size 50

# 生成指定 ID 列表
python3 generate_aruco_svg.py --dict 6x6_250 --ids 0,5,10,42 --size 100

# 混合范围 + 指定输出目录
python3 generate_aruco_svg.py --dict 7x7_1000 --ids 0-4,10,20-22 --size 80 -o ./output

# 不显示标签文字
python3 generate_aruco_svg.py --dict 5x5_100 --ids 0-9 --size 60 --no-label

# 生成单个标记
python3 generate_aruco_svg.py --dict 5x5_1000 --ids 7 --size 80
```




python3 generate_aruco_svg.py --dict 5x5_250 --ids 0-200 --size 200 -o ./output
python3 generate_aruco_svg.py --dict 5x5_1000 --ids 0-200 --size 200 -o ./output
选择 5x5_250 字典（最多支持 250 个 ID，刚好覆盖 0~200）。尺寸 200mm = 20cm。生成的 SVG 文件会输出到 ./output/5x5_250/ 目录下。

## 输出

SVG 文件按字典分子目录存放，文件名格式为：

```
aruco_{字典}_id{ID}_{尺寸}mm.svg
```

尺寸单位严格为 mm，可直接用于打印。



# 1个摄像头 (默认)
roslaunch usb_cam usb_camera.launch

# 2个摄像头
roslaunch usb_cam usb_camera.launch num_cameras:=2

## 鱼眼去畸变 focal_scale 与 FOV 对照表

基于标定 fx=264.03, 输出 640×480。

| focal_scale | new_fx | 水平 FOV | 垂直 FOV | 对角线 FOV |
|---|---|---|---|---|
| 0.4 | 105.6 | 143.7° | 126.6° | 152.4° |
| 0.5 | 132.0 | 135.5° | 117.5° | 143.2° |
| 0.6 | 158.4 | 128.0° | 109.4° | 135.1° |
| 0.7 | 184.8 | 120.9° | 102.1° | 127.5° |
| 0.8 | 211.2 | 114.2° | 95.5° | 120.5° |
| 0.9 | 237.6 | 107.9° | 89.6° | 114.0° |
| 1.0 | 264.0 | 101.5° | 84.6° | 113.4° |
| 1.1 | 290.4 | 95.5° | 79.2° | 108.1° |
| 1.2 | 316.8 | 90.5° | 74.4° | 102.6° |
| 1.3 | 343.3 | 86.0° | 70.3° | 97.2° |
| 1.4 | 369.6 | 81.3° | 66.2° | 94.6° |
| 1.5 | 396.0 | 77.3° | 62.5° | 90.5° |