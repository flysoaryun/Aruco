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
