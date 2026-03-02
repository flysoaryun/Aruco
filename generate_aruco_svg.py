#!/usr/bin/env python3
"""
ArUco Marker Batch SVG Generator
=================================
批量生成 ArUco 标记的 SVG 文件。

支持的字典 (Dictionary):
  - DICT_4X4_50, DICT_4X4_100, DICT_4X4_250, DICT_4X4_1000
  - DICT_5X5_50, DICT_5X5_100, DICT_5X5_250, DICT_5X5_1000
  - DICT_6X6_50, DICT_6X6_100, DICT_6X6_250, DICT_6X6_1000
  - DICT_7X7_50, DICT_7X7_100, DICT_7X7_250, DICT_7X7_1000
  - DICT_APRILTAG_16h5, DICT_APRILTAG_25h9
  - DICT_APRILTAG_36h10, DICT_APRILTAG_36h11
  - DICT_ARUCO_MIP_36h12

用法示例:
  # 生成 4x4_100 字典中 ID 0~9 的标记，尺寸 50mm
  python generate_aruco_svg.py --dict 4x4_100 --ids 0-9 --size 50

  # 生成指定 ID 列表
  python generate_aruco_svg.py --dict 6x6_250 --ids 0,5,10,42 --size 100

  # 生成单个标记
  python generate_aruco_svg.py --dict 5x5_1000 --ids 7 --size 80

  # 指定输出目录
  python generate_aruco_svg.py --dict 4x4_50 --ids 0-49 --size 60 -o ./markers

参考: https://chev.me/arucogen/
"""

import argparse
import os
import sys

try:
    import cv2
    import numpy as np
except ImportError:
    print("错误: 需要安装 opencv-contrib-python 和 numpy")
    print("请运行: pip install opencv-contrib-python numpy")
    sys.exit(1)


# ── 字典映射 ──────────────────────────────────────────────────────────────────
DICT_MAP = {
    # 4x4
    "4x4_50":    cv2.aruco.DICT_4X4_50,
    "4x4_100":   cv2.aruco.DICT_4X4_100,
    "4x4_250":   cv2.aruco.DICT_4X4_250,
    "4x4_1000":  cv2.aruco.DICT_4X4_1000,
    # 5x5
    "5x5_50":    cv2.aruco.DICT_5X5_50,
    "5x5_100":   cv2.aruco.DICT_5X5_100,
    "5x5_250":   cv2.aruco.DICT_5X5_250,
    "5x5_1000":  cv2.aruco.DICT_5X5_1000,
    # 6x6
    "6x6_50":    cv2.aruco.DICT_6X6_50,
    "6x6_100":   cv2.aruco.DICT_6X6_100,
    "6x6_250":   cv2.aruco.DICT_6X6_250,
    "6x6_1000":  cv2.aruco.DICT_6X6_1000,
    # 7x7
    "7x7_50":    cv2.aruco.DICT_7X7_50,
    "7x7_100":   cv2.aruco.DICT_7X7_100,
    "7x7_250":   cv2.aruco.DICT_7X7_250,
    "7x7_1000":  cv2.aruco.DICT_7X7_1000,
    # AprilTag
    "apriltag_16h5":  cv2.aruco.DICT_APRILTAG_16h5,
    "apriltag_25h9":  cv2.aruco.DICT_APRILTAG_25h9,
    "apriltag_36h10": cv2.aruco.DICT_APRILTAG_36h10,
    "apriltag_36h11": cv2.aruco.DICT_APRILTAG_36h11,
    # MIP
    "aruco_mip_36h12": cv2.aruco.DICT_ARUCO_MIP_36h12,
}

# 友好名称，用于 SVG 标注
DICT_FRIENDLY = {
    "4x4_50":    "4×4 (50)",
    "4x4_100":   "4×4 (100)",
    "4x4_250":   "4×4 (250)",
    "4x4_1000":  "4×4 (1000)",
    "5x5_50":    "5×5 (50)",
    "5x5_100":   "5×5 (100)",
    "5x5_250":   "5×5 (250)",
    "5x5_1000":  "5×5 (1000)",
    "6x6_50":    "6×6 (50)",
    "6x6_100":   "6×6 (100)",
    "6x6_250":   "6×6 (250)",
    "6x6_1000":  "6×6 (1000)",
    "7x7_50":    "7×7 (50)",
    "7x7_100":   "7×7 (100)",
    "7x7_250":   "7×7 (250)",
    "7x7_1000":  "7×7 (1000)",
    "apriltag_16h5":  "AprilTag 16h5",
    "apriltag_25h9":  "AprilTag 25h9",
    "apriltag_36h10": "AprilTag 36h10",
    "apriltag_36h11": "AprilTag 36h11",
    "aruco_mip_36h12": "MIP 36h12",
}


def get_aruco_dictionary(dict_name: str):
    """获取 ArUco 字典对象"""
    key = dict_name.lower().replace("dict_", "")
    if key not in DICT_MAP:
        print(f"错误: 不支持的字典 '{dict_name}'")
        print(f"支持的字典: {', '.join(sorted(DICT_MAP.keys()))}")
        sys.exit(1)
    aruco_dict = cv2.aruco.getPredefinedDictionary(DICT_MAP[key])
    return aruco_dict, key


def get_marker_bits(aruco_dict, marker_id: int) -> np.ndarray:
    """
    使用 OpenCV 生成标记图像，然后提取 bit 矩阵。
    返回包含边框的完整 bit 矩阵 (0=黑, 1=白)。
    """
    # 获取内部数据位大小
    marker_size = aruco_dict.markerSize  # 例如 4x4 字典为 4
    # 生成标记图像，像素大小 = marker_size + 2 (包含 1 像素宽的边框)
    total_size = marker_size + 2
    img = cv2.aruco.generateImageMarker(aruco_dict, marker_id, total_size)
    # 将图像转为 bit 矩阵: 0 -> 黑色(0), 255 -> 白色(1)
    bits = (img > 127).astype(int)
    return bits


def generate_svg(bits: np.ndarray, marker_size_mm: float, marker_id: int,
                 dict_name: str, show_label: bool = True) -> str:
    """
    根据 bit 矩阵生成 SVG 字符串。

    参数:
        bits: 二维数组, 0=黑, 1=白
        marker_size_mm: 标记尺寸 (mm)
        marker_id: 标记 ID
        dict_name: 字典名称 (用于标签)
        show_label: 是否在标记下方显示标签
    """
    rows, cols = bits.shape
    cell_size = marker_size_mm / cols  # 每个格子的尺寸 (mm)

    # SVG 画布尺寸
    svg_width = marker_size_mm
    label_height = marker_size_mm * 0.12 if show_label else 0
    margin_bottom = marker_size_mm * 0.05 if show_label else 0
    svg_height = marker_size_mm + margin_bottom + label_height

    friendly = DICT_FRIENDLY.get(dict_name, dict_name)

    lines = []
    lines.append(f'<?xml version="1.0" encoding="UTF-8"?>')
    lines.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" '
        f'version="1.1" '
        f'width="{svg_width}mm" height="{svg_height}mm" '
        f'viewBox="0 0 {svg_width} {svg_height}" '
        f'shape-rendering="crispEdges">'
    )

    # 白色背景
    lines.append(f'  <rect x="0" y="0" width="{svg_width}" height="{svg_height}" fill="white"/>')

    # 先画一个覆盖整个标记区域的黑色底，再在上面画白色格子
    # 这样可以避免相邻黑色格子之间出现抗锯齿白线
    lines.append(f'  <rect x="0" y="0" width="{marker_size_mm}" height="{marker_size_mm}" fill="black"/>')

    # 只绘制白色格子 (黑色由底色提供)
    for r in range(rows):
        for c in range(cols):
            if bits[r, c] == 1:  # 白色
                x = c * cell_size
                y = r * cell_size
                lines.append(
                    f'  <rect x="{x:.6f}" y="{y:.6f}" '
                    f'width="{cell_size:.6f}" height="{cell_size:.6f}" fill="white"/>'
                )

    # 标签
    if show_label:
        font_size = marker_size_mm * 0.07
        text_y = marker_size_mm + margin_bottom + label_height * 0.75
        lines.append(
            f'  <text x="{svg_width / 2:.4f}" y="{text_y:.4f}" '
            f'font-family="Arial, sans-serif" font-size="{font_size:.4f}" '
            f'fill="black" text-anchor="middle">'
            f'{friendly} - ID: {marker_id} - {marker_size_mm}mm'
            f'</text>'
        )

    lines.append('</svg>')
    return '\n'.join(lines)


def parse_ids(ids_str: str) -> list:
    """
    解析 ID 字符串，支持以下格式:
      "5"       -> [5]
      "0-9"     -> [0,1,2,...,9]
      "0,5,10"  -> [0,5,10]
      "0-4,10,20-22" -> [0,1,2,3,4,10,20,21,22]
    """
    result = []
    parts = ids_str.split(',')
    for part in parts:
        part = part.strip()
        if '-' in part:
            tokens = part.split('-')
            if len(tokens) != 2:
                print(f"错误: 无法解析 ID 范围 '{part}'")
                sys.exit(1)
            start, end = int(tokens[0]), int(tokens[1])
            result.extend(range(start, end + 1))
        else:
            result.append(int(part))
    return sorted(set(result))


def main():
    parser = argparse.ArgumentParser(
        description="ArUco Marker 批量 SVG 生成器",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
字典列表 (--dict):
  4x4_50    4x4_100    4x4_250    4x4_1000
  5x5_50    5x5_100    5x5_250    5x5_1000
  6x6_50    6x6_100    6x6_250    6x6_1000
  7x7_50    7x7_100    7x7_250    7x7_1000
  apriltag_16h5    apriltag_25h9
  apriltag_36h10   apriltag_36h11
  aruco_mip_36h12

ID 格式 (--ids):
  单个:       7
  范围:       0-9
  列表:       0,5,10,42
  混合:       0-4,10,20-22

示例:
  python generate_aruco_svg.py --dict 4x4_100 --ids 0-9 --size 50
  python generate_aruco_svg.py --dict 6x6_250 --ids 0,5,10 --size 100 --no-label
  python generate_aruco_svg.py --dict 7x7_1000 --ids 0-49 --size 80 -o ./output

参考: https://chev.me/arucogen/
""")

    parser.add_argument('--dict', '-d', required=True,
                        help='ArUco 字典名称, 如: 4x4_100, 6x6_250')
    parser.add_argument('--ids', '-i', required=True,
                        help='Marker ID, 如: 0-9, 0,5,10, 0-4,10,20-22')
    parser.add_argument('--size', '-s', type=float, required=True,
                        help='标记尺寸 (mm), 如: 50, 100')
    parser.add_argument('--output', '-o', default='./aruco_markers',
                        help='输出目录 (默认: ./aruco_markers)')
    parser.add_argument('--no-label', action='store_true',
                        help='不在标记下方显示标签文字')

    args = parser.parse_args()

    # 获取字典
    aruco_dict, dict_key = get_aruco_dictionary(args.dict)

    # 解析 ID 列表
    ids = parse_ids(args.ids)

    # 校验 ID 范围
    max_id = len(aruco_dict.bytesList) - 1
    invalid_ids = [i for i in ids if i < 0 or i > max_id]
    if invalid_ids:
        print(f"错误: 以下 ID 超出字典 '{dict_key}' 的有效范围 (0~{max_id}): {invalid_ids}")
        sys.exit(1)

    # 创建输出目录
    output_dir = os.path.join(args.output, dict_key)
    os.makedirs(output_dir, exist_ok=True)

    print(f"╔══════════════════════════════════════════════╗")
    print(f"║   ArUco Marker SVG 批量生成器               ║")
    print(f"╠══════════════════════════════════════════════╣")
    print(f"║  字典:     {DICT_FRIENDLY.get(dict_key, dict_key):<34s}║")
    print(f"║  ID 范围:  {f'{min(ids)} ~ {max(ids)} (共 {len(ids)} 个)':<34s}║")
    print(f"║  尺寸:     {f'{args.size} mm':<34s}║")
    print(f"║  输出目录: {output_dir:<34s}║")
    print(f"╚══════════════════════════════════════════════╝")
    print()

    show_label = not args.no_label
    generated = 0

    for marker_id in ids:
        bits = get_marker_bits(aruco_dict, marker_id)
        svg_content = generate_svg(bits, args.size, marker_id, dict_key, show_label)

        filename = f"aruco_{dict_key}_id{marker_id}_{int(args.size)}mm.svg"
        filepath = os.path.join(output_dir, filename)

        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(svg_content)

        generated += 1
        print(f"  ✓ 已生成: {filename}")

    print()
    print(f"完成! 共生成 {generated} 个 SVG 文件 → {output_dir}")


if __name__ == '__main__':
    main()
