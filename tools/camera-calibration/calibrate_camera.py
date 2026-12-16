#!/usr/bin/env python3
"""
镜头标定：算出摄像头的焦距 / 中心点（像素），填进 Constants，AprilTag 的距离和角度才准。

用法（在项目根目录）：
  1. 生成棋盘格，打印（100% 实际大小，不要"适合页面"），贴在硬板上：
       python3 tools/camera-calibration/calibrate_camera.py board
  2. 机器人上运行 "Calib: Camera Capture"，拿板子在摄像头前各个位置 / 角度按 A 拍 20–30 张。
  3. Control Hub 用 USB 连电脑，算：
       python3 tools/camera-calibration/calibrate_camera.py
     会先 adb pull /sdcard/FIRST/calib，再算，最后打印要贴进 Constants.java 的几行。
     加 --write 直接改 Constants.java。已经有照片在电脑上就用 --dir 指定文件夹（不 pull）。

需要：python3、opencv-python、numpy；pull 照片需要 adb。
"""

import argparse
import glob
import os
import re
import shutil
import subprocess
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.abspath(os.path.join(HERE, "..", ".."))
CONSTANTS = os.path.join(PROJECT, "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utils/Constants.java")
DEFAULT_CAPTURES = os.path.join(HERE, "captures")
REMOTE_DIR = "/sdcard/FIRST/calib"


def read_board_size():
    """从 Constants.java 读棋盘格内角点数，保证和机器人上一致。"""
    cols, rows = 9, 6
    try:
        text = open(CONSTANTS, encoding="utf-8").read()
        m = re.search(r"CALIB_BOARD_COLS\s*=\s*(\d+)", text)
        if m:
            cols = int(m.group(1))
        m = re.search(r"CALIB_BOARD_ROWS\s*=\s*(\d+)", text)
        if m:
            rows = int(m.group(1))
    except OSError:
        pass
    return cols, rows


def make_board(cols, rows, square_mm, out_path):
    """A4 横向、300 dpi 的棋盘格 PNG。cols/rows 是内角点数，格子数各多 1。"""
    dpi = 300
    px_per_mm = dpi / 25.4
    page_w, page_h = int(297 * px_per_mm), int(210 * px_per_mm)
    sq = int(round(square_mm * px_per_mm))
    nx, ny = cols + 1, rows + 1
    margin = int(12 * px_per_mm)  # 打印机边距
    if nx * sq > page_w - 2 * margin or ny * sq > page_h - 2 * margin - 40:
        sys.exit(f"{square_mm}mm 的格子放不下 A4，改小 --square")
    img = np.full((page_h, page_w), 255, np.uint8)
    x0 = (page_w - nx * sq) // 2
    y0 = (page_h - ny * sq) // 2
    for j in range(ny):
        for i in range(nx):
            if (i + j) % 2 == 0:
                img[y0 + j * sq:y0 + (j + 1) * sq, x0 + i * sq:x0 + (i + 1) * sq] = 0
    label = f"{cols}x{rows} inner corners, {square_mm}mm squares - print at 100% (actual size)"
    cv2.putText(img, label, (x0, min(page_h - margin, y0 + ny * sq + 60)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, 0, 2)
    cv2.imwrite(out_path, img)
    print(f"棋盘格：{out_path}")
    print(f"  {nx} x {ny} 个格子（{cols} x {rows} 内角点），每格 {square_mm} mm")
    print("  打印选 100% / 实际大小；贴在硬纸板或木板上，一定要平，不能有鼓包或弯曲。")


def pull_photos(dest):
    adb = shutil.which("adb") or os.path.expanduser("~/Library/Android/sdk/platform-tools/adb")
    if not os.path.exists(adb):
        sys.exit("找不到 adb。装 Android SDK Platform-Tools，或者用 --dir 指定已经拷到电脑上的照片。")
    if os.path.isdir(dest):
        shutil.rmtree(dest)
    os.makedirs(dest)
    print(f"从 Control Hub 拉照片：{REMOTE_DIR} → {dest}")
    r = subprocess.run([adb, "pull", REMOTE_DIR + "/.", dest], capture_output=True, text=True)
    if r.returncode != 0:
        sys.exit("adb pull 失败：\n" + r.stdout + r.stderr +
                 "\n确认 Control Hub 用 USB 连着，并且在 \"Calib: Camera Capture\" 里拍过照片。")


def find_corners(gray, cols, rows):
    size = (cols, rows)
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, corners = cv2.findChessboardCornersSB(gray, size, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if ok:
            return corners
    ok, corners = cv2.findChessboardCorners(gray, size,
                                            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), term)


def calibrate(obj_pts, img_pts, size):
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    errors = []
    for o, i, r, t in zip(obj_pts, img_pts, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        errors.append(float(np.sqrt(np.mean(np.sum((proj - i) ** 2, axis=2)))))
    return rms, K, dist, errors


def coverage_report(img_pts, size):
    """把画面分 3x3，看每格有没有角点。缺的区域标定不准。"""
    w, h = size
    hit = np.zeros((3, 3), int)
    for pts in img_pts:
        for x, y in pts.reshape(-1, 2):
            hit[min(int(y * 3 / h), 2), min(int(x * 3 / w), 2)] += 1
    names = [["左上", "上中", "右上"], ["左中", "中间", "右中"], ["左下", "下中", "右下"]]
    missing = [names[r][c] for r in range(3) for c in range(3) if hit[r, c] == 0]
    return missing


def write_constants(K, dist, size):
    text = open(CONSTANTS, encoding="utf-8").read()
    d = dist.ravel()
    values = {
        "CAMERA_K1": f"{d[0]:.6f}", "CAMERA_K2": f"{d[1]:.6f}", "CAMERA_P1": f"{d[2]:.6f}",
        "CAMERA_P2": f"{d[3]:.6f}", "CAMERA_K3": f"{d[4]:.6f}",
        "CAMERA_FX": f"{K[0, 0]:.2f}", "CAMERA_FY": f"{K[1, 1]:.2f}",
        "CAMERA_CX": f"{K[0, 2]:.2f}", "CAMERA_CY": f"{K[1, 2]:.2f}",
        "CAMERA_CALIB_WIDTH": str(size[0]), "CAMERA_CALIB_HEIGHT": str(size[1]),
    }
    for name, value in values.items():
        pattern = rf"(public static (?:double|int) {name}\s*=\s*)[-0-9.]+"
        text, n = re.subn(pattern, rf"\g<1>{value}", text, count=1)
        if n != 1:
            sys.exit(f"Constants.java 里找不到 {name}，没改。")
    open(CONSTANTS, "w", encoding="utf-8").write(text)
    print(f"已写入 {os.path.relpath(CONSTANTS, PROJECT)}")


def solve(photo_dir, write):
    cols, rows = read_board_size()
    files = sorted(glob.glob(os.path.join(photo_dir, "*.png")) + glob.glob(os.path.join(photo_dir, "*.jpg")))
    if not files:
        sys.exit(f"{photo_dir} 里没有照片。")
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)  # 单位：格子。焦距 / 中心点和格子实际大小无关

    obj_pts, img_pts, names, size = [], [], [], None
    for f in files:
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            print(f"  读不了：{os.path.basename(f)}")
            continue
        s = (gray.shape[1], gray.shape[0])
        if size is None:
            size = s
        elif s != size:
            sys.exit(f"照片尺寸不一样：{os.path.basename(f)} 是 {s}，前面是 {size}。删掉换分辨率前拍的照片再算。")
        corners = find_corners(gray, cols, rows)
        if corners is None:
            print(f"  ✗ 没找到棋盘：{os.path.basename(f)}")
            continue
        obj_pts.append(objp)
        img_pts.append(corners.astype(np.float32))
        names.append(os.path.basename(f))

    print(f"\n棋盘格 {cols}x{rows} 内角点，分辨率 {size[0]}x{size[1]}，能用 {len(img_pts)} / {len(files)} 张")
    if len(img_pts) < 8:
        sys.exit("能用的照片太少（至少 8 张，建议 20–30 张）。回去多拍几张。")

    rms, K, dist, errors = calibrate(obj_pts, img_pts, size)
    # 去掉误差特别大的（多半是糊了 / 板子弯了），再算一次
    med = float(np.median(errors))
    bad = [i for i, e in enumerate(errors) if e > max(2.5 * med, 1.0)]
    if bad and len(img_pts) - len(bad) >= 8:
        print("误差太大、去掉重算：" + ", ".join(f"{names[i]}({errors[i]:.2f}px)" for i in bad))
        keep = [i for i in range(len(img_pts)) if i not in bad]
        obj_pts = [obj_pts[i] for i in keep]
        img_pts = [img_pts[i] for i in keep]
        names = [names[i] for i in keep]
        rms, K, dist, errors = calibrate(obj_pts, img_pts, size)

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    hfov = 2 * np.degrees(np.arctan(size[0] / (2 * fx)))
    vfov = 2 * np.degrees(np.arctan(size[1] / (2 * fy)))
    print(f"\n重投影误差 RMS：{rms:.3f} 像素（< 0.5 很好，< 1 能用，> 1 照片有问题）")
    print(f"fx={fx:.2f}  fy={fy:.2f}  cx={cx:.2f}  cy={cy:.2f}")
    print(f"视场角：水平 {hfov:.1f}°  垂直 {vfov:.1f}°")
    print("畸变 k1 k2 p1 p2 k3：" + "  ".join(f"{v:+.4f}" for v in dist.ravel()[:5]))

    warnings = []
    if abs(fx - fy) / fx > 0.05:
        warnings.append("fx 和 fy 差了 5% 以上，通常是照片角度太单一或板子不平")
    if abs(cx - size[0] / 2) > size[0] * 0.1 or abs(cy - size[1] / 2) > size[1] * 0.1:
        warnings.append("中心点离画面中心太远，多拍些画面边缘和角落的照片")
    missing = coverage_report(img_pts, size)
    if missing:
        warnings.append("这些区域没有角点：" + "、".join(missing) + "（要拍到，边缘才准）")
    if abs(dist.ravel()[0]) > 0.3:
        warnings.append("镜头畸变很大（广角）。记得 CAMERA_UNDISTORT = true，AprilTagVision 会按畸变系数校正")
    for w in warnings:
        print("⚠ " + w)

    print("\n贴进 Constants.java（Camera 那一段）：")
    print(f"    public static double CAMERA_FX = {fx:.2f};")
    print(f"    public static double CAMERA_FY = {fy:.2f};")
    print(f"    public static double CAMERA_CX = {cx:.2f};")
    print(f"    public static double CAMERA_CY = {cy:.2f};")
    print(f"    public static int CAMERA_CALIB_WIDTH = {size[0]};")
    print(f"    public static int CAMERA_CALIB_HEIGHT = {size[1]};")
    for name, v in zip(["K1", "K2", "P1", "P2", "K3"], dist.ravel()[:5]):
        print(f"    public static double CAMERA_{name} = {v:.6f};")
    if write:
        write_constants(K, dist, size)


def main():
    parser = argparse.ArgumentParser(description="FTC 摄像头镜头标定")
    sub = parser.add_subparsers(dest="cmd")
    b = sub.add_parser("board", help="生成可打印的棋盘格")
    b.add_argument("--square", type=float, default=25.0, help="格子边长（毫米），默认 25")
    b.add_argument("--out", default=os.path.join(HERE, "board.png"))
    parser.add_argument("--dir", help="照片已经在电脑上：直接用这个文件夹，不 adb pull")
    parser.add_argument("--write", action="store_true", help="结果直接写进 Constants.java")
    args = parser.parse_args()

    if args.cmd == "board":
        cols, rows = read_board_size()
        make_board(cols, rows, args.square, args.out)
        return
    photo_dir = args.dir
    if not photo_dir:
        photo_dir = DEFAULT_CAPTURES
        pull_photos(photo_dir)
    solve(photo_dir, args.write)


if __name__ == "__main__":
    main()
