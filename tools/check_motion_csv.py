"""モーション CSV (時刻 + 腕・腰の関節角度) を再生前に検品する。Mac で動く (標準ライブラリだけ)。

確認すること:
  - ヘッダ: 1 列目が t、残りが関節名で、動かす関節の列が過不足なくそろっている
  - 時刻: 0 から 0.02 秒刻み (50Hz)
  - 角度: 設計上の可動範囲から両端を 0.05 rad 狭めた範囲に収まっている
  - 速さ: 隣り合う行の差が 3.0 rad/s (1 行あたり 0.06 rad) 以内
  - 最初と最後の行が全列 0 (違っていても再生はできるので WARN)

usage:
  python3 tools/check_motion_csv.py motions/a.csv [motions/b.csv ...]
  python3 tools/check_motion_csv.py --dof29 motions/a.csv   # 29 自由度機の列も受け付ける
終了コード: 全部 OK/WARN なら 0、FAIL が 1 つでもあれば 1

関節表・上限は src/common/motion_csv.hpp (g1_motion_player が再生前に行う検査) と同じ値にしておくこと。
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

DT = 0.02           # CSV の刻み [s]
DT_TOL = 1e-4
LIMIT_MARGIN = 0.05  # 可動範囲の両端から狭める量 [rad]
MAX_SPEED = 3.0      # 関節の速さの上限 [rad/s]
SPEED_TOL = 1e-6
REST_TOL = 0.02      # 最初と最後の行を「全列 0」とみなす幅 [rad]
MAX_LISTED = 20

# 列名: (モーター番号, 下限, 上限, 23 自由度機にあるか)
JOINTS = {
    "waist.yaw": (12, -2.618, 2.618, True),
    "waist.roll": (13, -0.52, 0.52, False),
    "waist.pitch": (14, -0.52, 0.52, False),
    "left.shoulder_pitch": (15, -3.089, 2.670, True),
    "left.shoulder_roll": (16, -1.588, 2.251, True),
    "left.shoulder_yaw": (17, -2.618, 2.618, True),
    "left.elbow": (18, -1.047, 2.094, True),
    "left.wrist_roll": (19, -1.972, 1.972, True),
    "left.wrist_pitch": (20, -1.614, 1.614, False),
    "left.wrist_yaw": (21, -1.614, 1.614, False),
    "right.shoulder_pitch": (22, -3.089, 2.670, True),
    "right.shoulder_roll": (23, -2.251, 1.588, True),
    "right.shoulder_yaw": (24, -2.618, 2.618, True),
    "right.elbow": (25, -1.047, 2.094, True),
    "right.wrist_roll": (26, -1.972, 1.972, True),
    "right.wrist_pitch": (27, -1.614, 1.614, False),
    "right.wrist_yaw": (28, -1.614, 1.614, False),
}


def check(path: Path, dof29: bool) -> bool:
    """1 ファイルを検査して結果を表示する。FAIL が無ければ True。"""
    errors: list[str] = []
    warnings: list[str] = []
    print(f"CSV: {path}")

    def finish() -> bool:
        for w in warnings:
            print(f"WARN  {w}")
        for e in errors[:MAX_LISTED]:
            print(f"FAIL  {e}")
        if len(errors) > MAX_LISTED:
            print(f"FAIL  … ほか {len(errors) - MAX_LISTED} 件")
        print(f"RESULT: {'FAIL' if errors else 'WARN' if warnings else 'OK'}\n")
        return not errors

    try:
        lines = path.read_text(encoding="utf-8-sig").splitlines()
    except (OSError, UnicodeDecodeError) as e:
        errors.append(f"ファイルを読めません: {e}")
        return finish()
    if not lines:
        errors.append("空のファイルです")
        return finish()

    # --- ヘッダ ---
    header = [c.strip() for c in lines[0].strip().split(",")]
    if header[0] != "t":
        errors.append(f"1 列目は時刻の列 't' にしてください (今は '{header[0]}')")
    names: list[str] = []
    for name in header[1:]:
        if name not in JOINTS:
            errors.append(f"知らない列名です: '{name}'")
        elif name in names:
            errors.append(f"列名が重複しています: {name}")
        elif not dof29 and not JOINTS[name][3]:
            errors.append(f"23 自由度機にない関節です: {name} (29 自由度機なら --dof29)")
        else:
            names.append(name)
    if errors:
        return finish()
    for name, (_, _, _, in23) in JOINTS.items():
        if (dof29 or in23) and name not in names:
            errors.append(f"列が足りません: {name}")
    if errors:
        return finish()

    # --- データ行 ---
    rows: list[list[float]] = []
    for line_no, line in enumerate(lines[1:], start=2):
        if not line.strip():
            continue
        cells = [c.strip() for c in line.strip().split(",")]
        if len(cells) != len(names) + 1:
            errors.append(f"{line_no} 行目: 列の数が {len(cells)} 個です (ヘッダは {len(names) + 1} 個)")
            continue
        try:
            values = [float(c) for c in cells]
        except ValueError:
            values = [math.nan]
        if not all(math.isfinite(v) for v in values):
            errors.append(f"{line_no} 行目: 数値として読めない値があります")
            continue
        expected = len(rows) * DT
        if abs(values[0] - expected) > DT_TOL:
            errors.append(f"{line_no} 行目: 時刻が {values[0]:.4f} です (0 から {DT:.2f} 秒刻みなら {expected:.4f})")
        rows.append(values[1:])
    if len(rows) < 2:
        errors.append("データが 2 行以上必要です")
    if errors:
        return finish()

    # --- 角度の範囲と速さ ---
    print(f"行数 {len(rows)}  長さ {(len(rows) - 1) * DT:.2f} 秒  関節 {len(names)} 個")
    print(f"  {'関節':<22} {'番号':>5} {'最小':>9} {'最大':>9} {'最大速さ':>9} {'その時刻':>8}")
    for c, name in enumerate(names):
        motor, lo, hi, _ = JOINTS[name]
        lo, hi = lo + LIMIT_MARGIN, hi - LIMIT_MARGIN
        col = [r[c] for r in rows]
        out = [i for i, q in enumerate(col) if q < lo or q > hi]
        if out:
            errors.append(f"{name}: t={out[0] * DT:.2f} で {col[out[0]]:+.4f} rad。範囲 {lo:+.3f} … {hi:+.3f} の外です")
        if len(out) > 1:
            errors.append(f"{name}: 範囲外の行が全部で {len(out)} 行あります")
        speeds = [abs(b - a) / DT for a, b in zip(col, col[1:])]
        v_max = max(speeds)
        i_max = speeds.index(v_max) + 1 if v_max > 0 else 0
        fast = [i + 1 for i, v in enumerate(speeds) if v > MAX_SPEED + SPEED_TOL]
        if fast:
            errors.append(f"{name}: t={fast[0] * DT:.2f} で {speeds[fast[0] - 1]:.2f} rad/s。上限 {MAX_SPEED:.1f} rad/s を超えています")
        if len(fast) > 1:
            errors.append(f"{name}: 速すぎる行が全部で {len(fast)} 行あります")
        if abs(col[0]) > REST_TOL:
            warnings.append(f"{name}: 最初の行が 0 ではありません ({col[0]:+.4f})")
        if abs(col[-1]) > REST_TOL:
            warnings.append(f"{name}: 最後の行が 0 ではありません ({col[-1]:+.4f})")
        print(f"  {name:<22} {motor:>5} {min(col):>+9.3f} {max(col):>+9.3f} {v_max:>9.2f} {i_max * DT:>8.2f}")
    return finish()


def main() -> int:
    ap = argparse.ArgumentParser(description="モーション CSV の検品")
    ap.add_argument("csv", nargs="+", type=Path)
    ap.add_argument("--dof29", action="store_true", help="29 自由度機 (手首ピッチ・ヨー、腰ロール・ピッチの列も受け付ける)")
    args = ap.parse_args()
    results = [check(p, args.dof29) for p in args.csv]
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
