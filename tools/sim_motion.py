"""モーション CSV を MuJoCo の G1 モデルで再生する (実機に流す前の確認用)。Mac で動く。

g1_motion_player と同じ流し方をする:
  - CSV を同じ検査に通す (FAIL なら再生しない)
  - 50Hz ごとに目標角度を更新し、関節は kp 60 / kd 1.5 の PD 制御で追従させる
  - --speed で行の間を補間して遅くする
実機と違うところ:
  - 骨盤を空中に固定している (脚の歩行制御は再現しない。バランスは見られない)
  - 開始姿勢は CSV の 1 行目 (実機は内蔵制御の姿勢から 1 行目へ動く)
  - モデルは 29 自由度版。CSV にない関節は 0 で固定する

再生しながら次を調べて、最後に表示する:
  - 目標と実際の角度の差の最大 (実機の再生プログラムは 0.6 rad を超えると中断する)
  - 腕と胴・頭・脚・反対の腕のいちばん近い距離と、接触の有無

usage (モデルは先に make sim-model で取得する):
  make sim F=motions/a.csv                 # ビューアで再生 (繰り返す。ウィンドウを閉じると終了)
  make sim F=motions/a.csv S=0.5           # 半分の速さ
  make sim F=motions/a.csv A='--headless'  # 画面なしで調べるだけ
  make sim F=motions/a.csv A='--video out.mp4 --wav motions/a.wav'   # 動画に書き出す (音付き)
  A='--kinematic' を付けると、PD 制御を通さず CSV の角度をそのまま姿勢にする
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from check_motion_csv import DT, JOINTS, Motion, load, report

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_MODEL = ROOT / "third_party" / "mujoco_menagerie" / "unitree_g1" / "scene.xml"

KP, KD = 60.0, 1.5              # g1_motion_player と同じ
HOLD_KP, HOLD_KD = 300.0, 10.0  # CSV にない関節 (脚など) を止めておく強さ
MAX_TRACK_ERR = 0.6             # g1_motion_player が中断する差 [rad]
PRE_SEC, POST_SEC = 0.5, 0.5    # 再生の前後に 1 行目 / 最終行で止まる時間
NEAR_DIST = 0.02                # これより近い組を報告する [m]
CLOSER_THAN_REST = 0.005        # 開始姿勢よりこれ以上近づいたときだけ報告する [m]
DIST_MAX = 0.3                  # 距離を測る上限 [m]
FPS = 25
VIDEO_W, VIDEO_H = 960, 720


def mj_joint_name(csv_name: str) -> str:
    """CSV の列名 (left.shoulder_pitch) → モデルの関節名 (left_shoulder_pitch_joint)"""
    return csv_name.replace(".", "_") + "_joint"


def build_model(scene: Path) -> mujoco.MjModel:
    """シーンを読み、骨盤を空中に固定し、モデル付属の位置制御を外す。"""
    spec = mujoco.MjSpec.from_file(str(scene))
    free = [j for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_FREE]
    for element in free + list(spec.keys):  # キーフレームは自由関節込みの大きさなので一緒に消す
        spec.delete(element) if hasattr(spec, "delete") else element.delete()
    model = spec.compile()
    model.actuator_gainprm[:] = 0  # トルクはこのスクリプトが qfrc_applied で与える
    model.actuator_biasprm[:] = 0
    model.vis.global_.offwidth, model.vis.global_.offheight = VIDEO_W, VIDEO_H  # --video の描画サイズ
    return model


class Sim:
    """CSV を 1 回分再生するシミュレーション。tick() が 20ms 進める。"""

    def __init__(self, model: mujoco.MjModel, motion: Motion, speed: float, kinematic: bool, dq_ff: bool):
        self.model, self.motion, self.speed = model, motion, speed
        self.kinematic, self.dq_ff = kinematic, dq_ff
        self.data = mujoco.MjData(model)
        self.substeps = max(1, round(DT / model.opt.timestep))

        jid = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, mj_joint_name(n)) for n in motion.names]
        missing = [n for n, j in zip(motion.names, jid) if j < 0]
        if missing:
            raise SystemExit(f"モデルに関節がありません: {missing}")
        self.qadr = model.jnt_qposadr[jid]
        self.dadr = model.jnt_dofadr[jid]
        self.others = np.setdiff1d(np.arange(model.nv), self.dadr)  # 全関節がヒンジなので qpos と dof の添字は同じ

        # トルクの上限 (モデルのアクチュエータの forcerange)
        self.tau_max = np.full(model.nv, np.inf)
        for a in range(model.nu):
            if model.actuator_forcelimited[a]:
                self.tau_max[model.jnt_dofadr[model.actuator_trnid[a, 0]]] = model.actuator_forcerange[a, 1]

        # 距離を測る組: 腕のリンクの当たり形状 × (胴・骨盤・脚・反対の腕)。親子のリンクどうしは除く
        def side(body: int) -> str:
            name = model.body(body).name
            arm = any(k in name for k in ("shoulder", "elbow", "wrist", "hand"))
            return ("L" if name.startswith("left") else "R") if arm else ""

        geoms = [g for g in range(model.ngeom) if model.geom_contype[g] or model.geom_conaffinity[g]]
        self.pairs = []
        for a in geoms:
            ba = model.geom_bodyid[a]
            if not side(ba):
                continue
            for b in geoms:
                bb = model.geom_bodyid[b]
                if bb == 0 or side(bb) == side(ba) or (side(bb) and a > b):
                    continue
                if model.body_parentid[ba] == bb or model.body_parentid[bb] == ba:
                    continue
                self.pairs.append((a, b))
        self.arm_bodies = {b for b in range(model.nbody) if side(b)}
        self.reset()

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.k = 0
        self.q_des = np.array(self.motion.rows[0])
        self.dq_des = np.zeros(len(self.q_des))
        self.data.qpos[self.qadr] = self.q_des
        mujoco.mj_forward(self.model, self.data)
        self.max_err = np.zeros(len(self.q_des))
        self.t_max_err = np.zeros(len(self.q_des))
        self.min_dist: dict[tuple[str, str], tuple[float, float]] = {}  # (リンク, リンク) → (距離, CSV 上の時刻)
        self.rest_dist: dict[tuple[str, str], float] = {}                # 開始姿勢での距離
        self.contacts: dict[tuple[str, str], tuple[float, int]] = {}    # (リンク, リンク) → (最初の時刻, 回数)

    @property
    def total_ticks(self) -> int:
        return int(round((PRE_SEC + self.motion.duration / self.speed + POST_SEC) / DT))

    @property
    def done(self) -> bool:
        return self.k >= self.total_ticks

    def csv_time(self) -> float:
        """今の tick が指す CSV 上の時刻 (再生前は 0、再生後は最後の時刻)"""
        return min(max((self.k * DT - PRE_SEC) * self.speed, 0.0), self.motion.duration)

    def tick(self) -> None:
        t = self.csv_time()
        self.q_des = np.array(self.motion.sample(t))
        if self.dq_ff:
            self.dq_des = (np.array(self.motion.sample(t + DT * self.speed)) - self.q_des) / DT
        d = self.data
        if self.kinematic:
            d.qpos[:] = 0
            d.qpos[self.qadr] = self.q_des
            d.qvel[:] = 0
            d.time += DT
            mujoco.mj_forward(self.model, d)
        else:
            for _ in range(self.substeps):
                tau = np.zeros(self.model.nv)
                tau[self.dadr] = KP * (self.q_des - d.qpos[self.qadr]) + KD * (self.dq_des - d.qvel[self.dadr])
                tau[self.others] = -HOLD_KP * d.qpos[self.others] - HOLD_KD * d.qvel[self.others]
                d.qfrc_applied[:] = np.clip(tau, -self.tau_max, self.tau_max)
                mujoco.mj_step(self.model, d)
        self.k += 1
        self._measure(t)

    def _measure(self, t: float) -> None:
        m, d = self.model, self.data
        err = np.abs(self.q_des - d.qpos[self.qadr])
        worse = err > self.max_err
        self.max_err[worse], self.t_max_err[worse] = err[worse], t

        def name(g: int) -> str:
            return m.body(m.geom_bodyid[g]).name

        for a, b in self.pairs:
            dist = mujoco.mj_geomDistance(m, d, a, b, DIST_MAX, None)
            key = (name(a), name(b))
            if self.k == 1:
                self.rest_dist[key] = min(dist, self.rest_dist.get(key, dist))
            if key not in self.min_dist or dist < self.min_dist[key][0]:
                self.min_dist[key] = (dist, t)
        for c in d.contact[: d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if b1 in self.arm_bodies or b2 in self.arm_bodies:
                key = (m.body(b1).name, m.body(b2).name)
                first, n = self.contacts.get(key, (t, 0))
                self.contacts[key] = (first, n + 1)

    def print_report(self) -> bool:
        """調べた結果を表示する。気になる点が無ければ True。"""
        ok = True
        print(f"--- シミュレーション結果 (速さ {self.speed:.2f} 倍{'、PD 制御なし' if self.kinematic else ''}) ---")
        if not self.kinematic:
            print("目標と実際の角度の差の最大 [rad] (その CSV 上の時刻):")
            for n, e, t in zip(self.motion.names, self.max_err, self.t_max_err):
                flag = "  ← 実機の再生プログラムが中断する差を超えています" if e > MAX_TRACK_ERR else ""
                ok &= e <= MAX_TRACK_ERR
                print(f"  {n:<22} {e:.3f}  (t={t:.2f}){flag}")
        # 開始姿勢でも近い組 (上腕と胴など) があるので、開始姿勢よりはっきり近づいた組だけを挙げる
        closest = sorted(self.min_dist.items(), key=lambda kv: kv[1][0])
        near = [(k, v) for k, v in closest if v[0] < NEAR_DIST and v[0] < self.rest_dist[k] - CLOSER_THAN_REST]
        if near:
            ok = False
            print(f"{NEAR_DIST * 100:.0f} cm より近づいた組 (かっこ内は開始姿勢での距離):")
            for (a, b), (dist, t) in near:
                print(f"  {a} と {b}  {dist * 100:.1f} cm  (t={t:.2f}、開始姿勢 {self.rest_dist[(a, b)] * 100:.1f} cm)")
        elif closest:
            (a, b), (dist, t) = closest[0]
            print(f"{NEAR_DIST * 100:.0f} cm より近づいた組: なし  (いちばん近いのは {a} と {b} の {dist * 100:.1f} cm、"
                  f"開始姿勢でも {self.rest_dist[(a, b)] * 100:.1f} cm)")
        if self.contacts:
            ok = False
            print("接触した組:")
            for (a, b), (t, n) in sorted(self.contacts.items(), key=lambda kv: kv[1][0]):
                print(f"  {a} と {b}  最初 t={t:.2f}、{n * DT:.2f} 秒間")
        else:
            print("腕の接触: なし")
        print("距離と接触はモデルの当たり形状 (メッシュの凸包) で測っています。実機の外装とは少し違います。")
        print(f"RESULT: {'OK' if ok else 'WARN'}\n")
        return ok


def make_camera() -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.0, 0.0, 0.85)
    cam.distance, cam.azimuth, cam.elevation = 1.9, 160.0, -8.0  # 正面やや斜めから、上半身を大きめに
    return cam


def run_video(sim: Sim, out: Path, wav: Path | None) -> None:
    import imageio.v2 as imageio
    import imageio_ffmpeg

    renderer = mujoco.Renderer(sim.model, VIDEO_H, VIDEO_W)
    cam = make_camera()
    tmp = out.with_suffix(".silent.mp4") if wav else out
    every = max(1, round(1 / (FPS * DT)))
    with imageio.get_writer(tmp, fps=1 / (every * DT), macro_block_size=None) as writer:
        while not sim.done:
            if sim.k % every == 0:
                renderer.update_scene(sim.data, cam)
                writer.append_data(renderer.render())
            sim.tick()
    if wav:
        if sim.speed != 1.0:
            print("WARN  速さが 1.0 倍ではないので、音と動きは合いません")
        # CSV の t=0 は動画の PRE_SEC 秒目
        subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-i", str(tmp),
                        "-itsoffset", str(PRE_SEC), "-i", str(wav), "-c:v", "copy", "-c:a", "aac", "-shortest",
                        str(out)], check=True)
        tmp.unlink()
    print(f"動画: {out}")


def run_viewer(sim: Sim) -> None:
    import mujoco.viewer

    print("ビューアで繰り返し再生します。ウィンドウを閉じると終了します。")
    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        cam = make_camera()
        viewer.cam.lookat[:], viewer.cam.distance = cam.lookat, cam.distance
        viewer.cam.azimuth, viewer.cam.elevation = cam.azimuth, cam.elevation
        reported = False
        while viewer.is_running():
            start = time.monotonic()
            while viewer.is_running() and not sim.done:
                sim.tick()
                viewer.sync()
                time.sleep(max(0.0, start + sim.k * DT - time.monotonic()))
            if sim.done and not reported:
                sim.print_report()
                reported = True
            sim.reset()


def main() -> int:
    ap = argparse.ArgumentParser(description="モーション CSV を MuJoCo の G1 モデルで再生する")
    ap.add_argument("csv", type=Path)
    ap.add_argument("--speed", type=float, default=1.0, help="再生の速さの倍率 0.1〜1.0 (既定 1.0)")
    ap.add_argument("--dof29", action="store_true", help="29 自由度機の列も受け付ける")
    ap.add_argument("--kinematic", action="store_true", help="PD 制御を通さず、CSV の角度をそのまま姿勢にする")
    ap.add_argument("--dq-ff", action="store_true", help="目標の角速度も使う (g1_motion_player の --dq-ff と同じ)")
    ap.add_argument("--headless", action="store_true", help="画面を出さずに調べるだけ")
    ap.add_argument("--video", type=Path, help="動画 (mp4) に書き出す")
    ap.add_argument("--wav", type=Path, help="--video に付ける音 (CSV の t=0 が音の 0 秒)")
    ap.add_argument("--model", type=Path, default=DEFAULT_MODEL, help="MuJoCo のシーン XML")
    args = ap.parse_args()
    if not 0.1 <= args.speed <= 1.0:
        ap.error("--speed は 0.1 〜 1.0 で指定してください")
    if args.wav and not args.video:
        ap.error("--wav は --video と一緒に指定してください")

    motion = load(args.csv, args.dof29)
    if not report(motion):
        print("CSV に問題があるので再生しません。")
        return 1
    if not args.model.exists():
        print(f"モデルがありません: {args.model}\n先に make sim-model で取得してください。")
        return 2

    sim = Sim(build_model(args.model), motion, args.speed, args.kinematic, args.dq_ff)
    if args.video:
        run_video(sim, args.video, args.wav)
        sim.print_report()
    elif args.headless:
        while not sim.done:
            sim.tick()
        sim.print_report()
    else:
        run_viewer(sim)
    return 0


if __name__ == "__main__":
    sys.exit(main())
