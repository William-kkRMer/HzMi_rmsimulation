#!/usr/bin/env python3
"""time_audit.py —— 一次跑完/一个包，检查"时间戳 + 传感器"是否自洽。

回答：
  ① 点云 timebase/offset 与 IMU 时间是否同一时间轴（每帧窗口里 IMU 数 ≈ IMU 频率×帧长）
  ② TF 各条边的戳是否与传感器同一时间轴（有没有被加前瞻/滞后）、TF 树有没有多父
  ③ 包里有没有 /clock（决定 `ros2 bag play --clock` 能不能让 use_sim_time 节点工作）
  ④ 传感器保真度：点云强度、**静止时 IMU 的角速度**（应≈噪声而不是物理抖动）

用法：
  python3 tools/scripts/diag/time_audit.py .tmp_diag/run/<ts>/bag
  python3 tools/scripts/diag/time_audit.py .tmp_diag/run/<ts>        # 自动进 bag/
  python3 tools/scripts/diag/time_audit.py .tmp_diag/run/<ts>/bag/bag_0.db3
"""
import sys, os, glob, shutil, tempfile, collections
import numpy as np
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


def resolve(path):
    """bag 目录 / .db3 都能用。录制中的包没有 metadata.yaml，**先拷贝再读**。"""
    if os.path.isfile(path):
        return path, ''
    if os.path.isfile(os.path.join(path, 'metadata.yaml')):
        return path, ''
    for cand in (path, os.path.join(path, 'bag')):
        dbs = sorted(glob.glob(os.path.join(cand, '*.db3')), key=os.path.getmtime)
        if dbs:
            # ★ 2026-11-18：**绝不能直接读正在写的 db3**：实测会让 recorder 抛
            #   `SqliteException: database is locked` 并终止（包只剩半截、没有 metadata.yaml）。
            #   所以没有 metadata.yaml 时先拷到 /tmp 再读（读副本不影响写入）。
            copy_dir = tempfile.mkdtemp(prefix='zug_')
            dst = os.path.join(copy_dir, os.path.basename(dbs[-1]))
            shutil.copy2(dbs[-1], dst)
            return dst, '（没有 metadata.yaml ⇒ 包可能还在录/未收尾；已**拷贝**一份再读，避免锁库）'
    return path, '（目录里既没有 metadata.yaml 也没有 .db3）'


def main(path):
    path, note = resolve(path)
    if note:
        print(f'   {note}')
    r = SequentialReader()
    r.open(StorageOptions(uri=path, storage_id='sqlite3'), ConverterOptions('', ''))

    cloud, imu, odom = [], [], []
    tf = collections.defaultdict(list)
    tf_static = collections.defaultdict(int)
    has_clock = 0

    while r.has_next():
        t, d, rt = r.read_next()
        if t == '/livox/lidar':
            m = deserialize_message(d, CustomMsg)
            pts = m.points
            off = max([p.offset_time for p in pts]) if pts else 0
            near5 = near25 = 0
            for q in pts:
                rr = (q.x * q.x + q.y * q.y + q.z * q.z) ** 0.5
                near5 += rr < 0.5
                near25 += rr < 0.25
            inten = [q.reflectivity for q in pts] or [0]
            cloud.append((m.timebase * 1e-9, (m.timebase + off) * 1e-9, len(pts),
                          near5 / max(1, len(pts)), near25 / max(1, len(pts)),
                          float(np.mean(inten)), float(np.max(inten))))
        elif t == '/livox/imu':
            m = deserialize_message(d, Imu)
            imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
        elif t == '/localization/odometry':
            m = deserialize_message(d, Odometry)
            odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                         m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z))
        elif t == '/tf':
            m = deserialize_message(d, TFMessage)
            for tr in m.transforms:
                tf[f'{tr.header.frame_id}->{tr.child_frame_id}'].append(
                    tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9)
        elif t == '/tf_static':
            m = deserialize_message(d, TFMessage)
            for tr in m.transforms:
                tf_static[f'{tr.header.frame_id}->{tr.child_frame_id}'] += 1
        elif t == '/clock':
            has_clock += 1

    print(f'== {path}')
    print(f'   /clock 消息: {has_clock} {"（✓ 可用 --clock 回放）" if has_clock else "（✗ 回放时 use_sim_time 节点会拿不到时间）"}')

    if cloud:
        c = np.array(cloud)
        print(f'   点云 {len(c)} 帧 | timebase {c[0,0]:.3f} → {c[-1,0]:.3f} s | 每帧跨 {1000*np.median(c[:,1]-c[:,0]):.1f} ms | 点数中位 {int(np.median(c[:,2]))}')
        print(f'   自击比例: <0.5 m {100*np.median(c[:,3]):.1f}%  <0.25 m {100*np.median(c[:,4]):.1f}%'
              f'  （抬高雷达前实测 34.7% / 31.7%；越低越好，zlio minimum_range=0.5 m 会丢弃 <0.5 m 的点）')
        print(f'   强度 intensity: 帧均值中位 {np.median(c[:,5]):.1f} | 帧最大中位 {np.median(c[:,6]):.0f}'
              f'  （全 0 = 材质没设 laser_retro）')

    if imu:
        im = np.array(imu)
        a = im[:, 0]
        dt = np.diff(a)
        gn = np.linalg.norm(im[:, 1:4], axis=1)
        an = np.linalg.norm(im[:, 4:7], axis=1)
        print(f'   IMU  {len(a)} 个 | {a[0]:.3f} → {a[-1]:.3f} s | 间隔中位 {1000*np.median(dt):.1f} ms | 单调 {bool(np.all(dt > 0))}')
        print(f'   IMU |gyro| 中位 {np.median(gn):.3f} rad/s p95 {np.percentile(gn,95):.3f} | |acc| 中位 {np.median(an):.2f} max {an.max():.2f}')
        if odom:
            od = np.array(odom)
            still = (np.abs(od[:, 1]) < 0.02) & (np.abs(od[:, 2]) < 0.02) & (np.abs(od[:, 3]) < 0.02)
            if still.sum() > 20:
                ts = od[still, 0]
                sel = np.zeros(len(a), bool)
                for tt in ts:
                    sel |= np.abs(a - tt) < 0.01
                if sel.sum() > 10:
                    sg = gn[sel]
                    sa = an[sel]
                    print(f'   静止窗（odom≈0，{sel.sum()} 个 IMU）|gyro| 中位 {np.median(sg):.3f} rad/s'
                          f' p95 {np.percentile(sg,95):.3f} | |acc| 中位 {np.median(sa):.2f} p95 {np.percentile(sa,95):.2f}'
                          f'  ← 真机静止应 ≈0.002；大 = 物理接触抖动')
                else:
                    print('   （静止窗里没有 IMU 样本）')
            else:
                print('   （没有 odom 静止窗，跳过静止 IMU 检查）')

    if cloud and imu:
        a = np.array(imu)[:, 0]
        c = np.array(cloud)
        cnt = np.array([int(((a >= tb) & (a <= te + 0.02)).sum()) for tb, te, *_ in c])
        print(f'   每帧窗口内 IMU 数: 中位 {int(np.median(cnt))} 最小 {cnt.min()} 最大 {cnt.max()}'
              f'  （100 Hz ⇒ ≈10~12；200 Hz ⇒ ≈20~22）')

    if odom:
        o = np.array(odom)
        print(f'   odom {len(o)} 条 | {o[0,0]:.3f} → {o[-1,0]:.3f} s')

    if tf_static:
        print('   TF 静态 (/tf_static): ' + ', '.join(sorted(tf_static)))
    for k, v in sorted(tf.items(), key=lambda kv: -len(kv[1])):
        s = np.array(v)
        print(f'   TF {k:34s} n={len(v):6d} | 戳 {s[0]:8.3f} → {s[-1]:8.3f} s')
    all_edges = set(tf) | set(tf_static)
    parents = collections.defaultdict(set)
    for e in all_edges:
        p, c = e.split('->')
        parents[c].add(p)
    bad = {c: sorted(ps) for c, ps in parents.items() if len(ps) > 1}
    print(f'   多父 frame: {bad if bad else "无（✓ TF 树干净）"}')
    dup = sorted(set(tf) & set(tf_static))
    print(f'   同一条边同时在 /tf 和 /tf_static: {dup if dup else "无（✓）"}')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else '.')
