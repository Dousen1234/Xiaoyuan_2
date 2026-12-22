#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""对比新旧前馈参数两次实跑的日志差异。

用法：
    python3 logs/compare_ff_effect.py <旧日志> <新日志>

判定口径（与 2026-12-08 的抖动分析一致）：
  · 跟踪误差 rms / 峰峰        —— 直接反映跟随精度
  · 3~6 Hz 频段能量            —— 上次 A2 的抖动主频段（3~3.5 Hz 占 54.8%）
  · 6~10 Hz 频段能量           —— 12-05 那次 9~13 Hz 高频振荡的频段（本次应保持在低位）
  · 力矩峰值                   —— 确认没有把力矩顶到钳位
"""
import sys
import csv

import numpy as np

R2D = 180.0 / np.pi
FS = 200.0          # 控制频率，日志一拍一行


def load(path):
    rows = list(csv.DictReader(open(path, encoding='utf-8')))
    out = {}
    for k in rows[0].keys():
        try:
            out[k] = np.array([float(r[k]) for r in rows])
        except (ValueError, TypeError):
            pass
    out['_n'] = len(rows)
    return out


def lowpass(x, fc, fs=FS):
    """一阶 IIR 低通（与控制器里 same 结构，方便对拍）"""
    a = 1.0 / (1.0 + 2.0 * np.pi * fc / fs)
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = y[i - 1] + a * (x[i] - y[i - 1])
    return y


def band(x, f_lo, f_hi):
    """粗略带通：两个一阶低通相减。幅值有衰减，只用来看相对变化。"""
    return lowpass(x, f_hi) - lowpass(x, f_lo)


def analyze(path, tag):
    d = load(path)
    res = {'tag': tag, 'n': d['_n'], 'file': path}
    for j in ('A2', 'A3'):
        qd = d[j + '_target_joint_pos_rad'] * R2D
        q = d[j + '_actual_joint_pos_rad'] * R2D
        e = qd - q
        tau = d[j + '_safe_motor_torque_nm']
        res[j] = dict(
            e_rms=float(np.sqrt((e ** 2).mean())),
            e_pp=float(e.max() - e.min()),
            e_max=float(np.abs(e).max()),
            b36=float(np.sqrt((band(e, 3.0, 6.0) ** 2).mean())),
            b610=float(np.sqrt((band(e, 6.0, 10.0) ** 2).mean())),
            tau_peak=float(np.abs(tau).max()),
        )
        # 按目标角 30~40° 的单列统计（上次抖得最凶的段）
        m = (qd >= 30) & (qd < 40)
        if m.sum() > 20:
            res[j]['seg30_40'] = dict(b36=float(np.sqrt((band(e, 3.0, 6.0)[m] ** 2).mean())),
                                      e_rms=float(np.sqrt((e[m] ** 2).mean())))
    return res


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    a = analyze(sys.argv[1], '旧 ff')
    b = analyze(sys.argv[2], '新 ff')

    print('=' * 74)
    print('%-22s %12s %12s %10s' % ('指标', '旧 ff', '新 ff', '变化'))
    print('=' * 74)
    for j in ('A2', 'A3'):
        print('\n【%s】' % j)
        for key, lbl, unit in (
            ('e_rms', '跟踪误差 rms', '°'),
            ('e_pp', '跟踪误差 峰峰', '°'),
            ('e_max', '跟踪误差 最大', '°'),
            ('b36', '3~6 Hz 分量 rms', '°'),
            ('b610', '6~10 Hz 分量 rms', '°'),
            ('tau_peak', '力矩峰值(电机端)', 'Nm'),
        ):
            va, vb = a[j][key], b[j][key]
            pct = (vb - va) / va * 100.0 if abs(va) > 1e-12 else float('nan')
            flag = ''
            if key in ('e_rms', 'e_pp', 'e_max', 'b36', 'b610'):
                flag = ' ✓改善' if pct < -5 else (' ✗变差' if pct > 5 else ' 持平')
            print('  %-20s %10.4f%-3s %10.4f%-3s %+7.1f%%%s'
                  % (lbl, va, unit, vb, unit, pct, flag))
        if 'seg30_40' in a[j] and 'seg30_40' in b[j]:
            va = a[j]['seg30_40']['b36']
            vb = b[j]['seg30_40']['b36']
            pct = (vb - va) / va * 100.0 if abs(va) > 1e-12 else float('nan')
            print('  %-18s %10.2f %10.2f  %+7.1f%%   ← 30~40° 段（单位 1e-3°，上次最抖）'
                  % ('└ 该段 3~6Hz rms', va * 1e3, vb * 1e3, pct))

    print('\n' + '=' * 74)
    print('说明：3~6 Hz 是上次定位到的抖动主频段；6~10 Hz 若明显上升，说明换了新的振荡模态。')
    print('      力矩峰值只需确认没有接近 13.5 Nm（电机端上限）。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
