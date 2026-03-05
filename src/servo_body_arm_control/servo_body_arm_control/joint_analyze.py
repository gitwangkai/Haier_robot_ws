import json
import math

def load_logs(filename):
    entries = []
    with open(filename, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            entries.append(json.loads(line))
    return entries

def show_joint_gaps_and_changes(entries, threshold=1e-4):
    n = len(entries)
    if n < 2:
        print("数据太少，无法计算变化")
        return

    print(f"{'序号':<4} {'时间间隔(s)':<10} {'关节变化量(rad)'}")
    print("-" * 80)

    for i in range(1, n):
        prev = entries[i-1]
        curr = entries[i]

        t_prev = prev['timestamp']
        t_curr = curr['timestamp']
        dt = t_curr - t_prev

        j_prev = prev['joints_rad']
        j_curr = curr['joints_rad']

        diffs = []
        for idx, (p, c) in enumerate(zip(j_prev, j_curr)):
            d = c - p
            if abs(d) < threshold:
                diffs.append(f"J{idx}:—")
            else:
                diffs.append(f"J{idx}:{d:>7.4f}")

        diff_str = " | ".join(diffs)
        print(f"{i:<4} {dt:<10.3f} {diff_str}")

if __name__ == '__main__':
    entries = load_logs("joint_angle_log.json")
    show_joint_gaps_and_changes(entries)