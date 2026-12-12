# Confidence 기록 정보(Local 기준)를 기준으로 csv파일에서 히스토그램 plot과 비율 print하는 코드

import csv
import matplotlib.pyplot as plt

# ── 1. CSV 읽기 ───────────────────────────────────────────
csv_path = "confidence_hist_total_1753616587157301233.csv"  # ← 파일명/경로 수정
bins_low, bins_high, counts = [], [], []

with open(csv_path, newline="") as f:
    reader = csv.DictReader(f)
    for row in reader:
        bins_low.append(float(row["bin_low"]))
        bins_high.append(float(row["bin_high"]))
        counts.append(int(row["count"]))

# ── 2. 퍼센티지 계산 ───────────────────────────────────────
total = sum(counts)
percentages = [c / total * 100.0 for c in counts]

# 터미널(콘솔) 출력
print("bin_low  bin_high   count   percentage(%)")
for low, high, c, pct in zip(bins_low, bins_high, counts, percentages):
    print(f"{low:>6.1f} – {high:<4.1f} : {c:>10}  ({pct:5.2f}%)")

# ── 3. 히스토그램 시각화 ──────────────────────────────────
plt.figure(figsize=(8, 4))
plt.bar(bins_low, percentages, width=0.1, align="edge", edgecolor="black")

plt.xlabel("confidence value")
plt.ylabel("percentage (%)")
plt.title("Total observed confidence histogram (0.1-bin)")
plt.grid(True, axis="y", alpha=0.3)

# 막대 위에 값 표시(선택)
for x, pct in zip(bins_low, percentages):
    plt.text(x + 0.05, pct + 0.5, f"{pct:.1f}%", ha="center", va="bottom", fontsize=8)

plt.tight_layout()
plt.show()

plt.savefig("histogram.png", dpi=300)