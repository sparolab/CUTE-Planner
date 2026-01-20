# ──────────────────────────────
# ① OpenCV(cv2) 사용 예시
# ──────────────────────────────
import cv2
import numpy as np

fname = "GBP_moon2_5.exr"
img = cv2.imread(fname, cv2.IMREAD_UNCHANGED)
if img is None:
    raise FileNotFoundError(f"{fname} 불러오기 실패!")

print("dtype:", img.dtype, "shape:", img.shape)
print("min =", np.min(img), "max =", np.max(img), "mean =", np.mean(img))

np.savetxt(
    "GBP_moon2_5_confidence_pixels_2d.csv",   # 행: Y, 열: X
    img,                          # (H, W) 그대로
    delimiter=",",
    fmt="%.10f"                   # 정밀도 ↑
)
print("CSV 저장 완료!")