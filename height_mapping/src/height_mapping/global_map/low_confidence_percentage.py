import numpy as np

# 500×500 CSV 불러오기
csv_path = "/workspace/docker_root/height_mapping/src/height_mapping/global_map/GBP_moon2_5_confidence_pixels_2d.csv"
data = np.loadtxt(csv_path, delimiter=",")

# 0이 아닌 값만 선택
nonzero = data[data != 0.0000000000]

# confidence ≤ 0.7 인 값의 비율(%) 계산
percentage = np.mean(nonzero <= 0.8) * 100

pixel_area = 0.2 * 0.2

# 0이 아닌 픽셀 수 * 픽셀 면적 = 총 탐사 면적
travel_map_size = len(nonzero) * pixel_area

print(f"Global confidence map 중 confidence ≤ 0.8 비율: {percentage:.4f}%")
print((f"Global traversability map size: {travel_map_size}"))