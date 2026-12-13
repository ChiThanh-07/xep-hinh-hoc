# Kết quả Benchmark `xep-hinh-hoc` (`dpvinh` — C++17 `build/nest`, `<= 120s/set`)

> [!NOTE]
> Lượt chạy GitHub Actions **Run #1** (`runs/49057045496`, tổng thời gian `11m 24s` trên 20 máy `ubuntu-latest`) đã chạy với tham số **`limit = 20`** (20 test đầu: `set_000000.json` → `set_000019.json`, mỗi máy 1 test). Khi chạy đủ 1.000 test (để trống `limit`), file này có thể cập nhật lại trực tiếp từ artifact mới.

---

## 1. Cấu hình chạy thực nghiệm (Run #1)

- **Bộ giải:** `build/nest` (C++17: NFP Bottom-Left-Fill Portfolio + Strip-Shrink + Guided Local Search)
- **Tham số:** `--time 110 --seed 1 --threads 4`
- **Checker:** `tools/checker.py` (kiểm tra khe cắt $\ge 1\text{ mm}$, không lật gương, nằm trong $[0, L] \times [0, W]$)
- **Hạ tầng:** 20 máy ảo GitHub Actions `ubuntu-latest` (4 vCPU, 16 GB RAM/máy)
- **Dữ liệu CSV gốc:** [`benchmark_results_20/train_1000_benchmark.csv`](benchmark_results_20/train_1000_benchmark.csv)

---

## 2. Bảng Tổng hợp Kết quả (20 Test: `set_000000` → `set_000019`)

| Chỉ số | Kết quả `xep-hinh-hoc` (20 test) |
|---|---|
| **Tổng số test hoàn thành** | **`20 / 20`** |
| **Tỷ lệ hợp lệ (`tools/checker.py`)** | **`20 / 20` (`100,00%`)** |
| **Tỷ lệ đúng hạn (`<= 120s`)** | **`20 / 20` (`100,00%`)** |
| **Trung bình số bộ (`avg_n`)** | **`18,650` bộ/test** (tổng **`373`** bộ) |
| **Trung bình số bộ theo luật BTC (`valid & <=120s`)** | **`18,650` bộ/test** (tổng **`373`** bộ) |
| **Trung bình % che phủ (`avg_util_pct`)** | **`79,752%`** (thấp nhất `74,428%`, cao nhất `84,124%`) |
| **Trung bình thời gian chạy (`avg_elapsed_s`)** | **`117,53s`** (thấp nhất `117,51s`, **lớn nhất `117,55s`**) |
| **Trung bình diện tích vải thừa (`avg_wa`)** | **`1.822.373,73 mm²`** |

---

## 3. Chi tiết từng Test (`set_000000.json` → `set_000019.json`)

| # | Test | `n / U` | % che phủ | Diện tích thừa `WA` (mm²) | Thời gian (s) | Hợp lệ | `<= 120s` |
|---:|---|---:|---:|---:|---:|:---:|:---:|
| 1 | `set_000000.json` | `30 / 35` | `83,643%` | `1.472.142,27` | `117,53` | True | True |
| 2 | `set_000001.json` | `23 / 28` | `81,692%` | `1.647.707,60` | `117,55` | True | True |
| 3 | `set_000002.json` | `27 / 32` | `84,124%` | `1.428.867,72` | `117,51` | True | True |
| 4 | `set_000003.json` | `16 / 20` | `77,882%` | `1.990.579,57` | `117,55` | True | True |
| 5 | `set_000004.json` | `14 / 17` | `80,787%` | `1.729.152,47` | `117,55` | True | True |
| 6 | `set_000005.json` | `22 / 26` | `83,876%` | `1.451.148,93` | `117,52` | True | True |
| 7 | `set_000006.json` | `15 / 20` | `74,428%` | `2.301.474,97` | `117,51` | True | True |
| 8 | `set_000007.json` | `14 / 18` | `76,147%` | `2.146.779,95` | `117,53` | True | True |
| 9 | `set_000008.json` | `10 / 13` | `76,111%` | `2.150.036,75` | `117,53` | True | True |
| 10 | `set_000009.json` | `26 / 31` | `81,700%` | `1.647.022,74` | `117,51` | True | True |
| 11 | `set_000010.json` | `21 / 26` | `78,432%` | `1.941.158,31` | `117,53` | True | True |
| 12 | `set_000011.json` | `9 / 11` | `79,484%` | `1.846.404,96` | `117,52` | True | True |
| 13 | `set_000012.json` | `23 / 29` | `79,011%` | `1.889.035,70` | `117,52` | True | True |
| 14 | `set_000013.json` | `28 / 33` | `82,726%` | `1.554.687,89` | `117,53` | True | True |
| 15 | `set_000014.json` | `20 / 24` | `80,586%` | `1.747.274,01` | `117,55` | True | True |
| 16 | `set_000015.json` | `10 / 12` | `78,427%` | `1.941.588,52` | `117,54` | True | True |
| 17 | `set_000016.json` | `16 / 20` | `78,598%` | `1.926.178,42` | `117,52` | True | True |
| 18 | `set_000017.json` | `14 / 17` | `80,683%` | `1.738.526,11` | `117,54` | True | True |
| 19 | `set_000018.json` | `15 / 19` | `77,833%` | `1.995.018,75` | `117,53` | True | True |
| 20 | `set_000019.json` | `20 / 25` | `78,860%` | `1.902.689,58` | `117,54` | True | True |

---

## 4. Lưu ý khi chạy đủ 1.000 Test trên GitHub Actions
- Ở Run #1 (`--time 110`), thời gian thực tế mỗi bài là **`117,51s – 117,55s`** (chỉ còn biên `~2,45s` trước mốc `120s`).
- Để chạy **đủ 1.000 test** an toàn `<= 120s` và nằm gọn trong hạn mức **2.000 phút/tháng** của repo Private:
  - Mở `Actions → Benchmark 1000 Train Sets → Run workflow`
  - Đặt **`seconds = 100`** (thời gian thực tế khoảng `~107s/test`, tổng 1.000 test `~1.780 phút`)
  - **Để trống ô `limit`** để chạy trọn bộ 1.000 test (`50 test/máy × 20 máy`).
