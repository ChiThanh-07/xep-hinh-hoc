# SPEC — Xếp sơ đồ cắt vải (IT Hackathon 2026, vòng loại)

Nguồn: `02 - Đề thi IT Hackathon 2026.docx`, `03 - Thể lệ IT Hackathon.docx` (không đưa vào repo).

## 1. Bài toán (tóm tắt đề)

- Tấm vải L × W = 6000 × 1500 mm, gốc (0,0) góc dưới-trái, y hướng lên.
- Một "bộ" = nhiều loại mảnh, mỗi loại có `quantity`. Mảnh là đa giác đơn (có thể lõm, 3–256 đỉnh, CCW) hoặc hình tròn (`radius` nguyên ≥ 1).
- Xếp n bộ hoàn chỉnh giống nhau. WA = L·W − n·A_bộ → **tối đa n**. Hoà WA (< 0,01 mm²) thì **chạy nhanh hơn thắng**.
- Ràng buộc: xoay góc bất kỳ, **không lật**; nằm trọn trong [0,L]×[0,W] (chạm mép được); khoảng cách mọi cặp mảnh ≥ g = 1 mm (kể cả cùng bộ); không có bộ dở dang. Một vi phạm → cả lời giải n = 0.
- Checker: double, ε = 1e-6 mm; khớp phép xoay+dời bằng trung bình đỉnh + phép quay số phức; mỗi đỉnh lệch ≤ ε.
- Giới hạn: ≤ 30 loại, ≤ 40 mảnh/bộ, 2 phút/bộ test. Không mạng, không nhận diện bộ test.
- Dữ liệu huấn luyện (`data/raw/train/`): 1000 file `set_000000..999.json`, 6–16 loại, 8–40 mảnh/bộ, 52–75 đỉnh theo đề (README dataset ghi 4–96 → code phải chịu 3–256), mảnh nằm trong đường tròn đường kính ≤ 583 mm. **Bộ test chấm khác đường viền / khoảng giá trị** → không được overfit.

## 2. Mục tiêu & phi mục tiêu

Mục tiêu vòng loại:
1. Solver C++ luôn ra lời giải **hợp lệ** (validator nội bộ chặt hơn checker), n càng gần cận trên càng tốt, ≤ 100 s mặc định.
2. Bộ công cụ Python: checker tái hiện đúng đề, thống kê dataset, benchmark hàng loạt, vẽ SVG.
3. Thuyết minh Mẫu S1 có số liệu thật (mục B3).

Phi mục tiêu (vòng loại): giao diện web hoàn chỉnh, AI/ML học từ dữ liệu, tối ưu riêng cho từng file.

## 3. Stack

- Core: **C++17**, CMake, g++ (MinGW đi kèm CLion), `-O3 -march=native` tắt cho bản nộp (dùng `-O2`, an toàn khi chấm trên máy khác).
- Thư viện vendored trong `solver/third_party/`: **Clipper2** (Boost Software License, offset/boolean đa giác), **nlohmann/json** (MIT). Thuật toán xếp tự viết.
- Tooling: Python 3.11, `shapely`, `numpy` (đã có trên máy).
- Không dùng Rust/engine nesting có sẵn (tránh vi phạm "sản phẩm làm sẵn", giữ điểm sáng tạo).

## 4. Kiến trúc

```
solver/            C++ core, 1 binary: nest <input.json> <output.json> [--time S] [--seed K] [--threads T]
  src/geom/        điểm, đa giác, xoay, diện tích, offset an toàn, khoảng cách
  src/collide/     broad-phase (lưới/AABB) + narrow-phase (giao đa giác, tròn–đa giác)
  src/place/       xếp dựng (constructive), hàng đợi mảnh, tập góc xoay ứng viên
  src/opt/         tìm kiếm cục bộ để thêm bộ (overlap minimization)
  src/validate/    validator chặt, mô phỏng checker
  src/io/          đọc/ghi JSON, in ≥ 12 chữ số thập phân
tools/             Python: checker.py, stats.py, bench.py, viz.py
data/raw/          dataset gốc (gitignore)
docs/              SPEC, PLAN, ALGO (do task 3 viết), báo cáo số liệu, thuyết minh
```

## 5. Mô hình hình học (quyết định)

- **Khe cắt bằng offset**: phình mỗi mảnh ra δ = 0,5 mm + biên an toàn (≥ 1e-4 mm + sai số xấp xỉ cung). Nếu các bản phình **không chồng lấn** thì khoảng cách thật ≥ 1 mm. Bản phình phải là **tập bao ngoài** của offset thật (cung tròn xấp xỉ bằng đa giác ngoại tiếp, không nội tiếp).
- **Nằm trong vải** kiểm tra trên hình gốc (không phình), với biên an toàn 1e-6 vào trong.
- Hình tròn xử lý giải tích (tâm + bán kính), không xấp xỉ khi validate.
- Toạ độ đầu ra tính từ đỉnh gốc: Q = T + Rot(θ)·P bằng double, in ≥ 12 chữ số → luôn khớp bản cứng.
- **Bộ chỉ là nhãn**: mọi mảnh của n bộ được xếp chung như một bài toán bin packing cố định; gán `set_id` sau cùng.
- Validator nội bộ chạy cuối mỗi lần giải; nếu lỗi thì bỏ bộ vi phạm (giảm n) thay vì nộp lời giải sai.

## 6. Thuật toán (khung; chi tiết do task 3 chốt trong `docs/ALGO.md`)

1. Cận trên UB = ⌊L·W·ρ_max / A_bộ⌋ (ρ_max ≈ 0,9) và cận theo diện tích thuần.
2. **Xếp dựng**: sắp mảnh giảm dần theo diện tích, thử tập góc ứng viên (cạnh dài nhất song song trục, 0/90/180/270, bước nhỏ quanh đó), vị trí bottom-left trên lưới ứng viên/điểm NFP; xếp từng bộ cho tới khi không vừa → n₀.
3. **Cải thiện**: thử n₀+1 bằng tối thiểu hoá chồng lấn (guided local search: dời/xoay liên tục mảnh có chồng lấn, phạt cặp va chạm lặp lại) tới khi hết chồng lấn hoặc hết giờ; thành công thì lặp với n+1.
4. Dừng sớm khi n = UB (để thắng phần tiebreak thời gian).
5. Đa luồng: nhiều seed song song, giữ kết quả tốt nhất; có cờ `--threads 1` vì cách đo thời gian chưa công bố.

## 7. Luồng người dùng

- `nest set_000123.json out.json` → ghi `{"placements":[...]}` + in tóm tắt n, WA, thời gian ra stderr.
- `python tools/checker.py set.json out.json` → hợp lệ?, n, WA, tỉ lệ dùng vải, danh sách lỗi.
- `python tools/bench.py --sample 50` → bảng n vs UB, thời gian, tỉ lệ hợp lệ trên mẫu dataset.
- `python tools/viz.py set.json out.json -o out.svg` → SVG (lật trục y).

## 8. Định nghĩa "xong" cho vòng loại

- 100 % lời giải hợp lệ theo `tools/checker.py` trên toàn bộ 1000 file.
- Mỗi file ≤ 100 s (mặc định) trên máy dev, không bao giờ > 110 s.
- Báo cáo `docs/results.md`: phân bố n/UB, tỉ lệ dùng vải trung bình, thời gian.
- Thuyết minh S1 hoàn chỉnh phần kỹ thuật (B1–B6), nhóm tự điền thông tin cá nhân.

## 9. Tuân thủ thể lệ (bắt buộc)

- **Mã có sẵn trước chung kết** chỉ được dùng nếu **công khai trước 26/12/2026** và khai báo; phần này không tính điểm sáng tạo/kỹ thuật. → Đẩy repo public trước 26/12, chung kết tạo repo mới, kế thừa có khai báo.
- **Khai báo dùng công cụ AI** (Claude Code) trung thực: ghi nhật ký trong `docs/AI_USAGE.md`.
- Liệt kê giấy phép bên thứ ba trong `THIRD_PARTY.md`.
- Không nhận diện file test, không truy cập mạng lúc chạy.
