# PLAN — vòng loại IT Hackathon 2026

Mốc: hạn đăng ký + nộp **20/12/2026 23:59**; vòng loại chấm 21/12; repo public trước **26/12**; chung kết 26–27/12.
Trạng thái: `[ ]` chưa làm, `[~]` đang làm, `[x]` đã nghiệm thu. Tier theo savvy-flow.

| # | Task | Tier | Chờ |
|---|------|------|-----|
| 1 | Scaffold | Light | — |
| 2 | Checker Python + thống kê dataset | Careful | 1 |
| 3 | Nghiên cứu & chốt thuật toán (`docs/ALGO.md`) | Heavy | 1 |
| 4 | Lõi hình học + validator C++ | Careful | 2, 3 |
| 5 | Xếp dựng + CLI | Medium | 4 |
| 6 | Benchmark hàng loạt + SVG | Medium | 2 (chạy song song task 4) |
| 7 | Tối ưu: thêm bộ bằng local search | Heavy (→ Fable nếu kẹt) | 6 |
| 8 | Chạy toàn bộ 1000 file, `docs/results.md` | Light | 7 |
| 9 | Nháp thuyết minh Mẫu S1 | Medium | 3, 8 |

Song song: 2 ∥ 3 sau task 1. Còn lại tuần tự.

## 1. Scaffold — Light — [x]
Tạo cây thư mục theo SPEC §4. CMake C++17 build ra `build/nest.exe` bằng g++/cmake đi kèm CLion (`C:/Program Files/JetBrains/CLion 2026.2.4.1/bin/mingw/bin`, `.../bin/cmake/win/x64/bin`); script `scripts/build.ps1`. Vendor Clipper2 (C++) và nlohmann/json single-header vào `solver/third_party/` kèm file LICENSE. `nest` tạm thời đọc input, ghi `{"placements":[]}` (hợp lệ, n=0). `tools/requirements.txt`. Clone dataset vào `data/raw/` (**chỉ khi người dùng đã cho phép**). `THIRD_PARTY.md`, `docs/AI_USAGE.md` (khung). Cập nhật `filemap.md`.
Kiểm: `scripts/build.ps1` chạy sạch; `build/nest.exe data/raw/.../set_000000.json out/x.json` ra JSON rỗng hợp lệ.

## 2. Checker Python + thống kê — Careful — [x]
`tools/checker.py` tái hiện đúng SPEC §1 và đề: khớp xoay+dời (trung bình đỉnh + quay số phức), ε = 1e-6, nằm trong vải, khoảng cách mọi cặp ≥ 1−ε (đa giác–đa giác chính xác theo đoạn thẳng, tròn–đa giác, tròn–tròn, có trường hợp lồng nhau), đủ bộ/đủ đỉnh, trả JSON {valid, n, WA, utilization, errors}. Test bằng 2 ví dụ trong đề + các ca lỗi tự dựng (lật, sai thứ tự đỉnh, khe 0,999, bộ thiếu mảnh, mảnh lồng trong hõm). `tools/stats.py`: A_bộ, cận trên theo diện tích, phân bố số đỉnh/kích thước → `docs/data-report.md`.
Kiểm: `python -m pytest tools/tests` xanh; data-report có số liệu đủ 1000 file.

## 3. Nghiên cứu & chốt thuật toán — Heavy — [x]
Khảo sát nesting 2D xoay tự do (BLF, NFP/orbital, Minkowski, GLS overlap-minimization kiểu sparrow/jagua-rs, cách xếp theo cặp 0°/180°) và đối chiếu với đặc thù dữ liệu (rập quần, 52–75 đỉnh, tấm dài 6000). Prototype nhanh bằng Python/shapely trên vài file để đo: tỉ lệ dùng vải đạt được với tập góc khác nhau, chi phí kiểm tra va chạm. Viết `docs/ALGO.md`: thuật toán chọn, cấu trúc dữ liệu, tập góc, ngân sách thời gian, rủi ro, và brief chính xác cho task 4/5/7. Ghi tài liệu tham khảo (dùng cho S1 mục B1, B4).
Kiểm: orchestrator duyệt ALGO.md; có bảng số đo prototype.

## 4. Lõi hình học + validator C++ — Careful — [x]
Theo `docs/ALGO.md`. Đa giác/tròn, xoay, offset an toàn (SPEC §5), broad-phase + narrow-phase, khoảng cách chính xác, validator chặt hơn checker. Unit test C++ (doctest hoặc tự viết, không thêm dependency lớn).
Kiểm: test xanh; validator C++ và `tools/checker.py` cho cùng kết quả trên ≥ 200 bố cục ngẫu nhiên (có ca sát 1 mm).

## 5. Xếp dựng + CLI — Careful — [x] (20 file: n/ub_gap 0,790; 30 file khác: 0,801; 100 % hợp lệ, ≤ 4 s)
Thuật toán xếp dựng theo ALGO.md, CLI theo SPEC §7, gán set_id, in ≥ 12 chữ số, validator chạy cuối.
Kiểm: 20 file mẫu đều hợp lệ theo checker Python, mỗi file < 10 s.

## 6. Benchmark + SVG — Medium — [x]
`tools/bench.py` (chạy song song, gọi checker, bảng n/UB/thời gian/hợp lệ, CSV vào `runs/`), `tools/viz.py` (SVG, lật trục y, tô màu theo bộ).
Kiểm: bench trên 50 file in bảng; viz mở được trong trình duyệt.

## 7. Tối ưu thêm bộ — Heavy — [x] (100 file: n trung bình 17,51 → 18,06, 51 file thêm bộ, 0 file mất, n/ub_gap 0,802 → 0,830, 100 % hợp lệ, ≤ 58,2 s; --stall mặc định tắt)
Tối thiểu hoá chồng lấn để thử n+1 (ALGO.md), đa seed/đa luồng, dừng sớm khi đạt UB, giới hạn thời gian cứng.
Kiểm: bench 100 file: n trung bình tăng so với task 5, 100 % hợp lệ, không file nào > 60 s.

## 8. Chạy toàn bộ — Light — [x] (1000/1000 hợp lệ, n 18,37, n/ub_gap 0,826, tối đa 57,7 s; pha 2 thêm bộ ở 468 file, 0 mất)
Bench 1000 file, viết `docs/results.md` (bảng, biểu đồ phân bố, vài SVG minh hoạ).

## 9. Nháp thuyết minh S1 — Medium — [x] (nháp B1–B6; nhóm điền phần A và chỗ [...])
`docs/proposal/S1.md` tiếng Việt theo đúng các mục B1–B6 của Mẫu S1, dùng ALGO.md và results.md; để trống thông tin cá nhân. Nhóm tự chuyển sang file Word và điền.

## Việc của nhóm (không giao worker)
- Điền thông tin thành viên (3–5 người) vào Mẫu S1, nộp trước 20/12.
- Hỏi BTC: vòng loại nộp code hay chỉ đề cương; cách đo thời gian chạy; máy chấm mấy nhân.
- Đẩy repo public trước 26/12 và khai báo là mã có sẵn.
