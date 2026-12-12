# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

Nguyễn Tuấn Dũng · MSSV 2A202603608 · L3 · [Repo GitHub](https://github.com/dzungapr6th99/K5-L3-DAY26-NguyenTuanDung-2A202603608-VLMVLA-ROBOT)

Các thí nghiệm dùng mô phỏng 2D NumPy và tay Franka Panda trong MuJoCo. Mỗi cấu hình được so trên cùng 5 seed tuning cá nhân. Quy tắc chọn ưu tiên số lượt thành công, sau đó ít va chạm, rồi ít lần takeover. Cấu hình được chọn chạy trên 5 seed eval riêng. Số liệu và dự đoán gốc nằm trong [results.json](../../src/robot/results.json), từng lượt chạy nằm trong [các bảng CSV](../../src/robot/results/).

## 0. Dự đoán so với kết quả

| TN | Dự đoán đã ghi trước khi chạy | Kết quả đo và nhận định |
|---|---|---|
| A | Hạ ngưỡng tau sẽ tăng số lần takeover nhưng có thể giảm va chạm vì phát hiện các mẫu phân kỳ. | Đúng một phần. Trên tuning, hạ τ từ ∞ xuống 0,01 tăng takeover/lượt từ 0,4 lên 1,6. Cả hai vẫn va chạm 1/5. |
| B | Tăng biên guard sẽ tăng takeover và giảm va chạm do cảm biến đánh giá thấp bán kính. | Đúng khi tăng từ 0,025 lên 0,05 m trên tuning. Va chạm giảm từ 1/5 xuống 0/5, takeover/lượt tăng từ 0,4 lên 1,4. |
| C | Guard thân tay sẽ tránh cột tốt hơn guard điểm vì tính thêm phần thân quanh quỹ đạo. Khi khối dời, replan sẽ thành công nhiều hơn resume. | Đúng trên các seed đã đo. Trên tuning, guard thân giảm va chạm từ 1/5 xuống 0/5 so với guard điểm. Khi dời khối ở C2, replan nhấc thành công 5/5 lượt eval, resume 0/5. |
| E | Khi đích dời, replan sẽ tới đích nhiều hơn resume vì nhận lại vị trí đích, dù phải chờ hai bước. | Sai về tỷ lệ tới đích. Cả hai đạt 5/5 trên eval. Lợi ích đo được của replan nằm ở số bước và số lần cần expert. |

## 1. Độ bất định và biên guard (TN A, B)

Mỗi ô ghi số lượt tới đích trên 5, số lượt va chạm trên 5 và số chu kỳ takeover trung bình mỗi lượt. Hai phép quét dùng tỷ lệ tiêm lỗi 0,3.

| TN A · biên 0,025 m | ∞ (tắt) | τ = 0,05 | τ = 0,02 | τ = 0,01 |
|---|---|---|---|---|
| Tuning | 4/5 · 1/5 · 0,4 | 4/5 · 1/5 · 0,8 | 4/5 · 1/5 · 0,8 | 4/5 · 1/5 · 1,6 |

- τ được chọn là ∞. Trên 5 seed eval, tới đích 5/5, va chạm 0/5, takeover/lần 0,2 và khoảng hở nhỏ nhất tại các điểm đã đi qua là 0,0160 m.

| TN B · τ = ∞ | Biên 0 m | 0,025 m | 0,05 m | 0,08 m |
|---|---|---|---|---|
| Tuning | 4/5 · 1/5 · 0,4 | 4/5 · 1/5 · 0,4 | 5/5 · 0/5 · 1,4 | 5/5 · 0/5 · 1,6 |

- Biên được chọn là 0,05 m. Trên 5 seed eval, tới đích 5/5, va chạm 0/5, takeover/lần 1,0.

Ở A, cổng τ đo độ phân tán của năm quỹ đạo đề xuất. Với τ = 0,02 trên tuning, số chu kỳ chạy đề xuất lỗi giảm từ 0,4 xuống 0 mỗi lượt, dù vẫn có một va chạm. Các mẫu có thể cùng tin vào một bản đồ vật cản sai. Guard dùng tuổi quan sát, tốc độ, giới hạn bàn và khoảng cách từ cả đoạn chuyển động tới vật cản. Ở B, tăng biên lên 0,05 m giúp bù sai số bán kính. Tăng tiếp lên 0,08 m tốn thêm 0,2 takeover/lượt mà số lượt thành công đã đạt 5/5.

## 2. Tay Panda (TN C)

Mỗi cấu hình chạy trên cùng 5 seed tuning. Thành công ở C yêu cầu tay máy nhấc được khối.

| Thiết kế | Nhấc thành công | Va chạm | Takeover/lượt |
|---|---|---|---|
| `no_guard` | 0/5 | 2/5 | 0,0 |
| `point_guard` | 4/5 | 1/5 | 12,0 |
| `body_guard` | 5/5 | 0/5 | 12,6 |
| `body_guard_tau` | 5/5 | 0/5 | 12,8 |

Khi đường đi thấp hơn đỉnh cột, guard điểm từ chối đoạn có khoảng cách tới tâm cột ≤ bán kính cột ước lượng + 0,025 m. Guard thân cộng thêm 0,05 m cho bàn tay và ngón kẹp, đưa ngưỡng lên bán kính cột + 0,075 m. Một đoạn có thể đủ chỗ cho tâm kẹp đi qua trong khi ngón kẹp quệt cột.

Hai cấu hình guard thân cùng đạt 5/5 trên tuning. Quy tắc chọn giữ `body_guard` vì cần ít hơn 0,2 takeover/lượt. Trên eval, cấu hình này có **0/5 va chạm nhưng chỉ nhấc thành công 1/5**, với 12,2 takeover/lượt. Bốn lượt còn lại có trạng thái `dropped`. Kết quả cho thấy tránh được cột vẫn có thể kết thúc bằng lỗi gắp. Khoảng hở nhỏ nhất được ghi trên eval là 0,0926 m.

Ở C2, mô phỏng dời khối 4 cm khi tay tạm dừng (τ = 0,02). Trên 5 seed eval, replan quan sát lại khối và tính lại đường gắp, nhấc thành công 5/5 với 20,6 takeover/lượt. Resume tiếp tục kế hoạch theo vị trí cũ, nhấc thành công 0/5 với 16,0 takeover/lượt. Cả hai có 0/5 va chạm.

Thí nghiệm chạy trực tiếp trên Windows với MuJoCo 3.17.0. Trong môi trường Python của lab, nạp `msvcp140.dll` từ `System32` trước khi import MuJoCo đã khắc phục lỗi khởi tạo DLL.

## 3. Trao quyền và dữ liệu (TN E)

Eval dùng expert script, τ = 0,02, biên 0,05 m. Ở điều kiện dời đích, mô phỏng dời đích 0,15 m trong lần takeover đầu tiên. Số bước tính cả thời gian đứng yên chờ quan sát.

| handback | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt | Số bước | Đoạn takeover/lượt |
|---|---|---|---|---|---|---|---|
| replan | không | expert | 5/5 | 1,2 | 0,0 | 16,8 | 1,2 |
| replan | có | expert | 5/5 | 1,2 | 0,0 | 20,8 | 1,2 |
| resume | có | expert | 5/5 | 1,6 | 0,2 | 33,6 | 1,2 |

Với replan, dời đích làm tăng trung bình 4 bước so với đối chứng. Mỗi lần trả quyền, replan chờ 2 bước (40 ms mô phỏng) để đọc đích mới. Resume tiếp tục hướng tới vị trí cũ, còn expert hướng tới đích thật khi can thiệp. Khi đích dời, resume cần thêm 12,8 bước và 0,4 chu kỳ takeover mỗi lượt so với replan. Phần tăng nằm ở trigger guard (1,2 so với 0,8), còn trigger bất định đều là 0,4.

Mỗi bước lưu nhãn quyền điều khiển. Khi xuất dữ liệu kiểu LeRobot, dùng khoảng chỉ số `[start, end)` để ghép ảnh, trạng thái và hành động với cùng đoạn can thiệp, giữ cả nguyên nhân kích hoạt tại bước đầu. Hai chu kỳ expert liên tiếp có thể thuộc cùng một đoạn. Điều này giải thích vì sao resume có 1,6 chu kỳ takeover nhưng chỉ 1,2 đoạn mỗi lượt. Chỉ học từ các đoạn can thiệp sẽ làm tập huấn luyện thiên về trạng thái khó, thiếu ví dụ chuyển động bình thường.

## 4. Giới hạn

1. Policy 2D được tiêm lỗi theo kịch bản. Tần suất và tương quan giữa năm mẫu quyết định lợi ích của τ, nên giá trị đã chọn chỉ áp dụng cho phép quét này.
2. Detector của Panda tách cột theo màu trong ảnh RGB-D. Sai số tâm và bán kính làm thay đổi khoảng hở mà guard ước tính, nhất là ở quỹ đạo sát cột.
3. Expert là bộ lập kế hoạch theo script, có quyền truy cập trạng thái thật trong 2D. Số lần và thời gian cứu lỗi trong bảng E phụ thuộc khả năng này.
4. Độ trễ trả quyền được mô hình bằng hai bước cố định. Dao động thời gian chụp ảnh, suy luận và phản ứng của người thật có thể làm thay đổi chênh lệch số bước giữa hai chế độ.

## Ghi nhận hỗ trợ

Codex hỗ trợ viết 10 TODO, soạn và ghi bốn dự đoán trước khi chạy, chạy các thí nghiệm, đọc kết quả và viết bản báo cáo để học viên rà soát. Đề bài, mô phỏng, test và bộ kiểm lấy từ repo Day 26.
