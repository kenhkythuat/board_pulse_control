# Luồng OTA qua ESP-NOW

```mermaid
sequenceDiagram
    participant K as Bàn phím
    participant P as Bo xung
    participant G as Raw GitHub
    K->>P: SET PULSE_OTA kèm token
    P-->>K: PENDING hoặc BUSY
    opt Yêu cầu được chấp nhận
        Note over P: Tạm dừng ESP-NOW, kết nối Wi-Fi đã lưu
        P->>G: HTTPS GET /OTA/version.json
        alt Có bản mới hợp lệ
            P->>G: HTTPS GET /OTA/file.bin
            Note over P: Kiểm tra image, ghi slot còn lại, lưu token
            Note over P: Reboot khi rảnh, tự kiểm tra và xác nhận bản mới
        else Không có bản mới hoặc lỗi
            Note over P: Ngắt Wi-Fi, khôi phục ESP-NOW
        end
        K->>P: GET PULSE_OTA sau khi liên lạc lại
        P-->>K: Trạng thái và token
    end
```

1. Bàn phím mở mục OTA qua `T5456E` và xác thực bằng mật khẩu cấu hình.
2. Token liên kết yêu cầu với kết quả. `PENDING` chỉ xác nhận đã tiếp nhận,
   chưa xác nhận kết nối Wi-Fi, tải file hay ghi slot thành công.
3. Trong lúc bo xung dùng Wi-Fi, bàn phím có thể không liên lạc được
   qua ESP-NOW. Bàn phím tiếp tục hỏi trạng thái, tối đa khoảng 180 giây
   theo thời gian chờ của giao diện.
4. Bo xung chỉ chọn slot mới sau khi tải đủ dữ liệu và xác minh ảnh.
   Token và thông tin đích được lưu qua reboot. `done` chỉ xuất hiện
   sau khi firmware mới tự kiểm tra đạt và bàn phím đọc được kết quả.
5. Nếu không có phiên bản mới hơn, bo xung không ghi slot và không reboot.
   Sau khi khôi phục ESP-NOW, bàn phím hiển thị `no new`.
