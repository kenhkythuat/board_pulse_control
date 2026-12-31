# Xử lý lỗi OTA

Bàn phím hiển thị kết quả ở hàng 3. Xem log ở **cả hai bo** để phân biệt
lỗi kết nối, lỗi bản phát hành và timeout chờ phản hồi.

| Kết quả bo xung | Mã | Hàng 3 | Kiểm tra và xử lý |
|---|---:|---|---|
| `PENDING` | 1 | Trống | Lệnh được nhận. Hàng 2 vẫn hiện `Load..`; chờ kết quả cuối. |
| `DONE` | 2 | `done` | Bản mới đã boot và tự kiểm tra đạt; đối chiếu version trong log boot. |
| `NO_NEW` | 3 | `no new` | Version trên server bằng hoặc thấp hơn bản đang chạy; không tải, không reboot. |
| `WIFI_ERROR` | 4 | `error` | Kiểm tra Wi-Fi đã lưu, vùng phủ sóng, DHCP và log `Pulse OTA Wi-Fi`. |
| `MANIFEST_ERROR` | 5 | `error` | Kiểm tra HTTPS, HTTP 200, JSON, version số, URL chính xác và size hợp lệ. |
| `IMAGE_ERROR` | 6 | `error` | Kiểm tra Raw binary, đúng chip/project/version, size, slot và log `OTA image failed`. |
| `BUSY` | 7 | `error` | Đợi hết phiên xung, hết xung chờ phát hoặc hết tác vụ cấu hình rồi thử lại. |
| `BOOT_ERROR` | 8 | `error` | Kiểm tra log tự kiểm tra, trạng thái bootloader và khởi tạo ESP-NOW. |
| `ROLLBACK` | 9 | `error` | Bản đích không được xác nhận; kiểm tra log boot và slot thực tế trước khi phát hành lại. |
| Timeout phía bàn phím | Không có | `error` | Kiểm tra ghép ESP-NOW và log bo xung. Timeout không chứng minh bo đã từ chối hoặc đã hủy OTA. |

## Kiểm tra nhanh

- **HTTP 404:** kiểm tra repo/nhánh, chữ hoa trong `OTA/`, quyền truy cập
  không đăng nhập và xem đã push cả hai file chưa. Không sửa URL trong
  manifest sang một nơi khác nếu chưa đổi URL cố định trong firmware.
- **Manifest mới nhưng binary cũ:** build lại, chạy `prepare_ota.py` rồi
  phát hành cả hai file cùng commit. Chờ hai URL Raw trả đúng nội dung
  trước khi nhấn OTA.
- **`Certificate validated` + `Current=1.0.0 remote=1.0.0` + `result=3`:**
  đó là kiểm tra phiên bản thành công, không phải cập nhật. Log Wi-Fi
  chuyển `run -> init` sau đó là bo ngắt STA để trở về ESP-NOW.
- **Mất liên lạc khi tải:** đọc log bo xung trước khi gửi lệnh khác.
  Bàn phím báo `error` nếu hết thời gian chờ; kết quả sau reboot có
  thể đến muộn hơn giới hạn hiển thị của bàn phím.
