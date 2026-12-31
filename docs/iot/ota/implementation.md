# Phát hành firmware OTA

Tài liệu dành cho bo xung `board_pulse_control` chạy ESP32-C3, flash 4 MB,
nhánh phát hành `port/esp32c3` của repo `kenhkythuat/board_pulse_control`.
Lệnh cập nhật đến từ bàn phím `KEYBOARD_PHUONG_NAM` qua ESP-NOW, không qua MQTT.
Xem [luồng thiết bị](flow.md) và [xử lý lỗi](exceptions.md).

## 1. Chuẩn bị bo thử

- Bo xung phải đang chạy firmware đã có chức năng OTA. Lần đầu, nạp đầy đủ
  qua serial bằng `idf.py -B build -p COMx flash` để nạp cả bootloader có
  rollback, bảng phân vùng và app. Thay `COMx` bằng cổng thực tế.
- Không dùng `erase-flash` nếu cần giữ NVS. Không tải bootloader hay file
  flash gộp lên đường dẫn OTA; OTA chỉ nhận app binary.
- Bàn phím phải hỗ trợ `T5456E` và đã ghép ESP-NOW với bo xung. Bo xung phải
  có Wi-Fi đã lưu với Internet. Chỉ thử khi hệ thống xung đang rảnh.
- Kiểm tra version thực tế trên bo qua log `Current=...`. Bản phát hành phải
  có version mới hơn bản đang chạy.

## 2. Tăng version và build

Trong terminal ESP-IDF 5.3.1, ở thư mục dự án bo xung, kiểm tra nhánh và thay đổi:

```powershell
git status --short --branch
```

Trong [CMakeLists.txt](../../../CMakeLists.txt), tăng `PROJECT_VER`.
Ví dụ bo đang chạy `1.0.0` thì phát hành `1.0.1`:

```cmake
set(PROJECT_VER "1.0.1")
```

Chỉ dùng version số có 2 đến 4 phần, không thêm tiền tố `v` hay hậu tố
`-beta`. Cấu hình build phải là `esp32c3`, flash 4 MB, dùng
[partitions_ota.csv](../../../partitions_ota.csv). Hai slot có kích thước
`0x1f0000` byte mỗi slot.

```powershell
idf.py -B build build
python tools/prepare_ota.py
```

[prepare_ota.py](../../../tools/prepare_ota.py) đọc `build/board_pulse_control.bin`,
kiểm tra chip, tên project, version nhúng và kích thước slot. Chỉ tiếp tục
khi script báo `Prepared OTA version ...`. Không sửa riêng version hay size
trong JSON để khớp với một file build cũ.

## 3. Kiểm tra, commit và push

```powershell
git diff -- CMakeLists.txt OTA/version.json
git status --short --branch
git add CMakeLists.txt OTA/version.json
git add -f OTA/file.bin
git diff --cached --stat
git commit -m "release: board pulse OTA 1.0.1"
git push origin port/esp32c3
```

Đưa các file nguồn dùng cho bản build vào **cùng commit phát hành**, sau khi
kiểm tra từng file. Nếu bản build phụ thuộc thay đổi ở component dùng chung
`espnow_link`, lưu thay đổi đó ở repo bàn phím và ghi lại revision tương ứng.
`OTA/file.bin` bị quy tắc ignore `*.bin` bỏ qua nếu chưa được theo dõi, nên
lần đầu cần `git add -f`. Đừng push chỉ manifest hoặc chỉ binary.

## 4. Kiểm tra file đã phát hành

- Manifest: <https://raw.githubusercontent.com/kenhkythuat/board_pulse_control/port/esp32c3/OTA/version.json>
- Firmware: <https://raw.githubusercontent.com/kenhkythuat/board_pulse_control/port/esp32c3/OTA/file.bin>

Cả hai phải tải được qua HTTPS mà không cần đăng nhập. Kiểm tra manifest
hiển thị đúng version mới và `firmware_url` khớp chính xác URL trên.
Khi cần, tải binary Raw để đối chiếu kích thước và SHA-256 với `OTA/file.bin`
cục bộ. Đây là kiểm tra phát hành thủ công; manifest hiện không có trường hash.

| Trường manifest | Kiểu | Quy tắc |
|---|---|---|
| `version` | Chuỗi | Bắt buộc, khớp version nhúng trong binary. |
| `firmware_url` | Chuỗi | Bắt buộc, khớp URL firmware cố định trong code. |
| `size` | Số nguyên | Bắt buộc, số byte chính xác, không vượt kích thước slot OTA. |

## 5. Xác nhận trên bo thử

Sau khi hai URL trả nội dung đúng, nhập `T5456E` trên bàn phím, nhập mật
khẩu cấu hình rồi nhấn `E`. Màn hình hiện `OTA` và `Load..`.
Kiểm tra log bo xung có `Current=1.0.0 remote=1.0.1`, sau đó có log
`Installed ...` và log boot với version mới. Hàng 3 hiện `done` khi
bàn phím nhận xác nhận sau reboot. Thử lại cùng version để kiểm tra `no new`.

Chỉ phát hành rộng sau khi thử trên bo mẫu. Nếu lỗi, giữ nguyên log của cả
hai bo và tra [bảng xử lý lỗi](exceptions.md).
