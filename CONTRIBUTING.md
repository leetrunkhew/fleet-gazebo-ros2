# Hướng dẫn đóng góp (Contributing Guide)

Tài liệu này quy định quy trình làm việc nhóm trên repository `fleet-gazebo-ros2`.

## 1. Môi trường chuẩn

- **Hệ điều hành:** Ubuntu 24.04 LTS
- **ROS 2:** Jazzy Jalisco
- **Mô phỏng:** Gazebo Harmonic

## 2. Quy trình GitHub Flow

Nhánh `main` được bảo vệ: **không push trực tiếp lên `main`**. Mọi thay đổi đều phải đi qua Pull Request (PR).

### Các bước làm việc hằng ngày

1. **Cập nhật `main` mới nhất:**
   ```bash
   git checkout main
   git pull origin main
   ```

2. **Tạo nhánh mới từ `main`:**
   ```bash
   git checkout -b feat/12-battery-fault
   ```

3. **Code và commit nhỏ gọn, rõ nghĩa:**
   ```bash
   git add <files>
   git commit -m "feat(fault): add battery drain scenario"
   ```

4. **Đẩy nhánh lên GitHub:**
   ```bash
   git push -u origin feat/12-battery-fault
   ```

5. **Mở Pull Request (PR) vào `main`:**
   - Điền đầy đủ mẫu PR và gắn link Issue (ví dụ `Closes #12`).
   - Chọn Reviewer là thành viên khác trong nhóm.
   - Sau khi được duyệt và giải quyết hết comment, chọn **Squash and merge** (nhánh cũ sẽ tự động xoá).

## 3. Quy ước đặt tên nhánh

Định dạng: `<type>/<mô-tả-kebab-case>` (khuyến khích kèm số Issue nếu có, ví dụ `feat/12-battery-fault`).

Các `<type>` hợp lệ:
- `feat/`: tính năng mới
- `fix/`: sửa lỗi
- `docs/`: cập nhật tài liệu
- `refactor/`: tái cấu trúc code (không đổi hành vi)
- `chore/`: cấu hình, dọn dẹp, bảo trì
- `test/`: bổ sung hoặc sửa test

## 4. Quy ước Commit (Conventional Commits)

Định dạng: `<type>(<scope>): <mô tả ngắn gọn>`

- `<type>`: `feat`, `fix`, `docs`, `refactor`, `chore`, `test`
- `<scope>` gợi ý: `gazebo`, `fleet`, `fault`, `mrta`, `benchmark`, `docs`

Ví dụ:
- `feat(mrta): add auction-based task allocator`
- `fix(gazebo): fix robot spawn namespace collision`
- `docs(readme): update ros2 jazzy launch commands`

## 5. Cập nhật nhánh khi `main` có thay đổi & xử lý conflict

Nếu nhánh của bạn làm kéo dài và `main` đã có commit mới:

```bash
git checkout <ten-nhanh-cua-ban>
git pull origin main
```

Nếu xảy ra conflict:
1. Mở các file bị đánh dấu conflict, chọn hoặc gộp lại code đúng.
2. Chạy build/test lại để chắc chắn không lỗi.
3. Commit lại kết quả merge và push lên nhánh của bạn.

## 6. Quy tắc Review PR

- Tác giả tự kiểm tra diff, đảm bảo không dính file tạm (`build/`, `install/`, `log/`, rosbag).
- Người review kiểm tra tính đúng đắn, khả năng đọc hiểu và cách test.
- Mọi comment review cần được giải quyết (resolve) trước khi merge.

## 7. Quản lý công việc với Issues & Project Board

- Mỗi task hoặc lỗi đều tạo thành **Issue** riêng, gắn label phù hợp và **Assign** rõ người phụ trách.
- Theo dõi tiến độ trên **GitHub Project** qua 4 cột:
  `Todo` → `In Progress` → `In Review` → `Done`

## 8. Lưu ý cho thành viên thao tác trên Windows

- Repo đã cấu hình `.gitattributes` ép xuống dòng `LF` cho Ubuntu. Không tắt thiết lập này.
- File script mới tạo trên Windows không có quyền thực thi trên Ubuntu. Khi cần cấp quyền chạy cho script, dùng lệnh:
  ```bash
  git update-index --chmod=+x <duong-dan-file>
  ```
- Tránh đổi tên file chỉ khác chữ hoa/thường (ví dụ `Robot.py` và `robot.py`) vì Windows không phân biệt hoa/thường trong tên file như Ubuntu.
