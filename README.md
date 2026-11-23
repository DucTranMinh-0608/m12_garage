# Hầm đỗ xe B2 — mô phỏng Gazebo Harmonic

Gói này chỉ chứa hầm đỗ xe (khung hầm, 28 xe, world) và môi trường Docker để mở hầm. Không cần ROS. Lần build image đầu tiên cần mạng (tải Ubuntu và Gazebo); sau đó chạy không cần mạng (mọi model nằm sẵn trong `models/`).

- Hầm 45,6 × 34,6 m, 38 ô (dãy A, B, C, D), làn robot sạc xe điện cạnh dãy B và C, trạm robot góc đông nam, lối vào tây bắc.
- Xe là mesh Gazebo Fuel giấy phép CC0, chỉnh tỉ lệ theo kích thước xe thật (`models/vehicles/_src/SOURCES.md`).
- Nguồn: repo `m12_slam_nav`, gói `src/parking_world`.

## 1. Yêu cầu máy

| Mục | Yêu cầu |
|---|---|
| Hệ điều hành | Linux (đã kiểm: Ubuntu 24.04, desktop GNOME/Wayland có XWayland) |
| Docker | Docker Engine + plugin Compose v2 (`docker compose version` chạy được; bản cũ `docker-compose` có gạch nối không dùng được) |
| GPU | Có `/dev/dri` (Intel/AMD, đã kiểm Intel UHD 770). Không có thì Gazebo vẫn chạy nhưng rất chậm (xem mục 7) |
| Đĩa | Khoảng 3 GB (image 2,6 GB + ảnh gốc Ubuntu) |
| Mạng | Chỉ cần khi build image lần đầu |

### Cài công cụ (Ubuntu 22.04/24.04, bỏ qua nếu đã có)

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-v2 x11-xserver-utils
sudo usermod -aG docker $USER      # để chạy docker không cần sudo
```

Đăng xuất rồi đăng nhập lại (hoặc khởi động lại máy) để quyền nhóm `docker` có hiệu lực. Kiểm:

```bash
docker run --rm hello-world        # in "Hello from Docker!"
docker compose version             # in "Docker Compose version v2..."
ls /dev/dri                        # có card0, renderD128
```

Máy khác Ubuntu: cài Docker Engine theo https://docs.docker.com/engine/install/ (đã gồm plugin Compose), cài gói chứa lệnh `xhost`.

## 2. Cấu trúc thư mục

```
m12_garage/
├── Dockerfile            # Ubuntu 24.04 + Gazebo Harmonic
├── docker-compose.yml    # service garage (GUI) và garage-headless (không GUI)
├── .env.example          # mẫu UID/GID và nhóm GPU của máy
├── save_world.sh         # lưu hầm đang mở vào worlds/parking.sdf
├── config/gui.config     # camera mở ra nhìn toàn hầm
├── models/               # parking_structure + 22 loại xe (vehicles/_src: mesh và texture gốc, các xe dùng chung)
└── worlds/parking.sdf    # world hầm: 1 khung hầm + 28 xe (thẻ <include>)
```

## 3. Chạy lần đầu

Chạy trên terminal của phiên desktop (không qua SSH), bằng tài khoản thường, không `sudo`:

```bash
# 0. Giải nén và vào thư mục
tar -xzf m12_garage.tar.gz
cd m12_garage

# 1. Ghi UID/GID và nhóm GPU của máy vào .env
printf "HOST_UID=%s\nHOST_GID=%s\nVIDEO_GID=%s\nRENDER_GID=%s\n" $(id -u) $(id -g) $(getent group video|cut -d: -f3) $(getent group render|cut -d: -f3) > .env

# 2. Cho container mở cửa sổ trên màn hình
xhost +SI:localuser:$(id -un)

# 3. Build image (lần đầu vài phút) và mở hầm
docker compose up -d --build
```

Lệnh `up -d` trả về ngay; khoảng 10–30 giây sau cửa sổ Gazebo hiện ra, nhìn toàn hầm từ trên cao. Sim mở ở trạng thái tạm dừng: bấm nút Play góc dưới trái để chạy.

Kiểm đã chạy đúng:

```bash
docker exec m12-garage gz model --list | grep -c car_                 # ra 28
docker exec m12-garage glxinfo -B | grep -i 'renderer string'         # tên GPU, không phải llvmpipe
docker compose logs garage | grep -c '\[Err\]'                        # ra 0
```

Xem log nếu cửa sổ không hiện: `docker compose logs -f garage`.

Sau khi khởi động lại máy, chạy lại bước 2 (`xhost`) trước khi mở hầm; bước 0, 1 và build không cần làm lại.

## 4. Thao tác thường dùng

| Việc | Lệnh |
|---|---|
| Mở hầm có giao diện | `docker compose up -d` |
| Đóng | `docker compose down` |
| Chạy không giao diện (máy chủ, kiểm thử) | `docker compose --profile headless up -d garage-headless` |
| Xem danh sách model đang chạy | `docker exec m12-garage gz model --list` |
| Xem tốc độ mô phỏng (RTF) | `docker exec m12-garage gz topic -e -t /stats -n 1` (bấm Play trước; khi tạm dừng không in dòng `real_time_factor`) |
| Vào shell trong container | `docker exec -it m12-garage bash` |

Với bản không giao diện, thay `m12-garage` bằng `m12-garage-headless`.

Điều khiển góc nhìn trong Gazebo: chuột trái kéo để dời, chuột giữa kéo để xoay, cuộn để phóng to/thu nhỏ.

## 5. Lưu hầm sau khi chỉnh trên giao diện

Gazebo cho phép dời xe, thêm hộp, thêm đèn trên giao diện. Muốn giữ lại thay đổi, khi Gazebo còn mở:

```bash
./save_world.sh                       # bản không giao diện: ./save_world.sh m12-garage-headless
```

Đạt khi in `đã lưu worlds/parking.sdf (N <include>), bản cũ: worlds/parking.sdf.<ngày-giờ>.bak`. N bằng 29 cộng số xe đã thêm, trừ số xe đã xoá. Lần mở sau dùng world đã lưu.

- Script giữ bản cũ ở `worlds/parking.sdf.<ngày-giờ>.bak`. Quay lại: `cp worlds/parking.sdf.<ngày-giờ>.bak worlds/parking.sdf`, rồi `docker compose down && docker compose up -d`.
- Nếu world xuất ra mất hết `<include>` (model bị bung), script báo `LỖI` và không ghi đè.
- Không dùng mục Save world trong menu của Gazebo: file đó ghi đường dẫn tuyệt đối trong container, mang sang máy khác không mở được.

Thêm xe bằng lệnh (ví dụ xe VinFast VF7 vào ô B03 đang trống, đầu xe hướng bắc):

```bash
docker exec m12-garage gz service -s /world/parking/create \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
  --req 'sdf: "<sdf version=\"1.9\"><include><uri>model://vehicles/vf7_silver</uri><name>car_B03</name><pose>18.95 20.425 0 0 0 1.5708</pose></include></sdf>"'
```

Loại xe: tên thư mục trong `models/vehicles/` (trừ `_src`).

## 6. Gỡ

```bash
docker compose down --rmi local     # xoá container và image m12-garage:harmonic
```

Sau đó xoá thư mục `m12_garage`.

## 7. Sự cố

- **`permission denied while trying to connect to the Docker daemon socket`:** tài khoản chưa vào nhóm `docker` hoặc chưa đăng nhập lại sau `usermod` (mục 1).
- **`docker: 'compose' is not a docker command`:** thiếu plugin Compose v2, cài `docker-compose-v2` (mục 1).
- **Build lỗi khi tải gói (`Could not resolve`, `Failed to fetch`):** máy không có mạng hoặc bị chặn `packages.osrfoundation.org`; build lại khi có mạng.
- **Cửa sổ không hiện, log có `could not connect to display` hoặc `Authorization required`:** chưa chạy `xhost` ở bước 2 (hoặc chạy qua SSH/`sudo`), hoặc biến `DISPLAY` của máy khác `:0` (kiểm `echo $DISPLAY`; terminal desktop đã có sẵn biến này nên compose tự dùng đúng).
- **`error gathering device information while adding custom device "/dev/dri"`:** máy không có GPU dùng được trong container. Xoá khối `devices` và `group_add` trong `docker-compose.yml`; Gazebo sẽ vẽ bằng CPU (llvmpipe), chậm.
- **Rất giật:** kiểm GPU trong container: `docker exec m12-garage glxinfo -B | grep -i renderer`. Ra `llvmpipe` là đang vẽ bằng CPU, thường do sai số nhóm `RENDER_GID`/`VIDEO_GID` trong `.env`.
- **Xe hoặc khung hầm không hiện, log có `Unable to find uri[model://...]`:** thư mục `models/` bị thiếu hoặc đổi tên.
- **Máy NVIDIA, Windows (WSL2), macOS:** chưa kiểm.
