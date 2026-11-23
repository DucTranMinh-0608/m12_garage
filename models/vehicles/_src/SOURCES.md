# Nguồn mesh xe (đầu vào của `scripts/vehicle_models.py`)

Chép từ Gazebo Fuel, chủ sở hữu `OpenRobotics`. Giấy phép đã kiểm ngày 2026-11-06 qua API công khai
`https://fuel.gazebosim.org/1.0/OpenRobotics/models/<tên>` (trường `license_name`): cả bốn model đều là
**Creative Commons Zero v1.0 Universal** (https://creativecommons.org/publicdomain/zero/1.0/), được phép chép, sửa, phát hành lại.

| Thư mục | Model Fuel | Phiên bản | Tác giả (model.config) | Giấy phép |
|---|---|---|---|---|
| `hatchback/` | Hatchback | 3 | Nate Koenig | CC0 1.0 |
| `prius/` | Prius Hybrid | 3 | Ian Chen | CC0 1.0 |
| `suv/` | SUV | 4 | Nate Koenig | CC0 1.0 |
| `pickup/` | Pickup | 4 | Nate Koenig | CC0 1.0 |

- Không có model VinFast trên Fuel. Xe `vf5..vf9` là mesh trên scale theo kích thước thật (xem `variants` trong `config/layout.yaml`).
- Chỉ chép `meshes/` và `materials/textures/`. Bản `Hatchback blue` trên Fuel không dùng: `.mtl` của nó trỏ `map_Kd` sang URL
  texture của model `Hatchback` gốc nên hiện xám; `vehicle_models.py` ghi lại đường dẫn texture tương đối và nhuộm màu bằng texture riêng của từng biến thể.
- Mọi file dưới `models/vehicles/<biến thể>/` do `make world` sinh từ thư mục này; không sửa tay.
