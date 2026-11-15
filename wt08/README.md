# WT08 – ros2_control Concepts (RRBot, DiffBot)

Script cho tuần 8. Không sửa gì trong package `robot_description`; tuần này dùng hai demo chính thức
`ros2_control_demos` (nhánh `humble`, Example 1 RRBot và Example 2 DiffBot).

| File | Làm gì |
|---|---|
| `setup_ws.sh` | Cài/cập nhật `ros2_control`, clone `ros2_control_demos` (humble) vào `~/ws_wt08`, build 3 package cần dùng. Demos **không có gói apt cho Humble**, phải build từ source. |
| `common.sh` | Hàm dùng chung: dừng chờ Enter, ghi log không màu vào `~/wt08_logs/`, nhắc tên ảnh cần chụp. |
| `rrbot_cli.sh` | 11 bước R1–R11 trên RRBot: xem hardware/interface/controller, gửi lệnh, nạp JTC, thử xung đột, `switch_controllers`, đổi trạng thái lifecycle của phần cứng. |
| `diffbot_cli.sh` | 3 bước D1–D3 trên DiffBot: xem hệ thống, lái `/cmd_vel`, đổi sang `mock_components/GenericSystem`. |
| `plot_wt08.py` | Vẽ `wt08_rrbot_step.png`, `wt08_diffbot_vel.png` từ các file CSV trong `~/wt08_logs/`. |

```bash
bash wt08/setup_ws.sh                     # mot lan
# Terminal 1
source /opt/ros/humble/setup.bash && source ~/ws_wt08/install/setup.bash
mkdir -p ~/wt08_logs
ros2 launch ros2_control_demo_example_1 rrbot.launch.py 2>&1 | tee ~/wt08_logs/rrbot_launch.log
# Terminal 2
source /opt/ros/humble/setup.bash && source ~/ws_wt08/install/setup.bash
bash wt08/rrbot_cli.sh
# ... sau do DiffBot (xem dau file diffbot_cli.sh)
python3 wt08/plot_wt08.py ~/wt08_logs figures/
```
