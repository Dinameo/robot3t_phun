<div align="center">

<img src="dobot_cr10a/Assets/Resources/Robot3TLogo.png" alt="Logo Robot 3T - Công ty Cổ phần Chế tạo máy 3C" width="240" />

# Hệ thống Thị giác 3D Zivid, Nhận diện AI & Digital Twin Sinh Quỹ đạo Phun Sơn Tự động cho Robot 6 Bậc Tự do Dobot CR10A (`Robot 3T`)

[![Unity 6000.4.5f1 URP](https://img.shields.io/badge/Unity-6000.4.5f1%20URP-111827?logo=unity)](dobot_cr10a/ProjectSettings/ProjectVersion.txt)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11%2B-1d4ed8?logo=python&logoColor=white)](requirements.txt)
[![YOLO11s Seg + Pose](https://img.shields.io/badge/AI-YOLO11s%20Seg%20%2B%20Pose-059669)](ai_src/step2_train_yolo/HUONG_DAN_KAGGLE_STEP2.md)
[![Zivid 3D Vision](https://img.shields.io/badge/3D%20Camera-Zivid%202%20M70-7c3aed)](HUONG_DAN_CAMERA.md)
[![Analytical 8-Branch IK](https://img.shields.io/badge/Kinematics-Analytical%208--Branch%20IK-d97706)](dobot_cr10a/Assets/src/DobotCR10AKinematics.cs)
[![Dobot & ROS 2 Export](https://img.shields.io/badge/Export-Dobot%20TCP%20%7C%20ROS%202%20YAML-dc2626)](dobot_cr10a/Assets/src/TrajectoryEvaluationEngine.cs)

**Giải pháp khép kín từ thu nhận đám mây điểm RGB-D có tổ chức, phân đoạn & định vị 12 mốc giải phẫu phôi mềm, vá vùng khuất 3D, sinh quỹ đạo bám pháp tuyến P1–P4, giải tích động học nghịch 8 nhánh đến khóa liên động an toàn và xuất chương trình thực thi cho cánh tay Dobot CR10A.**

[Tổng quan](#tong-quan) •
[Kiến trúc](#kien-truc) •
[Cơ sở Toán học & Động học](#co-so-toan-hoc) •
[Kết quả Thực nghiệm](#thuc-nghiem) •
[Cài đặt & Khởi chạy](#cai-dat-nhanh) •
[Giao diện Unity 8 Tab](#giao-dien-unity) •
[Cấu trúc & Tài liệu](#cau-truc-du-an)

</div>

---

<table>
  <tr>
    <td width="52%" align="center">
      <img src="docs/images/unity_3d_p1_zigzag.png" alt="Digital Twin Unity 6.4 góc 3/4: Cánh tay Dobot CR10A đang phun quỹ đạo P1 Zigzag trên mesh quần jean 3D kèm bảng Active Learning 12 mốc" />
      <br />
      <sub><b>Unity 6.4 Digital Twin Workbench (góc 3/4):</b> Cánh tay 6-DOF Dobot CR10A mô phỏng vệt phun trên mesh quần denim 3D từ camera Zivid kèm giao diện sửa 12 mốc Active Learning.</sub>
    </td>
    <td width="48%" align="center">
      <img src="ai_src/step3_3d_trajectory/outputs/pcl_live_20261121_125733_431495_step3_dashboard.jpg" alt="Dashboard 4 bước: Phân vùng an toàn từ 12 mốc AI, quỹ đạo P3/P4 và bản đồ mật độ sơn Gauss" />
      <br />
      <sub><b>Pipeline Thị giác 3D & Mô phỏng Phun Gauss:</b> Tách vùng phun an toàn từ 12 mốc giải phẫu, đối chiếu quỹ đạo P1/P3/P4 và dự báo độ phủ mật độ sơn 2D/3D.</sub>
    </td>
  </tr>
</table>

---

<a id="tong-quan"></a>

## 1. Tổng quan Bài toán & Điểm nhấn Kỹ thuật

### 1.1. Bài toán công nghiệp trên vật thể mềm biến dạng
Trong công đoạn phun hóa chất tạo hiệu ứng mài bạc (*whisker*, *hand-sand*, *PP spray*) cho ngành may mặc denim, phôi quần jean là **vật thể mềm biến dạng** (*deformable object*) không có mô hình CAD cứng cố định:
- Mỗi chu kỳ gá đặt lên bàn máy đều xuất hiện biến thiên về **kích cỡ (`S / M / L`)**, **vị trí tịnh tiến**, **góc xoay phẳng**, **độ mở hai ống quần** và **nếp nhăn 3D cục bộ** (cao độ biến thiên $5\text{--}45\text{ mm}$).
- Dạy điểm thủ công (*Teach Pendant*) cứng theo tọa độ bàn không thể thích ứng khi phôi xê dịch hoặc nhăn, dễ gây sai lệch khoảng cách súng phun $d$, lệch góc pháp tuyến bề mặt $\vec{n}$, loang màu hoặc tràn hóa chất ra mặt bàn gia công.

### 1.2. Nguyên tắc thiết kế cốt lõi & Vòng lặp Active Learning
Hệ thống tuân thủ chặt chẽ nguyên tắc an toàn công nghiệp:

> [!IMPORTANT]
> **Tách bạch hoàn toàn AI Nhận thức (*Perception*) khỏi Điều khiển Chuyển động (*Analytical Motion & Safety Interlock*):**
> - Hai mạng nơ-ron `YOLO11s-Seg` và `YOLO11s-Pose` **chỉ** đảm nhiệm bóc tách mặt nạ vùng vải và định vị 12 mốc giải phẫu trên ảnh 2D kết hợp đám mây điểm 3D Zivid, **tuyệt đối không** sinh trực tiếp xung hay góc khớp động cơ.
> - Toàn bộ quỹ đạo 6-DOF, tư thế súng bám pháp tuyến, động học nghịch 8 nhánh và kiểm tra va chạm 3D đều được tính bằng **thuật toán hình học giải tích tất định**, giám sát bởi **Khóa liên động an toàn (`Safety Interlock`)** trước khi cho phép xuất chương trình sang robot.

- **Vòng lặp Active Learning tại xưởng (`retrain_pose_feedback.py`):** Khi gặp mẫu vải lạ làm lệch mốc dự đoán, kỹ sư kéo chỉnh trực tiếp 12 mốc `M0..M11` ngay trên giao diện Unity (**Đánh lại mốc AI**). Khi gom đủ ngưỡng mặc định `10` mẫu sửa (hoặc kích hoạt cưỡng bức qua nút **Train lại**), máy chủ tự động sao lưu trọng số cũ vào `ai_src/step2_train_yolo/weights/backups/`, trộn dữ liệu mới với lịch sử (`history/`) cùng bộ đệm chống quên (*replay buffer* tối đa `30` mẫu, tách `20%` tập kiểm định), fine-tune `YOLO11s-Pose` trong `25` epoch, tráo nguyên tử tệp `.pt` và nạp nóng (*hot-reload*) lại mô hình. Kỹ sư có thể đối chiếu chỉ số kiểm định và chuyển đổi/khôi phục tức thì mọi bản sao lưu `.pt` qua **Web Dashboard (`:5000/dashboard`)**.

### 1.3. Phân định trung thực phạm vi kho mã nguồn
Để thuận tiện cho việc nghiệm thu và triển khai tiếp theo, phạm vi thực tế của kho mã này được phân định rõ như sau:
- **Có sẵn đầy đủ trong repo:** Ứng dụng mô phỏng & điều phối **Unity 6.4 C#** ([dobot_cr10a/](dobot_cr10a)), máy chủ & pipeline **Python AI / 3D Zivid** ([ai_src/](ai_src)) kèm cặp trọng số huấn luyện sẵn (`best_yolo11_seg.pt`, `best_yolo11_pose.pt`), giao diện quản trị **Web Dashboard** ([web_server/](web_server)), dữ liệu phôi mẫu `.ply` và báo cáo huấn luyện.
- **Không đi kèm trong repo:** Không chứa mã MATLAB hay C/C++; không kèm workspace ROS 2 (hệ thống xuất tệp quỹ đạo khớp `.yaml` chuẩn `FollowJointTrajectory` để nạp vào hệ ROS 2 / MoveIt 2 ngoài); không đính kèm thư viện hãng `dobot_api.py` (kịch bản Python xuất ra tự động chuyển sang chế độ mô phỏng an toàn `--dry-run` khi chưa cài `dobot_api.py`).
- **Trạng thái kiểm thử & dữ liệu thực nghiệm:** Repo hiện chưa có bộ *unit test* tự động (`pytest` / Unity NUnit) và chưa lưu sẵn tệp CSV xuất từ bảng 12 chỉ tiêu trong Unity hay biên bản đo độ dày màng sơn vật lý trên phôi thật. Các số liệu định lượng trong tài liệu này được trích xuất trực tiếp từ nhật ký huấn luyện `results.csv`, các tệp kết quả JSON trong `ai_src/step3_3d_trajectory/outputs/` và ảnh chụp thực nghiệm trên phần mềm.

---

<a id="kien-truc"></a>

## 2. Kiến trúc Hệ thống End-to-End

### 2.1. Sơ đồ luồng dữ liệu tổng thể

```mermaid
flowchart TD
    subgraph PY["1. Khối Thu nhận & Thị giác AI Python (ai_src + web_server)"]
        ZIV["Camera 3D Zivid 2 M70 / Tệp PLY RGB-D — Organized Cloud 1200 x 1944"]
        S1["Step 1: Auto-Labeling 3D — RANSAC mặt bàn + 3D GrabCut + 12 mốc bất biến xoay"]
        S2["Step 2: Suy luận kép YOLO11s — Seg mặt nạ + Pose 12 mốc (PyTorch / ONNX)"]
        SRV["Step 3: Máy chủ Cầu nối run_server.py — UDP 5005/5006 & HTTP/Dashboard 5000"]
        AL["Active Learning retrain_pose_feedback.py — Gom 10 mẫu sửa, Fine-tune 25 epochs, Hot-reload"]

        ZIV --> S1
        S1 --> S2
        ZIV --> SRV
        S2 --> SRV
        SRV <--> AL
    end

    subgraph UN["2. Khối Digital Twin Workbench Unity 6.4 C# (dobot_cr10a)"]
        CAL["CalibrationManager + PLYDirectLoader — Eye-to-Hand Horn 4x4 + Lưới cao độ 260 x 260"]
        HOLE["5 Thuật toán Vá vùng khuất & Dựng 3D Mesh — MLS, TPS, Laplace SOR, Bù góc, Đối xứng"]
        TRAJ["Dạy mẫu 2D & Sinh quỹ đạo 3D — P1 Zigzag, P2 Trục giữa, P3 Barycentric 32 tam giác, P4 ICP+CPD"]
        IK["DobotCR10AKinematics — FK + Closed-Form Analytical 8-Branch IK + Adaptive Tilt"]
        EVAL["TrajectoryEvaluationEngine & Safety Interlock — Mô phỏng phun Gauss + 12 chỉ tiêu + Khóa an toàn 3D"]

        CAL --> HOLE
        HOLE --> TRAJ
        TRAJ --> IK
        IK --> EVAL
    end

    subgraph OUT["3. Khối Đầu ra Thực thi & Tích hợp"]
        CSV["Tệp CSV Quỹ đạo 6-DOF — XYZ, RPY, J1..J6, Trạng thái van phun"]
        DOB["Kịch bản Dobot Python — TCP/IP 29999 & 30003: MovL / JointMovJ + DO (--dry-run)"]
        ROS["Tệp ROS 2 / MoveIt 2 YAML — JointTrajectory 6 khớp + time_from_start"]
        OBJ["Mô hình Bề mặt Phôi 3D (.OBJ) — Mesh đã vá lỗ phục vụ lưu trữ & kiểm định"]
    end

    SRV <-->|"JSON qua UDP 5005/5006 hoặc HTTP 5000"| CAL
    EVAL -->|"100% đạt khóa an toàn"| CSV
    EVAL -->|"100% đạt khóa an toàn"| DOB
    EVAL -->|"100% đạt khóa an toàn"| ROS
    HOLE --> OBJ
```

### 2.2. Phân định vai trò giữa Unity C# Workbench và Python AI Server

| Thành phần | Mô-đun chính | Vai trò & Đặc điểm kỹ thuật chuẩn xác trong mã nguồn |
| :--- | :--- | :--- |
| **Unity 6.4 Digital Twin (`dobot_cr10a/`)** | `DobotCR10AIKController.cs`<br/>`DobotCR10AKinematics.cs`<br/>`TrajectoryEvaluationEngine.cs`<br/>`PLYDirectLoader.cs`<br/>`CalibrationManager.cs` | **Nguồn sinh quỹ đạo & giải động học chuẩn xác nhất của hệ thống:** Cài đặt trọn vẹn cả **4 chiến lược `P1`, `P2`, `P3`, `P4`**, 5 thuật toán vá lỗ trên lưới cao độ $260 \times 260$, bộ giải **Analytical IK 8 nhánh** với chiều dài đầu phun mặc định `toolLength = 100.0 mm`, mô phỏng lắng đọng sơn Gauss 3D, ma trận quyết định 2 bước (12 chỉ tiêu), khóa liên động an toàn 3D toàn thân robot và trình xuất mã Dobot / ROS 2 / CSV / OBJ. |
| **Python AI & Zivid Bridge (`ai_src/` + `web_server/`)** | `run_server.py`<br/>`zivid_capture.py`<br/>`onnx_perception.py`<br/>`retrain_pose_feedback.py`<br/>`web_server/dashboard.py` | **Thu nhận phần cứng, nhận thức AI & quản trị mô hình:** Giao tiếp SDK camera Zivid 2 M70 (hoặc camera ảo `.zfc`), chạy suy luận kép `YOLO11s-Seg` + `YOLO11s-Pose` (PyTorch `.pt` hoặc ONNX FP32 $416 \times 640$), chiếu 2D $\rightarrow$ 3D kèm ước lượng pháp tuyến vi mô, phục vụ **Web Dashboard (`:5000/dashboard`)** để đổi nóng trọng số & xem log 500 dòng, và điều phối fine-tune Active Learning. |
| **Kịch bản Benchmark Python độc lập (Offline)** | `step3_3d_trajectory_generator.py`<br/>`unity_ai_server.py` | Phục vụ khảo sát và xuất biểu đồ kiểm thử nhanh phía Python với khoảng lùi danh nghĩa `standoff = 150.0 mm` cho 3 biến thể cơ sở (`P1` Zigzag, `P3` đường tâm giải phẫu *centerline feathering*, `P4` uốn mẫu TPS 2D). Khi vận hành thực tế cùng Digital Twin, toàn bộ việc lập quỹ đạo P1–P4 và giải IK 8 nhánh được thực hiện trực tiếp phía Unity C#. |

---

<a id="co-so-toan-hoc"></a>

## 3. Cơ sở Toán học, Động học Giải tích Dobot CR10A & Thuật toán Quỹ đạo 3D

### 3.1. Bảng Standard Denavit–Hartenberg (Standard D-H) & Giới hạn Cơ khí Dobot CR10A

Theo mã nguồn [DobotCR10AKinematics.cs](dobot_cr10a/Assets/src/DobotCR10AKinematics.cs) và [DobotCR10AIKController.cs](dobot_cr10a/Assets/src/DobotCR10AIKController.cs), cánh tay 6 bậc tự do Dobot CR10A được mô hình hóa theo quy ước **Standard Denavit–Hartenberg (Standard D-H)**. Phép biến đổi thuần nhất từ hệ trục khâu $i-1$ sang khâu $i$ là $A _ i = R _ z(\theta _ i)\thinspace T _ z(d _ i)\thinspace T _ x(a _ i)\thinspace R _ x(\alpha _ i)$:

$$
A _ i(\theta _ i, d _ i, a _ i, \alpha _ i) = \begin{bmatrix} \cos\theta _ i & -\sin\theta _ i \cos\alpha _ i & \sin\theta _ i \sin\alpha _ i & a _ i \cos\theta _ i \cr \sin\theta _ i & \cos\theta _ i \cos\alpha _ i & -\cos\theta _ i \sin\alpha _ i & a _ i \sin\theta _ i \cr 0 & \sin\alpha _ i & \cos\alpha _ i & d _ i \cr 0 & 0 & 0 & 1 \end{bmatrix}
$$

| Khâu $i$ | Góc khớp $\theta _ i$ | Lệch trục $d _ i$ (mm) | Chiều dài $a _ i$ (mm) | Góc xoắn $\alpha _ i$ | Giới hạn góc khớp cơ khí | Tốc độ khớp tối đa |
| :---: | :---: | ---: | ---: | ---: | :---: | ---: |
| **1** | $q _ 1$ | $176.5$ | $0.0$ | $+90^{\circ}$ | $[-360^{\circ},\thinspace +360^{\circ}]$ | $150^{\circ}/\text{s}$ |
| **2** | $q _ 2 + 90^{\circ}$ | $193.0$ | $607.0$ | $0^{\circ}$ | $[-360^{\circ},\thinspace +360^{\circ}]$ | $150^{\circ}/\text{s}$ |
| **3** | $q _ 3$ | $-127.0$ | $568.0$ | $0^{\circ}$ | $[-160^{\circ},\thinspace +160^{\circ}]$ | $180^{\circ}/\text{s}$ |
| **4** | $q _ 4 - 90^{\circ}$ | $125.0$ | $0.0$ | $-90^{\circ}$ | $[-360^{\circ},\thinspace +360^{\circ}]$ | $223^{\circ}/\text{s}$ |
| **5** | $q _ 5$ | $125.0$ | $0.0$ | $+90^{\circ}$ | $[-360^{\circ},\thinspace +360^{\circ}]$ | $223^{\circ}/\text{s}$ |
| **6** | $q _ 6$ | $111.0$ | $0.0$ | $0^{\circ}$ | $[-360^{\circ},\thinspace +360^{\circ}]$, mở cuộn $\pm 359^{\circ}$ | $223^{\circ}/\text{s}$ |

**Các hằng số hình học & cơ khí suy dẫn trực tiếp từ bảng D-H:**
- **Độ lệch vai tổng hợp (*Shoulder Offset*):** $H = -(d _ 2 + d _ 3 + d _ 4) = -(193.0 - 127.0 + 125.0) = -191.0\text{ mm}$, tạo thành vùng trụ chết tâm đế có bán kính $\lvert H \rvert = 191.0\text{ mm}$ đối với tâm cổ tay $p _ {05}$.
- **Tầm với phẳng tối đa của cơ cấu tay 2R:** $R _ {\max} = L _ 2 + L _ 3 = a _ 2 + a _ 3 = 607.0 + 568.0 = 1175.0\text{ mm}$.
- **Offset đầu công tác TCP mặc định:** $(o _ x,\thinspace o _ y,\thinspace o _ z) = (0.0,\thinspace 0.0,\thinspace 100.0)\text{ mm}$ đo trong hệ quy chiếu mặt bích khâu 6 (`D_TOOL_DEFAULT = 100.0 mm`).
- **Độ lặp lại vị trí danh nghĩa (*Repeatability*):** $\pm 0.03\text{ mm}$.

---

### 3.2. Động học Thuận (FK), Góc Z–Y–X RPY, Ánh xạ Hệ trục Unity & Ví dụ Kiểm chứng Số

Tích chuỗi 6 ma trận D-H cho tư thế mặt bích khâu 6 đối với gốc đế robot:

$$
T _ {06}(q) = A _ 1(q _ 1)\thinspace A _ 2(q _ 2)\thinspace A _ 3(q _ 3)\thinspace A _ 4(q _ 4)\thinspace A _ 5(q _ 5)\thinspace A _ 6(q _ 6) = \begin{bmatrix} x _ 6 & y _ 6 & z _ 6 & p _ {06} \cr 0 & 0 & 0 & 1 \end{bmatrix}
$$

Với vector offset đầu phun $(o _ x,\thinspace o _ y,\thinspace o _ z)^{\mathsf{T}}$ gắn cứng trên mặt bích (không xoay tương đối), tọa độ tâm đầu phun TCP trong hệ D-H là:

$$
p _ {0,\mathrm{TCP}} = p _ {06} + o _ x x _ 6 + o _ y y _ 6 + o _ z z _ 6, \qquad R _ {0,\mathrm{TCP}} = R _ {06} = \begin{bmatrix} r _ {11} & r _ {12} & r _ {13} \cr r _ {21} & r _ {22} & r _ {23} \cr r _ {31} & r _ {32} & r _ {33} \end{bmatrix}
$$

Góc định hướng **Roll–Pitch–Yaw** chuẩn Tait–Bryan $Z\text{--}Y\text{--}X$ với $R _ {06} = R _ z(\mathrm{yaw})\thinspace R _ y(\mathrm{pitch})\thinspace R _ x(\mathrm{roll})$ được trích xuất giải tích:

$$
\mathrm{pitch} = \mathrm{atan2}\left(-r _ {31},\thinspace \sqrt{r _ {11}^2 + r _ {21}^2}\right), \qquad \mathrm{roll} = \mathrm{atan2}(r _ {32},\thinspace r _ {33}), \qquad \mathrm{yaw} = \mathrm{atan2}(r _ {21},\thinspace r _ {11})
$$

**Ánh xạ song ánh giữa hệ D-H bàn tay phải (*Right-Handed*, mm) và hệ Unity bàn tay trái (*Left-Handed*, m):** Đặt ma trận phản chiếu trục $X$ là $S _ x = \mathrm{diag}(-1,\thinspace 1,\thinspace 1)$ (thỏa $S _ x^{-1} = S _ x$):

$$
p _ U = 10^{-3}\thinspace S _ x\thinspace p _ {0,\mathrm{TCP}}, \qquad R _ U = S _ x\thinspace R _ {06}\thinspace S _ x
$$

Trong scene chính `phunson.unity`, gốc đế Robot Global được đặt tại tọa độ `Z_origin = 1100.0 mm` (`1.1 m` dọc trục $Z$ của Unity World).

**Ví dụ kiểm chứng số chính xác:** Với vector khớp thử $q = (20,\thinspace -110,\thinspace 100,\thinspace -110,\thinspace 100,\thinspace 25)^{\circ}$ và offset TCP mặc định $(0,\thinspace 0,\thinspace 100)\text{ mm}$, ma trận mặt bích $T _ {06}$ và tọa độ TCP $p _ {0,\mathrm{TCP}}$ đạt:

$$
T _ {06} = \begin{bmatrix} 0.112603 & 0.845419 & -0.522099 & 737.775923 \cr 0.990804 & -0.135201 & -0.005236 & 85.782492 \cr -0.075015 & -0.516709 & -0.852869 & 371.096170 \cr 0 & 0 & 0 & 1 \end{bmatrix}, \qquad p _ {0,\mathrm{TCP}} = \begin{bmatrix} 685.565977 \cr 85.258879 \cr 285.809316 \end{bmatrix}\text{ mm}
$$

Góc định hướng tương ứng của đầu phun là $(\mathrm{Roll},\thinspace \mathrm{Pitch},\thinspace \mathrm{Yaw}) = (-148.7905^{\circ},\thinspace 4.3021^{\circ},\thinspace 83.5162^{\circ})$, và tâm cổ tay khâu 5 nằm tại $p _ {05} = (795.728964,\thinspace 86.363703,\thinspace 465.764577)^{\mathsf{T}}\text{ mm}$.

---

### 3.3. Động học Nghịch Giải tích Đóng 8 Nhánh (Closed-Form Analytical IK)

Bộ giải `DobotCR10AKinematics.SolveTcpPose` tìm **trọn vẹn tối đa 8 cấu hình nghiệm giải tích** dưới $0.04\text{ ms}$ mà không dùng lặp số Jacobian (tránh hoàn toàn hiện tượng trôi tích lũy hay kẹt cực trị địa phương), theo 5 bước khép kín sau:

**Bước 1 — Phân tách tâm mặt bích $p _ {06}$ và tâm cổ tay $p _ {05}$:** Cho tư thế đích $(p _ {\mathrm{TCP}},\thinspace R _ {\mathrm{dh}})$ với $R _ {\mathrm{dh}} = [x _ 6,\thinspace y _ 6,\thinspace z _ 6]$:

$$
\begin{aligned}
p _ {06} &= p _ {\mathrm{TCP}} - o _ x x _ 6 - o _ y y _ 6 - o _ z z _ 6 \cr
p _ {05} &= p _ {06} - d _ 6 z _ 6 = (X _ 5,\thinspace Y _ 5,\thinspace Z _ 5)^{\mathsf{T}}
\end{aligned}
$$

**Bước 2 — Giải khớp vai $q _ 1$ (2 nhánh: Vai Trái $s _ 1 = +1$, Vai Phải $s _ 1 = -1$):** Từ ràng buộc mặt phẳng vai $Y _ 5 \cos q _ 1 - X _ 5 \sin q _ 1 = H$:

$$
\Delta _ 1 = X _ 5^2 + Y _ 5^2 - H^2, \qquad q _ 1 = \mathrm{wrap} _ {\pi}\Bigl(\mathrm{atan2}\bigl(H,\thinspace s _ 1\sqrt{\Delta _ 1}\bigr) - \mathrm{atan2}(Y _ 5,\thinspace -X _ 5)\Bigr)
$$

Nếu $\Delta _ 1 \lt -10^{-6}$, tâm cổ tay rơi vào hình trụ chết bán kính $191.0\text{ mm}$ quanh trục đế và không có nghiệm hình học.

**Bước 3 — Chuyển về hệ khâu 1 và giải cổ tay $q _ 5,\thinspace q _ 6,\thinspace q _ {234}$ (2 nhánh: Cổ tay Ngửa $s _ 5 = +1$, Cổ tay Úp $s _ 5 = -1$):** Đặt $T _ {16} = A _ 1^{-1}(q _ 1)\thinspace T _ {06} = [t _ {ij}] _ {4 \times 4}$:

$$
A _ 1^{-1}(q _ 1) = \begin{bmatrix} \cos q _ 1 & \sin q _ 1 & 0 & 0 \cr 0 & 0 & 1 & -d _ 1 \cr \sin q _ 1 & -\cos q _ 1 & 0 & 0 \cr 0 & 0 & 0 & 1 \end{bmatrix}, \qquad c _ 5 = \mathrm{clamp}(t _ {33},\thinspace -1,\thinspace 1), \qquad u _ 5 = s _ 5\sqrt{1 - c _ 5^2}, \qquad q _ 5 = \mathrm{atan2}(u _ 5,\thinspace c _ 5)
$$

Góc $q _ 6$ và tổng góc phẳng $q _ {234} = q _ 2 + q _ 3 + q _ 4$ được tách theo ngưỡng suy biến cổ tay $\lvert u _ 5 \rvert \le 10^{-4}$ (khi trục khớp 4 và khớp 6 đồng trục, giữ nguyên $q _ {6,\mathrm{ref}}$ để chống giật khớp 6):

$$
(q _ 6,\thinspace q _ {234}) = \begin{cases} \left(\mathrm{atan2}\left(\dfrac{t _ {32}}{u _ 5},\thinspace -\dfrac{t _ {31}}{u _ 5}\right),\thinspace \mathrm{atan2}\left(\dfrac{t _ {23}}{u _ 5},\thinspace \dfrac{t _ {13}}{u _ 5}\right)\right), & \lvert u _ 5 \rvert \gt 10^{-4} \cr \Bigl(q _ {6,\mathrm{ref}},\thinspace \mathrm{atan2}(t _ {21},\thinspace t _ {11}) - \mathrm{sgn}(c _ 5)\thinspace q _ {6,\mathrm{ref}}\Bigr), & \lvert u _ 5 \rvert \le 10^{-4} \end{cases}
$$

> Ghi chú cài đặt: Trong mã nguồn, khi $c _ 5 \ge 0$ hệ thống dùng $\phi - q _ {6,\mathrm{ref}}$ và khi $c _ 5 \lt 0$ dùng $\phi + q _ {6,\mathrm{ref}}$ với $\phi = \mathrm{atan2}(t _ {21},\thinspace t _ {11})$.

**Bước 4 — Giải cơ cấu tay phẳng 2R cho $q _ 3,\thinspace q _ 2,\thinspace q _ 4$ (2 nhánh: Khuỷu Trên $s _ 3 = +1$, Khuỷu Dưới $s _ 3 = -1$):** Đổi tâm cổ tay sang hệ khâu 1 và lùi dọc khâu 5 ($d _ 5 = 125.0\text{ mm}$) về tâm khớp 4:

$$
\begin{aligned}
x _ {15} &= X _ 5 \cos q _ 1 + Y _ 5 \sin q _ 1, \qquad & y _ {15} &= Z _ 5 - d _ 1 \cr
x _ {14} &= x _ {15} + d _ 5 \sin q _ {234}, \qquad & y _ {14} &= y _ {15} - d _ 5 \cos q _ {234} \cr
c _ 3 &= \frac{x _ {14}^2 + y _ {14}^2 - L _ 2^2 - L _ 3^2}{2 L _ 2 L _ 3}, \qquad & u _ 3 &= s _ 3\sqrt{1 - c _ 3^2}, \qquad q _ 3 = \mathrm{atan2}(u _ 3,\thinspace c _ 3) \cr
q _ 2 &= \mathrm{atan2}(-x _ {14},\thinspace y _ {14}) - \mathrm{atan2}(L _ 3 u _ 3,\thinspace L _ 2 + L _ 3 c _ 3), \qquad & q _ 4 &= q _ {234} - q _ 2 - q _ 3
\end{aligned}
$$

Nếu $\lvert c _ 3 \rvert \gt 1 + 10^{-6}$, nhánh vượt ngoài tầm với cánh tay và bị loại. Các góc $q _ 1 \dots q _ 5$ được chuẩn hóa về $[-\pi,\thinspace \pi]$ qua $\mathrm{wrap} _ {\pi}(\alpha) = \mathrm{atan2}(\sin\alpha,\thinspace \cos\alpha)$; riêng khớp $J _ 6$ được mở cuộn liên tục (*unwrap*) quanh góc hiện tại $q _ {6,\mathrm{cur}} + \mathrm{wrap} _ {\pi}(q _ 6 - q _ {6,\mathrm{cur}})$ trong biên $\pm 359^{\circ}$ để không bị đảo $\pm 360^{\circ}$ khi đi qua mốc $\pm 180^{\circ}$, sau đó lọc giới hạn cơ khí $J _ 3 \in [-160^{\circ},\thinspace +160^{\circ}]$.

**Bước 5 — Hàm chi phí chọn nghiệm tối ưu $Q^{\ast}$ & Nghiêng súng thích ứng (*Adaptive Tilt*):** Khi bám quỹ đạo liên tục từ tư thế khớp hiện tại $q^{\mathrm{cur}}$, nghiệm tối ưu được xếp hạng theo khoảng cách góc có trọng số ưu tiên độ êm cho các khớp chịu tải lớn ($J _ 1,\thinspace J _ 2$):

$$
Q^{\ast} = \arg\min _ {q \in \mathcal{S} _ {\mathrm{valid}}} \sum _ {i=1}^{6} w _ i \Bigl[\mathrm{wrap} _ {\pi}\bigl(q _ i - q _ i^{\mathrm{cur}}\bigr)\Bigr]^2, \qquad w = (1.2,\thinspace 1.2,\thinspace 1.0,\thinspace 0.8,\thinspace 0.8,\thinspace 0.5)
$$

Khi điểm phun vươn xa mép bàn ($r = \sqrt{X _ {\mathrm{TCP}}^2 + Y _ {\mathrm{TCP}}^2} \gt 680.0\text{ mm}$) làm tư thế yêu cầu hết nghiệm mà chế độ `useAdaptiveTilt` được bật, bộ giải tự động thử nghiêng trục phun $z _ 6$ về phía tâm đế theo dãy góc ứng viên $\alpha \in \lbrace 10^{\circ},\thinspace 18^{\circ},\thinspace 25^{\circ},\thinspace \theta _ {\max} \rbrace$ và **trực chuẩn hóa Gram–Schmidt** để bảo toàn $R _ {\mathrm{tilt}} \in \mathrm{SO}(3)$ ($\det R _ {\mathrm{tilt}} = +1$).

**Bảng kiểm chứng đầy đủ 8 nhánh nghiệm IK cho tư thế TCP ở Mục 3.2:**

| Nhánh | Cấu hình Vai | Cổ tay | Khuỷu | $J _ 1$ ($^{\circ}$) | $J _ 2$ ($^{\circ}$) | $J _ 3$ ($^{\circ}$) | $J _ 4$ ($^{\circ}$) | $J _ 5$ ($^{\circ}$) | $J _ 6$ ($^{\circ}$) |
| :---: | :---: | :---: | :---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **1 ($Q^{\ast}$)** | Phải ($s _ 1=-1$) | Ngửa ($s _ 5=+1$) | Trên ($s _ 3=+1$) | $20.0000$ | $-110.0000$ | $100.0000$ | $-110.0000$ | $100.0000$ | $25.0000$ |
| **2** | Phải ($s _ 1=-1$) | Ngửa ($s _ 5=+1$) | Dưới ($s _ 3=-1$) | $20.0000$ | $-14.5304$ | $-100.0000$ | $-5.4696$ | $100.0000$ | $25.0000$ |
| **3** | Phải ($s _ 1=-1$) | Úp ($s _ 5=-1$) | Trên ($s _ 3=+1$) | $20.0000$ | $-113.0507$ | $77.9023$ | $95.1484$ | $-100.0000$ | $-155.0000$ |
| **4** | Trái ($s _ 1=+1$) | Ngửa ($s _ 5=+1$) | Trên ($s _ 3=+1$) | $172.3886$ | $38.2029$ | $78.1924$ | $-175.1811$ | $94.2635$ | $181.2659$ |
| **5** | Phải ($s _ 1=-1$) | Úp ($s _ 5=-1$) | Dưới ($s _ 3=-1$) | $20.0000$ | $-38.2223$ | $-77.9023$ | $176.1246$ | $-100.0000$ | $-155.0000$ |
| **6** | Trái ($s _ 1=+1$) | Úp ($s _ 5=-1$) | Trên ($s _ 3=+1$) | $172.3886$ | $14.5579$ | $99.7119$ | $6.9445$ | $-94.2635$ | $1.2659$ |
| **7** | Trái ($s _ 1=+1$) | Ngửa ($s _ 5=+1$) | Dưới ($s _ 3=-1$) | $172.3886$ | $113.3055$ | $-78.1924$ | $-93.8988$ | $94.2635$ | $181.2659$ |
| **8** | Trái ($s _ 1=+1$) | Úp ($s _ 5=-1$) | Dưới ($s _ 3=-1$) | $172.3886$ | $109.7624$ | $-99.7119$ | $111.1638$ | $-94.2635$ | $1.2659$ |

> Kiểm chứng sai số khép kín: Thế ngược cả 8 nghiệm vào hàm FK cho sai số hồi tiếp cỡ $3.5 \times 10^{-13}\text{ mm}$ ở chuẩn thực dấu phẩy động `float64` thuần, và cỡ $1.35 \times 10^{-6}\text{ mm}$ khi đi qua cấu trúc `Quaternion`/`Vector3` `float32` của Unity.

---

### 3.4. Hiệu chuẩn Camera–Robot (Eye-to-Hand) & Ngân sách Sai số Chuỗi (RSS)

Camera 3D Zivid 2 M70 được lắp cố định trên giá chữ L nhìn xuống bàn máy (*Eye-to-Hand*, mặc định danh nghĩa $T _ x = 765.0\text{ mm},\thinspace T _ y = 0.0\text{ mm},\thinspace T _ z = 1685.0\text{ mm}$). Từ $n \ge 3$ cặp điểm chạm mốc không thẳng hàng $\lbrace(c _ k,\thinspace r _ k)\rbrace _ {k=1}^{n}$ giữa tọa độ Camera và đầu nhọn TCP Robot, nút giao diện **`Giải 4x4 (SVD)`** trong [CalibrationManager.cs](dobot_cr10a/Assets/src/CalibrationManager.cs#L654-L806) giải bài toán đăng ký cứng tối ưu bằng **phương pháp Quaternion đơn vị Horn (1987) kết hợp phép quay Jacobi $4 \times 4$**:
1. Quy tâm hai tập điểm $\tilde{c} _ k = c _ k - \bar{c}$, $\tilde{r} _ k = r _ k - \bar{r}$ và lập ma trận hiệp phương sai chéo $H _ {\mathrm{cov}} = \sum _ {k=1}^{n} \tilde{c} _ k \tilde{r} _ k^{\mathsf{T}} = [s _ {ij}] _ {3 \times 3}$.
2. Xây dựng ma trận đối xứng $4 \times 4$ $N _ {\mathrm{Horn}}$ từ $H _ {\mathrm{cov}}$ và chạy tối đa `60` vòng quay **Jacobi Eigenvalue** (ngưỡng hội tụ ngoài đường chéo $10^{-12}$) để trích vector riêng đơn vị $q^{\ast} = (q _ w,\thinspace q _ x,\thinspace q _ y,\thinspace q _ z)^{\mathsf{T}}$ ứng với trị riêng dương lớn nhất, suy ra ma trận quay $R(q^{\ast})$ và tịnh tiến $t = \bar{r} - R\bar{c}$.

$$
\min _ {R \in \mathrm{SO}(3),\thinspace t \in \mathbb{R}^3} \sum _ {k=1}^{n} \lVert R c _ k + t - r _ k \rVert _ 2^2, \qquad \det(R) = +1
$$

> [!WARNING]
> **Lưu ý kỹ thuật về định thức ma trận hiệu chuẩn JSON:** Cả `CalibrationManager.ValidateRigidTransform4x4` (C#) và `ai_src/step3_3d_trajectory/calibration.py` (Python `--calibration`) đều kiểm tra nghiêm ngặt $R^{\mathsf{T}} R = I _ 3$ và $\det(R) = +1$. Ma trận khung nhìn top-down mặc định ban đầu trong bộ nhớ nội bộ `cameraToRobot4x4` (`X_r = 765 + Y_cam, Y_r = -X_cam, Z_r = 1685 - Z_cam`) có $\det = -1$, do đó khi nạp tệp JSON hiệu chuẩn thực tế cần giải từ $\ge 3$ cặp điểm chạm mốc qua nút **`Giải 4x4 (SVD)`** để sinh đúng phép quay cứng $\mathrm{SO}(3)$.

**Ngân sách sai số tổng hợp cả chuỗi (Root-Sum-Square — RSS):** Với 5 thành phần sai số chuẩn mặc định trong `CalibrationManager.cs` gồm Camera–Bàn ($\sigma _ {\mathrm{table}} = 0.45\text{ mm}$), Eye-to-Hand ($\sigma _ {\mathrm{he}} = 0.85\text{ mm}$), hiệu chuẩn mũi TCP ($\sigma _ {\mathrm{tcp}} = 0.35\text{ mm}$), trích biên vải ($\sigma _ {\mathrm{edge}} = 0.80\text{ mm}$) và độ lặp lại Dobot CR10A ($\sigma _ {\mathrm{rep}} = 0.03\text{ mm}$):

$$
\sigma _ {\mathrm{RSS}} = \sqrt{\sigma _ {\mathrm{table}}^2 + \sigma _ {\mathrm{he}}^2 + \sigma _ {\mathrm{tcp}}^2 + \sigma _ {\mathrm{edge}}^2 + \sigma _ {\mathrm{rep}}^2} = \sqrt{0.45^2 + 0.85^2 + 0.35^2 + 0.80^2 + 0.03^2} \approx 1.299\text{ mm}
$$

> Giao diện hiển thị làm tròn 2 chữ số thập phân `RSS = 1.30 mm`, nhỏ hơn ngưỡng mục tiêu $\le 1.50\text{ mm}$; tổng tuyến tính trường hợp xấu nhất là $2.48\text{ mm}$.

<div align="center">
  <img src="docs/images/unity_3d_calibration_rig.png" alt="Giao diện 3D Hiệu chuẩn Camera Eye-to-Hand và giải ma trận 4x4 trong Unity" width="92%" />
  <br />
  <sub><b>Mô hình 3D Hệ trục Hiệu chuẩn Eye-to-Hand trong Unity:</b> Đối chiếu trực quan hệ trục <code>(X_cam, Y_cam, Z_cam)</code> trên giá treo Zivid với gốc <code>(X_rob, Y_rob, Z_rob)</code> tại đế Dobot CR10A và bảng kiểm chứng chạm mốc TCP.</sub>
</div>

---

### 3.5. Thị giác 3D, 5 Phương pháp Vá vùng khuất, 4 Chiến lược Quỹ đạo (P1–P4) & Mô phỏng Phun Gauss

#### a) Tách mặt bàn RANSAC, Pháp tuyến vi mô SVD/PCA & Tư thế đầu phun
- **Tách mặt bàn & 3D-Guided GrabCut:** Mặt phẳng bàn $Z = aX + bY + c$ được khớp bằng RANSAC 3D; độ cao nổi vuông góc của từng điểm trên phôi là $h(X,\thinspace Y,\thinspace Z) = (aX + bY + c - Z)/\sqrt{a^2 + b^2 + 1}$. Vùng $h \ge 4.5\text{ mm}$ làm hạt giống Foreground, $h \le 1.2\text{ mm}$ làm Background cho GrabCut tối ưu biên theo gradient màu RGB.
- **Pháp tuyến cục bộ & Đặt tư thế súng:** Tại mỗi điểm bề mặt $p _ {\mathrm{surf}}$, tập $K = 35$ điểm lân cận gần nhất được phân tích trị riêng hiệp phương sai (SVD/PCA) để lấy pháp tuyến đơn vị $n$ hướng lên phía camera. Vị trí TCP và cường độ điều biến *feathering* dọc hành trình chuẩn hóa $t \in [0,\thinspace 1]$ (giảm đọng sơn hai đầu ống) được xác định bởi:

$$
p _ {\mathrm{TCP}} = p _ {\mathrm{surf}} + d\thinspace n, \qquad z _ {\mathrm{tool}} = -n, \qquad I(t) = \sin(\pi t)
$$

#### b) 5 Thuật toán Bù vùng khuất (*Hole Repair*) trên lưới cao độ $260 \times 260$
Để xử lý các vùng bóng khuất quang học hoặc nếp gấp sâu thiếu dữ liệu Zivid (`PLYDirectLoader.cs`, `GRID_RES = 260`), tab **Vá lỗ & Mesh** cung cấp 5 phương pháp:
1. **K-NN Moving Least Squares (`MLS`):** Khớp mặt phẳng có trọng số Gauss từ các ô đo hợp lệ lân cận.
2. **Thin-Plate Spline (`TPS RBF`):** Nội suy bề mặt trơn tối thiểu hóa năng lượng uốn từ vành điểm neo quanh miệng lỗ.
3. **Nội suy phương trình đạo hàm riêng Laplace (`Laplace PDE`):** Giải nghiệm điều hòa $\nabla^2 Y = 0$ từ biên Dirichlet của lỗ khuyết bằng `100` vòng lặp thư giãn liên tiếp (**SOR** — *Successive Over-Relaxation*).
4. **Bù góc súng & nâng $Z$ thích ứng:** Giữ nguyên dữ liệu đo gốc, tự động nghiêng hướng tiếp cận và tăng khoảng lùi an toàn khi đi ngang qua ô khuất.
5. **Đối xứng hai ống quần (*Bilateral Leg Symmetry*):** Phản chiếu cao độ từ ống quần nguyên vẹn đối diện qua mặt phẳng đối xứng trung tuyến đũng–cạp.

#### c) 4 Chiến lược Sinh Quỹ đạo Phun 3D (`P1` – `P4`)
- **`P1` — Zigzag Raster công nghiệp:** Co biên vùng mẫu vào trong khoảng an toàn $e$ bằng biến đổi khoảng cách Euclid 2D (**2D EDT**), chia ô lồi Boustrophedon và quét các lượt song song cách nhau bước $s = w(1 - r)$ theo trục chính PCA, hình chữ nhật bao nhỏ nhất hoặc góc tùy chỉnh.
- **`P2` — Trục giữa (*Medial Axis / Skeleton*):** Trích xuất đường xương sống ống quần hoặc biên offset đồng tâm để rải các lượt phun bám song song cấu trúc ống, sắp xếp thứ tự lượt theo thuật toán tham lam cực tiểu quãng chạy không tải.
- **`P3` — Ánh xạ Barycentric trên lưới 32 tam giác từ 12 mốc giải phẫu:** Nối 12 mốc `M0..M11` thành lưới cố định `32` tam giác chuẩn hóa. Mọi điểm mẫu vẽ $p = uA + vB + wC$ ($u + v + w = 1$) trên phôi dạy được ánh xạ sang phôi mới qua $p' = uA' + vB' + wC'$, kèm kiểm tra tam giác bị lật (*flipped triangle*) và độ méo diện tích.
- **`P4` — Đăng ký đám mây điểm phi cứng 3D (`Voxel 5 mm + Rigid ICP + Non-Rigid CPD / TPS`):** Giảm mẫu đám mây điểm bằng lưới Voxel $5.0\text{ mm}$, căn chỉnh thô theo mốc/PCA, tinh chỉnh cứng bằng `14` vòng lặp **ICP** (bán kính ghép $85\text{ mm}$), rồi uốn phi cứng quỹ đạo mẫu 3D bằng **Coherent Point Drift** (Myronenko & Song, 2010; tham số $\lambda = 2.0,\thinspace \beta = 180\text{ mm}$) hoặc **TPS RBF**. Nếu sai số dư đăng ký vượt ngưỡng chặn an toàn $12.0\text{ mm}$, hệ thống tự động cảnh báo kỹ sư.

<table>
  <tr>
    <td width="50%" align="center">
      <img src="docs/images/unity_3d_p1_zigzag.png" alt="Chiến lược P1: Quỹ đạo Zigzag song song trên mesh 3D" />
      <br />
      <sub><b>P1 — Zigzag Raster:</b> Quét song song <code>s = w(1 - r)</code> sau khi co biên an toàn <code>e</code> bằng 2D EDT.</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/images/unity_3d_p2_medial.png" alt="Chiến lược P2: Quỹ đạo bám song song trục giữa ống quần" />
      <br />
      <sub><b>P2 — Trục giữa (Medial Axis):</b> Các lượt phun phân bố dọc trục xương sống hai ống quần.</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="docs/images/unity_3d_p3_landmarks.png" alt="Chiến lược P3: Nội suy Barycentric trên lưới 32 tam giác từ 12 mốc AI" />
      <br />
      <sub><b>P3 — 12 Mốc Giải phẫu (32 Tam giác):</b> Biến đổi Barycentric <code>p' = uA' + vB' + wC'</code> bám pháp tuyến 2.5D/3D (<code>953/953</code> điểm đạt IK trong <code>66 ms</code>).</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/images/unity_3d_p4_cpd.png" alt="Chiến lược P4: Đăng ký đám mây điểm Voxel 5mm + ICP + Non-Rigid CPD" />
      <br />
      <sub><b>P4 — Đăng ký 3D ICP + CPD Phi cứng:</b> Uốn mẫu chuẩn 3D sang phôi mới khác kích cỡ/nếp nhăn kèm ngưỡng chặn sai số dư.</sub>
    </td>
  </tr>
</table>

#### d) Mô hình Lắng đọng Sơn Gauss 3D, Hàm Mục tiêu $J$ & Ma trận Quyết định 2 Bước
Lượng sơn tích lũy $\Delta T _ k(x)$ tại ô bề mặt $x$ khi đầu phun đi qua đoạn bật súng thứ $k$ (khoảng cách ngang đến tia phun $r _ {\perp}$, khoảng cách thực dọc trục phun $d _ k$, góc tới $\theta _ k$ so với pháp tuyến bề mặt) được mô phỏng theo phân bố Gauss:

$$
\Delta T _ k(x) = \frac{Q}{\sqrt{2\pi}\thinspace \sigma\thinspace v _ k}\thinspace \mathrm{clamp}\left(\frac{d _ 0^2}{d _ k^2},\thinspace 0.3,\thinspace 2.0\right)\thinspace \mathrm{clamp}(\cos\theta _ k,\thinspace 0.2,\thinspace 1.0)\thinspace \exp\left(-\frac{r _ {\perp}^2}{2\sigma^2}\right)
$$

Từ trường mật độ tổng $T(x) = \sum _ k \Delta T _ k(x)$ đối chiếu với mật độ mục tiêu $T^{\ast}(x)$ trên miền thiết kế $\mathcal{R}$, hệ thống lượng hóa:
- **Sai lệch đồng đều mật độ $E _ T$ (`%`):** $\mathrm{RMS}(T - T^{\ast}) / \mathrm{mean}(T^{\ast}) \times 100$ trên miền $\mathcal{R}$.
- **Độ phủ $C$ (`%`):** Tỷ lệ diện tích trên $\mathcal{R}$ đạt $T(x) \ge 0.5\thinspace T^{\ast}(x)$.
- **Tỷ lệ tràn biên $O$ (`%`):** Tỷ lệ tổng lượng sơn rơi ra ngoài miền mục tiêu $\mathcal{R}$.
- **Hàm mục tiêu tối ưu tổng hợp $J$:**

$$
J = \left(\frac{E _ T}{100}\right)^2 + 1.0\left(\frac{O}{100}\right) + 0.01\thinspace t _ {\mathrm{cycle}}
$$

**Ma trận Quyết định 2 Bước (`TrajectoryEvaluationEngine.cs`):**
- **Bước 1 — Ngưỡng loại cứng (*Hard Gate*):** Phương pháp chỉ được vào vòng xếp hạng khi đồng thời thỏa mãn 5 điều kiện: tỷ lệ điểm khả thi IK $F \ge 95$%, số điểm va chạm bằng $0$, thời gian sinh quỹ đạo $t _ {\mathrm{gen}} \le 60\text{ s}$, và (khi có quỹ đạo tham chiếu Ground Truth) sai số hình học trung bình $E _ {\mathrm{geo,mean}} \le 5.0\text{ mm}$ cùng bách phân vị thứ 95 $E _ {\mathrm{geo,P95}} \le 8.0\text{ mm}$.
- **Bước 2 — Chấm điểm trọng số (thang `0..100`) & Kiểm tra độ nhạy:**

$$
S _ {\mathrm{total}} = 0.30\thinspace S _ {\mathrm{spray}} + 0.20\thinspace S _ {\mathrm{geo}} + 0.15\thinspace S _ {\mathrm{robust}} + 0.15\thinspace S _ {\mathrm{feas}} + 0.10\thinspace S _ {\mathrm{speed}} + 0.10\thinspace S _ {\mathrm{eng}}
$$

Hệ thống tự động chạy thêm **kiểm tra độ nhạy trọng số $\pm 10$%** trên `12` kịch bản tăng/giảm từng nhóm tiêu chí để xác nhận tính ổn định của thứ hạng khuyến nghị.

---

<a id="thuc-nghiem"></a>

## 4. Kết quả Thực nghiệm AI & Đánh giá Định lượng

### 4.1. Huấn luyện Kép `YOLO11s-Pose` & `YOLO11s-Seg` (240 Train / 60 Val, GPU Kaggle)

Bộ dữ liệu gồm `300` mẫu phôi quần chụp thực tế từ camera Zivid 2 M70, được gán nhãn tự động từ 3D ở Bước 1 và chia tách độc lập `240` mẫu huấn luyện (`train`) / `60` mẫu kiểm định (`val`), huấn luyện với `imgsz = 640`, `batch = 16`, AMP bật, tăng cường xoay $\pm 15^{\circ}$, co giãn `0.25`, lật ngang `0.5` (có ánh xạ đảo đối xứng cặp mốc trái/phải `flip_idx`) và tắt mosaic 10 epoch cuối. Số liệu dưới đây trích nguyên bản từ [yolo11s_pose_jeans/results.csv](ai_src/step2_train_yolo/reports/yolo11s_pose_jeans/results.csv) và [yolo11s_seg_jeans/results.csv](ai_src/step2_train_yolo/reports/yolo11s_seg_jeans/results.csv):

| Chỉ tiêu đánh giá (Tập Validation 60 mẫu) | `YOLO11s-Pose` (12 mốc giải phẫu `M0..M11`) | `YOLO11s-Seg` (Mặt nạ phân đoạn thân quần) |
| :--- | :--- | :--- |
| **Tệp trọng số triển khai** | `best_yolo11_pose.pt` (`19.8 MB`) | `best_yolo11_seg.pt` (`20.5 MB`) |
| **Tổng số Epoch & Thời gian huấn luyện** | `120` epochs — **`16.18 phút`** (`970.85 s`) | `100` epochs — **`15.69 phút`** (`941.41 s`) |
| **Box mAP@50 (Đỉnh / Epoch cuối)** | `99.50%` / `99.50%` | `99.50%` / `99.50%` |
| **Box mAP@50–95 (Đỉnh / Epoch cuối)** | **`91.81%`** *(tại epoch 105)* / `88.87%` *(epoch 120)* | **`99.05%`** *(tại epoch 79)* / `98.72%` *(epoch 100)* |
| **Pose OKS / Mask mAP@50 (Đỉnh / Cuối)** | `99.50%` / `99.50%` | `99.50%` / `99.50%` |
| **Pose OKS / Mask mAP@50–95 (Đỉnh / Cuối)** | **`94.56%`** *(tại epoch 114)* / `94.20%` *(epoch 120)* | **`98.78%`** *(tại epoch 80)* / `98.57%` *(epoch 100)* |
| **Hội tụ hàm mất mát kiểm định chính** | `val/pose_loss`: `12.746` *(ep 1)* $\rightarrow$ `0.381` *(ep 120, min `0.376` @ ep 115)* | `val/seg_loss`: `3.194` *(ep 1)* $\rightarrow$ `0.305` *(ep 100, min `0.282` @ ep 53)* |
| **Đỉnh F1-Score & Ngưỡng Confidence** | `F1 = 1.00` tại `conf = 0.825` | `F1 = 1.00` tại `conf = 0.910` |

<details>
<summary><b>Bấm để mở biểu đồ hội tụ Loss & mAP chi tiết qua từng Epoch (YOLO11s-Pose & YOLO11s-Seg)</b></summary>
<br />

| Hội tụ `YOLO11s-Pose` (120 Epochs) | Hội tụ `YOLO11s-Seg` (100 Epochs) |
| :---: | :---: |
| ![Biểu đồ huấn luyện YOLO11s-Pose](ai_src/step2_train_yolo/reports/yolo11s_pose_jeans/results.png) | ![Biểu đồ huấn luyện YOLO11s-Seg](ai_src/step2_train_yolo/reports/yolo11s_seg_jeans/results.png) |
| ![Đường cong Pose PR](ai_src/step2_train_yolo/reports/yolo11s_pose_jeans/PosePR_curve.png) | ![Đường cong Mask PR](ai_src/step2_train_yolo/reports/yolo11s_seg_jeans/MaskPR_curve.png) |

</details>

**Kiểm thử suy luận kết hợp trên các phôi Zivid thực tế đa dạng màu sắc và góc đặt:**

| Mẫu `pcl_14` (Denim xanh chuẩn) | Mẫu `pcl_105` (Vải sáng màu) |
| :---: | :---: |
| ![Kết quả suy luận pcl_14](ai_src/step2_train_yolo/inference_results/pcl_14_ai_pred.jpg) | ![Kết quả suy luận pcl_105](ai_src/step2_train_yolo/inference_results/pcl_105_ai_pred.jpg) |
| **Mẫu `pcl_120` (Quần đặt xoay nghiêng)** | **Mẫu `pcl_180` (Denim sẫm màu)** |
| ![Kết quả suy luận pcl_120](ai_src/step2_train_yolo/inference_results/pcl_120_ai_pred.jpg) | ![Kết quả suy luận pcl_180](ai_src/step2_train_yolo/inference_results/pcl_180_ai_pred.jpg) |

<p align="center"><sub><i>Lớp phủ xanh lá bán trong suốt là mặt nạ phân đoạn YOLO11s-Seg kết hợp khung xương 12 mốc giải phẫu YOLO11s-Pose (~227–259 ms cho cả cặp mô hình khi chạy thuần CPU).</i></sub></p>

---

### 4.2. Chiếu 2D $\rightarrow$ 3D, Pháp tuyến Vi mô & Benchmark Pipeline Bước 3

Từ tọa độ pixel của 12 mốc và mặt nạ phân đoạn, pipeline Bước 3 tra cứu trực tiếp đám mây điểm có tổ chức $1200 \times 1944$ của Zivid (nội suy KDTree bán kính $5\text{ mm}$ tại các điểm khuyết quang học) và ước lượng pháp tuyến bề mặt vi mô để dựng tư thế súng phun 6-DOF:

<div align="center">
  <img src="ai_src/step3_3d_trajectory/outputs/pcl_101_3d_rendered_view.png" alt="Kết xuất đám mây điểm 3D và vector hướng súng phun trên mẫu pcl_101" width="84%" />
  <br />
  <sub><b>Kết xuất 3D đám mây điểm & tư thế đầu phun trên mẫu <code>pcl_101</code>:</b> Vector pháp tuyến vi mô định hướng trực tiếp góc tiếp cận của súng phun dọc theo bề mặt nếp nhăn vải.</sub>
</div>

**Thống kê thời gian thực thi thực tế từ các tệp `*_step3_trajectory_3d.json`:**
- Trên **14 tệp JSON lưu sẵn trong kho Git** ([ai_src/step3_3d_trajectory/outputs/](ai_src/step3_3d_trajectory/outputs)): thời gian suy luận AI kép `ai_inference_ms` đạt `min = 268.05 ms`, `median = 964.75 ms` (lần chạy khởi động lạnh đầu tiên `max = 10032.26 ms`); tổng thời gian toàn chuỗi 3D `total_pipeline_time_s` đạt **`min = 1.070 s`**, **`median = 3.822 s`**, **`max = 14.677 s`**.
- Mở rộng trên **toàn bộ lô 24 mẫu chạy benchmark** (gồm 14 tệp trong Git và 10 phiên chụp live bổ sung): `ai_inference_ms` đạt **`min = 268.05 ms`**, **`median = 907.15 ms`**; `total_pipeline_time_s` đạt **`min = 1.070 s`**, **`median = 4.367 s`**, **`max = 14.677 s`** — **100% mẫu đạt ngưỡng yêu cầu công nghiệp $\le 60\text{ s}$**.

**Bảng đối chiếu chi tiết 3 mẫu tiêu biểu trong `ai_src/step3_3d_trajectory/outputs/` (`standoff = 150.0 mm`):**

| Mẫu phôi | Thời gian AI / Tổng chuỗi | Phương pháp | Số Waypoint | Quãng đường (mm) | Chu kỳ $t _ {\mathrm{cycle}}$ (s) | Sai số $E _ d$ (mm) | Độ phủ mục tiêu | Tràn bàn $R _ {\mathrm{drop}}$ |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **`pcl_101`** | AI: `338.58 ms`<br/>Tổng: `1.921 s` | `P1` Zigzag Raster<br/>`P3` Centerline Feathering<br/>`P4` TPS Non-Rigid | `125`<br/>`159`<br/>`138` | `8095.8`<br/>`5928.1`<br/>`6432.8` | `25.37`<br/>`19.28`<br/>`21.76` | `0.0035`<br/>`0.0032`<br/>`0.0035` | `100.00%`<br/>`100.00%`<br/>`85.08%` | `1.671%`<br/>`2.279%`<br/>`1.952%` |
| **`pcl_105`** | AI: `268.05 ms`<br/>Tổng: `1.070 s` | `P1` Zigzag Raster<br/>`P3` Centerline Feathering<br/>`P4` TPS Non-Rigid | `125`<br/>`159`<br/>`124` | `9625.6`<br/>`6978.7`<br/>`7820.4` | `29.43`<br/>`24.12`<br/>`26.95` | `0.0034`<br/>`0.0034`<br/>`0.0034` | `100.00%`<br/>`100.00%`<br/>`83.35%` | `1.711%`<br/>`2.300%`<br/>`2.214%` |
| **`full_cloud_world`** | AI: `10032.26 ms` *(cold)*<br/>Tổng: `14.677 s` | `P1` Zigzag Raster<br/>`P3` Centerline Feathering<br/>`P4` TPS Non-Rigid | `140`<br/>`176`<br/>`134` | `10356.6`<br/>`5870.8`<br/>`5999.9` | `31.91`<br/>`18.46`<br/>`19.32` | `0.0032`<br/>`0.0034`<br/>`0.0033` | `100.00%`<br/>`100.00%`<br/>`81.69%` | `1.282%`<br/>`1.946%`<br/>`2.238%` |

---

### 4.3. Đánh giá 12 Chỉ tiêu & Ma trận Quyết định 2 Bước trong Unity

Trong tab **7. ĐG & An toàn**, công cụ `TrajectoryEvaluationEngine` chấm điểm đồng thời cả 4 chiến lược `P1`, `P2`, `P3`, `P4` trên cùng một phôi và mẫu thiết kế theo đầy đủ 12 chỉ tiêu kỹ thuật và phân tích độ nhạy trọng số $\pm 10$%:

<div align="center">
  <img src="docs/images/unity_trajectory_evaluation.png" alt="Bảng so sánh định lượng 12 chỉ tiêu và Ma trận quyết định 2 bước cho P1, P2, P3, P4 trong Unity" width="96%" />
  <br />
  <sub><b>Kết quả Ma trận Quyết định 2 Bước trên một lượt so sánh thực tế trong Unity:</b> Chỉ <b>P3 (12 Mốc Barycentric)</b> vượt qua ngưỡng loại Bước 1 (<code>ĐẠT</code>) và xếp hạng <b>#1 (<code>65.6 / 100</code>)</b>; <b>P4 (ICP + CPD)</b> đạt sai số trung bình <code>2.75 mm &le; 5.0 mm</code> nhưng bị lọc ở Bước 1 do bách phân vị <code>P95 = 10.4 mm &gt; 8.0 mm</code> (<code>LOẠI (E_geo=2.8/P95=10.4mm)</code>) và xếp hạng <b>#2 (<code>61.9 / 100</code>)</b> theo tổng điểm trọng số.</sub>
</div>

---

<a id="cai-dat-nhanh"></a>

## 5. Yêu cầu Hệ thống, Cài đặt & Khởi chạy Nhanh

### 5.1. Yêu cầu Phần mềm & Thư viện Phụ thuộc

| Nhóm môi trường | Thành phần / Gói cài đặt | Phiên bản chuẩn trong dự án | Ghi chú sử dụng |
| :--- | :--- | :--- | :--- |
| **Unity Digital Twin** | Unity Editor<br/>Universal Render Pipeline (`URP`)<br/>Unity Input System | **`6000.4.5f1`**<br/>`17.4.0`<br/>`1.19.0` | Theo [ProjectVersion.txt](dobot_cr10a/ProjectSettings/ProjectVersion.txt) và [manifest.json](dobot_cr10a/Packages/manifest.json) (Windows 10/11 64-bit). |
| **Python AI Core** ([requirements.txt](requirements.txt)) | `Python`<br/>`numpy` / `scipy` / `scikit-learn`<br/>`opencv-python`<br/>`torch` / `torchvision`<br/>`ultralytics` | **`3.11+`** *(3.11 hoặc 3.12)*<br/>`2.0.2` / `1.13.1` / `1.6.1`<br/>`4.13.0.92`<br/>`2.8.0` / `0.23.0`<br/>`8.4.216` | Cài bắt buộc khi chạy nhận diện phôi `.ply`, Web Dashboard hoặc Active Learning. |
| **Gói Python Tùy chọn** | `zivid`<br/>`PyQt5`<br/>`onnxruntime` | Khớp bản **Zivid SDK** trên máy<br/>Bản ổn định bất kỳ<br/>`1.19.2` | Chỉ cần khi chụp trực tiếp camera Zivid / tệp `.zfc`, mở trình sửa nhãn độc lập `landmark_editor_app.py`, hoặc suy luận chế độ ONNX CPU. |

### 5.2. Ba Chế độ Vận hành Chuẩn

#### Chế độ A — Mô phỏng thuần Unity (Không cần cài Python hay Camera Zivid)
1. Clone kho mã nguồn và giữ nguyên cấu trúc hai thư mục `dobot_cr10a/` và `ai_src/` nằm cùng cấp:

```powershell
git clone https://github.com/Dinameo/robot3t_phun.git
cd robot3t_phun
```

2. Mở **Unity Hub $\rightarrow$ Add project from disk**, trỏ tới thư mục `dobot_cr10a` và mở bằng **Unity 6000.4.5f1**.
3. Mở scene chính [phunson.unity](dobot_cr10a/Assets/Scenes/phunson.unity), nhấn **Play**.
4. Vào **1. Phôi $\rightarrow$ Chọn file .PLY...** nạp [full_cloud_world.ply](dobot_cr10a/Assets/PointCloud/full_cloud_world.ply); bấm **Mẫu mặc định** (hoặc nạp [pants_outline_cr10a.csv](dobot_cr10a/output_drawing/pants_outline_cr10a.csv) ở tab **5. Xuất**), quét an toàn ở tab **7. ĐG & An toàn** rồi nhấn **Chạy** ở tab **3. Quỹ đạo & MP**. *(Hai scene phụ [Robot_FK_IK.unity](dobot_cr10a/Assets/Scenes/Robot_FK_IK.unity) và [CR10A_Manual_Kinematics.unity](dobot_cr10a/Assets/Scenes/CR10A_Manual_Kinematics.unity) dùng để kiểm nghiệm riêng FK/IK từng khớp).*

#### Chế độ B — Unity kết nối Python AI Server & Web Dashboard (`:5000/dashboard`)
1. Tạo môi trường ảo Python tại thư mục gốc dự án và cài đặt thư viện:

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -c "import cv2, numpy, scipy, sklearn, torch, ultralytics; print('AI dependencies OK')"
```

2. Khởi chạy máy chủ cầu nối AI + Web Dashboard:

```powershell
.\.venv\Scripts\python.exe ai_src\step3_3d_trajectory\run_server.py --host 127.0.0.1 --udp-port 5005 --http-port 5000
```

> [!NOTE]
> Tệp tiện ích [START_AI_SERVER.cmd](START_AI_SERVER.cmd) ở thư mục gốc giúp tự động dò phiên bản `ZividCore.dll` và khởi chạy `run_server.py`, nhưng biến `PYTHON_EXE` ở dòng 7 hiện đang trỏ tới đường dẫn Miniconda của máy phát triển (`C:\Users\nhan\miniconda3\envs\py312\python.exe`). Khi chuyển sang máy trạm mới, hãy sửa `PYTHON_EXE` thành `"%~dp0.venv\Scripts\python.exe"` hoặc chạy trực tiếp lệnh PowerShell ở trên.

3. **Truy cập Web Dashboard quản trị:** Mở trình duyệt trên chính máy chạy server tại `http://127.0.0.1:5000/dashboard`, đăng nhập tài khoản **`admin`** với mật khẩu in trên cửa sổ terminal ở dòng `Dashboard login | admin | <mật_khẩu_ngẫu_nhiên>` (hoặc mật khẩu cố định đặt qua `DASHBOARD_PASSWORD`). Phiên đăng nhập có hiệu lực `8 giờ`, cho phép **đổi nóng (*hot-swap*) cặp trọng số `.pt`** trong `ai_src/step2_train_yolo/weights/` và giám sát **500 dòng log** thời gian thực.
4. Trong Unity (**1. Phôi**), đặt IP `127.0.0.1`, cổng `5005`, chọn **UDP (5005)**, bấm **Ping** rồi chọn phôi `.ply` và bấm **Nhận diện**.

#### Chế độ C — Chụp trực tiếp Camera 3D Zivid 2 M70 hoặc Camera ảo `.zfc`
1. Cài **Zivid SDK**, kiểm tra kết nối Ethernet trong Zivid Studio rồi **ngắt kết nối camera khỏi Zivid Studio** để giải phóng quyền truy cập thiết bị cho Python.
2. Cài gói `zivid` khớp phiên bản SDK vào `.venv` (hoặc chạy qua `START_AI_SERVER.cmd` đã trỏ đúng `PYTHON_EXE`), khởi động `run_server.py` kèm `--calibration <duong_dan_json>` (hoặc `--file-camera <tep.zfc>` khi thử nghiệm không có camera vật lý).
3. Trong Unity (**1. Phôi**), bấm **Chụp Zivid** hoặc **Chụp + AI**. Ảnh 2D và đám mây điểm thu được tự động lưu vào `ai_src/dataset/_2D/` và `ai_src/dataset/_3D/`.

### 5.3. Tham chiếu Cờ CLI & Biến Môi trường của Hệ thống Máy chủ Python

Bảng dưới đây đối chiếu chính xác toàn bộ tham số dòng lệnh và biến môi trường theo mã nguồn hiện hành của `run_server.py` cùng hai mô-đun phụ trợ:

| Mô-đun / Kịch bản | Cờ CLI / Biến môi trường | Giá trị mặc định | Chức năng chi tiết trong mã nguồn |
| :--- | :--- | :--- | :--- |
| **`run_server.py`** *(Máy chủ chính)* | `--host` | `127.0.0.1` | Địa chỉ IP lắng nghe cho cả UDP socket và HTTP server. |
| **`run_server.py`** | `--udp-port` | `5005` | Cổng UDP tốc độ cao nhận lệnh `PING`, `TRIGGER_DETECT`, `CAPTURE_DETECT`, `SAVE_LANDMARK_FEEDBACK`, `RETRAIN_POSE` từ Unity. |
| **`run_server.py`** | `--http-port` | `5000` | Cổng HTTP phục vụ đồng thời các route REST API mặc định (`/api/status`, `/api/camera/status`, `/api/capture/progress/<id>`, `/api/feedback/status`, `/api/detect`, `/api/custom_draw_3d`, `/api/capture`, `/api/feedback/landmarks`, `/api/feedback/retrain`) và Web Dashboard (`/dashboard`); riêng route tải luồng `/api/detect/ply` chỉ mở khi khởi tạo `serve(..., allow_cloud_detection=True)` kèm `http_guard`. |
| **`run_server.py`** | `--settings` | `None` | Đường dẫn tệp cấu hình chụp quang học Zivid `.yml` / `.yaml` chuyển cho `ZividCapture`. |
| **`run_server.py`** | `--serial` | `None` | Số sê-ri camera Zivid cụ thể cần mở khi trạm kết nối nhiều đầu đo. |
| **`run_server.py`** | `--file-camera` | `None` | Đường dẫn tệp camera ảo Zivid `.zfc` để mô phỏng luồng chụp phần cứng offline. |
| **`run_server.py`** | `--calibration` | `None` | Tệp JSON chứa ma trận hiệu chuẩn cứng $4 \times 4$ Camera $\rightarrow$ Robot ($\det R = +1$). |
| **Biến môi trường** | `DASHBOARD_PASSWORD` | *Tự sinh ngẫu nhiên* | Đặt mật khẩu đăng nhập cố định cho tài khoản `admin` của Web Dashboard `:5000/dashboard`. |
| **Biến môi trường** | `YOLO_CONFIG_DIR` | `runtime/ultralytics` | Thư mục lưu cấu hình cục bộ của Ultralytics, tránh ghi ra ngoài thư mục người dùng hệ điều hành. |
| **`unity_ai_server.py`** *(Bridge độc lập cũ)* | `--auto-port`<br/>`--warmup-sample`<br/>`--test-only` | `5006`<br/>`pcl_101`<br/>`False` | Cổng UDP đẩy kết quả tự động sang Unity (`Auto-Push 5006`), mẫu chạy làm nóng khi khởi động và cờ chạy kiểm thử 1 mẫu rồi thoát (cùng `--udp-port`, `--http-port`). |
| **`retrain_pose_feedback.py`** *(CLI Active Learning)* | `--status` / `--retrain` / `--force`<br/>`--min-samples` / `--epochs`<br/>`--imgsz` / `--batch` / `--lr0` | `False`<br/>`10` / `25`<br/>`640` / `4` / `0.002` | Kiểm tra số mẫu sửa đang chờ hoặc chạy fine-tune `YOLO11s-Pose` độc lập từ dòng lệnh. |

> [!TIP]
> - Việc đổi thư mục/cặp tệp trọng số `.pt` khi đang chạy `run_server.py` được thực hiện trực tiếp qua mục **Model YOLO** trên **Web Dashboard (`http://127.0.0.1:5000/dashboard`)** (quét thư mục `ai_src/step2_train_yolo/weights/`) thay vì truyền cờ CLI.
> - Ba kịch bản thử nghiệm offline đời đầu (`prepare_kaggle_dataset.py`, `test_inference_step2.py` và nhánh chạy trực tiếp `__main__` của `unity_ai_server.py`) vẫn còn hằng số đường dẫn mẫu từ môi trường Linux cũ (`/home/lehuyvu/...`); khi chạy chính thức trên Windows hãy luôn khởi động qua **`run_server.py`** (sử dụng đường dẫn tương đối chuẩn hóa `Path(__file__).resolve().parents[2]`).

---

<a id="giao-dien-unity"></a>

## 6. Giao diện Unity Workbench 8 Tab, Phím tắt, Khóa An toàn & Xuất Chương trình

<table>
  <tr>
    <td width="50%" align="center">
      <img src="docs/images/unity_app_tab1_zivid_ai.png" alt="Giao diện Unity Tab 1: Phôi 3D, Chụp Zivid, kết nối UDP 5005/5006 và Active Learning" />
      <br />
      <sub><b>Tab 1 — Phôi 3D & Kết nối Zivid / AI Server:</b> Điều khiển chụp Zivid trực tiếp, kết nối UDP <code>127.0.0.1:5005</code>, tự động nhận kết quả qua <code>UDP 5006</code>, đo kích thước <code>Inseam / Outseam / Eo</code> và quản lý mẫu sửa Active Learning.</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/images/unity_app_tab6_config_3d.png" alt="Giao diện Unity Tab 6: Cấu hình vận tốc khớp, offset đầu phun TCP 100mm và thông số vệt phun" />
      <br />
      <sub><b>Tab 6 — Cấu hình Robot & Đầu phun:</b> Tinh chỉnh gia tốc, tốc độ từng khớp <code>J1..J6</code>, offset mặt bích đến TCP (mặc định <code>Z = 100.0 mm</code>), nhánh nghiệm IK ưu tiên và thông số vệt phun mô phỏng.</sub>
    </td>
  </tr>
</table>

### 6.1. Bảng Tổng hợp 8 Tab Chức năng của Unity Workbench

| Tab trên thanh Ribbon | Nhóm chức năng chính |
| :--- | :--- |
| **1. Phôi** | **Nạp phôi:** Chụp trực tiếp Camera Zivid (`Chụp Zivid`, `Chụp + AI`), nạp tệp `.PLY`, kết nối AI Server (`UDP 5005` / `HTTP 5000`, tự động nhận `UDP 5006`), sửa 12 mốc `M0..M11` và kích hoạt `Train lại`. **Vá lỗ & Mesh:** Quét đánh dấu vùng khuyết, chạy 1 trong 5 thuật toán vá lỗ, áp vào quỹ đạo và xuất `.OBJ`. |
| **2. Views** | Chuyển nhanh các góc nhìn chuẩn (3/4, Trên, Trước, Ngang, POV ống kính Zivid, cửa sổ nhỏ PiP), đổi chế độ hiển thị **Point Cloud $\leftrightarrow$ 3D Mesh**, bật/tắt riêng từng lớp **Chỗ cần phun**, **Đường quỹ đạo** (tắt súng) và **Đường phun** (bật súng). |
| **3. Quỹ đạo & MP** | **Dạy phun & Quỹ đạo:** Bảng vẽ 2D $\rightarrow$ 3D trên ảnh RGB phôi (Vẽ tay, Tròn, Vuông, Đa giác, Sửa vùng, cỡ cọ), lưu/nạp mẫu `.json`, cấu hình tham số và sinh quỹ đạo **`P1` / `P2` / `P3` / `P4`**. **Mô phỏng:** Chạy/tạm dừng theo vận tốc TCP đều, chọn tia đặc hoặc tia mờ Gauss. |
| **4. Chỉnh điểm** | Duyệt từng waypoint, tinh chỉnh trực tiếp góc `Roll / Pitch / Yaw`, xem trước tất cả các nhánh nghiệm IK hợp lệ ngay trên mô hình 3D cánh tay và áp dụng cho điểm đang chọn hoặc toàn bộ quỹ đạo. |
| **5. Xuất** | Xuất chương trình thực thi **Dobot Python**, bảng tọa độ **CSV 6-DOF**, tệp quỹ đạo **ROS 2 / MoveIt 2 YAML**; xem trước mã nguồn ngay trong cửa sổ và nạp ngược tệp CSV để hậu kiểm. |
| **6. Cấu hình** | **Robot & Đầu phun:** Giới hạn tốc độ/gia tốc khớp, điều khiển tay 6 trục, offset 3 chiều `(X, Y, Z)` từ mặt bích tới TCP, màu và bề rộng tia phun. **Hiệu chuẩn Camera:** Chỉnh `Tx, Ty, Tz, Roll, Pitch, Yaw`, kiểm chứng chạm mốc TCP, giải ma trận cứng **`Giải 4x4 (SVD)`** và lưu/nạp JSON. |
| **7. ĐG & An toàn** | **Đánh giá & Gauss:** Chạy so sánh đồng thời P1–P4 theo 12 chỉ tiêu, Ma trận quyết định 2 bước, phân tích độ nhạy $\pm 10$%, hiển thị Heatmap mật độ sơn 3D và xuất CSV báo cáo. **Kiểm tra an toàn:** Quét khóa liên động `Safety Interlock` toàn bộ quỹ đạo. |
| **8. Giới thiệu** | Thông tin phiên bản phần mềm, kiến trúc trạm phun tự động **Robot 3T** và danh mục giải pháp của **Công ty Cổ phần Chế tạo máy 3C**. |

*(Nút **Lưu setup** trên thanh công cụ trên cùng lưu trạng thái làm việc vào `dobot_cr10a/UserSettings/CR10A_WorkbenchSetup.json` và thông số hiệu chuẩn vào `CR10A_CalibrationSetup.json`).*

<div align="center">
  <img src="docs/images/unity_waypoint_ik.png" alt="Tab 4 Chỉnh điểm: Xem trước và lựa chọn giữa các nhánh nghiệm IK giải tích của một waypoint" width="88%" />
  <br />
  <sub><b>Tab 4 — Chỉnh điểm & Lựa chọn Nhánh Nghiệm IK:</b> Với mỗi waypoint trên quỹ đạo phun, kỹ sư có thể xem trước từng cấu hình Vai / Cổ tay / Khuỷu hợp lệ và khóa nhánh ưu tiên để tránh lật tư thế.</sub>
</div>

### 6.2. Phím tắt Điều khiển Nhanh trong Khung nhìn 3D Viewport

Theo [RobotCameraController.cs](dobot_cr10a/Assets/src/RobotCameraController.cs#L386-L447) (hoạt động khi con trỏ không nằm trong ô nhập liệu văn bản):

| Phím / Thao tác chuột | Chức năng điều khiển Camera 3D |
| :--- | :--- |
| **`1` / `2` / `3` / `4`** *(cả hàng số & Numpad)* | Chuyển tức thì sang góc nhìn: **`1`** Phối cảnh 3/4, **`2`** Nhìn thẳng từ trên xuống (*Top-Down*), **`3`** Nhìn ngang (*Side*), **`4`** Nhìn chính diện (*Front*). |
| **`5`** hoặc **`C`** | Bật / tắt góc nhìn trực tiếp từ chính ống kính **Camera Zivid** (*Fixed Rig POV*). |
| **`P`** | Bật / tắt cửa sổ xem nhỏ **Picture-in-Picture (PiP)** của Camera Zivid ở góc màn hình. |
| **`F`** | Đưa tâm xoay camera hội tụ về lại tâm phôi / cánh tay robot (**Reset Focus**). |
| **`Space`** | Bật / tắt chế độ camera tự động bám theo đầu súng phun TCP khi robot di chuyển (**Follow Tool**). |
| **`+` (`=`)** / **`-`** hoặc **Con lăn chuột** | Phóng to / thu nhỏ khoảng cách quan sát (`0.35 m` đến `5.0 m`). |
| **`W` `A` `S` `D`** hoặc **Phím mũi tên** | Nâng / hạ góc nhìn dọc (`-10°..88°`) và xoay quỹ đạo ngang $360^{\circ}$ quanh tâm quan sát (kéo chuột trái/phải để Orbit, kéo chuột giữa hoặc `Shift + Chuột` để Pan). |

### 6.3. Ngưỡng Khóa Liên động An toàn (`Safety Interlock`) & Các Định dạng Xuất

Bộ chẩn đoán `RunDiagnostics` trong [DobotCR10AIKController.cs](dobot_cr10a/Assets/src/DobotCR10AIKController.cs#L4576-L4894) quét toàn bộ danh sách waypoint và phân loại mức độ nghiêm trọng (**Lỗi chặn xuất `Error`** vs **Cảnh báo công nghệ `Warning`**):

| Hạng mục kiểm tra | Điều kiện / Ngưỡng phát hiện trong mã nguồn | Mức độ & Hành động của hệ thống |
| :--- | :--- | :--- |
| **Vô nghiệm Động học Nghịch** | Waypoint có `isSolved == false` ($\Delta _ 1 \lt 0$ hoặc vượt tầm khâu 2R) | **`Error` — Khóa xuất lệnh** |
| **Vượt bán kính tầm với** | $\lVert p _ {\mathrm{TCP}} \rVert _ 2 \gt 1175.0\text{ mm}$ | **`Error` — Khóa xuất lệnh** |
| **Va chạm đầu phun TCP với mặt bàn** | Cao độ $Z _ {\mathrm{TCP}} \lt 10.0\text{ mm}$ trong hệ Robot Global | **`Error` — Khóa xuất lệnh** |
| **Va chạm 3D các khâu trung gian với bàn** | Bất kỳ khớp/khâu `J3..Flange` (chỉ số `l = 2..5`) có $Z _ l \lt 20.0\text{ mm}$ | **`Error` — Khóa xuất lệnh** |
| **Tự va chạm với trụ đế Robot** | Khâu từ `J4..Flange` (`l >= 3`) đi vào vùng $R _ {\mathrm{horiz}} \lt 115.0\text{ mm}$ và $Z _ l \lt 190.0\text{ mm}$ | **`Error` — Khóa xuất lệnh** |
| **Vượt giới hạn góc khớp cơ khí** | $J _ 3 \notin [-160^{\circ},\thinspace +160^{\circ}]$ hoặc khớp bất kỳ ngoài $[-360^{\circ},\thinspace +360^{\circ}]$ | **`Error` — Khóa xuất lệnh** |
| **Bước nhảy góc khớp đột ngột** | $\max _ j \lvert \Delta q _ j \rvert \gt 45.0^{\circ}$ giữa 2 điểm liền kề đang bật súng phun | **`Warning`** — Cảnh báo giật cơ khí |
| **Cận điểm kỳ dị cổ tay & khuỷu tay** | Cổ tay $\lvert q _ 5 \rvert \lt 3.0^{\circ}$ (`0.052 rad`); khuỷu duỗi/gập $\lvert q _ 3 \rvert \lt 3.0^{\circ}$ hoặc $\bigl\lvert \lvert q _ 3 \rvert - 180^{\circ} \bigr\rvert \lt 3.0^{\circ}$ | **`Warning`** — Gợi ý đổi nhánh nghiệm ở Tab 4 |
| **Vượt góc nghiêng súng & Vùng cấm phun** | Góc nghiêng súng vượt $\theta _ {\max} + 5^{\circ}$ hoặc điểm bật phun tràn ra ngoài biên an toàn của quần | **`Warning`** — Cảnh báo chất lượng vệt phun |

**Các định dạng xuất chương trình sau khi vượt qua Khóa an toàn (`hasCriticalErrors == false`):**
1. **CSV Quỹ đạo 6-DOF (`.csv`):** Lưu đầy đủ chỉ số điểm, tọa độ TCP $(X,\thinspace Y,\thinspace Z)$ (mm), góc $(\mathrm{Roll},\thinspace \mathrm{Pitch},\thinspace \mathrm{Yaw})$ ($^{\circ}$), sáu góc khớp $J _ 1 \dots J _ 6$ ($^{\circ}$), cờ bật/tắt van phun `spray_on` và tên phân đoạn.
2. **Dobot CR10A Python Playback (`.py`):** Kết nối TCP/IP tới bộ điều khiển Dobot qua cổng **Dashboard `29999`** (`ClearError`, `EnableRobot`, `SpeedFactor`, điều khiển van điện từ `DO(1, 0/1)`) và cổng **Move `30003`** (`MovL` nội suy đường thẳng hoặc `--use-joint` `JointMovJ`); tích hợp sẵn cờ `--ip` (mặc định `192.168.5.1`) và `--dry-run` (tự động kích hoạt nếu máy chưa cài `dobot_api.py`).
3. **ROS 2 / MoveIt 2 Trajectory (`.yaml`):** Chuẩn thông điệp `trajectory_msgs/JointTrajectory` cho 6 khớp `joint1..joint6` (radian) kèm mốc thời gian `time_from_start` tính theo tốc độ TCP mục tiêu.
4. **Bề mặt Phôi 3D (`.obj`) & Báo cáo Đánh giá (`.csv`):** Phục vụ lưu trữ hồ sơ chất lượng lô sản xuất.

### 6.4. Xử lý Sự cố Thường gặp

| Hiện tượng gặp phải | Nguyên nhân & Cách khắc phục nhanh |
| :--- | :--- |
| **Unity báo lỗi biên dịch hoặc không vào được Play Mode** | Kiểm tra mở đúng phiên bản **Unity `6000.4.5f1`** (URP `17.4.0`) từ thư mục dự án con `dobot_cr10a/`, không mở nhầm thư mục cha của kho Git. |
| **Bấm `START_AI_SERVER.cmd` báo không tìm thấy Python** | Mở `START_AI_SERVER.cmd`, cập nhật biến `PYTHON_EXE` trỏ tới `.\.venv\Scripts\python.exe` trên máy hiện tại, hoặc chạy thẳng `run_server.py` từ PowerShell. |
| **`Ping` thành công nhưng bấm `Nhận diện` báo đang khởi tạo** | Đợi cửa sổ terminal in dòng `Models ready: segmentation=best_yolo11_seg.pt \| pose=best_yolo11_pose.pt`; đảm bảo tệp `.ply` đầu vào có cả tọa độ `XYZ` lẫn màu `RGB`. |
| **Camera Zivid không chụp được từ Unity** | Đóng hoặc bấm *Disconnect* camera trong phần mềm **Zivid Studio** trước (mỗi thời điểm chỉ một tiến trình được giữ kết nối độc quyền tới camera); kiểm tra phiên bản gói `pip show zivid` khớp bản Zivid SDK. |
| **Chụp camera thật báo cần hiệu chuẩn trước khi sinh quỹ đạo** | Khởi động `run_server.py` kèm cờ `--calibration <file.json>` chứa ma trận cứng $\det(R) = +1$ đã giải từ Tab **6. Cấu hình $\rightarrow$ Hiệu chuẩn Camera $\rightarrow$ Giải 4x4 (SVD)**. |
| **Nút Xuất bị khóa đỏ ở Tab 5** | Mở **Tab 7. ĐG & An toàn $\rightarrow$ Quét lại quỹ đạo** để xem danh sách waypoint vi phạm tầm với/va chạm bàn, sau đó vào **Tab 4. Chỉnh điểm** chọn nhánh IK hợp lệ hoặc giảm cỡ vùng vẽ. |

---

<a id="cau-truc-du-an"></a>

## 7. Cấu trúc Thư mục, Tài liệu Kỹ thuật Chuyên sâu & Lưu ý An toàn Công nghiệp

### 7.1. Cây Thư mục Dự án

```text
robot3t_phun/
├── README.md                                     # Tài liệu tổng quan, toán học, cài đặt & vận hành hệ thống
├── requirements.txt                              # Danh sách gói Python cố định phiên bản cho AI & xử lý 3D
├── START_AI_SERVER.cmd                           # Script Windows tự kiểm tra Zivid SDK và khởi chạy run_server.py
├── CR10A_FK_IK_Calculation.docx                  # Thuyết minh chi tiết biến đổi động học thuận & nghịch Dobot CR10A
├── Gop-y-Bao-cao-lan-1-Tu-dong-sinh-chuong-trinh-phun.pdf  # Tài liệu phản biện & bộ tiêu chí đánh giá kỹ thuật
├── HUONG_DAN_CAMERA.md                           # Hướng dẫn thao tác điều khiển camera 3D trong Unity Viewport
│
├── ai_src/                                       # Toàn bộ pipeline Thị giác 3D, Huấn luyện AI & Máy chủ cầu nối
│   ├── HUONG_DAN_AI_PIPELINE.md                  # Đặc tả kỹ thuật 7 bước AI Pipeline & thuật toán 12 mốc bất biến xoay
│   ├── step1_auto_label/                         # Bước 1: Tự sinh nhãn từ đám mây điểm 3D Zivid (RANSAC + 3D GrabCut)
│   │   ├── step1_auto_labeling_3d.py             # Thuật toán bóc mặt bàn, tách mask và dò 12 mốc giải phẫu tự động
│   │   ├── landmark_editor_app.py                # Ứng dụng PyQt5 chỉnh sửa & thẩm định nhãn 12 mốc độc lập
│   │   └── LANDMARK_EDITOR_GUIDE.md              # Hướng dẫn sử dụng công cụ gán/sửa nhãn PyQt5
│   ├── step2_train_yolo/                         # Bước 2: Huấn luyện, kiểm thử & Active Learning cho YOLO11s
│   │   ├── weights/                              # Trọng số triển khai best_yolo11_seg.pt & best_yolo11_pose.pt
│   │   ├── reports/                              # Nhật ký results.csv, đường cong F1/PR và ảnh kiểm định Kaggle
│   │   ├── inference_results/                    # Ảnh kết quả suy luận kết hợp Seg + Pose trên phôi Zivid thật
│   │   ├── retrain_pose_feedback.py              # Động cơ Active Learning gom mẫu sửa, backup & fine-tune YOLO11-pose
│   │   ├── dobot_cr10a_yolo11_kaggle_notebook.ipynb # Notebook huấn luyện tái lập kết quả trên GPU Kaggle
│   │   └── HUONG_DAN_KAGGLE_STEP2.md             # Quy trình chuẩn bị dữ liệu và huấn luyện trên Kaggle
│   └── step3_3d_trajectory/                      # Bước 3: Chiếu 2D->3D, hiệu chuẩn, Zivid SDK & máy chủ kết nối Unity
│       ├── run_server.py                         # Máy chủ chính Windows (UDP 5005 + HTTP API & Web Dashboard 5000)
│       ├── zivid_capture.py                      # Giao tiếp chụp camera Zivid 2 M70 thật và File Camera (.zfc)
│       ├── calibration.py                        # Đọc, kiểm tra SO(3) (det R = +1) và biến đổi tọa độ Camera -> Robot
│       ├── onnx_perception.py                    # Bộ suy luận nhẹ CPU bằng ONNX Runtime (FP32 416x640)
│       ├── cloud_detection.py                    # API tải lên luồng tệp PLY (tối đa 80 MiB) xử lý bất đồng bộ
│       ├── step3_3d_trajectory_generator.py      # Kịch bản sinh quỹ đạo 3D & xuất biểu đồ benchmark offline
│       └── outputs/                              # Tệp JSON/CSV kết quả benchmark Bước 3 và ảnh kết xuất 3D
│
├── web_server/                                   # Giao diện Web Dashboard quản trị AI Server tại :5000/dashboard
│   ├── dashboard.py                              # Xử lý HTTP route, đổi nóng model .pt và bộ đệm 500 dòng log
│   ├── session.py                                # Xác thực SHA-256/HMAC, chống brute-force và phiên cookie 8 giờ
│   ├── index.html / login.html / app.js / styles.css
│   └── README.md                                 # Hướng dẫn đăng nhập và vận hành nhanh Web Dashboard
│
├── dobot_cr10a/                                  # Dự án Unity 6.4 (6000.4.5f1 URP) Digital Twin Workbench
│   ├── Assets/Scenes/                            # Scene chính phunson.unity và 2 scene kiểm nghiệm động học FK/IK
│   ├── Assets/Resources/Robot3TLogo.png          # Tài nguyên nhận diện thương hiệu Robot 3T
│   ├── Assets/PointCloud/                        # Đám mây điểm phôi mẫu tích hợp sẵn (full_cloud_world.ply)
│   ├── Assets/src/                               # Mã nguồn C#: Động học 8 nhánh, P1-P4, Vá lỗ, Hiệu chuẩn, UI 8 Tab
│   └── output_drawing/                           # Thư mục mặc định xuất CSV 6-DOF, Dobot Python, ROS 2 YAML & mẫu JSON
│
└── docs/images/                                  # Bộ ảnh chụp giao diện 3D góc 3/4 và Full HD dùng trong tài liệu
```

### 7.2. Danh mục Tài liệu Kỹ thuật Chuyên sâu trong Kho mã

| Tài liệu | Nội dung chuyên sâu |
| :--- | :--- |
| [ai_src/HUONG_DAN_AI_PIPELINE.md](ai_src/HUONG_DAN_AI_PIPELINE.md) | Kiến trúc chi tiết 7 bước AI Pipeline, bộ chỉ tiêu kỹ thuật và chứng minh hình học thuật toán tìm 12 mốc bất biến góc xoay. |
| [CR10A_FK_IK_Calculation.docx](CR10A_FK_IK_Calculation.docx) | Tài liệu thuyết minh gốc biến đổi ma trận D-H, phân tách cổ tay và suy dẫn hệ phương trình động học nghịch 8 nhánh Dobot CR10A. |
| [Gop-y-Bao-cao-lan-1-Tu-dong-sinh-chuong-trinh-phun.pdf](Gop-y-Bao-cao-lan-1-Tu-dong-sinh-chuong-trinh-phun.pdf) | Hồ sơ phản biện kỹ thuật định hình mô hình phun Gauss, ma trận quyết định 2 bước, chuỗi hiệu chuẩn và vùng cấm phun. |
| [ai_src/step1_auto_label/LANDMARK_EDITOR_GUIDE.md](ai_src/step1_auto_label/LANDMARK_EDITOR_GUIDE.md) | Hướng dẫn vận hành công cụ PyQt5 rà soát, chỉnh sửa nhãn phân đoạn và 12 mốc giải phẫu trên bộ dữ liệu 2D/3D. |
| [ai_src/step2_train_yolo/HUONG_DAN_KAGGLE_STEP2.md](ai_src/step2_train_yolo/HUONG_DAN_KAGGLE_STEP2.md) & [Notebook Kaggle](ai_src/step2_train_yolo/dobot_cr10a_yolo11_kaggle_notebook.ipynb) | Quy trình đóng gói dataset và tái lập toàn bộ quá trình huấn luyện cặp mô hình `YOLO11s-Seg` & `YOLO11s-Pose` trên GPU Kaggle. |
| [web_server/README.md](web_server/README.md) & [HUONG_DAN_CAMERA.md](HUONG_DAN_CAMERA.md) | Sổ tay đăng nhập quản trị Web Dashboard `:5000/dashboard` và hướng dẫn điều khiển góc nhìn 3D trong Unity. |

### 7.3. Đơn vị Phát triển & Khuyến cáo An toàn Công nghiệp

- **Đơn vị phát triển:** Dự án **Robot 3T** — **Công ty Cổ phần Chế tạo máy 3C**.

> [!CAUTION]
> **Khuyến cáo an toàn bắt buộc trước khi kết nối tay máy Dobot CR10A vật lý:**
> 1. Luôn chạy kiểm tra kịch bản xuất với cờ `--dry-run` và đối chiếu toàn bộ hành trình khớp trên Unity Digital Twin với `0` lỗi đỏ từ `Safety Interlock` (tuyệt đối không bật `forceBypassSafetyInterlock` khi xuất ra máy thật).
> 2. Đo kiểm chứng chạm mốc thực tế (`E_calib`) sau mỗi lần thay gá súng phun, thay béc phun hoặc xê dịch khung treo camera Zivid, đồng thời xác nhận lại vector offset TCP `(ox, oy, oz)` và cổng I/O van phun `DO(1, ...)` trên tủ điều khiển.
> 3. Khi chạy thử quỹ đạo mới lần đầu trên cánh tay thật, giới hạn hệ số tốc độ `SpeedFactor` ở mức thấp (`10%–30%`), đảm bảo vùng làm việc không có người đứng trong bán kính $1.2\text{ m}$ và người vận hành luôn giữ sẵn nút dừng khẩn cấp **E-Stop** trong tầm tay.
