**block_detector**  
用 Orbbec Astra Mini S 的彩色 + 深度图识别工作台上的白色长方体（充电器头），  
   
 输出三维中心坐标、真实尺寸、绕光轴偏航角，并在 RViz 里显示立方体与检测框。  
**1. 运行**  
```  
cd ~/deepthcamera && ./scripts/run.sh  
   
```  
脚本依次执行：清理旧进程 → 启动相机（深度对齐、关 IR）→ 起检测节点 + RViz。  
   
 `Ctrl-C` 结束全部，后台相机会一起收掉。  
  
|  |  |  
| - | - |  
| **命令** |  **作用** |  
| `./scripts/run.sh` |  启动全部（相机 + 检测 + RViz） |  
| `./scripts/run.sh stop` |  停掉所有相关进程 |  
| `./scripts/run.sh camera` |  只启动相机（后台），另开终端跑检测节点用 |  
  
   
手动分步（想单独调某个节点时）：  
```  
source /opt/ros/humble/setup.bash  
 source ~/astra_ws/install/setup.bash        # astra_camera 驱动  
 source ~/deepthcamera/install/setup.bash    # 本包  
 export PYTHONNOUSERSITE=1                   # 不设会和系统 cv_bridge 的 numpy ABI 冲突  
   
 ros2 launch block_detector block_detector.launch.py use_rviz:=true  
 ros2 topic echo /block/pose                 # 另开终端看数值  
   
```  
**2. 目录结构**  
```  
deepthcamera/  
 ├── scripts/run.sh                      # 运行脚本（启动/停止/只起相机）  
 ├── tools/selftest.py                   # 合成数据自检（不用相机、不用 ROS）  
 └── src/block_detector/  
     ├── package.xml / setup.py / setup.cfg / resource/  
     ├── config/detector.yaml            # 所有阈值参数  
     ├── launch/block_detector.launch.py # 检测节点（可选带 RViz）  
     ├── rviz/block_detector.rviz        # RViz 预设：检测框 + 三维方块  
     └── block_detector/  
         ├── segmentation.py             # 白色分割（HSV + 形态学 + 深度过滤）  
         ├── geometry.py                 # 候选筛选 + 三维位姿/尺寸估计  
         ├── visualizer.py               # 调试图 + RViz Marker  
         └── detector_node.py            # ROS 2 节点入口  
   
```  
核心文件： `segmentation.py` + `geometry.py` + `visualizer.py` + `detector_node.py`  
**3. 首次编译**  
```  
cd ~/deepthcamera  
 source /opt/ros/humble/setup.bash  
 colcon build --symlink-install  
 source install/setup.bash  
   
```  
改了 `package.xml` / `setup.py` / `config/` 下的文件后要重新 `colcon build`  
**4. 话题**  
  
|  |  |  |  |  
| - | - | - | - |  
| **方向** |  **话题** |  **类型** |  **说明** |  
| 订阅 |  `/camera/color/image_raw` |  `sensor_msgs/Image` |  bgr8，640×480 |  
| 订阅 |  `/camera/depth/image_raw` |  `sensor_msgs/Image` |  16UC1，单位 mm，已对齐到彩色 |  
| 订阅 |  `/camera/color/camera_info` |  `sensor_msgs/CameraInfo` |  彩色内参 |  
| 发布 |  `/block/pose` |  `geometry_msgs/PoseStamped` |  中心 xyz（米）+ 偏航四元数 |  
| 发布 |  `/block/marker` |  `visualization_msgs/MarkerArray` |  立方体 + 尺寸标签 |  
| 发布 |  `/block/debug_image` |  `sensor_msgs/Image` |  绿框 + 中心十字 + 数值 |  
  
   
坐标系为相机光学系：x 向右、y 向下、z 向前（`camera_color_optical_frame`）。  
**5. 参数（**`config/detector.yaml`**）**  
  
|  |  |  |  
| - | - | - |  
| **参数** |  **默认值** |  **作用** |  
| `white_v_min` |  140 |  HSV 亮度下限。这台相机偏暗，白色盒子 V 中位数只有 \~163，设 160 会切掉边缘 |  
| `white_s_max` |  60 |  HSV 饱和度上限 |  
| `depth_min_mm` / `depth_max_mm` |  250 / 1200 |  有效深度范围，同时用来把远处白墙从掩码里剔除 |  
| `min_area_px` |  500 |  候选最小像素面积 |  
| `min_rect_fill` |  0.85 |  面积 / 旋转外接矩形面积，圆角矩形接近 1，白墙白纸更低 |  
| `aspect_min` |  0.35 |  长宽比下限，过滤细长白条 |  
| `min_depth_valid_ratio` |  0.5 |  候选内有效深度像素占比下限 |  
| `size_min_mm` / `size_max_mm` |  10 / 300 |  反投影出的真实尺寸范围 |  
| `max_mask_ratio` |  0.60 |  白色占比超过该值判定过曝，直接不出结果 |  
| `marker_thickness_mm` |  20 |  RViz 立方体的厚度（单视角测不到，用参数代替） |  
  
   
运行时热调，不用重启：  
```  
ros2 param set /block_detector white_v_min 155  
   
```  
**6. 识别原理**  
1. **对齐**：`depth_align:=true` 让深度与彩色同视角同分辨率，否则"彩色像素查深度"会错位。  
2. **白色分割**：HSV 中 `V ≥ white_v_min` 且 `S ≤ white_s_max`，再做开运算去噪、闭运算补洞。  
3. **深度门限**：掩码与 `depth_min_mm~depth_max_mm` 取交集，剔除背景白墙。  
4. **几何筛选**：面积、深度有效率、深度中位数、矩形填充率、长宽比，逐条过滤误检。  
5. **三维化**：中心像素 + 邻域深度中位数 → 反投影得 XYZ；四角像素（向中心收缩采样，  
   
 避开圆角外的背景）→ 反投影得真实边长与偏航角。  
只依赖 numpy + OpenCV，采用纯几何 + 传统视觉方案。  
**7. 自检**  
```  
cd ~/deepthcamera && python3 tools/selftest.py  
   
```  
17 项断言，用合成场景验证：掩码 IoU、中心 XYZ、长宽尺寸、yaw 精度、无目标返回空、  
   
 小目标/超量程被过滤、深度门限行为、反投影一致性。不需要相机，也不需要 source ROS。  
   
 退出码 0 表示全通过，调试图存到 `/tmp/selftest_detect.png`。  
**8. 常见问题**  
  
|  |  |  |  
| - | - | - |  
| **现象** |  **原因** |  **处理** |  
| `Package 'block_detector' not found` |  该终端没 source 工作区 |  `source ~/deepthcamera/install/setup.bash` |  
| 节点报"分辨率不一致" |  相机没开 `depth_align` |  用 `./scripts/run.sh`（已带对齐参数） |  
| `cv_bridge` / numpy ABI 报错 |  用户级 numpy 2.x 抢先加载 |  `export PYTHONNOUSERSITE=1` |  
| **深度整幅为 0 / 有效率 < 10%** |  相机离目标太近（Astra 最小工作距离约 0.3–0.4 m） |  退到 **0.5–0.8 m**；日志会打印"深度几乎全无效" |  
| 深度伪彩只有上部有颜色 |  相机大角度俯拍桌面，画面下半部分进了近距盲区 |  抬高相机或放平一点 |  
| 白色掩码把桌面/墙面框进来 |  `white_v_min` 太低 |  提到 155–180；看 `/block/debug_image` 的红色叠加边调边看 |  
| 帧率只有 7–10 Hz |  USB 2.0 带宽不足 |  脚本已关 IR；别再开点云节点（驱动只提供 640×480@30Hz） |  
| `/block/pose` 一直无输出 |  相机话题名不同 |  `ros2 topic list` 核对后改 yaml 的 `*_topic` |  
| `/block/pose` 有 2 个发布者 |  节点或相机被启动了两次 |  `./scripts/run.sh stop` 后重来 |  
| RViz 窗口没出现 |  进程没起来，或被别的窗口挡住 |  `pgrep -a rviz2`；`wmctrl -l \| grep -i rviz` |  
  
   
**9. 精度与限制**  
- 0.5–0.8 m、正对相机、光照均匀时：中心 Z 误差约 ±5–10 mm，X/Y 约 ±5 mm，  
   
 长宽误差约 ±3–5%（受深度噪声与圆角影响）。  
- 单视角测不出深度方向的厚度，`marker_thickness_mm` 是假定值；姿态只发布绕光轴的 yaw。  
- 目标超出 `size_max_mm`、深度有效率低于 `min_depth_valid_ratio`、或白色占比超过  
 `max_mask_ratio` 时会被判为"未检出"——这是刻意保守：宁可不出结果，也不出错误的数。  
