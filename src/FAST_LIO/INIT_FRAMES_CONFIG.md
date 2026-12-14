# FAST-LIO 先验地图初始化帧数配置

## 修改说明

FAST-LIO 现已支持通过配置文件修改用于构建**先验地图（初始 ikd-tree）** 的帧数，从原始的 **1 帧** 改为可配置的多帧（推荐 **10 帧**）。

## 关键改进

### 原始行为 ❌
- ikd-tree 在**第一帧**收到时立即构建
- 初始地图只包含 1 帧数据
- `INIT_TIME=0.1s` 实际上只用了 1 帧

### 改进后行为 ✅
- ikd-tree 在 `INIT_TIME` 时间窗口内**收集多帧数据**后再构建
- 初始地图包含完整的多帧点云
- `INIT_TIME=1.0s` 能真正使用约 10 帧数据

## 修改内容

### 源代码修改（laserMapping.cpp）

1. **INIT_TIME 参数化**：从硬编码改为全局变量，从配置文件读取
2. **初始化缓冲区**：
   - `init_feats_buffer`：在初始化阶段收集特征点
   - `ikdtree_built` 标志：追踪 ikd-tree 构建状态
3. **新的 ikd-tree 初始化流程**：
   ```cpp
   if (!ikdtree_built) {
       // 收集当前帧到缓冲区
       *init_feats_buffer += *feats_down_world;
       
       // 当初始化时间达到时
       if ((lidar_time - first_lidar_time) >= INIT_TIME) {
           // 一次性构建 ikd-tree（包含所有收集的帧）
           ikdtree.Build(init_feats_buffer->points);
           ikdtree_built = true;
       }
   }
   ```
4. **EKF 初始化条件**：确保等待 ikd-tree 构建完成

### 配置文件修改（mid360.yaml）

```yaml
initialization:
    init_time_s: 1.0            # 用于构建先验地图的时间窗口（秒）
```

## 使用方法

编辑 `lidar_ws/src/FAST_LIO/config/mid360.yaml`：

```yaml
initialization:
    init_time_s: 1.0            # 修改此值以调整初始化帧数
```

## 参考值与说明

| init_time_s | @10Hz 预期帧数 | 说明 |
|-------------|--------------|------|
| 0.1        | ~1 帧        | 原始默认值 |
| 0.5        | ~5 帧        | 较少帧 |
| **1.0**    | ~**10 帧**   | **推荐值（新默认值）** |
| 2.0        | ~20 帧       | 更多帧 |
| 3.0+       | 30+帧        | 较多帧，初始化耗时长 |

## 工作流程对比

### 原始流程（1 帧）
```
Lidar frame 1 arrives
        ↓
    Downsample & transform
        ↓
    Build ikdtree immediately (1 frame only)
        ↓
    Start EKF matching
        ↓
    ⚠️ Initial map too sparse, may cause instability
```

### 改进流程（10 帧）
```
Lidar frame 1 arrives
    ↓ Add to buffer
Lidar frame 2 arrives
    ↓ Add to buffer
    ...
Lidar frame N arrives
    ↓ INIT_TIME reached
    Build ikdtree with all collected frames (10+ frames)
        ↓
    Start EKF matching
        ↓
    ✅ Initial map rich with information, stable positioning
```

## 优缺点分析

### 优点 ✅
- 初始地图信息更完整，特征点更丰富
- EKF 初始化条件更好，定位更稳定
- 减少初始定位漂移的可能性

### 缺点 ⏱️
- 系统初始化延迟增加（约 0.9 秒）
- 临时缓冲区占用内存（通常不是瓶颈）

## 编译与运行

### 第一次使用（或改变默认值）
```bash
cd ~/aeromaze/lidar_ws
catkin_make -j4
```

### 之后使用（仅改配置文件）
```bash
# 修改 mid360.yaml 中的 init_time_s
# 无需重新编译，重启 FAST-LIO 节点即生效
roslaunch fast_lio mapping.launch
```

## 验证日志

运行时应该看到：
```
Initialization complete: Building ikdtree with 2000 points from 1.00 seconds of data
```

## 故障排除

| 现象 | 原因 | 解决方案 |
|------|------|--------|
| 没有看到初始化日志 | 配置未被读取或特征点不足 | 检查 YAML 参数，确保点云数据 >5 |
| 系统初始化太慢 | `init_time_s` 设置过大 | 减小到 0.5-1.0 秒 |
| ikd-tree 构建失败 | 缓冲区数据异常 | 检查点云坐标转换是否正确 |
