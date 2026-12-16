# Slingshot3D 三维物理实验台

在一个 Swing 窗口中观察刚体碰撞、软块形变和水粒子运动。按 **L** 可进入双球落体实验，记录两种材料的反弹曲线。

## 运行与编译

完整解压后，使用带图形界面的 Java 17 或更高版本。程序和三张天空贴图均在 **Slingshot3D.jar** 内，可以离线演示。

1. 如果电脑已用 Java 打开 JAR 文件，双击 **Slingshot3D.jar**。
2. 如果双击后打开了压缩软件或没有窗口，在解压目录中打开终端，输入 `java -jar Slingshot3D.jar`。可用 `java -version` 检查当前 Java 版本。
3. 从源码运行时，在 IDE 中选择 JDK 17 或更高版本，将 `src` 设为源文件夹，项目根目录设为工作目录，启动 `com.slingshot3d.Main`。源码编码为 UTF-8，使用标准 Java 和 Swing。

![三态靶场](docs/screenshots/overview.png)

## 水池后壁与池沿

第二关按 **4** 切换至水池特写。选择软块，在后壁附近的地面位置添加物体。也可以把木箱和软块连续添加在池角，按空格暂停，再按 **N** 单步观察。物体可以从池沿上方越过，池壁会挡住低位运动的物体。

下图来自同一个落块实验。第二关在 x = 2 m、z = 20 m 处添加一个软块，运行 90 步，在 1.50 秒记录画面。

| 仅检查软块角点 | 检查变形后的整体轮廓 |
|---|---|
| ![原接触模型](docs/screenshots/pool-rim-before.png) | ![修正后的接触模型](docs/screenshots/pool-rim-after.png) |

[池壁测试记录](docs/pool-wall.csv) 与 [原模型对照记录](docs/pool-wall-before.csv) 包含同一组 64 项测试，具体输入与判据见 [实现说明](docs/SPEC.md)。

## 第三关怎么观察

1. 点击 **3 多米诺塔**，再点 **重置并演示**。程序会重新加载第三关，使用默认重力、铁球和 30° 仰角，切换到骨牌特写。演示与手动释放使用相同的物理计算。
2. 按 **X** 切换四分之一速度，按空格暂停，再按 **N** 逐步看。特写视角只统计曾经倾倒至少 45° 的骨牌。其他视角统计全关全部目标，还包括木箱与浮标。
3. 手动操作时，点 **重置当前关卡** 回到射手视角。释放后按 **4** 观察。比较球碰到牌的中央、上沿和侧边时，牌底滑动与牌身转动的区别。按 **1** 返回。
4. 五张牌按珊瑚红、金黄、青绿、蓝、紫排列。上半面的点数从一到五，可在交叠时辨认不同的牌。配色集中在 SceneColors.java，右侧采用 Swing 原生浅色控件。

[初始排列](docs/screenshots/domino.png)　[倾倒过程](docs/screenshots/chain.png)　[落稳状态](docs/screenshots/settled.png)

![第三关的骨牌连锁](docs/screenshots/chain.png)

## 第四关怎么观察

选择 **4 软墙攻防**，按 **4** 切换到软墙特写。按 **1** 回到射手视角，释放球后再按 **4**，观察软块受挤压和回弹。也可在下拉框中选软块，连续点击同一片场地，观察相邻块如何分开落稳。

[软墙初始位置](docs/screenshots/wall.png)　[撞击软墙](docs/screenshots/wall-hit.png)　[水池中的软块](docs/screenshots/water-soft.png)

## 播放速度

自由场景默认 **1.25×**。右侧可切换为实时 **1×**、慢放 **0.25×** 或 **1.5×**。按 **X** 慢放，再按一次恢复原倍率。切换场景时退出慢放。双球实验默认按 **1×** 播放，曲线和 CSV 使用仿真时间。改变播放速度不改变重力、碰撞参数和每一步的时长。

## 其他演示

- 在三态靶场观察右侧的 14 个实体和 360 个水粒子。一个水池仅占实体列表中的一个位置。在“点击地面/随机生成”下拉框里选择类型，再点击场地，观察节点和弹簧数如何变化。
- 水池场景下按 4 看入水与漂浮，按 X 切换四分之一速度。切换到多米诺塔或软墙攻防，按空格暂停、N 单步，观察碰撞前后的位移和应变。
- 按 L 进入双球实验。两球从球底距地面 3 米处同步释放，默认重力下 4 秒采样完成并自动暂停。按 R 重做。若要保留数据，请在重新释放、切换场景或改变重力前导出 CSV。拖动重力滑块会在松手时清空曲线并暂停，按空格开始下一组。
- 观察两球的首次反弹。忽略空气阻力时，理论首跳高度等于初始高度乘以恢复系数的平方。采样时刻不一定正好落在最高点。

![双球实验](docs/screenshots/drop.png)

## 控制

| 操作 | 功能 |
|---|---|
| 左键向下拖球并释放 | 自由场景中预览轨迹并释放。侧视下向左下拖动，Esc 取消。预测点表示未遇到障碍的运动。 |
| 鼠标滚轮或上下方向键 | 瞄准时调仰角，平时滚轮缩放。侧视拉伸方向由鼠标决定。 |
| 左键点击场内地面 | 在 z ≥ 3 m 的区域添加选定物体。场内最多保留 80 个实体。 |
| 右键拖动 | 旋转视角 |
| 中键或 Shift + 右键拖动，W/A/S/D | 平移 |
| 1 / 2 / 3 / 4 | 射手、侧视、全景、特写。第一、二关看水池，第三关看骨牌，第四关看软墙。选择视角会退出追踪。 |
| F / X / T | 追踪小球、慢放、切换材料 |
| 空格 / N | 暂停或继续、单步并保持暂停 |
| L / R | 切换模式、装填或重新释放双球 |

## 交付内容

- [Word 课程报告](Slingshot3D_Report.docx)　按五章组织，表 1 逐条说明八项课程要求的实现和验证方法。
- [实验数据](docs/drop-earth.csv)　默认重力下 241 条记录，含初始时刻。
- [技术说明](docs/SPEC.md) 和 [类图源码](docs/class_diagram.puml)。
- [测试日志](docs/test-results.txt) 和 [早期版本对照计时](docs/benchmark.txt)。早期对照仅覆盖物理步，本次分段计时见下文。
- `src/com/slingshot3d/` 含 24 个 Java 源文件。测试目录提供 SelfTest、RegressionTest、DominoTest、SoftContactTest、SoftSweep、Preview、Benchmark、WaterExperiment、FrameBenchmark、WindowRate、PoolWallTest。
- [水池特写](docs/screenshots/pool.png) 和 [完整曲线](docs/screenshots/result.png)。离线截图不显示实时帧率。
- [骨牌输入对照](docs/domino-sweep.csv)　每组运行 6 秒，记录倒牌数、最大重叠、最低角点高度和回滚次数。
- [软块密集添加对照](docs/soft-sweep.csv)　第二关和第四关各 12 组，记录软块中心间距、最大应变和回滚次数。

## 命令行复现

在项目根目录使用 JDK 17 或更高版本。第一行编译源码和测试，第二行从编译结果启动窗口。关闭窗口后可以继续运行测试。

```text
javac --release 17 -encoding UTF-8 -d build src/com/slingshot3d/*.java test/*.java
java -cp build com.slingshot3d.Main
java -cp build com.slingshot3d.SelfTest
java -cp build com.slingshot3d.RegressionTest
```

以下命令依次输出 24 组软块试验、66 组骨牌试验和第二关的物理步计时。最后一行用发布版离线生成第四关特写，关卡与视角编号均从 0 开始。

```text
java -cp build com.slingshot3d.SoftSweep
java -cp build com.slingshot3d.DominoTest
java -cp build com.slingshot3d.Benchmark
java -jar Slingshot3D.jar --snapshot wall.png 3 3 idle 1
```

## 复现报告第四章的实验

在根目录完成上述编译后，可分别运行以下三个测试。

```text
java -cp build com.slingshot3d.WaterExperiment
java -cp build com.slingshot3d.FrameBenchmark
java -cp build com.slingshot3d.WindowRate
```

命令默认在当前目录分别生成 water-local.csv、frames-local.csv 和 window-local.csv。再次运行会更新相应本地记录，保留 docs 中随报告提交的样本。也可在类名后追加一个输出文件名。

- [双球入水](docs/water.csv)　水池含 300 个粒子，静水面高 1.40 米。两球球心初始高度均为 1.50 米，水平相距 3 米。每个物理步记录两球球心高度，含起点共 601 行数据。
- [分段计时](docs/frames.csv)　对第二、三、四关各预热 180 步，再分别记录 3 轮，每轮 180 步。每帧推进一个物理步，随后在 1260 × 766 的图像上绘制完整界面。每关共 540 行。统计方法见报告表 6。
- [实时帧率](docs/window.csv)　需要桌面环境。测试将 Swing 窗口移至屏幕外，按默认 1.25 倍速运行。每关先运行约 1.1 秒，随后每隔 0.6 秒读取一次窗口的帧率统计值，记录 8 次后切换场景。测试结束时窗口自动关闭。

两组计时都使用各关的特写视角。第二关使用 24° 仰角与 250 像素竖直拖动量，第三关运行“重置并演示”，第四关使用 30° 与 200 像素。计时数据会随电脑配置、图形环境和负载变化。

## 素材

沿用原项目的三张天空全景图。原项目标注来源为 [Poly Haven](https://polyhaven.com/hdris)，素材名为 belfast_sunset_puresky、kloofendal_48d_partly_cloudy_puresky、kloppenheim_02_puresky，许可为 CC0。
