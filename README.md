![TrafficRiskLab — microscopic traffic simulation](docs/overview.svg)

<h1 align="center">TrafficRiskLab · 交通风险仿真实验室</h1>
<p align="center">用同一组车辆和道路，比较不同响应时间下的跟车间距、冲突与通行结果。</p>
<p align="center"><b>Python 3.10+</b>　 · 　<b>SUMO / TraCI</b>　 · 　<b>MIT</b>　 · 　<a href="docs/README.en.md">English</a></p>

<p align="center"><a href="#quickstart">快速运行</a>　 / 　<a href="#results">实验结果</a>　 / 　<a href="#scenarios">场景索引</a>　 / 　<a href="docs/experiments.md">复现指南</a></p>

**如果前车突然减速，后车晚两秒响应，会少多少空间？** 从一个双车实验开始，再尝试路口横穿、窄路会车和左转冲突。仓库还保留了事故采集、轨迹回放、联合仿真和风险评价的研究脚本。

<a id="quickstart"></a>
## 快速运行

安装 [Eclipse SUMO](https://sumo.dlr.de/docs/Downloads.php) 和 Python 3.10+，将 SUMO 的 `bin` 加入 PATH。设置 `SUMO_HOME` 指向 SUMO 安装目录，或在 Python 环境中安装匹配版本的 `traci` 和 `sumolib`。双车实验优先使用 `SUMO_HOME/tools`。

```bash
git clone https://github.com/irun-plus/TrafficRiskLab.git
cd TrafficRiskLab
sumo --version
python demo/compare.py
```

想看车辆运动，可以运行 `python demo/compare.py --gui`。程序依次运行两个工况，每次在 `demo/runs/` 下创建独立目录，写入两条逐步轨迹和一份 `summary.json`。无需 CARLA、通信服务或额外地图。

<a id="results"></a>
## 两秒之差

![仿真间距曲线。较早响应组最终保持 19.5 米，延迟响应组在 5.45 秒检测到碰撞。](docs/gap.svg)

| 后车响应延迟 | 首次检测到碰撞 | 最小带符号净间距 | 记录结束 |
| --- | --- | ---: | ---: |
| 0.5 s | 未检测到 | 19.50 m | 10.00 s |
| 2.5 s | 5.45 s | −0.25 m | 5.45 s |

两车初速 20 m/s，初始净间距 27 m。前车在第 2 秒开始减速，3 秒内降至 5 m/s。两组后车执行相同的减速曲线，仅改变开始时刻。图表取自 SUMO 1.27.0、种子 7、步长 0.05 s 的合成实验。负值表示本步采样时车身纵向重叠。发生碰撞后该组停止采样。

> 这是受控轨迹实验。脚本显式控制速度，关闭了部分默认安全约束。两个工况只演示响应延迟对本例的影响，不能推断真实道路事故率、制动安全距离或车联网系统效能。

<a id="scenarios"></a>
## 从一个场景开始

| 入口 | 观察重点 | 命令行复测 |
| --- | --- | --- |
| [双车跟驰](demo/compare.py) | 改变后车响应时间，比较净间距 | 两组轨迹已生成 |
| [06 · 横穿](scene6/collect_accident_data_rou) | 观察车辆与行人的交互 | 完成 120 s |
| [11 · 窄路会车](scene11/control_yield.py) | 停车等待、让行、回到原行驶位置 | 恢复通行，SUMO 报告 0 次碰撞 |
| [12 · 交叉口](scene12/risk_left_collision.py) | 在四个方向构造左转与直行冲突 | 4/4 组触发预设碰撞 |

```bash
sumo -c scene6/collect_accident_data_rou/simulation.sumocfg
python scene11/control_yield.py --nogui
python scene12/risk_left_collision.py --no-gui
```

[查看 13 类场景与运行条件 →](docs/experiments.md)

其余目录按研究场景归档，包含 [高速公路事故](scene5)、[匝道汇入](scene8)、[窄桥交替通行](scene13) 等控制和评价方法。部分入口需要自备匹配的路网、外部仿真服务或通信工程。真实地图、采集数据与历史实验记录未随库发布。

## 程序如何协作

```mermaid
flowchart LR
    A[路网与车流] --> B[SUMO]
    B <-->|TraCI| C[Python 场景控制]
    C --> D[轨迹与事件]
    D --> E[安全 · 效率 · 舒适性]
    B <-->|可选| F[Veins / OMNeT++]
    B -->|可选同步| G[CARLA]
```

建议从 [响应延迟对照](demo/compare.py) 读起，再看 [预警后制动和放行](scene12/scene12_braking.py) 以及 [事件评价](scene12/risk_left_collision_eval_omnet.py)。判断任务成功时，还要检查车辆是否在观察窗口内完成通行。仅凭一次无碰撞记录无法判断预警是否有效。

## 许可与贡献

项目自有代码采用 [MIT](LICENSE)。CARLA 等上游组件的说明见 [第三方声明](THIRD_PARTY_NOTICES.md)。提交实验问题时请附软件版本、运行命令和可复现的合成输入，勿附个人信息、私有路网或原始采集记录。
