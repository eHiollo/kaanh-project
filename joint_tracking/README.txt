EE当前默认：2mm/0.2°几何门控快速收尾，自动收紧内部关节候选；timed_aj不变。
最新结果results/timed-ee-fast-v2/结论.txt；EE协议包和客户端已同步。

末端入口timed_ee已实现，复用timed_aj/capture_fast。位姿m+xyzw、ee0右/ee1左。
接入说明：timed_ee接入说明.txt；隔离虚拟测量：results/timed-ee-v1/结论.txt。

实机运行时并行虚拟验证：parallel_virtual.py；用法见“虚拟并行测试说明.txt”。
独立网络/端口/运行目录，测试专用虚拟总线适配，不修改或重启实机。

2026-11-25 最新：生产timed_aj已切换capture_fast，直接接原上游模型。
0ms、端点±0.5°、速度135/162°/s、加速度450°/s²、jerk12000°/s³。
启动/UDP协议不变；状态tracking_profile=capture_fast。重启kaanhbin加载新库。
最终到位等待采用状态endpoint_tolerance_deg；新版timed_client.py已适配。
下面为历史版本记录，旧A只通过测试预设A/A40或生产delay=0.04复现。

有限时长收尾新试验：timed_aj_test --preset=capture_hold/capture_direct/capture_fast。
生产timed_aj默认仍为此前A；详细参数与离线/SDK结果见results/endpoint-capture-v1/结论.txt。

2026-11-25 0ms试验更新
---------------------
默认timed_aj与timed_aj_test改为0ms接收缓冲，因果最新目标受限跟踪。
旧40ms A可用timed_aj --delay=0.04或timed_aj_test --preset=A40复现。
增益、V/A/J上限、30Hz单发及轴映射不变；0ms并不代表末点收到时已经停稳。
离线同输入对照见results/tail-20261125/结论.txt；实机需重启kaanhbin后另测。
以下未更新段落为此前40ms版本历史记录。

UDP入口默认0.0.0.0:10000，重启后可由外部192.168.0.150:10000接入；taj_status可查绑定地址。
参考客户端支持host参数；接入协议包已同步网络说明。

当前生产timed_aj支持无限等首点、块间末点保持和续接；启动无需业务流号。
内部编号、点号及旧缓存由控制器/客户端管理；允许块间暂停，详见FluxVLA新版接入协议.txt。

外部timed_aj等待首点无超时，state=0保持当前命令位置；首点收到才开始模型时轴。
生产timed_aj已锁定A及动态上限：每臂速度135/162°/s、加速度225°/s²、J5000，
不再从XML/电机配置取V/A，不接受其他调参；位置与SDK保护仍有效。
详见fixed_a.hpp；taj_status新增parameter_policy与motion_limits可查固定值。

实机选择（2026-11-25）：已将A设为timed_aj_test、timed_aj和Python客户端默认。
上游接入使用timed_aj；地址、协议、连续块及Python示例见“上游接入说明.txt”。
给上游AI的独立协议与参数归属见“FluxVLA新版接入协议.txt”；无新增GET完成字段。
A：ω25 / 速度前馈0.8 / 带宽3Hz / 末点淡出40ms；其余上限和40ms缓冲不变。
7次实机记录、参数与选择依据：deployment-20261125-default-A/选择说明.txt。
用户反馈所有配置实机效果均好；以下ω30默认及全虚拟描述为历史阶段记录。

现场注册与独立测试已接入：实机测试指令.txt。
XML含timed_aj、timed_aj_test、timed_aj_init，支持真实轴；原虚拟测试工具仍强制虚拟。
内部测试现按用户最新选择完整30点，历史报告的20点结果不变。

30 Hz 关节目标跟踪排查（SDK 2.5.10.6）
=====================================

用户追加“自己写Plan试试”后，已进入定时Plan原型阶段。
最新离线跟踪优化见“离线跟踪优化结论.txt”和results/offline-tracking-v1/index.html。
此前离线新增带限速度前馈与末点淡出；当时保留ω30零前馈。当前现场默认已改A。
最终以实机平顺、跟手、换向与停止表现选择，jerk改善比例为参考，不设硬门槛。
此前平滑性调整见“平滑性调整结论.txt”和results/smooth40-v1/report/index.html。
平滑性历史基线40 ms、omega=30、速度/加速度前馈权重为0；此前结果按各自参数保留。
新实现、协议和结果入口见“定时Plan原型说明.txt”及results/timed40-v1/report/index.html。
当前40 ms实测结论见“定时Plan验证结论.txt”；接收积压已避开，末点过冲仍需改进。
以下内容主要记录8189ab9提交的原生接口排查阶段，原始证据保持独立。

用户当前优先级：上层只按固定频率发送绝对关节目标，每点一次，由控制器处理平顺和时序。
用户已放宽“0.666667 s的20点动作必须在0.699667 s内到位”的要求。
0.699667 s及within_deadline仅保留为原目标的诊断参考，不作为当前硬性通过条件。
主要报告实际完成用时、连续输入的延迟增长、速度/加速度波形、断流与停止行为。
位置精度也已放宽；0.1°到位等多档阈值均为辅助观测，不偷偷改变时间轴。
每个模型点只发送一次；不采用重复补发或提高重复频率的方案。

运行与结果全部是虚拟轴，不能证明真实电机的跟踪精度或没有机械振动。
原生排查阶段未修改生产配置；当前新增现场XML命令和启动器加载。
标定、原厂二进制、原登录库和生产记录器的反馈有效性定义保持原样。

文件
----
prepare.py：复制运行目录及XML，虚拟化全部14个EtherCAT从站和Modbus外设。
  保留标定、模型、轴序、运动限位、4ms周期；增加独立 follower_aj_direct。
  补全TG/direct命令的 tg / continuous_id / reinit 参数声明。
  程序复制，doc与翻译资源指向原目录；测试不会运行夹爪IO。
observer.cpp：仅用于测试的ELF采样钩子，不修改SDK轨迹或队列。
  预分配固定缓冲，RT只写内存，停止RT后由NRT输出CSV。
  记录UDP回调进入、TG插入开始/结束、普通队列加入/消费、同周期模型位置、
  电机目标、虚拟反馈、队列长度、TG剩余长度、实际moveAbsolute2调用参数。
  满缓冲会显式overflow，分析禁止据此验收。虚拟反馈单独标记有效来源。
client.py：ARIS 40字节头+JSON；UDP9999 motor_pos为十二轴角度；
  命令/GET走5867，长Plan单独走5888，避免结束回复混入GET。
trajectory.py：20点30Hz原始时间轴、历史实测发包、60Hz重复、自然三次样条。
  125/250Hz样条额外发送一次精确末点，记录时间，不改变0.666667s窗口。
  C²只在样条各段内部成立，末点保持的速度跳变明确报告，不宣称整个动作C²。
  构造多块通过上一块末段延续方向平移样例，明确为合成数据，不是新模型输出。
  另提供--block-pattern bounded_sine，用样例位移幅度生成有界周期轨迹，验证长时间输入；
  它不是实际模型输出，参考p/v/a在块边界连续，首尾接保持的动态需单独观察。
replay.py：SDK初始化/使能确认；单个目标交给原生Absolute2作初始衔接；
  固定绝对deadline发包；末点保持；确认停止后重启；故障时停止并留证。
  增加加速度对照时，先确认虚拟实例Disabled/Stopped，再写入和回读完整配置。
suite.py：每组独立SDK实例，隔离未消费TG历史和UDP积压。
  早期共享实例实验仅作为故障发现记录，不能用于候选接口优劣验收。
  默认跳过historical/repeat60；只有显式--include-historical-controls才回放旧对照。
analyze.py：同一CLOCK_MONOTONIC，不对齐/平移误差。分别报告原始点时刻误差、
  原始零阶保持参考、样条参考；0.01/0.1/0.3/0.5/1°到位及低速停止时刻。
  到位需持续40ms；停止另要求十二轴速度<=0.5°/s。它们是观测阈值，
  不能凭放宽容差掩盖轨迹延时。覆盖不足/周期不连续不会产生通过结论。
  within_deadline还要求全部目标已进入SDK路径；position_within_deadline仅描述位置接近。
  settled_within_deadline另外要求低速停止，不能把最后目标尚未处理时的接近当作执行完成。
report.py：生成中文HTML报告、总览图和每轴曲线链接。
data/：原ZIP、完整解包样例及校验。source_audit.py恢复历史事件证据。

构建（不替换现场部署文件）
--------------------------
cmake -S joint_tracking -B build/joint-tracking -DCMAKE_BUILD_TYPE=Release
cmake --build build/joint-tracking -j2
python3 -m venv build/joint-tracking-venv
build/joint-tracking-venv/bin/pip install -r joint_tracking/requirements.txt

当前机器初始缺ensurepip，使用build/get-pip.py在上述独立venv内安装pip；
没有把分析依赖装入控制器SDK或系统Python。依赖版本见requirements.txt。

离线检查
--------
build/joint-tracking-venv/bin/python -m unittest discover -s joint_tracking -p 'test_*.py' -v
ctest --test-dir build/auto-login-sdk-2.5.10.6 --output-on-failure
build/joint-tracking-venv/bin/python joint_tracking/source_audit.py

虚拟回放（需要本机控制器运行权限；只在独立目录运行）
--------------------------------------------------
sudo -n build/joint-tracking-venv/bin/python joint_tracking/replay.py build/example-result --mode raw30 --percent 100
sudo -n build/joint-tracking-venv/bin/python joint_tracking/suite.py build/example-suite
# 选择组：在suite命令后加 --only direct_raw30 absolute_raw30_p100
# 单组改变加速度：replay.py命令后加 --motor-acc 1000
# 指定接口：--interface follower_aj_tg 或 follower_aj_direct
# 指定外部样条：--mode spline --hz 60 / 125 / 250
# 注：样条是诊断对照，最终目标仍是上层只按固定频率发送目标。
# 旧的重复发送对照只供复核：--include-historical-controls（不属于候选方案）

启动前读取全虚拟标记、资源和端口（502、5867、5888、5999、6789、8001、9998、9999）。
端口检查遇到占用立即退出，不杀已有进程；根目录模型文件不能作为测试启动配置。
启动检查与使能等待单独计时，不算动作执行时间。
测试进程通过专用jt_finish停止RT、保存后退出；兜底只终止自己创建的Popen子进程。
禁止把测试observer部署到现场启动脚本。

本次正式回放命令与分析
----------------------
sudo -n build/joint-tracking-venv/bin/python joint_tracking/suite.py joint_tracking/results/fresh-v1
build/joint-tracking-venv/bin/python joint_tracking/analyze.py joint_tracking/results/fresh-v1/absolute_raw30_p100
build/joint-tracking-venv/bin/python joint_tracking/report.py joint_tracking/results/fresh-v1

本次38组包括最新单次发送要求前已完成的重复发送历史对照。
按旧目录完整复现需增加--include-historical-controls；新测试默认不会执行它们。
其中absolute_raw30_acc2500在旧脚本初始衔接阶段未达到0.008°检查，未进入计时动作。
当前脚本统一以250°/s²完成初始衔接，再改变测试加速度；
absolute_raw30_acc2500_after_init是修正流程后的有效计时对照，不冒充同一次运行。
追加的absolute_raw30_blocks10平移样例越过J10正限位，SDK报-503；
该组保留为超限故障证据，不用于评价连续流性能。
absolute_raw30_bounded_blocks10和tg_raw30_bounded_blocks10采用有界正弦构造，
参考位置/速度/加速度均在模型限制内；不是实际连续模型输出。
三个原生接口的主对照已用最新版单次初始化/单次动作点/单次重启目标脚本重新采集。
其他旧组的动作本身也是逐点单次发送，但末尾重启探针曾发送8次保持值；
这些探针均在main_end_s之后，未参与动作误差或到位统计。

原始记录位于results/fresh-v1/records.tar.gz；从仓库根目录解包：
tar -xzf joint_tracking/results/fresh-v1/records.tar.gz -C joint_tracking/results/fresh-v1
再运行analyze.py或report.py。压缩包包含各组原始CSV、发送日志、虚拟XML、配置清单、
轨迹NPZ和运行参数；manifest.json记录压缩包和原始文件校验值。
results/fresh-v1/report/index.html和PNG无需解包即可查看。
完整性检查和汇总：
build/joint-tracking-venv/bin/python joint_tracking/verify_results.py joint_tracking/results/fresh-v1
该检查会生成summary.csv与verification.json；完整性通过不等于运动性能通过。
记录的monotonic_ns为同一台主机同一CLOCK_MONOTONIC；原模型点时刻不改动。
原始事件不包含历史启动命令的完整有效参数，报告明确区分“部署默认10%”、
“参考项目配置12%”与“历史当天实际参数未知”。

参考项目
--------
https://github.com/eHiollo/FluxVLA/tree/inference_1118
本地只读克隆build/reference-FluxVLA，commit 3d506838e95ffcad22a602d28667d7deb75013af。
其udpFollower.cpp是参考源码，不等于当前部署SDK实现；必要行为用当前库实测。
本次按用户 /subagents 指令使用子代理完成参考流程核对、反汇编对照与独立测量审查。
