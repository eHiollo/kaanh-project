机器人现场控制器项目
====================

当前整理基线：2026-11-25，SDK 2.5.10.6。
这是现场部署目录，根目录和 program/ 的相对路径供控制器使用。

运行入口
--------
在本目录执行 sudo ./kaanhbin。
kaanhbin 是启动脚本，依次加载 joint_tracking/libtimed_aj_plan.so 和
startup_login/libkaanh_startup_login.so，
再执行原厂 kaanhbin.sdk-2.5.10.6，并转发启动参数。
默认在初始化后自动登录 Manufacturer；手动退出后不重复登录。
关闭自动登录：sudo env KAANH_STARTUP_AUTO_LOGIN=0 ./kaanhbin。

目录索引
--------
kaanh.xml / ethercat.xml：现场模型、标定、接口及总线配置。
program/：现场机器人程序及点位数据，保留原目录以便控制器读取。
startup_login/：自动登录适配、构建入口和离线测试。
runtime_recorder/：状态记录、日志解析工具和测试；默认容量上限 10 GiB。
doc/：SDK 运行资源，保留厂商原目录。
diagnostics/：诊断图片与说明。
joint_tracking/：独立全虚拟30Hz跟踪回放、接口对照、同周期采样及曲线报告；
  新增XML注册的timed_aj/timed_aj_test/timed_aj_init；实机指令见
  joint_tracking/实机测试指令.txt。虚拟回放工具保持独立。
translate_resources/：翻译源文件、编译脚本及部署语言资源。
startup_login/backup/、runtime_recorder/backup/：历史回退文件与校验记录。
kaanhbin.original、kaanhbin.sdk-2.5.10.4 及根目录 .bak：历史部署备份。
build/、log/、syslog.db：本机构建或运行产物，Git 忽略。

本仓库保留部署所需的原厂可执行文件和适配共享库；重新构建需要本机
/usr/kaanh、/usr/kaanhbot、/usr/aris 及 kaanhcode、EtherCAT 等依赖。
详细操作见 startup_login/使用说明.txt 和 runtime_recorder/使用说明.txt；
其中带日期的验收和备份说明反映当时状态，不代表当前提交的验证结果。
CLI.txt 是既有本地登录命令记录，包含认证字段，不在此重复展示。

构建与离线验证
--------------
cmake -S startup_login -B build/auto-login-sdk-2.5.10.6 -DCMAKE_BUILD_TYPE=Release -DKAANH_SDK_VERSION=2.5.10.6
cmake --build build/auto-login-sdk-2.5.10.6 -j2
ctest --test-dir build/auto-login-sdk-2.5.10.6 --output-on-failure

上述测试使用离线模型或本机临时端口，不启动现场 kaanhbin。
构建生成的共享库位于 build/ 内；部署位置为 startup_login/ 下，
构建命令本身不会替换现场部署库。

配置说明
--------
本次提交保存工作区现有现场配置，不重设标定、关节状态或 IO 行为。
现有 follower_aj 配置使用厂商 FollowerAjAbsolute2；此前讨论的
FollowerAj 直通方案尚未接入本项目。

定时跟踪现场命令
----------------
manual_en 后先 timed_aj_init --speed=5 --acceleration=25 --jerk=500，
结束后 timed_aj_test，默认A，内部回放原包完整30点，无需上游发包。
timed_aj及TimedJointClient.start()固定为A，V/A/J为代码常量，XML默认不能覆盖。
baseline/B/C仍可通过timed_aj_test显式对照；回init保留原低速设置。
原日志仅执行过前20点，后10点来自同一块预测，现按用户要求一并执行。
中止用 taj_stop，查看用 taj_status；每次换组前回init。
