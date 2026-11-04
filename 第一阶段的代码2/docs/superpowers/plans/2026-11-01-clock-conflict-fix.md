# WSL时间源冲突修复

证据：独立20ms探针测得realtime ±2秒跳变而monotonic仅20ms；strace捕获systemd-timesyncd对CLOCK_REALTIME调用clock_adjtime ADJ_SETOFFSET；仅暂停该服务的95秒对照（含新WSL会话）没有时钟异常。

实现：不更改RotorTM、不替换time/Rate、不注入仿真clock。外部入口在WSL独占锁下暂停Ubuntu NTP，使用现有/dev/ptp0（hyperv）对齐宿主一次，再启动原版节点。实验结束、异常和普通中断均恢复服务原运行状态；原本未运行则不启动。缺少可信PHC或服务查询失败时拒绝启动，不能默默退化。SIGKILL/断电不能承诺finally执行，说明恢复方式。

测试：先验证缺少模块失败，再覆盖退出恢复、异常恢复、未运行服务保留、非WSL不操作；运行实际1m/s完整任务三次，并主动发起额外WSL会话；保持原有0.1秒消息年龄和0.25秒采样间隔阈值。记录每次clock环境状态，保留失败历史和全部原始数据。
