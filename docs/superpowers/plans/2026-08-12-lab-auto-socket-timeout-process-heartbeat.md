# Lab_Auto 采数超时与进程监控 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在不改变 Lab_Auto 的 3 台设备、48 轴、6 台激光和三种采集策略合同的前提下，避免 PLC/激光 `recv()` 无限阻塞，并让主进程发现已退出或超过 60 秒无响应的关键子进程。

**Architecture:** PLC 与激光通信层负责一次请求、绝对期限内分段接收和失败断连；四类关键子进程负责刷新共享心跳；wxPython 主进程负责创建、注册、检查心跳并在故障时执行一次性有界停机。通信和心跳机制参考 `D:\SHHC` 已验证实现，但逐段适配 Lab_Auto 的进程参数和三种策略，不整文件覆盖。

**Tech Stack:** Python 3.11/3.12、multiprocessing、socket、wxPython、TOML、NumPy、Cython/setuptools。

## Global Constraints

- socket 单次接收等待 50ms，最多 3 个时间片，总等待约 150ms；每个业务周期只发送一次请求。
- 150ms 后本事务失败并断开重连；PLC 本周期不再规划/发送，激光本周期不在重连后再次扫描。
- 子进程心跳周期 1 秒，无响应阈值 60 秒。
- 配置项带中文说明，代码保留相同默认值并拒绝非正数。
- 不自动单独重启子进程；退出或无响应时停止全部关键子进程并报警。
- 不修改 MachineConfig1/2/3、48 轴帧协议、MachineAxisMap、运动规划、喷枪策略、点云坐标系、工件 FIFO 和队列数据格式。
- 不连接现场 PLC/激光，不执行运动测试，不向 `tests/` 增加现场长期测试；按项目规则使用一次性假 socket、假心跳、假进程脚本完成红—绿验证。
- 用户已明确授权直接在 `main` 分支实施。

---

### Task 1: 配置与 socket 有界接收

**Files:**
- Modify: `model/tomls/ReadDataConfig.toml`
- Modify: `model/plc/PlcCommon.py`
- Modify: `model/lidar/LidarCommon.py`

**Interfaces:**
- Consumes: `socket_recv_poll_timeout_ms: number`、`socket_recv_max_attempts: int`。
- Produces: `BasePlc._read_data(...) -> bytes`、`BaseLidar._read_data() -> bytes` 在完整响应时立即返回；达到绝对期限抛出 `socket.timeout`；结束时恢复 socket 原 timeout。

- [ ] **Step 1: 运行一次性失败验证**

用不连接硬件的假 socket 分别替换 PLC TCP socket 和激光 socket。假 socket 的前两个 `recv()` 抛出 `socket.timeout`，第三次返回完整帧；期望方法只发送一次并在第三个时间片成功。当前实现会在第一次超时直接失败，或缺少超时配置属性，因此验证必须失败。

```python
fake.responses = [socket.timeout(), socket.timeout(), complete_frame]
assert component._read_data(...) == complete_frame
assert fake.send_count == 1
assert fake.timeout == original_timeout
```

- [ ] **Step 2: 增加配置和构造校验**

在 `ReadDataConfig.toml` 的连接参数区增加四个带中文行尾说明的配置：

```toml
socket_recv_poll_timeout_ms = 50          # Socket单次接收等待时长，单位毫秒；只等待响应，不重复发送请求
socket_recv_max_attempts = 3              # 单次通信最多等待3个接收时间片，总超时约150毫秒
process_heartbeat_interval_s = 1          # 子进程正常运行时更新共享心跳的最小间隔，单位秒
process_unresponsive_timeout_s = 60       # 主进程判定子进程无响应的心跳超时阈值，单位秒
```

PLC 和激光构造函数读取前两个值，转换为秒，并在任一值 `<= 0` 时抛出 `ValueError("Socket接收超时配置必须为正数")`。

- [ ] **Step 3: 实现绝对 deadline 接收**

两个 `_read_data()` 均使用：

```python
deadline = time.monotonic() + poll_timeout_s * max_attempts
previous_timeout = active_socket.gettimeout()
try:
    active_socket.sendall(request)
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise socket.timeout(...)
        active_socket.settimeout(min(poll_timeout_s, remaining))
        try:
            chunk = active_socket.recv(4096)
        except socket.timeout:
            if time.monotonic() >= deadline:
                raise
            continue
        if not chunk:
            raise ConnectionError(...)
        buffer.extend(chunk)
        if complete(buffer):
            return bytes(buffer)
finally:
    active_socket.settimeout(previous_timeout)
```

UDP 分支保留 `recvfrom()`；`disconnect()` 关闭后将对应 socket 引用设为 `None`。

- [ ] **Step 4: 运行一次性通过验证**

验证立即响应、两次超时后第三次成功、连续超时约 0.15 秒失败、请求仅发送一次、空块视为断连、原 timeout 恢复、`disconnect()` 清空引用。

- [ ] **Step 5: 提交通信层**

```powershell
git add -- model/tomls/ReadDataConfig.toml model/plc/PlcCommon.py model/lidar/LidarCommon.py
git commit -m "fix: 为采数socket增加有界接收"
```

### Task 2: 心跳工具及四类子进程接入

**Files:**
- Create: `model/utils/ProcessHeartbeat.py`
- Modify: `control/PlcCommunicationProcess.py`
- Modify: `control/LidarAcquisitionProcess.py`
- Modify: `control/DataProcessingProcess.py`
- Modify: `control/DataProcessWorker.py`

**Interfaces:**
- Consumes: `multiprocessing.Value('d', ...)`、`heartbeat_interval_s: float`。
- Produces: `ProcessHeartbeat.touch(force=False) -> None`、`sleep(seconds) -> None`、`keep_alive(max_duration_s=30.0)`；四类进程构造函数新增可选 `heartbeat=None` 和 `heartbeat_interval_s=1.0`。

- [ ] **Step 1: 运行心跳工具失败验证**

一次性脚本导入 `model.utils.ProcessHeartbeat`，验证强制刷新、频率限制、等待期间刷新和最长 30 秒有限租约接口。当前模块不存在，验证必须因导入失败。

- [ ] **Step 2: 实现轻量心跳工具**

`touch()` 使用 `time.monotonic()` 写入共享双精度值；`sleep()` 将长等待分割为不超过心跳间隔的小段；`keep_alive()` 使用 daemon 线程在有限租约内刷新，退出上下文时停止线程并最终刷新一次。共享值使用 `multiprocessing.Value` 默认同步锁，不使用 `lock=False`。

- [ ] **Step 3: 接入 PLC 进程**

`PlcCommunicationProcess.__init__()` 和 `create()` 增加兼容的可选心跳参数。`run()` 启动强制刷新；主循环每轮刷新。将 `_update_plc_data()` 明确改为 `-> bool`：成功返回 `True`，通信异常处理/重连后返回 `False`；主循环收到 `False` 立即 `continue`，禁止旧 PLC 数据进入运动规划或发送。重连等待使用 `self._heartbeat.sleep(10)`。

- [ ] **Step 4: 接入激光进程**

`LidarAcquisitionProcess` 增加兼容心跳参数，在启动、采集循环、扫描前后和重连循环刷新。现有 `time.sleep(1/0.1/10)` 改为心跳等待。扫描失败时先安全断开旧 socket，再调用现有重连；重连成功只恢复连接，本周期返回空点云，不立即再次 `scan()`。

- [ ] **Step 5: 接入完整工件处理和调试回放**

`DataProcessingProcess` 在启动、队列循环及 `DataFindBlocks.start_process()` 前后刷新；空队列/异常等待改为心跳等待。`DataFindBlocks` 计算期间不使用无限 guardian。

`DataProcessWorker` 在启动和循环刷新；大文件 `np.loadtxt()`、分帧和分组使用 `with self._heartbeat.keep_alive(max_duration_s=30):`；调试等待使用心跳等待。保留现有构造参数顺序和数据路径逻辑。

- [ ] **Step 6: 运行一次性通过验证**

验证心跳工具实值变化与间隔限制，并通过 `inspect.signature()` 检查四类进程的新参数有默认值、旧调用仍可构造。使用 `PlcCommunicationProcess.__new__` 和替代依赖验证 `_update_plc_data() == False` 时主周期不会调用下游规划入口。

- [ ] **Step 7: 提交心跳接入**

```powershell
git add -- model/utils/ProcessHeartbeat.py control/PlcCommunicationProcess.py control/LidarAcquisitionProcess.py control/DataProcessingProcess.py control/DataProcessWorker.py
git commit -m "fix: 为关键采数进程增加心跳"
```

### Task 3: wxPython 主进程监控与有界停机

**Files:**
- Modify: `control/MainFrameControl.py`

**Interfaces:**
- Consumes: `process_heartbeat_interval_s`、`process_unresponsive_timeout_s` 和每个关键子进程的共享时间戳。
- Produces: `_new_process_heartbeat()`、`_register_process(process, heartbeat)`、`monitor_subprocesses(event)`、`_handle_process_fault(title, detail)`；`on_stop(event)` 最长先等待 2 秒，必要时 kill 后再等待 1 秒。

- [ ] **Step 1: 运行主进程监控失败验证**

通过为 `wx`、`view.MainFrame` 等 GUI 依赖注入最小替代模块后导入控制器，使用 `MainFrameController.__new__()`、假进程和共享时间戳验证正常、已退出和 61 秒无响应分支。当前类缺少心跳注册和无响应处理接口，验证必须失败。

- [ ] **Step 2: 读取与校验心跳配置**

控制器初始化时读取两个心跳配置，非正数时抛出 `ValueError("子进程心跳配置必须为正数")`。初始化：

```python
self.process_heartbeats = {}
self._process_fault_handled = False
```

`_new_process_heartbeat()` 返回带默认锁的 `multiprocessing.Value('d', time.monotonic())`；`_register_process()` 同时写入进程列表和心跳映射。

- [ ] **Step 3: 覆盖全部关键进程创建路径**

正式自动模式注册激光、完整工件处理（仅对应策略）和 PLC；手动模式不创建激光；调试回放注册回放、完整工件处理（仅对应策略）和 PLC。每个进程构造时传入自己的共享值及 1 秒间隔，启动后统一 `_register_process()`。

- [ ] **Step 4: 实现无响应检查和一次性报警**

500ms 定时器先查 `is_alive()`，再计算 `time.monotonic() - heartbeat.value`。超过 60 秒调用 `_handle_process_fault()`。故障处理先将 `_process_fault_handled=True`，记录进程名和无响应秒数，调用 `on_stop(None)`，最后使用 `wx.MessageBox` 提示，防止重复定时事件反复报警。

- [ ] **Step 5: 实现有界停止**

先对所有存活进程调用 `terminate()`，再逐个 `join(timeout=2.0)`；仍存活且支持 `kill()` 时调用 `kill()` 后 `join(timeout=1.0)`。捕获单进程异常并继续停止其余进程，最后清空 `processes` 和 `process_heartbeats`。

- [ ] **Step 6: 运行主进程监控通过验证**

验证正常心跳不报警；退出进程报警一次；61 秒无响应报警一次；再次调用监控不重复报警；假进程的 join 超时参数依次为 2.0 和 1.0。

- [ ] **Step 7: 提交主进程监控**

```powershell
git add -- control/MainFrameControl.py
git commit -m "fix: 监控子进程无响应并有界停机"
```

### Task 4: 集成验证与差异边界检查

**Files:**
- Verify: Tasks 1-3 的全部 Python/TOML 文件
- Verify: `MachineConfig1.toml`、`MachineConfig2.toml`、`MachineConfig3.toml`、`MovingFrameData.py`、`MachineAxisMap.py` 未修改

**Interfaces:**
- Consumes: Tasks 1-3 的实现。
- Produces: 可解析、可编译、通信超时及心跳故障路径通过一次性回归的源码提交。

- [ ] **Step 1: 配置和语法验证**

使用工作区 Python 解析 TOML；对 9 个改动 Python 文件执行 `py_compile`。检查配置实际值为 50、3、1、60。

- [ ] **Step 2: 重跑完整一次性故障回归**

重跑 Task 1-3 的假 socket、假心跳、假进程脚本，要求全部断言通过。额外记录连续超时实测耗时，允许调度误差但必须有界，且不得接近秒级无限等待。

- [ ] **Step 3: 定向导入和已有调试回放回归**

在不启动 GUI/硬件的条件下导入通信和进程模块。因为本次改动触及 `DataProcessWorker` 且仓库已有其回归，运行 `tests/test_data_process_worker_debug.py`；不运行运动规划测试。若项目 `.venv` 失效，使用工作区 Python并临时加入项目 `.venv\Lib\site-packages`，不安装依赖。

- [ ] **Step 4: 检查设备合同和工作树**

运行 `git diff --check`、`git status --short`、`git diff --stat`。确认三份 MachineConfig 仍为 10+19+19=48 轴，SystemConfig 仍为左 3/右 3 激光，设备/运动/点云协议文件没有改动，所有改动行不超过 180 字符。

- [ ] **Step 5: 最终提交或修正提交**

若集成验证产生必要修正，只暂存计划范围内文件并以 `fix: 完善采数异常保护验证` 提交；若没有修正，不创建空提交。

- [ ] **Step 6: 进入完成审查**

使用 `superpowers:verification-before-completion` 重新运行关键验证，再使用 `superpowers:requesting-code-review` 对设计一致性和代码质量执行独立审查；仅在证据通过后报告完成。
