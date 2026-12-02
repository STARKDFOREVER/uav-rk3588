# RK3588 无源码 `.deb` 封装与板载自启服务迁移操作手册

> **核心原则**：明天客户演示前**不要动飞机上的任何文件或服务**。演示结束后，再按本手册操作，整个切换过程约 **5 分钟**，且可零风险回滚。

---

## 0. 你现在手里有什么（已为你准备好）

本目录 `delivery-kit/` 下已准备好（未改动原始 `uav-rk3588-FinalTestRunnable` 备份）：

1. `uav-rk3588-final-src.tar.gz`：干净的源码归档（来自 `uav-rk3588-FinalTestRunnable`，已剔除 400 MB 历史日志与 `.build` 缓存，且内置了 `packaging/` 打包目录），供内部永久存档或新开发板重编。
2. `packaging/`：`.deb` 封装工具包，内含：
   - `build_deb.sh`：一键生成 `uav-onboard_<version>_arm64.deb`
   - `runtime/start_onboard.sh`、`setup_lidar_network.sh`：与实飞验证版一致的启动与网口脚本（路径已完全解耦源码目录）
   - `runtime/uav-onboard-configure`：新机一键绑定用户/网口/串口的命令
   - `systemd/uav-lidar-ptp.service`、`uav-onboard.service`：完整移植的开机自启服务
   - `debian/preinst`、`postinst`、`prerm`、`postrm`：自动保留原有运行用户、自动迁移 `/etc/uav-onboard.env` 与 `mission.kml`

---

## 1. 演示完成后：在 RK3588 上打包 `.deb`

把本机的 `delivery-kit/packaging/` 目录拷到 RK3588 的 `/home/cat/uav-rk3588/packaging/`（或传 `uav-rk3588-final-src.tar.gz` 到任意临时目录）。

### 推荐方式 A：零风险复用已演示通过的二进制（最推荐）

**不重编一行业务代码**，直接拿板上刚演示通过的 `.build/onboard/onboard_main`，在临时副本上执行 `strip --strip-all` 去符号表后打包：

```bash
cd /home/cat/uav-rk3588
chmod +x packaging/build_deb.sh
bash packaging/build_deb.sh --reuse-binary --version 1.0.0 --out /tmp
```

> 产物：`/tmp/uav-onboard_1.0.0_arm64.deb`（内含 `onboard_main` 二进制已剥离符号表，不含任何源码）。

### 方式 B：彻底重编加固版（以后改源码发新版本，或想抹除 SDK 里的 `/home/cat/...` 路径字符串时用）

会自动加上 `-fvisibility=hidden -ffile-prefix-map=...` 重编 Release 并 `strip`：

```bash
cd /home/cat/uav-rk3588
bash packaging/build_deb.sh --rebuild --version 1.0.0 --out /tmp
```

> **重要**：打包完成后，先把 `/tmp/uav-onboard_1.0.0_arm64.deb` 拷贝一份回你自己的电脑留档！

---

## 2. 在当前 RK3588 上安装 `.deb` 并平滑迁移自启服务

直接执行安装命令（**无需卸载旧服务，安装包会自动接管**）：

```bash
sudo apt install -y /tmp/uav-onboard_1.0.0_arm64.deb
```

安装过程中会自动完成以下迁移：
1. `preinst` 自动读取旧 `/etc/systemd/system/uav-onboard.service` 里的 `User=cat`，写入 `/etc/systemd/system/uav-onboard.service.d/user.conf` 保持运行用户不变；
2. 将二进制与运行脚本安装到 `/opt/uav-onboard/bin/`，配置文件释放到 `/etc/uav-onboard/`；
3. 更新 `/etc/systemd/system/uav-lidar-ptp.service` 和 `uav-onboard.service` 指向 `/opt/uav-onboard/`；
4. 自动把原 `/home/cat/uav-rk3588/missions/mission.kml` 复制到 `/var/lib/uav-onboard/missions/mission.kml`，并更新 `/etc/uav-onboard.env` 中的 `UAV_KML`（同时保留原有 `UAV_SERIAL`、`UAV_LIDAR_IFACE`、`UAV_BAUD`、`UAV_MODE` 并生成 `.pre-deb` 备份）；
5. 自动执行 `systemctl daemon-reload`、启用并重启两个开机自启服务。

---

## 3. 删源码前的验证（确认服务已彻底脱离源码目录）

先**不要删 `/home/cat/uav-rk3588`**，先检查服务状态和进程路径：

```bash
# 1. 检查两个服务都已开机自启且处于 active (running)
systemctl is-enabled uav-lidar-ptp.service uav-onboard.service
systemctl status uav-lidar-ptp.service uav-onboard.service --no-pager -l

# 2. 确认运行的是 /opt/uav-onboard/bin/onboard_main，且命令行参数不再引用 /home/cat/uav-rk3588
ps -ef | grep onboard_main

# 3. 检查 /etc/uav-onboard.env 与最新日志
cat /etc/uav-onboard.env
ls -la /var/log/uav-onboard/latest
journalctl -u uav-onboard.service -n 40 --no-pager
```

确认日志正常进入 `WAIT_OFFBOARD`（`pose=1 sync=1 ptp=1`）且不再引用 `/home/cat/uav-rk3588` 后，**就可以安全清理源码了**：

```bash
# 删除板载源码目录、临时安装包与命令历史
rm -rf /home/cat/uav-rk3588 /tmp/uav-onboard_*.deb
history -c && rm -f ~/.bash_history
```

最后做一次**断电/重启验收**：

```bash
sudo reboot
```

重启后不登录任何终端，等 30 秒再 SSH 进去检查：

```bash
systemctl status uav-lidar-ptp.service uav-onboard.service --no-pager
ls -la /var/log/uav-onboard/latest
```

---

## 4. 交付到一台“全新 RK3588 板子”上的操作步骤

以后拿到全新的 RK3588（同款 Debian 11），**全程无需放任何源码，也无需装 `cmake`/`g++`**：

```bash
# 1. 安装 .deb（自动拉起 libyaml-cpp0.6、libxml2、linuxptp、iproute2 依赖）
sudo apt-get update
sudo apt-get install -y ./uav-onboard_1.0.0_arm64.deb

# 2. 查看本机网口与飞控串口
ip -br link show
ls -l /dev/serial/by-id/

# 3. 一键绑定运行用户、雷达网口和飞控串口，并启动开机自启服务
sudo uav-onboard-configure <运行用户如cat> <雷达网口如eth0> <飞控串口如/dev/serial/by-id/...>

# 4. 放入航线 KML
cp mission.kml /var/lib/uav-onboard/missions/mission.kml
```

---

## 5. 交付后日常运维：改巡航高度、换航线、看日志、升级版本

| 日常操作 | 命令 / 路径 |
| --- | --- |
| **修改巡航高度等参数** | 编辑 `/etc/uav-onboard/onboard.yaml` 中的 `mission_input.constant_alt_m`（若超过 10 m 同步调大 `map.virtual_ceiling_height`），再执行 `sudo systemctl restart uav-onboard.service` |
| **更换航线 KML** | 原子覆盖 `/var/lib/uav-onboard/missions/mission.kml`，执行 `sudo systemctl restart uav-onboard.service` |
| **修改串口/网口绑定** | 编辑 `/etc/uav-onboard.env` 或重跑 `sudo uav-onboard-configure ...` |
| **查看实时运行日志** | `journalctl -u uav-onboard.service -f` 或查看 `/var/log/uav-onboard/latest/` |
| **未来升级新版本 `.deb`** | `sudo apt install ./uav-onboard_1.0.1_arm64.deb`（`/etc/uav-onboard/*` 已登记为 `conffiles`，不会静默覆盖现场已调好的高度/外参） |
