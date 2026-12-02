// 统一通信日志转换工具（格式仿照 261025_154738_未知.txt）
//
// 输出：
//   MM-DD HH:MM:SS:mmm <epoch_ms> [对象]:接收<- / 发送-> <数据内容> | src=<数据源码>
//
// 三条流：
//   1) [雷达]:接收<-      : --lidar scans.csv（每帧点数、帧时间跨度、雷达时间、与 RK3588 的时差、整帧标记）
//   2) [RTK/K9飞控]:接收<-: fcu_rx.bin 中的 GPS_RAW_INT/GPS2_RAW/GPS_INPUT/GPS_RTCM_DATA
//      [K9飞控]:接收<-    : fcu_rx.bin 中其余 MAVLink 报文
//   3) [RK3588]:发送->    : fcu_tx.bin（含期望位置、速度方向、发送间隔/频率）
//
// 用法：
//   mavlink_decode [fcu_rx.bin] [fcu_tx.bin] --lidar scans.csv
//                  [--chunks <csv>] [--dir rx|tx] [--out <out.txt>] [--epoch <unix_s>]

#include <mavlink/mavlink_codec.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <vector>

namespace
{

  struct Chunk
  {
    double t = 0.0;
    uint64_t offset = 0;
    uint64_t size = 0;
  };

  struct Event
  {
    double t = 0.0;          // 主机单调时钟（秒）
    bool has_abs = false;    // 雷达帧直接用 PTP 绝对时间
    double abs_epoch = 0.0;
    uint64_t order = 0;
    std::string object;      // 雷达 / RTK/K9飞控 / K9飞控 / RK3588
    std::string direction;   // 接收<- / 发送->
    std::string body;        // 解码后的内容
    std::string src;         // 原始数据源码
    std::string rate_key;    // 同 key 计算发送间隔/频率
    double dt_ms = -1.0;
    double hz = -1.0;
  };

  struct Stats
  {
    uint64_t mav_frames = 0;
    uint64_t lidar_frames = 0;
    uint64_t udp_packets = 0;
    uint64_t crc_errors = 0;
    std::vector<std::pair<uint32_t, uint64_t>> crc_by_id;
  };

  // 由雷达 PTP 时间与主机单调时钟得到 boot epoch；没有雷达时用文件 mtime 估算。
  double g_anchor = 0.0;
  bool g_anchor_set = false;
  double g_mtime_anchor = 0.0;
  bool g_mtime_anchor_set = false;

  // lidar_frames.csv: seq,offset,bytes,... -> 在 [雷达] 行里给出点云数据位置
  std::map<uint64_t, std::pair<uint64_t, uint64_t>> g_cloud_index;

  void loadCloudIndex(const std::string &path)
  {
    std::ifstream f(path);
    if (!f)
    {
      std::fprintf(stderr, "[WARN] cannot open lidar index %s\n", path.c_str());
      return;
    }
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line))
    {
      if (line.empty())
        continue;
      std::stringstream ss(line);
      std::string a, b, c;
      if (!std::getline(ss, a, ',') || !std::getline(ss, b, ',') || !std::getline(ss, c, ','))
        continue;
      try
      {
        g_cloud_index[std::stoull(a)] = {std::stoull(b), std::stoull(c)};
      }
      catch (...)
      {
      }
    }
  }

  bool endsWith(const std::string &s, const std::string &suffix)
  {
    return s.size() >= suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
  }

  std::string replaceSuffix(const std::string &path, const std::string &suffix, const std::string &rep)
  {
    if (endsWith(path, suffix))
      return path.substr(0, path.size() - suffix.size()) + rep;
    return path + rep;
  }

  std::vector<Chunk> loadChunks(const std::string &path)
  {
    std::vector<Chunk> out;
    std::ifstream f(path);
    if (!f)
      return out;
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line))
    {
      if (line.empty())
        continue;
      const size_t c1 = line.find(',');
      if (c1 == std::string::npos)
        continue;
      const size_t c2 = line.find(',', c1 + 1);
      if (c2 == std::string::npos)
        continue;
      try
      {
        Chunk c;
        c.t = std::stod(line.substr(0, c1));
        c.offset = std::stoull(line.substr(c1 + 1, c2 - c1 - 1));
        c.size = std::stoull(line.substr(c2 + 1));
        out.push_back(c);
      }
      catch (...)
      {
      }
    }
    return out;
  }

  const char *messageName(uint32_t id)
  {
    switch (id)
    {
    case 0: return "HEARTBEAT";
    case 1: return "SYS_STATUS";
    case 2: return "SYSTEM_TIME";
    case 24: return "GPS_RAW_INT";
    case 30: return "ATTITUDE";
    case 32: return "LOCAL_POSITION_NED";
    case 33: return "GLOBAL_POSITION_INT";
    case 36: return "SERVO_OUTPUT_RAW";
    case 66: return "REQUEST_DATA_STREAM";
    case 74: return "VFR_HUD";
    case 76: return "COMMAND_LONG";
    case 77: return "COMMAND_ACK";
    case 84: return "SET_POSITION_TARGET_LOCAL_NED";
    case 85: return "POSITION_TARGET_LOCAL_NED";
    case 111: return "TIMESYNC";
    case 124: return "GPS2_RAW";
    case 132: return "DISTANCE_SENSOR";
    case 232: return "GPS_INPUT";
    case 233: return "GPS_RTCM_DATA";
    case 242: return "HOME_POSITION";
    case 245: return "EXTENDED_SYS_STATE";
    case 253: return "STATUSTEXT";
    case 330: return "OBSTACLE_DISTANCE";
    default: return nullptr;
    }
  }

  bool isRtkMessage(uint32_t id)
  {
    return id == 24 || id == 124 || id == 232 || id == 233;
  }

  const char *rtkName(uint8_t fix)
  {
    switch (fix)
    {
    case 0:
    case 1: return "NO_FIX";
    case 2: return "2D";
    case 3: return "3D";
    case 4: return "DGPS";
    case 5: return "RTK_FLOAT";
    case 6: return "RTK_FIXED";
    case 7: return "STATIC_FIXED";
    default: return "UNKNOWN";
    }
  }

  std::string describe(const mavlink_message_t &m)
  {
    std::ostringstream o;
    o << std::setprecision(7);
    switch (m.msgid)
    {
    case MAVLINK_MSG_ID_HEARTBEAT:
    {
      mavlink_heartbeat_t v;
      mavlink_msg_heartbeat_decode(&m, &v);
      const uint8_t main_mode = uint8_t((v.custom_mode >> 16) & 0xFF);
      const uint8_t sub_mode = uint8_t((v.custom_mode >> 24) & 0xFF);
      o << "type=" << unsigned(v.type) << " autopilot=" << unsigned(v.autopilot)
        << " base_mode=" << unsigned(v.base_mode) << " custom_mode=0x" << std::hex << v.custom_mode << std::dec
        << "(main=" << unsigned(main_mode) << ",sub=" << unsigned(sub_mode) << ")"
        << " system_status=" << unsigned(v.system_status) << " mavlink_version=" << unsigned(v.mavlink_version);
      break;
    }
    case MAVLINK_MSG_ID_SYSTEM_TIME:
    {
      mavlink_system_time_t v;
      mavlink_msg_system_time_decode(&m, &v);
      o << "unix_us=" << v.time_unix_usec << " boot_ms=" << v.time_boot_ms;
      break;
    }
    case MAVLINK_MSG_ID_TIMESYNC:
    {
      mavlink_timesync_t v;
      mavlink_msg_timesync_decode(&m, &v);
      o << "tc1=" << v.tc1 << " ts1=" << v.ts1
        << " target_system=" << unsigned(v.target_system) << " target_component=" << unsigned(v.target_component);
      break;
    }
    case MAVLINK_MSG_ID_HOME_POSITION:
    {
      mavlink_home_position_t v;
      mavlink_msg_home_position_decode(&m, &v);
      o << "lat=" << (v.latitude * 1e-7) << " lon=" << (v.longitude * 1e-7)
        << " alt_mm=" << v.altitude << " x=" << v.x << " y=" << v.y << " z=" << v.z
        << " time_us=" << v.time_usec;
      break;
    }
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
    {
      mavlink_global_position_int_t v;
      mavlink_msg_global_position_int_decode(&m, &v);
      o << "lat=" << (v.lat * 1e-7) << " lon=" << (v.lon * 1e-7)
        << " alt_mm=" << v.alt << " rel_alt_mm=" << v.relative_alt
        << " vx_cms=" << v.vx << " vy_cms=" << v.vy << " vz_cms=" << v.vz
        << " hdg_cdeg=" << v.hdg << " boot_ms=" << v.time_boot_ms;
      break;
    }
    case MAVLINK_MSG_ID_ATTITUDE:
    {
      mavlink_attitude_t v;
      mavlink_msg_attitude_decode(&m, &v);
      o << "roll=" << v.roll << " pitch=" << v.pitch << " yaw=" << v.yaw
        << " rollspeed=" << v.rollspeed << " pitchspeed=" << v.pitchspeed
        << " yawspeed=" << v.yawspeed << " boot_ms=" << v.time_boot_ms;
      break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT:
    {
      mavlink_gps_raw_int_t v;
      mavlink_msg_gps_raw_int_decode(&m, &v);
      o << "fix_type=" << unsigned(v.fix_type) << "(" << rtkName(v.fix_type) << ")"
        << " sats=" << unsigned(v.satellites_visible)
        << " eph_cm=" << v.eph << " epv_cm=" << v.epv
        << " lat=" << (v.lat * 1e-7) << " lon=" << (v.lon * 1e-7) << " alt_mm=" << v.alt
        << " time_us=" << v.time_usec;
      break;
    }
    case MAVLINK_MSG_ID_GPS2_RAW:
    {
      mavlink_gps2_raw_t v;
      mavlink_msg_gps2_raw_decode(&m, &v);
      o << "fix_type=" << unsigned(v.fix_type) << "(" << rtkName(v.fix_type) << ")"
        << " sats=" << unsigned(v.satellites_visible)
        << " eph_cm=" << v.eph << " epv_cm=" << v.epv
        << " lat=" << (v.lat * 1e-7) << " lon=" << (v.lon * 1e-7) << " alt_mm=" << v.alt
        << " time_us=" << v.time_usec;
      break;
    }
    case MAVLINK_MSG_ID_GPS_RTCM_DATA:
    {
      mavlink_gps_rtcm_data_t v;
      mavlink_msg_gps_rtcm_data_decode(&m, &v);
      o << "flags=0x" << std::hex << unsigned(v.flags) << std::dec << " len=" << unsigned(v.len);
      break;
    }
    case MAVLINK_MSG_ID_GPS_INPUT:
    {
      mavlink_gps_input_t v;
      mavlink_msg_gps_input_decode(&m, &v);
      o << "fix_type=" << unsigned(v.fix_type) << "(" << rtkName(v.fix_type) << ")"
        << " sats=" << unsigned(v.satellites_visible)
        << " lat=" << (v.lat * 1e-7) << " lon=" << (v.lon * 1e-7) << " alt_mm=" << v.alt
        << " time_us=" << v.time_usec;
      break;
    }
    case MAVLINK_MSG_ID_COMMAND_ACK:
    {
      mavlink_command_ack_t v;
      mavlink_msg_command_ack_decode(&m, &v);
      o << "command=" << v.command << " result=" << unsigned(v.result)
        << " progress=" << unsigned(v.progress) << " result_param2=" << v.result_param2;
      break;
    }
    case MAVLINK_MSG_ID_COMMAND_LONG:
    {
      mavlink_command_long_t v;
      mavlink_msg_command_long_decode(&m, &v);
      o << "command=" << v.command << " target=" << unsigned(v.target_system) << "/" << unsigned(v.target_component)
        << " confirmation=" << unsigned(v.confirmation)
        << " p1=" << v.param1 << " p2=" << v.param2 << " p3=" << v.param3 << " p4=" << v.param4
        << " p5=" << v.param5 << " p6=" << v.param6 << " p7=" << v.param7;
      break;
    }
    case MAVLINK_MSG_ID_REQUEST_DATA_STREAM:
    {
      mavlink_request_data_stream_t v;
      mavlink_msg_request_data_stream_decode(&m, &v);
      o << "target=" << unsigned(v.target_system) << "/" << unsigned(v.target_component)
        << " req_stream_id=" << unsigned(v.req_stream_id)
        << " rate_hz=" << v.req_message_rate << " start_stop=" << unsigned(v.start_stop);
      break;
    }
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
    {
      mavlink_set_position_target_local_ned_t v;
      mavlink_msg_set_position_target_local_ned_decode(&m, &v);
      const double vnorm = std::sqrt(double(v.vx) * v.vx + double(v.vy) * v.vy + double(v.vz) * v.vz);
      const double yaw_deg = std::atan2(double(v.vy), double(v.vx)) * 180.0 / 3.14159265358979323846;
      o << "target=" << unsigned(v.target_system) << "/" << unsigned(v.target_component)
        << " frame=" << unsigned(v.coordinate_frame) << " mask=0x" << std::hex << v.type_mask << std::dec
        << " expected_pos=(" << v.x << "," << v.y << "," << v.z << ")"
        << " vel=(" << v.vx << "," << v.vy << "," << v.vz << ")"
        << " yaw=" << v.yaw << " yaw_rate=" << v.yaw_rate << " boot_ms=" << v.time_boot_ms;
      if (vnorm > 0.05)
        o << " traj_dir_deg=" << yaw_deg << " traj_speed=" << vnorm;
      break;
    }
    case MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED:
    {
      mavlink_position_target_local_ned_t v;
      mavlink_msg_position_target_local_ned_decode(&m, &v);
      o << "frame=" << unsigned(v.coordinate_frame) << " mask=0x" << std::hex << v.type_mask << std::dec
        << " x=" << v.x << " y=" << v.y << " z=" << v.z
        << " vx=" << v.vx << " vy=" << v.vy << " vz=" << v.vz
        << " yaw=" << v.yaw << " yaw_rate=" << v.yaw_rate << " boot_ms=" << v.time_boot_ms;
      break;
    }
    case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
    {
      mavlink_extended_sys_state_t v;
      mavlink_msg_extended_sys_state_decode(&m, &v);
      o << "vtol_state=" << unsigned(v.vtol_state) << " landed_state=" << unsigned(v.landed_state);
      break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT:
    {
      mavlink_statustext_t v;
      mavlink_msg_statustext_decode(&m, &v);
      const size_t n = strnlen(v.text, sizeof(v.text));
      o << "severity=" << unsigned(v.severity) << " text=\"" << std::string(v.text, n) << "\"";
      break;
    }
    default:
      break;
    }
    return o.str();
  }

  std::string hexString(const std::vector<uint8_t> &bytes)
  {
    static const char *kHex = "0123456789abcdef";
    std::string s;
    s.reserve(bytes.size() * 2);
    for (uint8_t b : bytes)
    {
      s.push_back(kHex[b >> 4]);
      s.push_back(kHex[b & 0x0F]);
    }
    return s;
  }

  void addMavlinkFile(const std::string &path, const std::string &chunks_override,
                      const std::string &dir_override, uint64_t &order,
                      std::vector<Event> &events, Stats &stats)
  {
    std::ifstream raw(path, std::ios::binary);
    if (!raw)
    {
      std::fprintf(stderr, "[WARN] cannot open %s\n", path.c_str());
      return;
    }
    const std::string chunks_path = chunks_override.empty()
                                        ? replaceSuffix(path, ".bin", "_chunks.csv")
                                        : chunks_override;
    const std::vector<Chunk> chunks = loadChunks(chunks_path);
    if (chunks.empty())
      std::fprintf(stderr, "[WARN] no chunks for %s (%s); timestamps fall back to byte offsets\n",
                   path.c_str(), chunks_path.c_str());

    std::string dir = dir_override;
    if (dir.empty())
      dir = path.find("_tx") != std::string::npos ? "tx" : "rx";
    const bool tx = (dir == "tx");

    ego_mav::Parser parser;
    mavlink_message_t msg;
    std::vector<uint8_t> rawbuf;
    rawbuf.reserve(512);
    uint64_t byte_index = 0;
    size_t chunk_index = 0;
    double last_t = 0.0;

    char b;
    while (raw.get(b))
    {
      const uint8_t byte = uint8_t(b);
      double t = double(byte_index);
      if (!chunks.empty())
      {
        while (chunk_index + 1 < chunks.size() &&
               byte_index >= chunks[chunk_index].offset + chunks[chunk_index].size)
          ++chunk_index;
        t = chunks[chunk_index].t;
      }

      rawbuf.push_back(byte);
      if (rawbuf.size() > 1024)
        rawbuf.erase(rawbuf.begin(), rawbuf.begin() + (rawbuf.size() - 512));

      const bool ok = parser.push(byte, msg);
      ++byte_index;
      if (!ok)
        continue;

      size_t wire_len = (msg.magic == MAVLINK_STX) ? (12 + size_t(msg.len)) : (8 + size_t(msg.len));
      if (msg.magic == MAVLINK_STX && (msg.incompat_flags & 0x01))
        wire_len += 13;
      std::vector<uint8_t> frame;
      if (rawbuf.size() >= wire_len)
        frame.assign(rawbuf.end() - wire_len, rawbuf.end());
      else
        frame = rawbuf;

      const char *name = messageName(msg.msgid);
      Event e;
      e.t = t;
      e.order = order++;
      if (tx)
      {
        e.object = "RK3588";
        e.direction = "发送->";
      }
      else if (isRtkMessage(msg.msgid))
      {
        e.object = "RTK/K9飞控";
        e.direction = "接收<-";
      }
      else
      {
        e.object = "K9飞控";
        e.direction = "接收<-";
      }

      std::ostringstream body;
      if (name)
        body << name << "(" << msg.msgid << ")";
      else
        body << "MSG_" << msg.msgid << "(" << msg.msgid << ")";
      body << " sys=" << unsigned(msg.sysid) << " comp=" << unsigned(msg.compid)
           << " seq=" << unsigned(msg.seq) << " len=" << unsigned(msg.len);
      const std::string fields = describe(msg);
      if (!fields.empty())
        body << " " << fields;
      e.body = body.str();
      e.src = hexString(frame);
      e.rate_key = std::string(tx ? "tx:" : "rx:") + std::to_string(msg.msgid);
      events.push_back(std::move(e));

      ++stats.mav_frames;
      last_t = t;
      rawbuf.clear();
    }

    if (!tx && !g_mtime_anchor_set && last_t > 0.0)
    {
      struct stat st;
      if (stat(path.c_str(), &st) == 0 && double(st.st_mtime) > last_t)
      {
        g_mtime_anchor = double(st.st_mtime) - last_t;
        g_mtime_anchor_set = true;
      }
    }

    stats.crc_errors += parser.crcErrors();
    for (const auto &kv : parser.crcErrorsByMsgid())
      stats.crc_by_id.push_back({kv.first, kv.second});
  }

  // scans.csv: raw_epoch,host_monotonic,receive_monotonic,time_type,points,span_s,
  //            aligned,timing_ready,crc_verified,packet_policy_ok
  void addLidarFile(const std::string &path, uint64_t &order, std::vector<Event> &events, Stats &stats)
  {
    std::ifstream f(path);
    if (!f)
    {
      std::fprintf(stderr, "[WARN] cannot open %s\n", path.c_str());
      return;
    }
    std::string line;
    uint64_t seq = 0;
    while (std::getline(f, line))
    {
      if (line.empty() || line[0] == '#')
        continue;
      std::vector<std::string> col;
      std::stringstream ss(line);
      std::string cell;
      while (std::getline(ss, cell, ','))
        col.push_back(cell);
      if (col.size() < 10)
        continue;
      double raw_epoch = 0.0, host = 0.0, recv = 0.0, span = 0.0;
      try
      {
        raw_epoch = std::stod(col[0]);
        host = std::stod(col[1]);
        recv = std::stod(col[2]);
        span = std::stod(col[5]);
      }
      catch (...)
      {
        continue; // header
      }

      // 第一帧建立 boot epoch 估计：此后用同一 anchor 检查雷达 PTP 与 RK3588 单调时钟的偏差。
      if (!g_anchor_set)
      {
        g_anchor = raw_epoch - host;
        g_anchor_set = true;
      }
      const double dt_ms = (raw_epoch - (host + g_anchor)) * 1000.0;

      const uint64_t this_seq = seq++;
      std::ostringstream body;
      body << "FRAME seq=" << this_seq
           << " points=" << col[4]
           << " span=" << std::fixed << std::setprecision(3) << span * 1000.0 << "ms"
           << " lidar_epoch=" << std::setprecision(6) << raw_epoch
           << " rk_monotonic=" << std::setprecision(6) << host
           << " dt_vs_rk=" << std::showpos << std::setprecision(3) << dt_ms << std::noshowpos << "ms"
           << " time_type=" << col[3]
           << " aligned=" << col[6]
           << " timing_ready=" << col[7]
           << " crc_verified=" << col[8]
           << " policy_ok=" << col[9]
           << " receive_monotonic=" << std::setprecision(6) << recv
           << " frame_built=1";
      const auto ci = g_cloud_index.find(this_seq);
      if (ci != g_cloud_index.end())
        body << " cloud=lidar_frames.bin@" << ci->second.first << "+" << ci->second.second;

      Event e;
      e.t = host;
      e.has_abs = true;
      e.abs_epoch = raw_epoch;
      e.order = order++;
      e.object = "雷达";
      e.direction = "接收<-";
      e.body = body.str();
      e.src = line;
      e.rate_key = "lidar";
      events.push_back(std::move(e));
      ++stats.lidar_frames;
    }
  }

  // lidar_udp.csv:
  // seq,offset,bytes,host_monotonic,lidar_timestamp_ns,udp_cnt,length,dot_num,data_type,time_type,frame_cnt
  void addLidarUdpIndex(const std::string &path, uint64_t &order, std::vector<Event> &events, Stats &stats)
  {
    std::ifstream f(path);
    if (!f)
    {
      std::fprintf(stderr, "[WARN] cannot open %s\n", path.c_str());
      return;
    }
    std::string line;
    std::getline(f, line); // header
    while (std::getline(f, line))
    {
      if (line.empty() || line[0] == '#')
        continue;
      std::vector<std::string> col;
      std::stringstream ss(line);
      std::string cell;
      while (std::getline(ss, cell, ','))
        col.push_back(cell);
      if (col.size() < 11)
        continue;
      double host = 0.0;
      try
      {
        host = std::stod(col[3]);
      }
      catch (...)
      {
        continue;
      }
      std::ostringstream body;
      body << "UDP_PACKET seq=" << col[0]
           << " udp_cnt=" << col[5]
           << " length=" << col[6]
           << " dot_num=" << col[7]
           << " data_type=" << col[8]
           << " time_type=" << col[9]
           << " frame_cnt=" << col[10]
           << " lidar_ts_ns=" << col[4]
           << " raw=lidar_udp.bin@" << col[1] << "+" << col[2];

      Event e;
      e.t = host;
      e.order = order++;
      e.object = "雷达";
      e.direction = "接收<-";
      e.body = body.str();
      e.src = line;
      e.rate_key = "lidar_udp";
      events.push_back(std::move(e));
      ++stats.udp_packets;
    }
  }

  std::string formatStamp(double epoch, int64_t &epoch_ms)  {
    epoch_ms = (int64_t)std::llround(epoch * 1000.0);
    time_t sec = (time_t)(epoch_ms / 1000);
    int ms = (int)(epoch_ms % 1000);
    if (ms < 0)
    {
      ms += 1000;
      --sec;
    }
    sec += 8 * 3600; // Asia/Shanghai
    struct tm tmv;
    gmtime_r(&sec, &tmv);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%02d-%02d %02d:%02d:%02d:%03d",
                  tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ms);
    return buf;
  }

  void usage()
  {
    std::puts(
        "Usage:\n"
        "  mavlink_decode [fcu_rx.bin] [fcu_tx.bin] --lidar <scans.csv> [--lidar-index <lidar_frames.csv>]\n"
        "                 [--lidar-udp-index <lidar_udp.csv>] [--chunks <csv>]\n"
        "                 [--dir rx|tx] [--out <out.txt>] [--epoch <unix_seconds>]\n"
        "\n"
        "Line: MM-DD HH:MM:SS:mmm <epoch_ms> [object]:接收<- / 发送-> <data> | src=<raw>\n"
        "  [雷达]       <- scans.csv: points/span/lidar_epoch/dt_vs_rk/frame_built\n"
        "                  --lidar-index 会追加 cloud=lidar_frames.bin@offset+bytes\n"
        "                  --lidar-udp-index 追加 UDP_PACKET 行（raw=lidar_udp.bin@offset+bytes）\n"
        "  [RTK/K9飞控] <- GPS_RAW_INT, GPS2_RAW, GPS_INPUT, GPS_RTCM_DATA\n"
        "  [K9飞控]     <- 其余飞控下行 MAVLink\n"
        "  [RK3588]     -> 上行 MAVLink（含 expected_pos / vel / traj_dir_deg）\n"
        "dt/rate 按同一对象+同一报文 id 统计。--epoch 可覆盖时间锚点。\n");
  }

} // namespace

int main(int argc, char **argv)
{
  std::vector<std::string> mav_inputs;
  std::vector<std::string> lidar_inputs;
  std::string chunks_override, out_path, dir_override, lidar_index_path, lidar_udp_index_path;
  double epoch_override = 0.0;

  for (int i = 1; i < argc; ++i)
  {
    const std::string a = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc)
      {
        std::fprintf(stderr, "missing value for %s\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--chunks")
      chunks_override = value();
    else if (a == "--out")
      out_path = value();
    else if (a == "--dir")
      dir_override = value();
    else if (a == "--lidar")
      lidar_inputs.push_back(value());
    else if (a == "--lidar-index")
      lidar_index_path = value();
    else if (a == "--lidar-udp-index")
      lidar_udp_index_path = value();
    else if (a == "--epoch")
      epoch_override = std::stod(value());
    else if (a == "--help" || a == "-h")
    {
      usage();
      return 0;
    }
    else if (!a.empty() && a[0] == '-')
    {
      std::fprintf(stderr, "unknown argument: %s\n", a.c_str());
      usage();
      return 2;
    }
    else
      mav_inputs.push_back(a);
  }

  if (mav_inputs.empty() && lidar_inputs.empty())
  {
    usage();
    return 2;
  }
  if (!dir_override.empty() && dir_override != "rx" && dir_override != "tx")
  {
    std::fprintf(stderr, "--dir must be rx or tx\n");
    return 2;
  }
  if (mav_inputs.size() > 1 && !chunks_override.empty())
  {
    std::fprintf(stderr, "--chunks can only be used with a single MAVLink input\n");
    return 2;
  }
  if (out_path.empty())
    out_path = !mav_inputs.empty() ? replaceSuffix(mav_inputs.front(), ".bin", ".txt") : "lidar_log.txt";

  if (epoch_override > 0.0)
  {
    g_anchor = epoch_override;
    g_anchor_set = true;
  }
  if (!lidar_index_path.empty())
    loadCloudIndex(lidar_index_path);

  std::vector<Event> events;
  events.reserve(1 << 20);
  Stats stats;
  uint64_t order = 0;

  for (const auto &p : mav_inputs)
    addMavlinkFile(p, mav_inputs.size() == 1 ? chunks_override : std::string(), dir_override, order, events, stats);
  for (const auto &p : lidar_inputs)
    addLidarFile(p, order, events, stats);
  if (!lidar_udp_index_path.empty())
    addLidarUdpIndex(lidar_udp_index_path, order, events, stats);
  if (!g_anchor_set && g_mtime_anchor_set)
  {
    g_anchor = g_mtime_anchor; // 没有雷达时用文件 mtime 估算
    g_anchor_set = true;
  }

  std::stable_sort(events.begin(), events.end(), [](const Event &a, const Event &b) {
    if (a.t != b.t) return a.t < b.t;
    return a.order < b.order;
  });

  // 同一对象+同一报文 id 的发送间隔/频率
  std::map<std::string, double> last_seen;
  for (auto &e : events)
  {
    if (e.rate_key.empty())
      continue;
    auto it = last_seen.find(e.rate_key);
    if (it != last_seen.end())
    {
      const double dt = e.t - it->second;
      if (dt > 1e-6)
      {
        e.dt_ms = dt * 1000.0;
        e.hz = 1.0 / dt;
      }
    }
    last_seen[e.rate_key] = e.t;
  }

  std::ofstream out(out_path);
  if (!out)
  {
    std::fprintf(stderr, "cannot open %s\n", out_path.c_str());
    return 2;
  }

  for (const auto &e : events)
  {
    const double epoch = e.has_abs ? e.abs_epoch : (e.t + g_anchor);
    int64_t epoch_ms = 0;
    const std::string stamp = formatStamp(epoch, epoch_ms);
    out << stamp << ' ' << epoch_ms << " [" << e.object << "]:" << e.direction << ' ' << e.body;
    if (e.dt_ms >= 0.0)
      out << " dt=" << std::fixed << std::setprecision(2) << e.dt_ms
          << "ms rate=" << std::setprecision(2) << e.hz << "Hz";
    out << " | src=" << e.src << "\n";
  }
  out.flush();

  std::fprintf(stderr, "[DONE] %s  mavlink_frames=%llu lidar_frames=%llu lidar_udp=%llu crc_errors=%llu anchor=%.3f\n",
               out_path.c_str(),
               (unsigned long long)stats.mav_frames,
               (unsigned long long)stats.lidar_frames,
               (unsigned long long)stats.udp_packets,
               (unsigned long long)stats.crc_errors,
               g_anchor);
  for (const auto &kv : stats.crc_by_id)
  {
    const char *name = messageName(kv.first);
    std::fprintf(stderr, "[CRC] %s(%u): %llu\n", name ? name : "MSG", kv.first,
                 (unsigned long long)kv.second);
  }
  return 0;
}
