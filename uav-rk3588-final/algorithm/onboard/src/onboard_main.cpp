// Local KML -> FCU mission -> GCS takeoff -> synchronized LiDAR/EGO -> return/hold.
#include <onboard/async_planner.h>
#include <onboard/algo_log.h>
#include <onboard/config_file.h>
#include <onboard/kml_planner_start.h>
#include <onboard/livox_source.h>
#include <onboard/route_utils.h>
#include <mavlink/mavlink_codec.h>
#include "serial_port.h"
#include <csignal>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/resource.h>
using namespace ego_onboard;
using namespace ego_mav;
namespace {
volatile std::sig_atomic_t stopped=0;
void stop(int) { stopped=1; }
std::string hexBytes(const uint8_t *data, size_t len) {
  static const char kHex[]="0123456789ABCDEF";
  std::string s; s.reserve(len*3);
  for(size_t i=0;i<len;++i){
    if(i) s.push_back(' ');
    s.push_back(kHex[data[i]>>4]); s.push_back(kHex[data[i]&0x0F]);
  }
  return s;
}
// 与 261025_154738_未知.txt 一致：MM-DD HH:MM:SS:mmm + epoch_ms
std::string stampText(double epoch, int64_t &epoch_ms) {
  epoch_ms=(int64_t)std::llround(epoch*1000.0);
  time_t sec=(time_t)(epoch_ms/1000);
  int ms=(int)(epoch_ms%1000);
  if(ms<0) {ms+=1000;--sec;}
  struct tm tmv; localtime_r(&sec,&tmv);
  char buf[32];
  std::snprintf(buf,sizeof(buf),"%02d-%02d %02d:%02d:%02d:%03d",
                tmv.tm_mon+1,tmv.tm_mday,tmv.tm_hour,tmv.tm_min,tmv.tm_sec,ms);
  return buf;
}
void usage() {
  std::puts("onboard_main --lidar-only --config <yaml> --livox-config <sdk.json> --lidar-ip <ip> [--duration <seconds>]\n"
    "onboard_main --prepare-only --config <yaml> --kml <path>\n"
    "onboard_main --serial <device|tcp://host:port> --config <yaml> [--baud 921600]\n"
    "             [--livox-config <sdk.json> --lidar-ip <ip>] [--record-dir <directory>]\n"
    "             [--duration <seconds>] [--enable-control --kml <path>]\n"
    "Record directories include handover.csv, lidar.csv, lidar_frames.bin/.csv, lidar_udp/index.csv and raw fcu_rx.bin/fcu_tx.bin MAVLink streams with chunk indexes.\n"
    "The algorithm log (algo_<time>.log) gets 1 Hz [POS] lines: FCU GLOBAL_POSITION_INT raw fields + MAVLink hex, "
    "ENU/control position, waypoint-reach check, and nearest obstacle distance. Each leg switch also prints "
    "[LEG] lookahead sample points along the KML segment.\n"
    "             [--no-wait-kml] (observe-only diagnostics; skip the default inbox)\n"
    "             [--diagnose-zero-point-crc] (observe-only raw inspection; no trusted mapping)\n"
    "Waits for one stable valid KML at the configured path, then starts automatically.\n"
    "No arm/takeoff commands; GCS starts flight. --duration begins after KML loading.\n"
    "Physical mode defaults to observe-only. No synthetic cloud is permitted.\n"
    "Observe-only sends heartbeat, telemetry requests and clock sync only.");
}
void snapshot(const std::string &path,const ego_sensor::LidarFrame &f) {
  std::ofstream out(path);
  out << "# Raw sensor coordinates; NOT deskewed\nVERSION .7\nFIELDS x y z intensity time\nSIZE 4 4 4 4 8\nTYPE F F F F F\nCOUNT 1 1 1 1 1\nWIDTH " << f.points.size()
      << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << f.points.size() << "\nDATA ascii\n";
  for(const auto &p:f.points) out << p.p.x()<<' '<<p.p.y()<<' '<<p.p.z()<<' '<<p.reflectivity<<' '<<std::setprecision(12)<<p.t_rel<<'\n';
}
}
int main(int argc,char **argv) {
  bool prepare=false,control=false,diagnose_zero_crc=false,lidar_only=false,no_wait_kml=false,kml_override=false;
  std::string dev,config,kml,lidar_config,lidar_ip,record;
  int baud=921600; double duration=0;
  try {
    for(int i=1;i<argc;++i) {
      const std::string a=argv[i];
      auto value=[&]() -> std::string { if(i+1>=argc) throw std::runtime_error("missing value for "+a); return argv[++i]; };
      if(a=="--lidar-only") lidar_only=true;
      else if(a=="--serial") dev=value();
      else if(a=="--config") config=value();
      else if(a=="--kml") {kml=value();kml_override=true;}
      else if(a=="--livox-config") lidar_config=value();
      else if(a=="--lidar-ip") lidar_ip=value();
      else if(a=="--record-dir") record=value();
      else if(a=="--baud") baud=std::stoi(value());
      else if(a=="--duration") duration=std::stod(value());
      else if(a=="--prepare-only") prepare=true;
      else if(a=="--no-wait-kml") no_wait_kml=true;
      else if(a=="--enable-control") control=true;
      else if(a=="--observe-only") control=false;
      else if(a=="--diagnose-zero-point-crc") diagnose_zero_crc=true;
      else if(a=="--help" || a=="-h") {usage();return 0;}
      else throw std::runtime_error("unknown option: "+a);
    }
    if(!std::isfinite(duration)||duration<0) throw std::runtime_error("duration must be finite and nonnegative");
    if(!prepare&&!lidar_only&&dev.empty()) throw std::runtime_error("--serial is required unless using --prepare-only or --lidar-only");
    if(diagnose_zero_crc && (control || prepare)) throw std::runtime_error("zero CRC diagnostics require physical observe-only mode");
    if(lidar_only&&(prepare||control||!dev.empty()||lidar_config.empty()||lidar_ip.empty())) throw std::runtime_error("lidar-only requires SDK config and lidar IP, without serial/prepare/control");
    if(config.empty()) throw std::runtime_error("--config is required to preserve deployment parameters");
    if(no_wait_kml&&control) throw std::runtime_error("--no-wait-kml is only for observe-only diagnostics");
    if(lidar_only&&kml_override) throw std::runtime_error("--lidar-only does not load a KML");
    AppConfig app; std::string error;
    if(!loadConfigFile(config,app,error)) throw std::runtime_error(error);
    if(kml_override) app.mission_input.file=kml;
    if(prepare||no_wait_kml) app.mission_input.wait_for_file=false;
    if(lidar_only||(no_wait_kml&&!kml_override)) app.mission_input.file.clear();
    // 丢星位置推算只落盘到输出目录，不再构建 UDP 上传通道。
    std::vector<GeoWaypoint> route;
    // 输出目录：默认 ./log，指定 --record-dir 时写在记录目录下。
    const std::string log_dir = record.empty() ? std::string("log") : record;
    // 算法日志：默认写在 ./log，指定 --record-dir 时写在记录目录下；文件名带启动时刻。
    {
      // log_dir 见上方定义
      if (AlgoLog::instance().open(log_dir))
        std::printf("[LOG] algorithm log: %s\n", AlgoLog::instance().path().c_str());
      else
        std::fprintf(stderr, "[LOG] cannot open algorithm log in %s\n", log_dir.c_str());
      ALOGF("[BOOT] ===== onboard_main 启动 =====");
      ALOGF("[BOOT] serial=%s config=%s kml=%s lidar_config=%s lidar_ip=%s record=%s output_dir=%s "
            "duration=%.1fs control=%d diagnose_zero_crc=%d",
            dev.c_str(), config.c_str(), app.mission_input.file.c_str(), lidar_config.c_str(),
            lidar_ip.c_str(), record.c_str(), log_dir.c_str(), duration, control ? 1 : 0,
            diagnose_zero_crc ? 1 : 0);
    }
    std::signal(SIGINT,stop); std::signal(SIGTERM,stop); std::signal(SIGPIPE,SIG_IGN);
    // Always validate a supplied KML before opening any device.
    if(!app.mission_input.file.empty()) {
      MissionInput input; input.start(app.mission_input);
      if(app.mission_input.wait_for_file) {
        std::printf("[STATE] WAIT_KML path=%s; waiting for one stable valid task\n",app.mission_input.file.c_str());
        std::fflush(stdout);
      }
      std::string last_error;
      while(input.state()!=MissionInputState::READY && input.state()!=MissionInputState::FAILED && !stopped) {
        input.step();
        if(input.error()!=last_error) {
          last_error=input.error();
          if(!last_error.empty()) {std::printf("[KML] %s\n",last_error.c_str());std::fflush(stdout);}
        }
        if(input.state()==MissionInputState::WAIT_KML) std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      if(stopped) {std::puts("[STOP] KML wait cancelled; no device opened");return 0;}
      if(input.state()==MissionInputState::FAILED) throw std::runtime_error(input.error());
      route=input.mission().route;
      std::puts("[KML READY] valid task accepted; starting configured mode automatically");
      ALOGF("[KML] 任务就绪: 航点数=%zu 起飞点高度=%.2fm", route.size(),
            route.empty() ? 0.0 : route.front().alt_rel_m);
      for(const auto &w:input.mission().warnings) std::printf("[KML] %s\n",w.c_str());
    }
    else if(control||prepare) throw std::runtime_error("physical control requires an explicit local KML");
    if(!route.empty()) {
      bool added=false;
      if(!ensureReturnToStart(route,app.mission_input.max_waypoints,added,error)) throw std::runtime_error(error);
      app.pilot.cruise_alt_m=route.front().alt_rel_m;
      std::printf("[KML] %zu local route points, height %.2fm\n",route.size(),route.front().alt_rel_m);
      ALOGF("[KML] 本地航线: %zu 点 巡航高度=%.2fm", route.size(), route.front().alt_rel_m);
      for(size_t i=0;i<route.size();++i)
        ALOGF("[KML]   航点 %zu: lat=%.7f lon=%.7f alt_rel=%.2fm", i, route[i].lat_deg,
              route[i].lon_deg, route[i].alt_rel_m);
    }
    const bool kml_ready=route.size()>=2;
    if(prepare) { std::puts("[READY] KML validated; no device opened"); return 0; }
    if(control&&(lidar_config.empty()||lidar_ip.empty()))
      throw std::runtime_error("control requires --livox-config and --lidar-ip");
    if(control&&(app.pilot.gps_min_fix<6||!app.pilot.gps_failsafe||!app.pilot.sensing_failsafe||!app.pilot.use_planner))
      throw std::runtime_error("physical RTK control requires min_fix=6, GPS/sensing failsafes, and EGO planner");
    app.pilot.observe_only=!control;
    app.adapter.strict_pose_coverage=true;
    std::ofstream diag,frame_log,handover_log,lidar_log,lidar_frames,lidar_index,comm_raw,raw_rx,raw_tx,rx_chunks,tx_chunks;
    std::mutex comm_raw_mtx;
    uint64_t rx_offset=0,tx_offset=0;
    LivoxSource lidar;
    if(!record.empty()) {
      if(::mkdir(record.c_str(),0755)!=0&&errno!=EEXIST) throw std::runtime_error("cannot create record directory");
      // 只落盘 comm_raw.log 与 lidar_udp/index.csv；其余诊断文件不再创建（对应流保持关闭）。
      if(!lidar_only) {
        comm_raw.open(record+"/comm_raw.log");
        if(!comm_raw) throw std::runtime_error("cannot open comm_raw.log");
      }
      if(!lidar_config.empty()) {
        // 原始 UDP 点云包索引（雷达->RK3588）：只记每包元数据，不落原始包文件；先开日志再初始化 SDK。
        std::string raw_err;
        if(!lidar.startRawLog(record+"/lidar_udp",raw_err))
          throw std::runtime_error(raw_err);
      }
    }
    std::unique_ptr<AsyncPlanner> async(new AsyncPlanner(app.adapter,app.pilot.cruise_alt_m));
    PlannerIO *planner=async.get();
    OffboardPilot pilot; pilot.setConfig(app.pilot);pilot.setPlanner(planner);
    SerialPort serial;
    Parser raw_rx_parser;
    if(!record.empty()&&!lidar_config.empty()) {
      lidar.setRawPacketSink([&](double,uint64_t ts,const LivoxLidarEthernetPacket *p){
        int64_t ms=0; const std::string st=stampText(unixSeconds(),ms);
        std::ostringstream oss;
        oss<<st<<' '<<ms<<" [LiDAR->RK3588]:接收<- lidar_ts_ns="<<ts
           <<" length="<<p->length<<" udp_cnt="<<p->udp_cnt<<" dot_num="<<p->dot_num
           <<" data_type="<<int(p->data_type)<<" time_type="<<int(p->time_type)
           <<" frame_cnt="<<int(p->frame_cnt)<<'\n';
        const std::string line = oss.str();
        std::lock_guard<std::mutex> lk(comm_raw_mtx);
        if(comm_raw) comm_raw<<line;
      });
    }
    if(!lidar_only&&!serial.open(dev,baud,error)) throw std::runtime_error(error);
    if(!lidar_config.empty()&&!lidar.start(lidar_config,lidar_ip,error,diagnose_zero_crc,&app.lidar)) throw std::runtime_error(error);
    // 丢星后的位置推算写入 gps_reckoning.csv（在输出目录内），不再经 UDP 上报。
    std::ofstream gps_reckoning(log_dir + "/gps_reckoning.csv");
    if(gps_reckoning)
      gps_reckoning << "t,phase,hold,fix,est_ok,lat,lon,alt,age,x,y,z,leg,clock_ok\n";
    if(app.pilot.observe_only) pilot.startObserving(); else pilot.start(route);
    if(kml_ready) std::puts("[PLANNER] valid KML received: planner enabled; waiting for valid inputs");
    std::puts(lidar_only?"[LIDAR ONLY] Ethernet SDK2 directly to onboard; FCU serial is not opened":"[HARDWARE] real FCU; SDK2 cloud only");
    std::printf("[LIDAR PROFILE] policy=%s SN=%s type=%d frame=%.3fs range=[%.2f,%.2f] queue=%zu\n",app.lidar.allow_zero_crc?"mid360s_sample":"strict",app.lidar.expected_serial.c_str(),app.lidar.point_data_type,app.lidar.frame_duration_s,app.lidar.min_range_m,app.lidar.max_range_m,app.lidar.queue_capacity);
    std::puts(app.pilot.observe_only?"[OBSERVE] no task/mode/motion commands":"[CONTROL] GCS/RC owns arm/takeoff/Offboard/landing; onboard waits for Offboard indefinitely and flies local KML with avoidance");
    ALOGF("[BOOT] 运行模式=%s 准备建立 EGO 规划器", app.pilot.observe_only?"OBSERVE_ONLY":"CONTROL");
    const double begin=monotonicSeconds(); double now=begin,previous=now,last_report=-1e9,last_handover_log=-1e9;
    double last_gps_reckoning=-1e9;
    bool ptp_ready=false;
    double max_loop=0,last_input_ok=-1e9,clock_stable_since=begin; uint64_t aligned=0,rejected=0;
    bool planner_bound=false;
    bool snapshot_done=false; Phase last_phase=pilot.phase();
    // lidar.csv 每秒状态行 + 最近一帧的明细
    double last_lidar_log=-1e9,last_lidar_span=0,last_lidar_recv=0,last_lidar_raw_epoch=0;
    uint64_t last_lidar_packets=0,last_lidar_frames=0; size_t last_lidar_points=0;
    int last_lidar_time_type=-1,last_lidar_time_bad=-1,last_lidar_crc_bad=-1,last_lidar_policy_bad=-1;
    int last_lidar_timing_ready=-1,last_lidar_accepted=0;
    uint64_t lidar_frame_seq=0;
    EpochBridge epoch; epoch.sample(monotonicSeconds(),unixSeconds());
    uint64_t sync_generation=0; bool failed=false;
    double last_gap_warn=-1e9, last_serial_reopen=-1e9, last_write_warn=-1e9;
    while(!stopped && (duration==0 || (now-begin)<duration)) {
      now=monotonicSeconds();
      const double gap=now-previous;previous=now;max_loop=std::max(max_loop,gap);
      if(control&&gap>0.15 && now-last_gap_warn>=1.0) {
        last_gap_warn=now;
        std::fprintf(stderr,"[WARN] control loop gap=%.1fms (>150ms), continuing mission\n",gap*1000.0);
        ALOGF("[WARN] 主循环周期超时 %.1fms (>150ms)，保持进程继续运行", gap*1000.0);
      }
      pilot.setReceiveTime(now);
      if(!lidar_only&&!serial.isOpen()) {
        if(now-last_serial_reopen>=1.0) {
          last_serial_reopen=now;
          std::string reopen_err;
          if(serial.open(dev,baud,reopen_err)) {
            std::fprintf(stderr,"[WARN] serial reconnected: %s\n",dev.c_str());
            ALOGF("[WARN] 飞控串口已自动重连: %s", dev.c_str());
          } else {
            std::fprintf(stderr,"[WARN] serial disconnected, retry failed: %s\n",reopen_err.c_str());
            ALOGF("[WARN] 飞控串口断开，重连失败(继续等待): %s", reopen_err.c_str());
          }
        }
      }
      std::vector<uint8_t> bytes; if(serial.isOpen()) serial.take(bytes);
      if(!bytes.empty()) {
        if(raw_rx) {
          raw_rx.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());
          rx_chunks<<std::setprecision(16)<<now<<','<<rx_offset<<','<<bytes.size()<<'\n';
          rx_offset+=bytes.size();
        }
        if(comm_raw) {
          mavlink_message_t raw_msg{};
          std::ostringstream oss;
          for(size_t i=0;i<bytes.size();++i) {
            raw_rx_parser.push(bytes[i],raw_msg);
            if(raw_rx_parser.lastFrameReady()) {
              const auto &fr=raw_rx_parser.lastFrame();
              int64_t ms=0; const std::string st=stampText(unixSeconds(),ms);
              oss<<st<<' '<<ms<<" [FCU->RK3588]:接收<- "<<hexBytes(fr.data(),fr.size())<<'\n';
            }
          }
          const std::string chunk = oss.str();
          if(!chunk.empty()) { std::lock_guard<std::mutex> lk(comm_raw_mtx); comm_raw<<chunk; }
        }
        pilot.onMavlinkBytes(bytes.data(),bytes.size());
      }
      const bool stable=epoch.sample(monotonicSeconds(),unixSeconds());
      if(!stable || sync_generation!=pilot.timeAlignment().generation()) {
        clock_stable_since=now;last_input_ok=-1e9;sync_generation=pilot.timeAlignment().generation();
        // Clock discontinuity: discard pose history and in-flight frames only.
        // The occupancy map is world-frame and stays valid, so no rebuild here.
        const bool active=pilot.phase()==Phase::OFFBOARD_CRUISE||pilot.phase()==Phase::HOLD;
        if(control&&active) {
          std::fprintf(stderr,"[WARN] clock discontinuity during active control, resetting perception and continuing\n");
          ALOGF("[WARN] 巡航/悬停期间检测到时钟跳变，重置位姿缓存并保持进程继续运行");
        }
        if(planner) planner->resetClockState();
      }
      const auto lidar_status=lidar.stats();
      const double last_sync=epoch.toMonotonic(lidar_status.last_sync_ns*1e-9);
      ptp_ready=lidar_status.sync_type==1 && now-lidar_status.state_rx<2.0 &&
                now-last_sync>=-0.005 && now-last_sync<2.0;
      ego_sensor::LidarFrame frame;
      while(lidar.pop(frame)) {
        const double raw=frame.t_base;
        frame.t_base=epoch.toMonotonic(raw);
        const double end=frame.points.empty()?frame.t_base:frame.t_base+frame.points.back().t_rel;
        const bool timing_ready=ptp_ready&&stable&&now-clock_stable_since>=2&&frame.time_type==1&&!frame.points.empty()&&
            pilot.clockReady(now)&&pilot.poseFresh(now)&&now-end<app.adapter.sensing_timeout_s&&end<=now+0.005;
        // Missing CRC and configured packet acceptance are separate properties.
        const bool crc_verified=frame.payload_crc_present;
        const bool packet_policy_ok=crc_verified||app.lidar.allow_zero_crc;
        const bool ok=!lidar_only&&!diagnose_zero_crc&&packet_policy_ok&&timing_ready;
        if(frame_log) frame_log<<std::setprecision(16)<<raw<<','<<frame.t_base<<','<<now<<','<<int(frame.time_type)<<','<<frame.points.size()<<','<<end-frame.t_base<<','<<ok<<','<<timing_ready<<','<<crc_verified<<','<<packet_policy_ok<<'\n';
        if(lidar_frames&&lidar_index) {
          const uint64_t seq=lidar_frame_seq++;
          const uint64_t off=(uint64_t)lidar_frames.tellp();
          const char magic[4]={'L','F','R','M'};
          const uint8_t ver=1,tt=frame.time_type,lid=frame.lidar_id,
                        dtype=(uint8_t)frame.data_type,crc=frame.payload_crc_present?1:0;
          const uint16_t rsv=0; const uint32_t n=(uint32_t)frame.points.size();
          const double span=end-frame.t_base;
          lidar_frames.write(magic,4); lidar_frames.write((const char*)&ver,1);
          lidar_frames.write((const char*)&seq,8);
          lidar_frames.write((const char*)&frame.t_base,8);
          lidar_frames.write((const char*)&raw,8);
          lidar_frames.write((const char*)&span,8);
          lidar_frames.write((const char*)&n,4);
          lidar_frames.write((const char*)&tt,1); lidar_frames.write((const char*)&lid,1);
          lidar_frames.write((const char*)&dtype,1); lidar_frames.write((const char*)&crc,1);
          lidar_frames.write((const char*)&rsv,2);
          for(const auto &pt: frame.points) {
            const float x=(float)pt.p.x(),y=(float)pt.p.y(),z=(float)pt.p.z();
            const float tr=(float)pt.t_rel,refl=pt.reflectivity;
            const uint8_t tag=pt.tag,line=pt.line; const uint16_t pad=0;
            lidar_frames.write((const char*)&x,4); lidar_frames.write((const char*)&y,4);
            lidar_frames.write((const char*)&z,4); lidar_frames.write((const char*)&tr,4);
            lidar_frames.write((const char*)&refl,4);
            lidar_frames.write((const char*)&tag,1); lidar_frames.write((const char*)&line,1);
            lidar_frames.write((const char*)&pad,2);
          }
          const uint64_t bytes=(uint64_t)lidar_frames.tellp()-off;
          lidar_index<<seq<<','<<off<<','<<bytes<<','<<std::setprecision(16)<<frame.t_base<<','
                     <<raw<<','<<span<<','<<n<<','<<int(frame.time_type)<<','<<int(frame.lidar_id)<<','
                     <<frame.data_type<<','<<(frame.payload_crc_present?1:0)<<'\n';
          if((seq%100)==0) {lidar_frames.flush();lidar_index.flush();}
        }
        last_lidar_points=frame.points.size(); last_lidar_span=end-frame.t_base;
        last_lidar_time_type=int(frame.time_type);
        last_lidar_time_bad=timing_ready?0:1; last_lidar_crc_bad=crc_verified?0:1;
        last_lidar_policy_bad=packet_policy_ok?0:1; last_lidar_timing_ready=timing_ready?1:0;
        last_lidar_accepted=ok?1:0;
        last_lidar_recv=now; last_lidar_raw_epoch=raw;
        if(!control&&!snapshot_done&&!record.empty()) {snapshot(record+"/raw_cloud.pcd",frame);snapshot_done=true;}
        if(ok) {planner->onScanFrame(frame);last_input_ok=now;++aligned;} else ++rejected;
      }
      if(lidar_log && now-last_lidar_log>=1.0) {
        last_lidar_log=now;
        const auto ls=lidar.stats();
        const int rx_bad=(ls.last_rx>0&&now-ls.last_rx<app.adapter.sensing_timeout_s)?0:1;
        const uint64_t dp=ls.packets-last_lidar_packets; last_lidar_packets=ls.packets;
        const uint64_t df=ls.frames-last_lidar_frames; last_lidar_frames=ls.frames;
        lidar_log<<std::fixed<<std::setprecision(6)<<now<<','<<(now-begin)<<','<<rx_bad<<','
          <<ls.last_packet_size<<','<<dp<<','<<df<<','
          <<(ls.last_rx>0?now-ls.last_rx:-1.0)<<','
          <<last_lidar_points<<','<<last_lidar_span<<','<<last_lidar_time_type<<','
          <<last_lidar_time_bad<<','<<last_lidar_crc_bad<<','<<last_lidar_policy_bad<<','
          <<last_lidar_timing_ready<<','<<last_lidar_accepted<<','
          <<std::setprecision(9)<<last_lidar_recv<<','<<last_lidar_raw_epoch<<'\n';
      }
      pilot.setInputReady(ptp_ready&&now-last_input_ok<app.adapter.sensing_timeout_s&&now-lidar.stats().last_rx<app.adapter.sensing_timeout_s);
      if(kml_ready&&!planner_bound&&planner&&pilot.origin().valid)
        planner_bound=bindKmlPlanner(route,pilot.origin(),*planner);
      // A valid KML begins onboard planning before arm/takeover. Preview is not sent.
      if(!lidar_only&&planner) {
        const bool inputs_ready=pilot.poseFresh(now)&&pilot.clockReady(now)&&
          pilot.gpsFixType()>=app.pilot.gps_min_fix&&planner->sensingHealthy();
        preplanKml(kml_ready,planner_bound,inputs_ready,pilot.phase(),now,pilot.latestPose().p,*planner);
      }
      std::vector<std::vector<uint8_t>> tx; if(!lidar_only) pilot.tick(now,tx);
      for(const auto &f:tx) {
        if(!serial.isOpen() || !serial.write(f.data(),f.size())) {
          if(now-last_write_warn>=1.0) {
            last_write_warn=now;
            std::fprintf(stderr,"[WARN] serial write failed or timed out, skipping frame and continuing\n");
            ALOGF("[WARN] 串口发送失败或超时，跳过该帧并保持进程继续运行");
          }
          continue;
        }
        if(raw_tx) {
          raw_tx.write(reinterpret_cast<const char*>(f.data()),f.size());
          tx_chunks<<std::setprecision(16)<<now<<','<<tx_offset<<','<<f.size()<<'\n';
          tx_offset+=f.size();
        }
        if(comm_raw) {
          int64_t ms=0; const std::string st=stampText(unixSeconds(),ms);
          std::ostringstream oss;
          oss<<st<<' '<<ms<<" [RK3588->FCU]:发送-> "<<hexBytes(f.data(),f.size())<<'\n';
          const std::string line = oss.str();
          std::lock_guard<std::mutex> lk(comm_raw_mtx);
          comm_raw<<line;
        }
      }
      if(pilot.phase()!=last_phase) {
        std::printf("[STATE] %.2fs %s (%s)\n",now-begin,phaseName(pilot.phase()),holdReasonName(pilot.holdReason()));last_phase=pilot.phase();
        ALOGF("[STATE] t=%.2fs %s hold=%s leg=%d/%d mode=%u/%u(%s) armed=%d gps_fix=%u clock=%d pose=%d sense=%d",
              now-begin,phaseName(pilot.phase()),holdReasonName(pilot.holdReason()),pilot.currentLeg(),
              pilot.routeSize(),unsigned(pilot.mainMode()),unsigned(pilot.subMode()),pilot.flightModeName(),
              pilot.armed()?1:0,
              unsigned(pilot.gpsFixType()),pilot.clockReady(now)?1:0,pilot.poseFresh(now)?1:0,
              pilot.handoverDiagnostics(now).sensing_ok?1:0);}
      if(handover_log && now-last_handover_log>=0.2) {
        last_handover_log=now;
        const auto d=pilot.handoverDiagnostics(now);
        handover_log<<std::setprecision(12)<<now-begin<<','<<phaseName(pilot.phase())<<','<<d.phase_elapsed_s<<','
          <<d.fc_alive<<','<<d.armed<<','<<unsigned(d.main_mode)<<','<<unsigned(d.sub_mode)<<','
          <<d.pose_ok<<','<<d.timing_ok<<','<<d.sensing_ok<<','<<d.gps_rx<<','<<unsigned(d.gps_fix_type)<<','
          <<d.gps_ok<<','<<d.route_valid<<','<<d.horizontal_error_m<<','<<d.horizontal_position_ok<<','
          <<d.altitude_rel_m<<','<<d.altitude_ok<<','<<d.speed_mps<<','<<d.speed_ok<<','<<d.ready<<','
          <<d.ready_stable_s<<','<<d.mode_switch_sent<<','<<d.waiting_offboard<<','<<d.mode_ack_seen<<','
          <<unsigned(d.mode_ack_result)<<','<<d.mode_ack_age_s<<'\n';
        handover_log.flush();
      }
      if(now-last_report>=1) {
        last_report=now; const auto st=async->stats(); const auto ls=lidar.stats(); const auto &ts=pilot.timeAlignment();
        if(raw_rx) { raw_rx.flush(); raw_tx.flush(); rx_chunks.flush(); tx_chunks.flush(); }
        { std::lock_guard<std::mutex> lk(comm_raw_mtx); if(comm_raw) comm_raw.flush(); }
        std::printf("[STATUS] t=%.1f %s GPS=%u pose=%d sync=%d n=%d RTT=%.2fms reject=%llu lidar=%llu type=%u ptp=%d aligned=%llu map=%d loop_max=%.1fms CRC=%llu\n",now-begin,phaseName(pilot.phase()),pilot.gpsFixType(),pilot.poseFresh(now),pilot.clockReady(now),ts.samples(),ts.rtt()*1000,(unsigned long long)ts.rejected(),(unsigned long long)ls.packets,ls.time_type,ptp_ready,(unsigned long long)aligned,st.inflate_samples,max_loop*1000,(unsigned long long)pilot.crcErrors());
        const auto d=pilot.handoverDiagnostics(now);
        std::printf("[HANDOVER] phase=%s fc=%d armed=%d mode=%u sub=%u pose=%d timing=%d sensing=%d gps_rx=%d fix=%u gps=%d route=%d xy=%.2fm/%d alt=%.2fm/%d speed=%.2fmps/%d ready=%d stable=%.2fs request=%d waiting=%d ack=%d result=%u age=%.2fs\n",
          phaseName(pilot.phase()),d.fc_alive,d.armed,unsigned(d.main_mode),unsigned(d.sub_mode),d.pose_ok,d.timing_ok,d.sensing_ok,
          d.gps_rx,unsigned(d.gps_fix_type),d.gps_ok,d.route_valid,d.horizontal_error_m,d.horizontal_position_ok,
          d.altitude_rel_m,d.altitude_ok,d.speed_mps,d.speed_ok,d.ready,d.ready_stable_s,d.mode_switch_sent,
          d.waiting_offboard,d.mode_ack_seen,unsigned(d.mode_ack_result),d.mode_ack_age_s);
        rusage memory{}; getrusage(RUSAGE_SELF, &memory);
        std::printf("[EGO] trajectory=%d plans_ok=%llu plans_fail=%d optimizations=%llu astar_ok=%llu/%llu tracked=%llu holds=%llu sent=%llu cruise_holds=%llu plan_last=%.1fms plan_max=%.1fms rss_peak=%.1fMiB\n",
          st.trajectory_active,(unsigned long long)st.plan_success,st.plan_fail,
          (unsigned long long)st.ego_optimizations,(unsigned long long)st.astar_successes,
          (unsigned long long)st.astar_searches,(unsigned long long)st.tracking_commands,
          (unsigned long long)st.hold_commands,(unsigned long long)pilot.plannerSetpoints(),
          (unsigned long long)pilot.cruiseHoldSetpoints(),st.last_plan_ms,st.plan_ms_max,memory.ru_maxrss/1024.0);
        // 飞控实际位置（含 MAVLink 原始帧）/ 目标到达判定 / 最近障碍物距离
        if(!lidar_only) {
          const auto &raw=pilot.fcuPositionRaw();
          const auto &gpi=pilot.globalPositionEnu();
          const auto &ctrl=pilot.latestPose().p;
          const auto tgt=pilot.targetStatus(now);
          const double obs_age=(st.nearest_obstacle_time>-1e8)?(now-st.nearest_obstacle_time):-1.0;
          // 超过 sensing_timeout_s 的障碍读数视为过期，不再当作"当前距离"
          const double obs=(std::isfinite(st.nearest_obstacle_m)&&obs_age>=0.0&&obs_age<=app.adapter.sensing_timeout_s)
                               ? st.nearest_obstacle_m : -1.0;
          const double tgt_dist=std::isfinite(tgt.distance_m)?tgt.distance_m:-1.0;
          ALOGF("[POS] fcu_src=GLOBAL_POSITION_INT(%u) valid=%d boot_ms=%u "
                "raw=(lat=%.7f lon=%.7f alt=%.3fm rel_alt=%.3fm) gpi_enu=(%.3f,%.3f,%.3f) ctrl_enu=(%.3f,%.3f,%.3f) "
                "fix=%u mode=%s armed=%d | "
                "target: leg=%d/%d idx=%d dist=%.2fm tol=%.1fm reached=%d last_reached=%d age=%.1fs mission_done=%d | "
                "obstacle: nearest=%.2fm age=%.2fs | mavlink_hex=%s",
                unsigned(raw.msgid),raw.valid?1:0,raw.time_boot_ms,
                raw.lat_e7*1e-7,raw.lon_e7*1e-7,raw.alt_mm*1e-3,raw.rel_alt_mm*1e-3,
                gpi.x(),gpi.y(),gpi.z(),ctrl.x(),ctrl.y(),ctrl.z(),
                unsigned(pilot.gpsFixType()),pilot.flightModeName(),pilot.armed()?1:0,
                tgt.leg,tgt.leg_count,tgt.target_index,tgt_dist,tgt.tolerance_m,
                tgt.within_tolerance?1:0,tgt.last_reached_index,tgt.last_reached_age_s,tgt.mission_complete?1:0,
                obs,obs_age,raw.frame_hex.c_str());
        }
        if(diag) {diag<<std::setprecision(12)<<(now-begin)<<','<<phaseName(pilot.phase())<<','<<int(pilot.gpsFixType())<<','<<pilot.clockReady(now)<<','<<ts.samples()<<','<<ts.rtt()*1000<<','<<ts.residual()*1000<<','<<ls.packets<<','<<int(ls.time_type)<<','<<aligned<<','<<rejected<<','<<st.inflate_samples<<','<<pilot.poseFresh(now)<<','<<max_loop*1000<<','<<pilot.crcErrors()<<','<<ptp_ready<<','<<ls.time_offset_ns<<','<<ls.crc_missing<<','<<kml_ready<<','<<st.step_calls<<'\n';diag.flush();}

      }
      // 丢星后的位置推算：每 0.5s 追加一行到输出目录的 gps_reckoning.csv（不建上传通道）。
      if(gps_reckoning&&now-last_gps_reckoning>=0.5) {
        last_gps_reckoning=now;GeoFix estimate;double age=0;const bool have=pilot.gpsEstimate(estimate,age);
        const auto p=pilot.latestPose().p;
        gps_reckoning<<std::setprecision(12)<<(now-begin)<<','<<phaseName(pilot.phase())<<','
          <<holdReasonName(pilot.holdReason())<<','<<unsigned(pilot.gpsFixType())<<','<<(have?1:0)<<','
          <<(have?estimate.lat_deg:0.0)<<','<<(have?estimate.lon_deg:0.0)<<','<<(have?estimate.alt_m:0.0)<<','
          <<age<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<pilot.currentLeg()<<','
          <<(pilot.clockReady(now)?1:0)<<'\n';
        gps_reckoning.flush();
      }
      // Runtime loss/reset conditions are handled as HOLD or WAIT_OFFBOARD.
      // Never let a transient offboard/clock/position fault terminate the service.
      if(failed) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const auto final_lidar=lidar.stats();
    lidar.stop(); lidar.setRawPacketSink(nullptr); serial.close();
    std::printf("[LIDAR] packets=%llu frames=%llu invalid=%llu queue_drops=%llu missing_crc=%llu (zero CRC means absent; packet acceptance follows configured policy)\n", (unsigned long long)final_lidar.packets,(unsigned long long)final_lidar.frames,(unsigned long long)final_lidar.invalid,(unsigned long long)final_lidar.queue_drops,(unsigned long long)final_lidar.crc_missing);
    const auto stats=async->stats();
    std::printf("[RESULT] phase=%s reason=%s error=%s maps=%d points=%ld plans=%d failures=%d aligned=%llu rejected=%llu max_loop=%.2fms\n",phaseName(pilot.phase()),holdReasonName(pilot.holdReason()),pilot.lastError(),stats.inflate_samples,stats.cloud_points,stats.replan,stats.plan_fail,(unsigned long long)aligned,(unsigned long long)rejected,max_loop*1000);
    if(gps_reckoning) ALOGF("[SHUTDOWN] 丢星位置推算记录: %s/gps_reckoning.csv", log_dir.c_str());
    gps_reckoning.flush();
    for(const auto &e:pilot.crcErrorsByMsgid()) std::printf("[CRC] msg=%u failures=%llu\n",e.first,(unsigned long long)e.second);
    ALOGF("[SHUTDOWN] 主循环结束: phase=%s hold=%s error=%s 运行=%.2fs 地图点=%ld 重规划=%d 失败=%d "
          "进图帧=%d 点云帧对齐=%llu 丢弃=%llu 最大循环=%.2fms",
          phaseName(pilot.phase()),holdReasonName(pilot.holdReason()),pilot.lastError(),now-begin,
          stats.cloud_points,stats.replan,stats.plan_fail,stats.inflate_samples,
          (unsigned long long)aligned,(unsigned long long)rejected,max_loop*1000);
    ALOGF("[SHUTDOWN] 规划统计: 成功=%llu EGO优化=%llu A*=%llu(成功 %llu) 跟踪指令=%llu 保持=%llu "
          "规划耗时last=%.1fms max=%.1fms",
          (unsigned long long)stats.plan_success,(unsigned long long)stats.ego_optimizations,
          (unsigned long long)stats.astar_searches,(unsigned long long)stats.astar_successes,
          (unsigned long long)stats.tracking_commands,(unsigned long long)stats.hold_commands,
          stats.last_plan_ms,stats.plan_ms_max);
    ALOGF("[SHUTDOWN] 雷达: packets=%llu frames=%llu invalid=%llu queue_drops=%llu",
          (unsigned long long)final_lidar.packets,(unsigned long long)final_lidar.frames,
          (unsigned long long)final_lidar.invalid,(unsigned long long)final_lidar.queue_drops);
    for(const auto &e:pilot.crcErrorsByMsgid())
      ALOGF("[SHUTDOWN] CRC 错误: msg=%u failures=%llu",e.first,(unsigned long long)e.second);
    ALOGF("[SHUTDOWN] ===== 结束 =====");
    AlgoLog::instance().flush();
    return (failed||(lidar_only&&final_lidar.frames==0))?1:0;
  } catch(const std::exception &e) { std::fprintf(stderr,"[FATAL] %s\n",e.what());
    ALOGF("[FATAL] %s",e.what()); AlgoLog::instance().flush(); return 2; }
}
