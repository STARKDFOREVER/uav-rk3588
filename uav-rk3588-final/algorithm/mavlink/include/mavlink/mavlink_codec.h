#ifndef _MAVLINK_MAVLINK_CODEC_H_
#define _MAVLINK_MAVLINK_CODEC_H_

// MAVLink 通信底层：直接使用 mavlink-gbp-release（官方 schema + mavgen）生成的 C 库。
//
// 头文件由 CMake 在配置阶段调用
//   pymavlink/tools/mavgen.py --lang=C --wire-protocol=2.0 common.xml
// 生成到构建目录，并通过 include 路径 <mavlink_generated> 暴露，使用时包含
//   #include <common/mavlink.h>
//
// 本文件只提供工程需要的两点封装：
//   1) Parser：把逐字节输入接到 mavlink_frame_char_buffer，并保留 CRC 统计；
//   2) sendMessage / isV2：把生成的消息转成可直接写串口的完整帧。
// 报文语义（对时、模式、设定点）在 fcu_interface.h 与 offboard_pilot 里。

#include <common/mavlink.h>

#include <cstdint>
#include <map>
#include <vector>

namespace ego_mav
{

  // 是否为 MAVLink v2 帧（0xFD）。生成库用 magic 区分 v1/v2。
  inline bool isV2(const mavlink_message_t &msg) { return msg.magic == MAVLINK_STX; }

  // 把生成库打包好的消息序列化成完整的线上字节流（含 STX/头/CRC）。
  inline std::vector<uint8_t> encodeFrame(const mavlink_message_t &msg)
  {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    if (n == 0)
      return {};
    return std::vector<uint8_t>(buf, buf + n);
  }

  // 流式解析：同时兼容 v1(0xFE)/v2(0xFD)，逐个字节喂入，CRC 正确才吐出一条消息。
  // 使用调用方提供的 mavlink_message_t / mavlink_status_t，不依赖全局 channel 状态。
  class Parser
  {
  public:
    bool push(uint8_t b, mavlink_message_t &out)
    {
      last_frame_ready_ = false;
      buf_.push_back(b);
      if (buf_.size() > 1024)
        buf_.erase(buf_.begin(), buf_.begin() + (buf_.size() - 512));
      mavlink_message_t rx{};
      const uint8_t framing = mavlink_frame_char_buffer(&rx_, &status_, b, &rx, &rx_status_);
      if (framing == MAVLINK_FRAMING_OK || framing == MAVLINK_FRAMING_BAD_CRC)
      {
        const size_t wire = (rx.magic == MAVLINK_STX)
                                ? (12 + size_t(rx.len) + ((rx.incompat_flags & 0x01) ? 13 : 0))
                                : (8 + size_t(rx.len));
        if (buf_.size() >= wire)
          last_frame_.assign(buf_.end() - wire, buf_.end());
        else
          last_frame_ = buf_;
        last_frame_ready_ = true;
        last_frame_ok_ = (framing == MAVLINK_FRAMING_OK);
        buf_.clear();
      }
      if (framing == MAVLINK_FRAMING_OK)
      {
        ++frames_;
        out = rx;
        return true;
      }
      if (framing == MAVLINK_FRAMING_BAD_CRC)
      {
        // 生成库只认识 common.xml 里的报文；ACFly 私有报文（ID 200+ 等）会让它
        // 走到 "not found in CRC_EXTRA table" 的 BAD_CRC 分支。这类报文本工程本来
        // 就不处理，不能算成链路 CRC 错误，否则会把正常链路误报成故障。
        if (mavlink_get_msg_entry(rx.msgid) != nullptr)
        {
          ++crc_errors_;
          ++crc_err_by_id_[rx.msgid];
        }
      }
      return false;
    }

    uint64_t crcErrors() const { return crc_errors_; }
    uint64_t frames() const { return frames_; }
    const std::map<uint32_t, uint64_t> &crcErrorsByMsgid() const { return crc_err_by_id_; }
    // 原始帧（不做解码）：BAD_CRC / 私有方言报文也保留，便于原样记录。
    bool lastFrameReady() const { return last_frame_ready_; }
    bool lastFrameOk() const { return last_frame_ok_; }
    const std::vector<uint8_t> &lastFrame() const { return last_frame_; }

  private:
    mavlink_message_t rx_{};
    mavlink_status_t status_{};
    mavlink_status_t rx_status_{};
    uint64_t crc_errors_ = 0;
    uint64_t frames_ = 0;
    std::map<uint32_t, uint64_t> crc_err_by_id_;
    std::vector<uint8_t> buf_, last_frame_;
    bool last_frame_ready_ = false, last_frame_ok_ = false;
  };

} // namespace ego_mav

#endif
