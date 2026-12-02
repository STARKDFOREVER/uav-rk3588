#ifndef EGO_CORE_PLANNER_LOG_H
#define EGO_CORE_PLANNER_LOG_H

// ego_planner_core 与宿主的日志桥。
// 核心库不依赖 onboard 的日志实现，只暴露一个函数指针：
//   onboard 侧启动时 setPlannerLogSink(...) 注入写文件实现；
//   未注入时所有 EGO_PLOG 都是空操作（单测/工具不会产生日志）。
#include <cstdarg>
#include <cstdio>

namespace ego_planner {

using PlannerLogSink = void (*)(const char *line);

inline PlannerLogSink &plannerLogSinkRef() {
  static PlannerLogSink sink = nullptr;
  return sink;
}

inline void setPlannerLogSink(PlannerLogSink sink) { plannerLogSinkRef() = sink; }

inline void plannerLogf(const char *fmt, ...) {
  PlannerLogSink sink = plannerLogSinkRef();
  if (!sink)
    return;
  char buf[2048];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  sink(buf);
}

} // namespace ego_planner

#define EGO_PLOG(...) ::ego_planner::plannerLogf(__VA_ARGS__)

#endif
