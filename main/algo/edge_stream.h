#pragma once

#include "common.h"
#include "imu_ring.h"

/* 超过一个 20 点窗口并留一轮检测调度余量。 */
#define EDGE_STALE_US 250000LL

/**
 * 处理一条采样，或在环形缓冲为空时传 NULL 检查断流。
 * now_us 与 sample->ts_us 均取自单调时钟。返回 true 时应生成一次告警。
 * 调用方需将判定、快照写入与阈值变更串行化。
 */
bool edge_stream_update(edge_detector_t *detector, edge_snapshot_t *view,
                        const imu_sample_t *sample, int64_t now_us);
