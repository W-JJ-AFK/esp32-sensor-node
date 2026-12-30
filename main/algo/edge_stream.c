#include "edge_stream.h"

#include <stddef.h>

bool edge_stream_update(edge_detector_t *detector, edge_snapshot_t *view,
                        const imu_sample_t *sample, int64_t now_us)
{
    /* 用采样时间判断批内缺口，用当前时间判断流已停止。 */
    const int64_t check_us = sample ? sample->ts_us : now_us;
    if (detector->primed && check_us - view->last_sample_us >= EDGE_STALE_US) {
        const int64_t last_alert_us = detector->last_alert_us;
        edge_detector_reset(detector);
        detector->last_alert_us = last_alert_us; /* 短暂断流不能绕过告警冷却 */
        *view = (edge_snapshot_t){.state = EDGE_STATE_UNKNOWN};
    }
    if (!sample || now_us - sample->ts_us >= EDGE_STALE_US) {
        return false;
    }

    view->last_sample_us = sample->ts_us;
    const bool fire = edge_detector_feed(detector, sample->ax, sample->ay, sample->az,
                                         sample->ts_us, &view->rms);
    /* 新启动或恢复期间，窗口中的 0 只是占位值，不能作为真实读数。 */
    view->state = detector->win_count == EDGE_WINDOW_SIZE
                    ? detector->state : EDGE_STATE_UNKNOWN;
    if (view->rms > view->peak) {
        view->peak = view->rms;
    }
    return fire;
}
