#include "tasks.h"

#include "edge_stream.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "TASK_DETECT";

/* 每轮逐条消费样本，缓冲为空时也要检查采集是否停止。 */
static void detect_task(void *arg)
{
    (void)arg;
    imu_sample_t sample;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(APP_DETECT_PERIOD_MS));

        for (;;) {
            const bool has_sample = imu_ring_pop(&g_imu_ring, &sample);
            edge_alert_t alert;
            /* 远程调阈值也持有这把锁。告警记录必须使用判定时的阈值。 */
            xSemaphoreTake(g_state_mutex, portMAX_DELAY);
            const bool was_valid = g_edge.state != EDGE_STATE_UNKNOWN;
            const bool fire = edge_stream_update(&g_detector, &g_edge,
                                                 has_sample ? &sample : NULL,
                                                 esp_timer_get_time());
            const bool valid = g_edge.state != EDGE_STATE_UNKNOWN;
            if (fire) {
                alert = (edge_alert_t){
                    .rms = g_edge.rms,
                    .threshold = g_detector.threshold_on,
                    .state = g_edge.state,
                    .ts_ms = g_edge.last_sample_us / 1000,
                };
            }
            xSemaphoreGive(g_state_mutex);

            if (was_valid && !valid) {
                ESP_LOGW(TAG, "IMU data stale: UNKNOWN, check MPU6050/I2C");
            } else if (!was_valid && valid) {
                ESP_LOGI(TAG, "IMU ready: %d fresh samples", EDGE_WINDOW_SIZE);
            }
            if (!has_sample) {
                break;
            }
            if (fire) {
                if (xQueueSend(g_alert_queue, &alert, 0) != pdPASS) {
                    ESP_LOGW(TAG, "alert queue full, event dropped");
                } else {
                    ESP_LOGW(TAG, "ALARM rms=%.3fg (threshold %.3fg)", alert.rms,
                             alert.threshold);
                }
            }
        }
    }
}

void task_detect_start(void)
{
    xTaskCreate(detect_task, "task_detect", APP_STACK_DETECT, NULL,
                APP_PRIO_DETECT, &g_task_handles[APP_TASK_DETECT]);
}
