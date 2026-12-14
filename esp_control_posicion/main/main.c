#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/usb_serial_jtag.h"
#include "as5600.h"
#include "l298n.h"
#include "pid.h"

#define TAG "EI_MAIN"
#define DIR_GPIO_NUM GPIO_NUM_4
#define I2C_MASTER_PORT I2C_NUM_0
#define I2C_MASTER_SCL_IO GPIO_NUM_9
#define I2C_MASTER_SDA_IO GPIO_NUM_8

#define ERROR_DEADBAND_ENTER    1.0f
#define ERROR_DEADBAND_EXIT     2.0f

#define DEADZONE_PWM            480
#define PWM_FREQ                20000
#define PWM_RES                 LEDC_TIMER_10_BIT
#define PWM_MAX                 (1 << PWM_RES)
#define PWM_GPIO                GPIO_NUM_1
#define IN1_GPIO                GPIO_NUM_2
#define IN2_GPIO                GPIO_NUM_3
#define PID_TS                  5 // En ms
_Static_assert(configTICK_RATE_HZ >= (1000 / PID_TS), "CONFIG_FREERTOS_HZ must support PID_TS");

#define USB_BUFF                256
#define USB_TX_TIMEOUT_MS       20
#define USB_TX_FAIL_STOP_COUNT  25
#define TX_QUEUE_LEN            16

typedef struct {
    pid_params_t pid_params;
    float ref;
    bool start;
    bool reset_pid;
    SemaphoreHandle_t mutex;
    TaskHandle_t pid_task;
} control_context_t;

typedef enum {
    TX_TELEMETRY,
    TX_ACK,
    TX_PARAMS,
} tx_type_t;

typedef struct {
    float kp;
    float ki;
    float kd;
    float ref;
    bool windup;
    bool kick;
    bool running;
} pid_snapshot_t;

typedef struct {
    tx_type_t type;
    float ref;
    float angle;
    float u_control;
    char ack_msg[48];
    pid_snapshot_t params;
} uart_transmit_t;

QueueHandle_t q_angle;
QueueHandle_t q_tx_data;

void usb_init(void);

static void stop_motor(pwm_handle_t pwm_handle, direction_gpio_t direction_gpio) {
    l298n_set_dc(pwm_handle, 0);
    l298n_change_dir(direction_gpio, NO_DIRECTION);
}

void task_read_angle(void *params) {
    as5600_init_dir(DIR_GPIO_NUM);
    as5600_set_dir(DIR_GPIO_NUM, 0);
    i2c_master_bus_handle_t bus_handle;
    i2c_master_bus_config_t i2c_mst_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_MASTER_PORT,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_mst_config, &bus_handle));

    i2c_device_config_t as5600_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AS5600_ADDRESS,
        .scl_speed_hz = 400000,
    };
    i2c_master_dev_handle_t as5600_handle;

    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &as5600_cfg, &as5600_handle));

    TickType_t ticks = xTaskGetTickCount();
    as5600_status_t status;
    uint16_t angle;
    float degrees = 0.0f;

    while(1) {
        if (as5600_get_status((as5600_handle_t)as5600_handle, &status) == ESP_OK && status.md) {
            if (as5600_get_angle((as5600_handle_t)as5600_handle, &angle) == ESP_OK) {
                degrees = as5600_angle_to_degrees(angle) + 22;
                if(degrees >= 360) degrees -= 360;
            } else {
                ESP_LOGE(TAG, "Failed to read angle");
            }
        } else {
            ESP_LOGE(TAG, "Invalid status");
        }
        xQueueOverwrite(q_angle, &degrees);
        vTaskDelayUntil(&ticks, pdMS_TO_TICKS(PID_TS));
    }
}

void task_pid(void *params) {
    control_context_t *ctx = (control_context_t *)params;

    pid_variables_t pid_variables = {
        .e_0 = 0, .e_1 = 0,
        .integral_action = 0,
        .max_out = PWM_MAX, .min_out = -PWM_MAX,
        .u = 0,
        .y_0 = 0, .y_1 = 0,
    };

    pwm_handle_t pwm_handle;
    pwm_config_t pwm_config = {
        .ledc_timer_config = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_10_BIT,
            .timer_num = LEDC_TIMER_0,
            .freq_hz = PWM_FREQ,
            .clk_cfg = LEDC_AUTO_CLK,
        },
        .ledc_channel_config = {
            .gpio_num = PWM_GPIO,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_0,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        },
    };
    direction_gpio_t direction_gpio = {
        .in1 = IN1_GPIO,
        .in2 = IN2_GPIO,
    };
    ESP_ERROR_CHECK(l298n_init(pwm_config, &pwm_handle, direction_gpio));
    ESP_ERROR_CHECK(ledc_fade_func_install(0));

    pid_params_t pid_params;
    float angle = 0, ref = 0;
    float angle_prev = 0, angle_unwrapped = 0;
    bool start = false;
    bool reset_pid = true;
    bool in_deadband = false;

    uart_transmit_t uart_tx_data;

    while(1) {
        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
        if (ctx->start && !usb_serial_jtag_is_connected()) {
            ESP_LOGW(TAG, "USB disconnected, stopping motor");
            ctx->start = false;
        }
        pid_params = ctx->pid_params;
        ref = ctx->ref;
        start = ctx->start;
        reset_pid = ctx->reset_pid;
        ctx->reset_pid = false;
        xSemaphoreGive(ctx->mutex);

        if(!start) {
            stop_motor(pwm_handle, direction_gpio);
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            continue;
        }

        xQueueReceive(q_angle, &angle, portMAX_DELAY);

        float error = ref - angle;

        if(error > 180.0f)       error -= 360.0f;
        else if(error < -180.0f) error += 360.0f;

        if(reset_pid) {
            angle_prev = angle;
            angle_unwrapped = angle;
            pid_variables.integral_action = 0;
            pid_variables.e_1 = error;
            pid_variables.y_1 = angle;
            in_deadband = false;
            reset_pid = false;
        }

        float abs_err = fabsf(error);
        if (!in_deadband && abs_err <= ERROR_DEADBAND_ENTER) {
            in_deadband = true;
        }
        else if (in_deadband && abs_err >= ERROR_DEADBAND_EXIT) {
            in_deadband = false;
        }

        float d = angle - angle_prev;
        if(d > 180.0f) d -= 360.0f;
        else if(d < -180.0f) d += 360.0f;
        angle_prev = angle;
        angle_unwrapped += d;

        uint32_t duty = 0;

        if (in_deadband) {
            // Apagar puente H para evitar calentamiento y conmutación innecesaria
            stop_motor(pwm_handle, direction_gpio);

            // Mantener actualizadas las variables de estado derivativas sin acumular integral
            pid_variables.y_0 = angle_unwrapped;
            pid_variables.y_1 = angle_unwrapped;
            pid_variables.e_0 = error;
            pid_variables.e_1 = error;
            pid_variables.u   = 0.0f;
            pid_variables.integral_action = 0.0f;
        } else {
            pid_variables.y_0 = angle_unwrapped;
            pid_variables.e_0 = error;

            pid_position(pid_params, &pid_variables);

            if (pid_variables.u < 0.0f) {
                l298n_change_dir(direction_gpio, COUNTER_CLOCKWISE);
            } else {
                l298n_change_dir(direction_gpio, CLOCKWISE);
            }

            // Evitar pérdida de resolución por truncamiento antes de escalar
            float u_abs = fabsf(pid_variables.u);
            if (u_abs > (float)PWM_MAX) u_abs = (float)PWM_MAX;

            if (u_abs > 0.0f) {
                duty = DEADZONE_PWM + (uint32_t)(u_abs * (float)(PWM_MAX - DEADZONE_PWM) / (float)PWM_MAX);
            }
            l298n_set_dc(pwm_handle, duty);
        }

        uart_tx_data.type = TX_TELEMETRY;
        uart_tx_data.ref = ref;
        uart_tx_data.angle = angle;
        uart_tx_data.u_control = duty;
        xQueueSendToBack(q_tx_data, &uart_tx_data, 0);
    }
}

void task_uart_tx(void *params) {
    control_context_t *ctx = (control_context_t *)params;
    uart_transmit_t final_buffer;
    char buffer[USB_BUFF];
    int consecutive_tx_failures = 0;

    while(1) {
        xQueueReceive(q_tx_data, &final_buffer, portMAX_DELAY);

        int len = 0;
        if (final_buffer.type == TX_ACK) {
            len = snprintf(buffer, sizeof(buffer), "%s", final_buffer.ack_msg);
        } else if (final_buffer.type == TX_PARAMS) {
            len = snprintf(
                buffer,
                sizeof(buffer),
                "ok params kp:%.6f ki:%.6f kd:%.6f windup:%d kick:%d ref:%.6f state:%d\n",
                final_buffer.params.kp,
                final_buffer.params.ki,
                final_buffer.params.kd,
                final_buffer.params.windup ? 1 : 0,
                final_buffer.params.kick ? 1 : 0,
                final_buffer.params.ref,
                final_buffer.params.running ? 1 : 0
            );
        } else {
            len = snprintf(
                buffer,
                sizeof(buffer),
                "R%.2fA%.2fU%.2f\n",
                final_buffer.ref,
                final_buffer.angle,
                final_buffer.u_control
            );
        }

        if (len <= 0) {
            continue;
        }
        size_t to_write = (len < (int)sizeof(buffer)) ? (size_t)len : (sizeof(buffer) - 1);

        if (!usb_serial_jtag_is_connected()) {
            if (final_buffer.type == TX_TELEMETRY) {
                xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                ctx->start = false;
                xSemaphoreGive(ctx->mutex);
            }
            consecutive_tx_failures = 0;
            continue;
        }

        int written = usb_serial_jtag_write_bytes(buffer, to_write, pdMS_TO_TICKS(USB_TX_TIMEOUT_MS));
        if (written > 0) {
            consecutive_tx_failures = 0;
        } else if (final_buffer.type == TX_TELEMETRY) {
            consecutive_tx_failures++;
            if (consecutive_tx_failures >= USB_TX_FAIL_STOP_COUNT) {
                ESP_LOGW(TAG, "USB TX timeout, stopping motor");
                xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                ctx->start = false;
                xSemaphoreGive(ctx->mutex);
                consecutive_tx_failures = 0;
            }
        }
    }
}

void task_uart_rx(void *params) {
    control_context_t *ctx = (control_context_t *)params;
    uart_transmit_t uart_transmit;
    char rx_buff[USB_BUFF];
    int rx_idx = 0;
    bool rx_overflow = false;

    while(1) {
        uint8_t ch;
        int read_len = usb_serial_jtag_read_bytes(&ch, 1, portMAX_DELAY);

        if(read_len > 0) {
            if(ch == '\n' || ch == '\r') {
                if (rx_overflow) {
                    ESP_LOGW(TAG, "RX line overflow discarded");
                    rx_idx = 0;
                    rx_overflow = false;
                    continue;
                }
                if(rx_idx > 0) {
                    rx_buff[rx_idx] = '\0';
                    float value = 0.0f;

                    if (strcmp(rx_buff, "get") == 0) {
                        uart_transmit.type = TX_PARAMS;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        uart_transmit.params.kp = ctx->pid_params.kp;
                        uart_transmit.params.ki = ctx->pid_params.ki;
                        uart_transmit.params.kd = ctx->pid_params.kd;
                        uart_transmit.params.ref = ctx->ref;
                        uart_transmit.params.windup = (ctx->pid_params.windup == WITH_WINDUP);
                        uart_transmit.params.kick = (ctx->pid_params.kick == WITH_KICK);
                        uart_transmit.params.running = ctx->start;
                        xSemaphoreGive(ctx->mutex);
                    }
                    else if (strcmp(rx_buff, "start") == 0) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->start = true;
                        ctx->reset_pid = true;
                        xSemaphoreGive(ctx->mutex);
                        if (ctx->pid_task != NULL) {
                            xTaskNotifyGive(ctx->pid_task);
                        }
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok start\n");
                    }
                    else if (strcmp(rx_buff, "stop") == 0) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->start = false;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok stop\n");
                    }
                    else if (sscanf(rx_buff, "set kp %f", &value) == 1) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->pid_params.kp = value;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok kp:%f\n", value);
                    }
                    else if (sscanf(rx_buff, "set kd %f", &value) == 1) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->pid_params.kd = value;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok kd:%f\n", value);
                    }
                    else if (sscanf(rx_buff, "set ki %f", &value) == 1) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->pid_params.ki = value;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok ki:%f\n", value);
                    }
                    else if (sscanf(rx_buff, "set windup %f", &value) == 1) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->pid_params.windup = (value != 0) ? WITH_WINDUP : NO_WINDUP;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok windup:%f\n", value);
                    }
                    else if (sscanf(rx_buff, "set kick %f", &value) == 1) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->pid_params.kick = (value != 0) ? WITH_KICK : NO_KICK;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok kick:%f\n", value);
                    }
                    else if (sscanf(rx_buff, "set ref %f", &value) == 1) {
                        uart_transmit.type = TX_ACK;
                        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
                        ctx->ref = value;
                        xSemaphoreGive(ctx->mutex);
                        snprintf(uart_transmit.ack_msg, sizeof(uart_transmit.ack_msg), "ok ref:%f\n", value);
                    } else {
                        ESP_LOGW(TAG, "Unknown command received: %s", rx_buff);
                        rx_idx = 0;
                        continue;
                    }

                    xQueueSendToBack(q_tx_data, &uart_transmit, pdMS_TO_TICKS(50));
                    rx_idx = 0;
                }
            }
            else if (!rx_overflow) {
                if(rx_idx < USB_BUFF - 1) {
                    rx_buff[rx_idx++] = ch;
                } else {
                    rx_overflow = true;
                }
            }
        }
    }
}

void app_main(void) {
    static control_context_t control_ctx = {
        .pid_params = {
            .kp = 4.0f,
            .ki = 3.0f,
            .kd = 0.1f,
            .ts = (float)PID_TS / 1000.0f,
            .kick = WITH_KICK,
            .windup = NO_WINDUP,
        },
        .ref = 0.0f,
        .start = false,
        .reset_pid = true,
        .mutex = NULL,
        .pid_task = NULL,
    };

    control_ctx.mutex = xSemaphoreCreateMutex();
    configASSERT(control_ctx.mutex != NULL);

    q_angle = xQueueCreate(1, sizeof(float));
    q_tx_data = xQueueCreate(TX_QUEUE_LEN, sizeof(uart_transmit_t));
    ESP_LOGI(TAG, "Queue created");
    usb_init();

    xTaskCreate(
        task_read_angle,
        "task_read_angle",
        1024 * 4,
        NULL,
        tskIDLE_PRIORITY + 1,
        NULL
    );
    ESP_LOGI(TAG, "Task created: task_read_angle");
    xTaskCreate(
        task_pid,
        "task_pid",
        1024 * 4,
        &control_ctx,
        tskIDLE_PRIORITY + 1,
        &control_ctx.pid_task
    );
    ESP_LOGI(TAG, "Task created: task_pid");
    xTaskCreate(
        task_uart_tx,
        "task_uart_tx",
        1024 * 4,
        &control_ctx,
        tskIDLE_PRIORITY + 1,
        NULL
    );
    ESP_LOGI(TAG, "Task created: task_uart_tx");
    xTaskCreate(
        task_uart_rx,
        "task_uart_rx",
        1024 * 4,
        &control_ctx,
        tskIDLE_PRIORITY + 1,
        NULL
    );
    ESP_LOGI(TAG, "Task created: task_uart_rx");
}

void usb_init(void) {
    usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    // Instalar driver de USB Serial JTAG
    usb_serial_jtag_driver_install(&usb_config);
}
