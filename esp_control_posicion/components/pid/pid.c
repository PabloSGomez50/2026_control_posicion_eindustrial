#include "pid.h"
#include "esp_log.h"

static const char *TAG = "PID";

/**
 * @brief   Asigns the previous variables
 * 
 * @param   pid_variables variables for the PID control
 * @return  esp_err_t
 */
esp_err_t pid_prev_variables(pid_variables_t *pid_variables);

/**
 * @brief   Limits the value of a variable
 * 
 * @param   variable variable to limit
 * @param   pid_variables variables for the PID control
 * @return  esp_err_t
 */
esp_err_t pid_limit(float *variable, pid_variables_t *pid_variables, float max_limit, float min_limit);

esp_err_t pid_position(pid_params_t pid_params, pid_variables_t *pid_variables) {
    pid_variables->integral_action += pid_params.ki * pid_params.ts * (pid_variables->e_0 + pid_variables->e_1);

    if(pid_params.windup == WITH_WINDUP) {
        pid_limit(&pid_variables->integral_action, pid_variables, INT_LIMIT, -INT_LIMIT);
    }

    switch (pid_params.kick) {
        case WITH_KICK: {
            pid_variables->u = pid_variables->integral_action + 
                               pid_params.kd * (pid_variables->e_0 - pid_variables->e_1) / pid_params.ts +
                               pid_params.kp * pid_variables->e_0;
        } break;

        case NO_KICK: {
            pid_variables->u = pid_variables->integral_action - 
                               pid_params.kd * (pid_variables->y_0 - pid_variables->y_1) / pid_params.ts +
                               pid_params.kp * pid_variables->e_0;
        } break;
    }

    pid_limit(&pid_variables->u, pid_variables, pid_variables->max_out, pid_variables->min_out);

    pid_prev_variables(pid_variables);

    return ESP_OK;
}

esp_err_t pid_limit(float *variable, pid_variables_t *pid_variables, float max_limit, float min_limit) {
    if(*variable > max_limit)
        *variable = max_limit;
    if(*variable < min_limit)
        *variable = min_limit;
    return ESP_OK;
}

esp_err_t pid_prev_variables(pid_variables_t *pid_variables) {
    pid_variables->e_1 = pid_variables->e_0;
    pid_variables->y_1 = pid_variables->y_0;

    return ESP_OK;
}
