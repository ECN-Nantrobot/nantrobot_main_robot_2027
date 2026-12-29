#include "motor.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "esp_check.h"
#include <stdlib.h>

#define MOTOR_TIMER_RESOLUTION_HZ 1000000
#define MOTOR_DEFAULT_PERIOD_TICKS 1000
#define MOTOR_PCNT_LOW_LIMIT -32768
#define MOTOR_PCNT_HIGH_LIMIT 32767
#define MOTOR_MIN_STEPS_PER_S 16
#define MOTOR_MAX_STEPS_PER_S 40000 //for now. To be verified


static const char *TAG = "motor";

struct motor_t {
     
    motor_config_t config;

    //pwm
    mcpwm_timer_handle_t timer ; 
    mcpwm_oper_handle_t oper ; // links timer to generator
    mcpwm_cmpr_handle_t cmpr;
    mcpwm_gen_handle_t gen;
    bool timer_enabled;

    //pulse counter :: Helps with getting position traveled
    pcnt_unit_handle_t pcnt;
    pcnt_channel_handle_t channel;
    bool counter_enabled;

    bool running;


} ;

// Release everything a motor owns, newest first, then the motor itself.
// Also used when motor_new() fails halfway: handles that were never created
// are still NULL (from calloc), so they are skipped.

static void motor_release(motor_handle_t motor)
{
    if (motor->running) {
        mcpwm_timer_start_stop(motor->timer, MCPWM_TIMER_STOP_EMPTY);
    }
    if (motor->timer_enabled) {
        mcpwm_timer_disable(motor->timer);
    }

    if (motor->counter_enabled) {
        pcnt_unit_stop(motor->pcnt);
        pcnt_unit_disable(motor->pcnt);
    }
    if (motor->channel) {
        pcnt_del_channel(motor->channel);
    }
    if (motor->pcnt) {
        pcnt_del_unit(motor->pcnt);
    }

    if (motor->gen) {
        mcpwm_del_generator(motor->gen);
    }
    if (motor->cmpr) {
        mcpwm_del_comparator(motor->cmpr);
    }
    if (motor->oper) {
        mcpwm_del_operator(motor->oper);
    }
    if (motor->timer) {
        mcpwm_del_timer(motor->timer);
    }
    free(motor);
}

esp_err_t motor_new(const motor_config_t *config, motor_handle_t *ret_motor)
{

    if (config ==NULL ||  ret_motor ==NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->steps_per_rev == 0)
    {
        ESP_LOGE(TAG, "steps_per_rev must be greater than 0");
        return ESP_ERR_INVALID_ARG;
    }

    switch (config->microstep)
    {
        case MOTOR_MICROSTEP_FULL:
        case MOTOR_MICROSTEP_HALF:
        case MOTOR_MICROSTEP_QUARTER:
        case MOTOR_MICROSTEP_EIGHTH:
        case MOTOR_MICROSTEP_SIXTEENTH:
            break;
        default:
            ESP_LOGE(TAG, "invalid microstep %d", (int)config->microstep);
            return ESP_ERR_INVALID_ARG;
    }

    if (!GPIO_IS_VALID_OUTPUT_GPIO(config->step_gpio) || !GPIO_IS_VALID_OUTPUT_GPIO(config->dir_gpio))
    {
        ESP_LOGE(TAG, "STEP (GPIO %d) and DIR (GPIO %d) must be output-capable pins",
                 config->step_gpio, config->dir_gpio);
        return ESP_ERR_INVALID_ARG;
    }

    motor_handle_t motor =  calloc(1, sizeof(struct motor_t));
    esp_err_t ret = ESP_OK;

    if (motor == NULL)
    {
        return ESP_ERR_NO_MEM;
    }
    
    motor->config = *config;

    mcpwm_timer_config_t timer_config = {
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .group_id = 0,
        .resolution_hz = MOTOR_TIMER_RESOLUTION_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = MOTOR_DEFAULT_PERIOD_TICKS,
        .flags.update_period_on_empty =true 
    };

    // create the timer and store its handle in the motor
    ESP_GOTO_ON_ERROR(mcpwm_new_timer(&timer_config, &motor->timer),
                      err, TAG, "failed to create MCPWM timer");

    mcpwm_operator_config_t oper_config = { .group_id = 0 };

    ESP_GOTO_ON_ERROR(mcpwm_new_operator(&oper_config, &motor->oper),
                      err, TAG, "failed to create MCPWM operator");

    ESP_GOTO_ON_ERROR(mcpwm_operator_connect_timer(motor->oper, motor->timer),
                      err, TAG, "failed to connect operator to timer");

    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
    };

    ESP_GOTO_ON_ERROR(mcpwm_new_comparator(motor->oper, &comparator_config, &motor->cmpr), 
                     err,TAG, "failed to create MCPWM comparator");
    ESP_GOTO_ON_ERROR (mcpwm_comparator_set_compare_value(motor->cmpr, MOTOR_DEFAULT_PERIOD_TICKS/2), 
                        err, TAG, "failed to assign value to MCPWM comparator");    
    
    mcpwm_generator_config_t generator_config = {
        .gen_gpio_num = motor->config.step_gpio
    };

    ESP_GOTO_ON_ERROR(mcpwm_new_generator(motor->oper, &generator_config, &motor->gen ),
                        err, TAG, "failed to create MCPWM generator");
                        
    ESP_GOTO_ON_ERROR(mcpwm_generator_set_action_on_timer_event(motor->gen, 
                        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)),
                        err, TAG, "failed to set action on timer event");
                        
    ESP_GOTO_ON_ERROR(mcpwm_generator_set_action_on_compare_event(motor->gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, motor->cmpr, MCPWM_GEN_ACTION_LOW)),
                        err, TAG, "failed to set action on compare event");  
                        
    gpio_config_t config_gpio ={
        .pin_bit_mask = 1ULL << motor->config.dir_gpio, // 64 bit mask with only bit n set . how gpio_config can configure several pins at a go.
        .mode = GPIO_MODE_OUTPUT
    };

    ESP_GOTO_ON_ERROR(gpio_config(&config_gpio),
                        err, TAG, "failed to configure DIR pin");
                  
    ESP_GOTO_ON_ERROR (gpio_set_level(motor->config.dir_gpio, 0),
                        err, TAG, "failed to set direction pin level");                    


    pcnt_unit_config_t pcnt_config = {
        .low_limit = MOTOR_PCNT_LOW_LIMIT,
        .high_limit = MOTOR_PCNT_HIGH_LIMIT,
        .flags.accum_count = true,  // avoids wrapping up of position
    };                    
     
    ESP_GOTO_ON_ERROR (pcnt_new_unit(&pcnt_config, &motor->pcnt),
                        err, TAG, "failed to create PCNT unit");                    

    pcnt_chan_config_t config_channel = {
        .edge_gpio_num = motor->config.step_gpio,
        .level_gpio_num = motor->config.dir_gpio
    };                   

    ESP_GOTO_ON_ERROR(pcnt_new_channel(motor->pcnt, &config_channel, &motor->channel),
                        err, TAG, "failed to configure channel");

    ESP_GOTO_ON_ERROR(pcnt_channel_set_edge_action(motor->channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD),
                        err, TAG, "failed to set edge level action");

    // Forward must count up on both motors. The inverted motor drives DIR
    // high for forward, so its two level actions are swapped.
    if (motor->config.invert_direction) {
        // DIR high: keep counting up, DIR low: count down
        ESP_GOTO_ON_ERROR(pcnt_channel_set_level_action(motor->channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                            err, TAG, "failed to set action level");
    }
    else {
        // DIR high: count down, DIR low: keep counting up
        ESP_GOTO_ON_ERROR(pcnt_channel_set_level_action(motor->channel, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP),
                            err, TAG, "failed to set action level");
    }

    ESP_GOTO_ON_ERROR(pcnt_unit_add_watch_point(motor->pcnt , MOTOR_PCNT_HIGH_LIMIT),
                        err, TAG, "failed to add upper watch limit");
    ESP_GOTO_ON_ERROR(pcnt_unit_add_watch_point(motor->pcnt , MOTOR_PCNT_LOW_LIMIT),
                        err, TAG, "failed to add lower watch limit");
    
    ESP_GOTO_ON_ERROR(pcnt_unit_enable(motor->pcnt),
                        err, TAG, "failed to enable counter");
    motor->counter_enabled = true;       
                        
    ESP_GOTO_ON_ERROR(pcnt_unit_clear_count(motor->pcnt),
                        err, TAG, "failed to clear counter");
    ESP_GOTO_ON_ERROR(pcnt_unit_start(motor->pcnt),
                        err, TAG, "failed to start counter");                     

              

    ESP_GOTO_ON_ERROR(mcpwm_timer_enable(motor->timer),
                        err, TAG, "failed to enable timer");
    motor->timer_enabled = true;

    // The timer is enabled but not started: no pulse leaves the STEP pin until
    // motor_set_speed() asks for a speed.

    *ret_motor = motor;
             
    ESP_LOGI(TAG, "motor created: STEP GPIO %d, DIR GPIO %d, %d steps/rev, 1/%d microstep",
             config->step_gpio, config->dir_gpio, config->steps_per_rev, (int)config->microstep);


    return ESP_OK;

err:
    motor_release(motor);
    return ret;
}

esp_err_t motor_del(motor_handle_t motor)
{
    if (motor == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    motor_release(motor);
    return ESP_OK;
}

// get position
esp_err_t motor_get_position(motor_handle_t motor, int32_t *ret_position) {
    
    if (motor == NULL || ret_position == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    int value_count ;
    esp_err_t err = pcnt_unit_get_count(motor->pcnt, &value_count);
    
    if (err==ESP_OK) {
        
        *ret_position = (int32_t)value_count;
    }
   return err;
}

esp_err_t motor_set_speed(motor_handle_t motor, int32_t steps_per_s) {
    if(motor == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    int32_t speed =abs(steps_per_s);

    if (speed < MOTOR_MIN_STEPS_PER_S)
    {
        if (motor->running)
        {
            ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(motor->timer, MCPWM_TIMER_STOP_EMPTY),
                                TAG, "failed to stop timer");
            motor->running = false;
        }
       return ESP_OK; 
    }

    bool backward = false ;
     if (steps_per_s < 0)
     {
        backward = true;
     }


     if (speed>  MOTOR_MAX_STEPS_PER_S)
     {
        speed =MOTOR_MAX_STEPS_PER_S;
     }
    
     if (backward != motor->config.invert_direction)
     {
        ESP_RETURN_ON_ERROR(gpio_set_level(motor->config.dir_gpio, 1),
                            TAG, "failed to set DIR pin");
     }
      
     else
     {
        ESP_RETURN_ON_ERROR(gpio_set_level(motor->config.dir_gpio, 0),
                            TAG, "failed to set DIR pin");
     }
     
    int32_t period = MOTOR_TIMER_RESOLUTION_HZ / speed;

    ESP_RETURN_ON_ERROR(mcpwm_timer_set_period(motor->timer, period),
                        TAG, "failed to set timer period");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(motor->cmpr, period / 2),
                        TAG, "failed to set compare value");

    if (!motor->running)
    {
        ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(motor->timer, MCPWM_TIMER_START_NO_STOP),
                            TAG, "failed to start timer");
        motor->running = true;
    }
    return ESP_OK;

}
