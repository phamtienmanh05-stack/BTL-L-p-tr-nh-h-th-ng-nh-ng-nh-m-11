#include "hal_data.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <app_uart.h>
// ===================== AI MODEL =====================
#include "model.h"      // phải chứa khai báo AI_Init, AI_Run, output_buffer
void AI_Init(void);
void AI_Run(float* input_data);
extern float output_buffer[3];

// ===================== WINDOW CONFIG =====================
#define WINDOW 5
#define FEAT   3

float window_buffer[WINDOW][FEAT];
float flat_input[WINDOW * FEAT];
static int  current_idx    = 0;
static bool is_buffer_full = false;

// ===================== CALLBACK & BIẾN HỖ TRỢ =====================
#define G_ZMOD4XXX_SENSOR0_NON_BLOCKING (1)
#define G_ZMOD4XXX_SENSOR0_IRQ_ENABLE   (1)

#if G_ZMOD4XXX_SENSOR0_NON_BLOCKING
volatile bool g_zmod4xxx_i2c_completed = false;
volatile rm_zmod4xxx_event_t g_zmod4xxx_i2c_callback_event;
#endif
#if G_ZMOD4XXX_SENSOR0_IRQ_ENABLE
volatile bool g_zmod4xxx_irq_completed = false;
#endif

void zmod4xxx_comms_i2c_callback(rm_zmod4xxx_callback_args_t * p_args)
{
#if G_ZMOD4XXX_SENSOR0_NON_BLOCKING
    g_zmod4xxx_i2c_callback_event = p_args->event;
    if (RM_ZMOD4XXX_EVENT_ERROR != p_args->event)
    {
        g_zmod4xxx_i2c_completed = true;
    }
#else
    FSP_PARAMETER_NOT_USED(p_args);
#endif
}

void zmod4xxx_irq_callback(rm_zmod4xxx_callback_args_t * p_args)
{
#if G_ZMOD4XXX_SENSOR0_IRQ_ENABLE
    if (RM_ZMOD4XXX_EVENT_MEASUREMENT_COMPLETE == p_args->event)
    {
        g_zmod4xxx_irq_completed = true;
    }
#else
    FSP_PARAMETER_NOT_USED(p_args);
#endif
}

// ===================== HÀM AI =====================
void add_to_window(rm_zmod4xxx_iaq_1st_data_t *d)
{
    window_buffer[current_idx][0] = (float)d->tvoc;
    window_buffer[current_idx][1] = (float)d->eco2;
    window_buffer[current_idx][2] = (float)d->etoh;
    current_idx++;
    if (current_idx >= WINDOW)
    {
        current_idx    = 0;
        is_buffer_full = true;
    }
}

/*
 * Chuẩn hóa dữ liệu trước khi đưa vào mô hình AI.
 *
 * QUAN TRỌNG: Các hằng số MEAN và SCALE bên dưới là GIÁ TRỊ TẠM THỜI
 * dựa trên quan sát thực tế từ cảm biến. Bạn cần thay thế chúng bằng
 * giá trị mean và std thực sự từ scaler đã dùng khi huấn luyện (Python).
 *
 * Công thức:  normalized = (raw_value - MEAN) / SCALE
 */
#define TVOC_MEAN  0.01f    // Thay bằng giá trị thực từ StandardScaler.mean_[0]
#define TVOC_SCALE 0.01f    // Thay bằng StandardScaler.scale_[0]
#define ECO2_MEAN  400.0f   // Thay bằng StandardScaler.mean_[1]
#define ECO2_SCALE 100.0f   // Thay bằng StandardScaler.scale_[1]
#define ETOH_MEAN  0.005f   // Thay bằng StandardScaler.mean_[2]
#define ETOH_SCALE 0.005f   // Thay bằng StandardScaler.scale_[2]

void flatten_window(void)
{
    int k = 0;
    for (int i = 0; i < WINDOW; i++)
    {
        // Scale từng đặc trưng về phân phối chuẩn (gần với dữ liệu huấn luyện)
        float tvoc_norm = (window_buffer[i][0] - TVOC_MEAN) / TVOC_SCALE;
        float eco2_norm = (window_buffer[i][1] - ECO2_MEAN) / ECO2_SCALE;
        float etoh_norm = (window_buffer[i][2] - ETOH_MEAN) / ETOH_SCALE;

        flat_input[k++] = tvoc_norm;
        flat_input[k++] = eco2_norm;
        flat_input[k++] = etoh_norm;
    }
}

// ===================== QUICK SETUP & GETTING =====================
#define G_ZMOD4XXX_SENSOR0_DELAY_50     (50)
#define G_ZMOD4XXX_SENSOR0_DELAY_MS     (1000)

void g_comms_i2c_bus0_quick_setup(void)
{
    fsp_err_t err;
    i2c_master_instance_t * p_driver_instance =
        (i2c_master_instance_t *) g_comms_i2c_bus0_extended_cfg.p_driver_instance;
    err = p_driver_instance->p_api->open(p_driver_instance->p_ctrl, p_driver_instance->p_cfg);
    assert(FSP_SUCCESS == err);
}

void g_zmod4xxx_sensor0_quick_setup(void)
{
    fsp_err_t err;
    err = g_zmod4xxx_sensor0.p_api->open(g_zmod4xxx_sensor0.p_ctrl, g_zmod4xxx_sensor0.p_cfg);
    assert(FSP_SUCCESS == err);
}

bool g_zmod4xxx_sensor0_quick_getting_iaq_1st_gen_continuous_mode_data(rm_zmod4xxx_iaq_1st_data_t * p_gas_data)
{
    fsp_err_t              err;
    rm_zmod4xxx_raw_data_t raw;
    bool                   stabilization_complete = false;

#if G_ZMOD4XXX_SENSOR0_IRQ_ENABLE
    g_zmod4xxx_irq_completed = false;
#endif
#if G_ZMOD4XXX_SENSOR0_NON_BLOCKING
    g_zmod4xxx_i2c_completed = false;
#endif

    err = g_zmod4xxx_sensor0.p_api->measurementStart(g_zmod4xxx_sensor0.p_ctrl);
    assert(FSP_SUCCESS == err);

#if G_ZMOD4XXX_SENSOR0_NON_BLOCKING
    while (!g_zmod4xxx_i2c_completed) {}
    g_zmod4xxx_i2c_completed = false;
#endif

    do
    {
#if G_ZMOD4XXX_SENSOR0_IRQ_ENABLE
        while (!g_zmod4xxx_irq_completed) {}
        g_zmod4xxx_irq_completed = false;
#else
        err = g_zmod4xxx_sensor0.p_api->statusCheck(g_zmod4xxx_sensor0.p_ctrl);
        assert(FSP_SUCCESS == err);
#if G_ZMOD4XXX_SENSOR0_NON_BLOCKING
        while (!g_zmod4xxx_i2c_completed) {}
        g_zmod4xxx_i2c_completed = false;
#endif
#endif
        err = g_zmod4xxx_sensor0.p_api->read(g_zmod4xxx_sensor0.p_ctrl, &raw);
        if (err == FSP_ERR_SENSOR_MEASUREMENT_NOT_FINISHED)
        {
            R_BSP_SoftwareDelay(G_ZMOD4XXX_SENSOR0_DELAY_50, BSP_DELAY_UNITS_MILLISECONDS);
        }
    }
    while (err == FSP_ERR_SENSOR_MEASUREMENT_NOT_FINISHED);
    assert(FSP_SUCCESS == err);

#if G_ZMOD4XXX_SENSOR0_NON_BLOCKING
    while (!g_zmod4xxx_i2c_completed) {}
    g_zmod4xxx_i2c_completed = false;
#endif

    err = g_zmod4xxx_sensor0.p_api->iaq1stGenDataCalculate(g_zmod4xxx_sensor0.p_ctrl, &raw, p_gas_data);
    if (err == FSP_SUCCESS)
    {
        stabilization_complete = true;
    }
    else if (err == FSP_ERR_SENSOR_IN_STABILIZATION)
    {
        stabilization_complete = false;
    }
    else
    {
        assert(false);
    }
    return stabilization_complete;
}

// ===================== HAL ENTRY =====================
void hal_entry(void)
{
    g_comms_i2c_bus0_quick_setup();
    g_zmod4xxx_sensor0_quick_setup();

    uart3_init();   // dùng UART thanh ghi

    AI_Init();

    char uart_msg[128];

    while (1)
    {
        rm_zmod4xxx_iaq_1st_data_t iaq_data;
        bool stable = g_zmod4xxx_sensor0_quick_getting_iaq_1st_gen_continuous_mode_data(&iaq_data);

        if (stable)
        {
            snprintf(uart_msg, sizeof(uart_msg),
                     "IAQ -> TVOC:%.5f eCO2:%.5f ETOH:%.5f\r\n",
                     (double)iaq_data.tvoc,
                     (double)iaq_data.eco2,
                     (double)iaq_data.etoh);

            uart3_send_string(uart_msg);

            add_to_window(&iaq_data);

            if (is_buffer_full)
            {
                flatten_window();

                AI_Run(flat_input);

                snprintf(uart_msg, sizeof(uart_msg),
                         "AI -> TVOC: %.5f | eCO2: %.5f | ETOH: %.5f\r\n",
                         output_buffer[0],
                         output_buffer[1],
                         output_buffer[2]);

                uart3_send_string(uart_msg);

                memset(window_buffer, 0, sizeof(window_buffer));
                is_buffer_full = false;
            }
        }

        R_BSP_SoftwareDelay(1000, BSP_DELAY_UNITS_MILLISECONDS);
    }
}
