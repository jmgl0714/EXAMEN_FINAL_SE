#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/i2c.h"
#include "driver/spi_master.h"

//Puntp 3
#define PIN_MOSI 23
#define PIN_MISO 19
#define PIN_SCLK 18
#define PIN_CS   5
#define MCP_SPI_HOST  SPI2_HOST
#define MCP_SPI_FREQ  1000000   
#define MCP_SPI_MODE  0
#define MCP_CMD_WRITE 0x00      // Command bits C1:C0 = 00 for write
#define MCP_CMD_READ  0x03      // Command bits C1:C0 = 11 for read

static spi_device_handle_t mcp4132_handle;
 
static uint8_t mcp4132_build_command(uint8_t address, uint8_t command, uint16_t value)
{
    uint8_t cmd = 0;
 
    cmd |= (address & 0x0F) << 4;  
    cmd |= (command & 0x03) << 2;
    cmd |= (value >> 8) & 0x03; 
 
    return cmd;
}
 
esp_err_t spi_bus_init(void)
{
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_LOGI("MCP4132", "Inicializando SPI");
 
    esp_err_t ret = spi_bus_initialize(
        MCP_SPI_HOST,
        &bus_cfg,
        SPI_DMA_CH_AUTO
    );
 
    if (ret != ESP_OK) { ESP_LOGE("MCP4132", "Error al inicializar SPI bus: %s", esp_err_to_name(ret)); }
    if (ret != ESP_OK) {
        return ret;
    }
 
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = MCP_SPI_FREQ,
        .mode = MCP_SPI_MODE,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
    };
 
    return spi_bus_add_device(
        MCP_SPI_HOST,
        &dev_cfg,
        &mcp4132_handle
    );
}
 
// b)
 
esp_err_t mcp4132_write_register(uint8_t address, uint16_t value)
{
    uint8_t tx_data[2];
 
    tx_data[0] = mcp4132_build_command(address, MCP_CMD_WRITE, value);
    tx_data[1] = value & 0xFF;
 
    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
 
    trans.length = 16;
    trans.tx_buffer = tx_data;
 
    return spi_device_transmit(mcp4132_handle, &trans);
}
 
// c)
 
uint16_t mcp4132_read_register(uint8_t address)
{
    uint8_t tx_data[2];
    uint8_t rx_data[2];
 
    tx_data[0] = mcp4132_build_command(address, MCP_CMD_READ, 0);
    tx_data[1] = 0x00;  // dummy byte 
 
    memset(rx_data, 0, sizeof(rx_data));
 
    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
 
    trans.length = 16;
    trans.tx_buffer = tx_data;
    trans.rx_buffer = rx_data;
 
    esp_err_t ret = spi_device_transmit(mcp4132_handle, &trans); // Transmit command and receive data

    if (ret != ESP_OK) {
        ESP_LOGE("MCP4132", "SPI error: %s", esp_err_to_name(ret));
        return 0xFFFF;
    }
 
    uint16_t value = ((rx_data[0] & 0x01) << 8) | rx_data[1];
 
    return value;
}
 
 
//Punto 4
 
/*Ecuación 1:
fc = 1 / (2 * pi * RWB * C)
 
Ecuación 2:
RWB = ((RAB*N) / 128) * RW
 
siendo c= 10 nF, RAB=10k Ohm, RW=75 Ohm*/
 
 
#define MCP4132_REG_WIPER0  0x00
#define MCP4132_N_MIN       0
#define MCP4132_N_MAX       128
#define RAB_OHMS            10000.0f
#define RW_OHMS             75.0f
#define C_FARADS            10e-9f
#define PI_VALUE            3.14159265f
 

extern esp_err_t mcp4132_write_register(uint8_t address, uint16_t value);
 
// a) 
esp_err_t mcp4132_set_wiper(uint8_t n)
{
    if (n > MCP4132_N_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
 
    return mcp4132_write_register(MCP4132_REG_WIPER0, (uint16_t)n);
}
 
// b) 
esp_err_t mcp4132_set_cutoff_frequency(float fc_hz)
{
    if (fc_hz <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }
 
    // Ecuación 1 ya despejada
    float target_rwb = 1.0f / (2.0f * PI_VALUE * fc_hz * C_FARADS);
 
    // Ecuación 2 ya despejada
    float n_float = ((target_rwb - RW_OHMS) * 128.0f) / RAB_OHMS;
 
    //N más cercano
    int n = (int)(n_float + 0.5f);
 
    // Validar rango de N
    if (n < MCP4132_N_MIN) {
        n = MCP4132_N_MIN;
        ESP_LOGW("MCP4132", "Calculo N (%.2f) esta debajo del min %d. %d.", n_float, MCP4132_N_MIN, n);
    }
 
    if (n > MCP4132_N_MAX) {
        n = MCP4132_N_MAX;
        ESP_LOGW("MCP4132", "Calculo N (%.2f) esta encima del max %d. %d.", n_float, MCP4132_N_MAX, n);
    }
 
    ESP_LOGI("MCP4132", "For fc=%.2f Hz, Calculado RWB=%.2f Ohm, Wiper N=%d", fc_hz, target_rwb, n);
    return mcp4132_set_wiper((uint8_t)n);
}
