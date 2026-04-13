/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * Copyright 2026 NXP
 */

#include "FreeRTOS.h"
#include <semphr.h>

#include "config.h"
#include "fsl_dspi.h"
#include "la9310_dcs_api.h"
#include "la9310_host_if.h"
#include "la9310_i2cAPI.h"
#include "debug_console.h"
#include "io.h"
#include "core_cm4.h"
#include "drivers/serial/serial_ns16550.h"

#include "immap.h"
#include <string.h>

#include "la9310.h"

#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "lms7002m/spi.h"

#include "eeprom.h"
#include "debug_console.h"

static uint16_t xo_dac_value = 0;

extern struct LA931xDspiInstance *lmsspihandle;
extern int32_t spi_lms7002m_read( struct LA931xDspiInstance * pDspiHandle, uint16_t addr, uint16_t *value );
extern int32_t spi_lms7002m_write( struct LA931xDspiInstance * pDspiHandle, uint16_t addr, uint16_t value );
extern void UseExternalReferenceClock(bool external);
extern int IsExternalRefClkUsed();

extern struct lms7002m_context* rfsoc;
extern struct la9310_info g_la9310_info;

static SemaphoreHandle_t xSwCmdSemaphore;
static volatile int runEngine = 1;

enum CommandStatus { cmd_status_Undefined, cmd_status_Completed, cmd_status_Unknown, cmd_status_Busy, cmd_status_TooManyBlocks, cmd_status_Error, cmd_status_WrongOrder, cmd_status_ResourceDenied, cmd_status_Count };

uint16_t ReadXODAC_EEPROM()
{
    uint16_t dac_value = 0;
    EEPROM_Read(0xFFFE, &dac_value, 2);
    return dac_value;
}

void SetXODAC(uint16_t value)
{
    uint8_t buffer[2] = {value >> 8, value & 0xFF};
    int bytesWritten = iLa9310_I2C_Write(LA9310_FSL_I2C1, 0x4C, 0x30, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, buffer, 2);
    if (bytesWritten != 2)
    {
        log_err("Failed to write XODAC(%d) bytesWritten %d\n", value, bytesWritten);
    }
    else
    {
        xo_dac_value = value;
        log_info("XO_DAC set to (%d)\n", value);
    }
}

static lime_Result SetLA9310SystemClock(struct la9310_info * pLa9310Info, uint32_t system_clk_hz)
{
    if (system_clk_hz == 0)
        return lime_Result_InvalidValue;

    lime_Result result = lms7002m_set_frequency_cgen(rfsoc, 4 * system_clk_hz);
    if (result != lime_Result_Success)
        return result;

    vSerialInit((void *)UART_BASEADDR, UART_BAUDRATE, system_clk_hz * 2);

    uint32_t i2c_input_clk_hz = system_clk_hz / 2;
    iLa9310_I2C_Init( LA9310_FSL_I2C1, i2c_input_clk_hz, LA9310_I2C_FREQ );

    uint32_t spi_input_clk_hz = system_clk_hz * 4 / 2;
    uint32_t spi_frequency = 4000000;
    if (spi_input_clk_hz < spi_frequency*2)
        spi_frequency = spi_input_clk_hz/2;
    vDspiClkSet( lmsspihandle, spi_input_clk_hz, spi_frequency );

    vDcsInit(IN_32(&pLa9310Info->pHif->adc_mask),
        IN_32(&pLa9310Info->pHif->adc_rate_mask),
        IN_32(&pLa9310Info->pHif->dac_mask),
        IN_32(&pLa9310Info->pHif->dac_rate_mask));

    // TODO: reconfigure PPS out phytimer

    return result;
}

static lime_Result ConfigureReferenceClock(uint32_t clk_hz, bool external)
{
    if (clk_hz == 0)
        return lime_Result_InvalidValue;

    if (clk_hz < 10000000 || clk_hz > 52000000)
        return lime_Result_OutOfRange;

    uint32_t currentRefClk = lms7002m_get_reference_clock(rfsoc);
    if (clk_hz == currentRefClk)
    {
        // just flip the switch
        UseExternalReferenceClock(external);
        return lime_Result_Success;
    }
    bool isExtClkUsed = IsExternalRefClkUsed();

    uint32_t currentCGEN_Hz = lms7002m_get_frequency_cgen(rfsoc);
    lime_Result status = lime_Result_Error;
    if (clk_hz < currentRefClk)
    {
        // preconfigure CGEN to a higher frequency, so that when ref clock source switches CGEN would not fall below supported frequency
        uint32_t upscaleRatio = (currentRefClk / clk_hz) + ((currentRefClk % clk_hz) != 0);
        status = lms7002m_set_frequency_cgen(rfsoc, currentCGEN_Hz * upscaleRatio);
    }
    else
    {
        // preconfigure CGEN to a lower frequency, so that when ref clock source switches CGEN would not fall above supported frequency
        uint32_t downscaleRatio = (clk_hz / currentRefClk) + ((clk_hz % currentRefClk) != 0);
        status = lms7002m_set_frequency_cgen(rfsoc, currentCGEN_Hz / downscaleRatio);
    }

    // flip clock source switch
    UseExternalReferenceClock(external);
    lms7002m_set_reference_clock(rfsoc, clk_hz);

    // retune with new reference clock values
    status = lms7002m_set_frequency_cgen(rfsoc, currentCGEN_Hz);
    if (status != lime_Result_Success)
    {
        // revert back to original settings
        UseExternalReferenceClock(isExtClkUsed);
        lms7002m_set_reference_clock(rfsoc, currentRefClk);
        lms7002m_set_frequency_cgen(rfsoc, currentCGEN_Hz);
    }
    return status;
}

int set_lms7002m_tx_ch_set(const uint32_t channel,uint32_t freq_Hz)
{
    int ret = 0;
    uint64_t actualRate = 0;
    const uint8_t i2c_expander_address = 0x20;
    uint8_t value = 0;

    PRINTF("(rfsoc 0x%08x)set_lms7002m_tx_ch_set %d: %llu Hz\n",rfsoc,LMS7002M_CHANNEL_A,freq_Hz);
    ret=lms7002m_set_active_channel(rfsoc, LMS7002M_CHANNEL_A);
    if(ret) {
        PRINTF(" lms7002m_set_active_channel failed ret %d\n",ret);
        goto out;
    }

    ret=lms7002m_enable_channel(rfsoc, 1, LMS7002M_CHANNEL_A, 1);
    if(ret) {
        PRINTF(" lms7002m_enable_channel failed ret %d\n",ret);
        goto out;
    }
    PRINTF("(rfsoc 0x%08x)set_lms7002m_tx_ch_set %llu Hz\n",rfsoc,freq_Hz);

    ret = lms7002m_set_frequency_sx(rfsoc, 1, (uint64_t)freq_Hz);
    if(ret) {
        PRINTF(" lms7002m_set_frequency_sx failed ret %d\n",ret);
        goto out;
    }

    actualRate = lms7002m_get_frequency_sx(rfsoc, 1);
    PRINTF("TX LO freq %u Hz\n", (uint32_t)actualRate);

    iLa9310_I2C_Read(LA9310_FSL_I2C1, i2c_expander_address, 0x19, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &value, 1);
    PRINTF("i2c_expander i2c old value 0x%02x\n",value);
    value &= ~(1 << 1); // clear TX_SW
    if(freq_Hz > 1900000000) {
        PRINTF(" lms7002m_set_band_trf(1)\n");
        lms7002m_set_band_trf(rfsoc, 1);
        value |= (1 << 1); // set TX_SW, Band1
     } else {
        PRINTF(" lms7002m_set_band_trfr(2)\n");
        lms7002m_set_band_trf(rfsoc, 2);
        value |= (0 << 1); // set TX_SW, Band2
     }
     PRINTF("i2c_expander new value 0x%02x\n",value);
     iLa9310_I2C_Write(LA9310_FSL_I2C1, i2c_expander_address, 0x19, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &value, 1);
out:
    return ret;

}

int set_lms7002m_rx_ch_set(const uint32_t channel,uint32_t freq_Hz)
{
    int ret = 0;
    uint64_t actualRate = 0;

    PRINTF("set_lms7002m_rx_ch_set %d: %llu Hz\n",channel,freq_Hz);
    lms7002m_set_active_channel(rfsoc, channel);
    if(freq_Hz <= 60000) {
        lms7002m_set_path_rfe(rfsoc, LMS7002M_PATH_RFE_LNAL);
    } else if(freq_Hz <= 1400000) {
        lms7002m_set_path_rfe(rfsoc, LMS7002M_PATH_RFE_LNAW);
    } else {
        lms7002m_set_path_rfe(rfsoc, LMS7002M_PATH_RFE_LNAH);
    }

    if(freq_Hz < 30000) {
        freq_Hz = 30000;
    }

    ret = lms7002m_set_frequency_sx(rfsoc, false,(uint64_t)freq_Hz);
    if(ret) {
        PRINTF("Tuning failed!\n");
        goto out;
    }

    actualRate = lms7002m_get_frequency_sx(rfsoc, false);
    PRINTF("RX LO freq %llu Hz\n", actualRate);

    lms7002m_set_rx_lpf(rfsoc, 160000000);

out:
    return ret;
}

int set_lms7002m_tx_ch_set_gain(const uint32_t channel,int32_t value)
{
    int ret = 0;
    struct lms7002m_decibel old,gain_db;

    gain_db.data=value*(1<<16);
    old=lms7002m_get_trfpad_db(rfsoc , LMS7002M_CHANNEL_A);
    PRINTF("(rfsoc 0x%08x)lms7002m_set_trfpad_db %d -> %d db\n",rfsoc,old.data>>16,value);
    ret=lms7002m_set_trfpad_db(rfsoc, gain_db , LMS7002M_CHANNEL_A);
    if(ret) {
        PRINTF(" lms7002m_set_trfpad_db failed ret %d\n",ret);
        goto out;
    }

out:
    return ret;

}

int set_lms7002m_rx_ch_set_gain(const uint32_t channel,int32_t value)
{
    int ret = 0;
    struct lms7002m_decibel old,gain_db;

    gain_db.data=value*(1<<16);
    old=lms7002m_get_rfelna_db(rfsoc,channel);
    PRINTF("(rfsoc 0x%08x)lms7002m_set_rfelna_db %d -> %d db\n",rfsoc,old.data>>16,value);
    ret=lms7002m_set_rfelna_db(rfsoc, gain_db , channel);
    if(ret) {
        PRINTF(" lms7002m_set_trfpad_db failed ret %d\n",ret);
        goto out;
    }

out:
    return ret;

}


