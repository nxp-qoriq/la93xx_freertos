/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * Copyright 2026 NXP 
 */

#ifndef LIMESDR_MICRO_H
#define LIMESDR_MICRO_H

int initialize_lms7002m_clock_generator();
int set_lms7002m_tx_ch_set(const uint32_t channel,uint32_t freq_Hz);
int set_lms7002m_rx_ch_set(const uint32_t channel,uint32_t freq_Hz);
int set_lms7002m_tx_ch_set_gain(const uint32_t channel,uint32_t gain_db);
int set_lms7002m_rx_ch_set_gain(const uint32_t channel,uint32_t gain_db);

#endif
