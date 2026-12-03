/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_ETHERNET_ETH_SENSRY_SY1XX_MAC_PRIV_H_
#define ZEPHYR_DRIVERS_ETHERNET_ETH_SENSRY_SY1XX_MAC_PRIV_H_

#include <zephyr/sys/util.h>

/* TSN and TimeSync registers relative to the TSN_CTRL base. */
#define SY1XX_TSN_VERSION        0xF000U
#define SY1XX_TSN_CR             0xF004U
#define SY1XX_TSN_CR_TQ_TSYNC    0x7U
#define SY1XX_TSN_TQAV           0x200CU
#define SY1XX_TSN_TQEM           0x2010U
#define SY1XX_TSN_MXSDU(n)       (0x2100U + (n) * 4U)
#define SY1XX_TSN_MXSDU_COUNT   8U
#define SY1XX_TSYNC_VERSION      0x1000U
#define SY1XX_TSYNC_CR           0x1004U
#define SY1XX_TSYNC_SR           0x1008U
#define SY1XX_TSYNC_PTP_TX_STS   0x1010U
#define SY1XX_TSYNC_PTP_TX_DONE  0x1014U
#define SY1XX_TSYNC_PTP_TX_TRIG  0x1018U

#define SY1XX_TSYNC_CR_TXIE      BIT(0)
#define SY1XX_TSYNC_SR_TXIS      BIT(0)

#define SY1XX_TSYNC_TX_BIN_COUNT 8U
#define SY1XX_TSYNC_TX_BIN_SIZE  256U
#define SY1XX_TSYNC_TX_DATA_SIZE 240U
#define SY1XX_TSYNC_TX_BIN_MASK  0xFFU

#define SY1XX_TSYNC_TX_BIN_BASE(n)  (0x1800U + (n) * SY1XX_TSYNC_TX_BIN_SIZE)
#define SY1XX_TSYNC_TX_BIN_LEN(n)   (SY1XX_TSYNC_TX_BIN_BASE(n) + 0xF0U)
#define SY1XX_TSYNC_TX_BIN_TS_LO(n) (SY1XX_TSYNC_TX_BIN_BASE(n) + 0xF8U)
#define SY1XX_TSYNC_TX_BIN_TS_HI(n) (SY1XX_TSYNC_TX_BIN_BASE(n) + 0xFCU)

#endif /* ZEPHYR_DRIVERS_ETHERNET_ETH_SENSRY_SY1XX_MAC_PRIV_H_ */
