/*
 * Copyright (c) 2025 sensry.io
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT sensry_sy1xx_mac

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(sy1xx_mac, CONFIG_ETHERNET_LOG_LEVEL);

#include <sys/types.h>
#include <zephyr/kernel.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/net/phy.h>
#include <udma.h>
#include "eth.h"
#include "eth_sensry_sy1xx_mac_priv.h"

/* MAC register offsets */
#define SY1XX_MAC_VERSION_REG      0x0000
#define SY1XX_MAC_ADDRESS_LOW_REG  0x0004
#define SY1XX_MAC_ADDRESS_HIGH_REG 0x0008
#define SY1XX_MAC_CTRL_REG         0x000c

/* MAC control register bit offsets */
#define SY1XX_MAC_CTRL_RESET_OFFS   (0)
#define SY1XX_MAC_CTRL_RX_EN_OFFS   (1)
#define SY1XX_MAC_CTRL_TX_EN_OFFS   (2)
#define SY1XX_MAC_CTRL_GMII_OFFS    (3)
#define SY1XX_MAC_CTRL_CLK_DIV_OFFS (8)
#define SY1XX_MAC_CTRL_CLK_SEL_OFFS (10)

/* MAC clock sources */
#define SY1XX_MAC_CTRL_CLK_SEL_REF_CLK 0
#define SY1XX_MAC_CTRL_CLK_SEL_MII_CLK 1

/* Clock divider options */
#define SY1XX_MAC_CTRL_CLK_DIV_1  0x0
#define SY1XX_MAC_CTRL_CLK_DIV_5  0x1
#define SY1XX_MAC_CTRL_CLK_DIV_10 0x2
#define SY1XX_MAC_CTRL_CLK_DIV_50 0x3

/* Clock divider mask */
#define SY1XX_MAC_CTRL_CLK_DIV_MASK (0x3)

#define SY1XX_MAC_MAX_PACKET_LEN    1600
/* The DMA trailer contains eight timestamp bytes and one status byte. */
#define SY1XX_MAC_RX_METADATA_SIZE 9U
#define SY1XX_MAC_MAX_TX_RETRIES    5
#define SY1XX_MAC_RX_GRACE_TIME_MS  1

#define SY1XX_PTP_TX_TIMEOUT_MS    300000U
#define SY1XX_PTP_TX_POLL_MS       1U
#define SY1XX_PTP_TX_TS_LOG_MS     1000U
#define SY1XX_PTP_TX_TEST_PASSES   10U
#define SY1XX_PTP_TX_TEST_COUNT    (SY1XX_PTP_TX_TEST_PASSES * SY1XX_TSYNC_TX_BIN_COUNT)
#define SY1XX_PTP_TX_TEST_STACK    1536

#define SY1XX_ETH_STACK_SIZE      4096
#define SY1XX_ETH_THREAD_PRIORITY K_PRIO_PREEMPT(0)

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
struct sy1xx_ptp_tx_context {
	struct k_spinlock lock;
	struct k_thread test_thread;
	struct k_sem test_start;

	K_KERNEL_STACK_MEMBER(test_stack, SY1XX_PTP_TX_TEST_STACK);
	const struct device *dev;
	atomic_t test_passed;
	bool running;
};
#endif

struct sy1xx_mac_dev_config {
	/* address of controller configuration registers */
	uint32_t ctrl_addr;
	/* address of udma for data transfers */
	uint32_t base_addr;
	/* optional - enable promiscuous mode */
	bool promiscuous_mode;

	struct net_eth_mac_config mcfg;

	/* phy config */
	const struct device *phy_dev;

	/* pinctrl for rgmii pins */
	const struct pinctrl_dev_config *pcfg;
};

struct sy1xx_mac_dma_buffers {
	uint8_t tx[SY1XX_MAC_MAX_PACKET_LEN];
	uint8_t rx[SY1XX_MAC_MAX_PACKET_LEN];
};

struct sy1xx_mac_dev_data {
	/* current state of link and mac address */
	bool link_is_up;
	enum phy_link_speed link_speed;

	uint8_t mac_addr[6];

	/* intermediate, linear buffers that can hold a received or transmit msg */
	struct {
		uint8_t tx[SY1XX_MAC_MAX_PACKET_LEN];
		uint16_t tx_len;

		uint8_t rx[SY1XX_MAC_MAX_PACKET_LEN];
		uint16_t rx_len;
	} temp;

	/* buffers used for dma transfer, cannot be accessed while transfer active */
	struct sy1xx_mac_dma_buffers *dma_buffers;
	struct k_mutex dma_tx_lock;

	struct k_thread rx_data_thread;

	K_KERNEL_STACK_MEMBER(rx_data_thread_stack, SY1XX_ETH_STACK_SIZE);

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
	struct sy1xx_ptp_tx_context ptp_tx;
#endif

	struct net_if *iface;
};

/* prototypes */
static int sy1xx_mac_set_promiscuous_mode(const struct device *dev, bool promiscuous_mode);
static int sy1xx_mac_set_config(const struct device *dev,
				struct net_if *iface,
				enum ethernet_config_type type,
				const struct ethernet_config *config);
static void sy1xx_mac_rx_thread_entry(void *p1, void *p2, void *p3);

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
static void sy1xx_mac_ptp_tx_ack_done(uintptr_t base, uint32_t bit, uint32_t done)
{
	if ((done & bit) != 0U) {
		LOG_DBG("PTP TX before DONE acknowledge: mask=%08x STS=%08x DONE=%08x "
			"TQAV=%08x TQEM=%08x",
			bit, sys_read32(base + SY1XX_TSYNC_PTP_TX_STS), done,
			sys_read32(base + SY1XX_TSN_TQAV), sys_read32(base + SY1XX_TSN_TQEM));
		sys_write32(bit, base + SY1XX_TSYNC_PTP_TX_DONE);
		LOG_DBG("PTP TX after DONE acknowledge: mask=%08x STS=%08x DONE=%08x "
			"TQAV=%08x TQEM=%08x",
			bit, sys_read32(base + SY1XX_TSYNC_PTP_TX_STS),
			sys_read32(base + SY1XX_TSYNC_PTP_TX_DONE),
			sys_read32(base + SY1XX_TSN_TQAV), sys_read32(base + SY1XX_TSN_TQEM));
	}
}

static uint32_t sy1xx_mac_ptp_tx_read_done(uintptr_t base, uint32_t bit)
{
	uint32_t done = sys_read32(base + SY1XX_TSYNC_PTP_TX_DONE);

	sy1xx_mac_ptp_tx_ack_done(base, bit, done);
	return done;
}

/* The test thread owns the PTP TX bins. */
static int sy1xx_mac_ptp_tx_fill_bin(uintptr_t base, uint32_t bin, const uint8_t *frame,
				    size_t len)
{
	uintptr_t addr = base + SY1XX_TSYNC_TX_BIN_BASE(bin);
	uint32_t bit = BIT(bin);

	if ((sy1xx_mac_ptp_tx_read_done(base, bit) & bit) != 0U) {
		return -EBUSY;
	}

	for (size_t i = 0U; i < len; i += sizeof(uint32_t)) {
		sys_write32(sys_get_le32(&frame[i]), addr + i);
	}

	sys_write32((uint32_t)len, base + SY1XX_TSYNC_TX_BIN_LEN(bin));
	sys_write32(0U, base + SY1XX_TSYNC_TX_BIN_TS_LO(bin));
	sys_write32(0U, base + SY1XX_TSYNC_TX_BIN_TS_HI(bin));
	/* Read back from the PTP block before allowing the caller to trigger TX. */
	return (sy1xx_mac_ptp_tx_read_done(base, bit) & bit) == 0U ? 0 : -EBUSY;
}

static void sy1xx_mac_ptp_tx_test_frame(const struct sy1xx_mac_dev_data *data, uint32_t bin,
				       uint8_t *frame)
{
	const size_t header_len = sizeof(struct net_eth_hdr);

	memset(frame, 0, ROUND_UP(NET_ETH_MINIMAL_FRAME_SIZE, sizeof(uint32_t)));
	memset(frame, 0xff, sizeof(data->mac_addr));
	memcpy(frame + sizeof(data->mac_addr), data->mac_addr, sizeof(data->mac_addr));
	/* Local experimental EtherType with the bin index as payload. */
	sys_put_be16(0x88B5U, &frame[header_len - sizeof(uint16_t)]);
	frame[header_len] = (uint8_t)bin;
}

static int sy1xx_mac_ptp_tx_test_bin(struct sy1xx_ptp_tx_context *tx, uint32_t pass, uint32_t bin)
{
	const struct sy1xx_mac_dev_config *cfg = tx->dev->config;
	const struct sy1xx_mac_dev_data *data = tx->dev->data;
	uintptr_t base = cfg->ctrl_addr;
	uint32_t bit = BIT(bin);
	int64_t deadline = k_uptime_get() + SY1XX_PTP_TX_TIMEOUT_MS;
	int64_t next_timestamp_log = 0;
	bool completed = false;
	bool sent = false;

	while (true) {
		uint32_t status = sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
		uint32_t done = sys_read32(base + SY1XX_TSYNC_PTP_TX_DONE);
		int64_t now = k_uptime_get();

		if (!sent) {
			sy1xx_mac_ptp_tx_ack_done(base, bit, done);
		} else if (!completed && (done & bit) != 0U) {
			uint32_t ts_lo = sys_read32(base + SY1XX_TSYNC_TX_BIN_TS_LO(bin));
			uint32_t ts_hi = sys_read32(base + SY1XX_TSYNC_TX_BIN_TS_HI(bin));

			LOG_INF("PTP TX test pass %u bin %u observed DONE=%08x "
				"TQAV=%08x TQEM=%08x timestamp=0x%08x%08x",
				pass, bin, done, sys_read32(base + SY1XX_TSN_TQAV),
				sys_read32(base + SY1XX_TSN_TQEM), ts_hi, ts_lo);
			sy1xx_mac_ptp_tx_ack_done(base, bit, done);
			completed = true;
			status = sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
			done = sys_read32(base + SY1XX_TSYNC_PTP_TX_DONE);
		}

		if (sent && now >= next_timestamp_log) {
			uint32_t ts_lo = sys_read32(base + SY1XX_TSYNC_TX_BIN_TS_LO(bin));
			uint32_t ts_hi = sys_read32(base + SY1XX_TSYNC_TX_BIN_TS_HI(bin));

			LOG_INF("PTP TX test pass %u bin %u waiting: STS=%08x DONE=%08x "
				"TQAV=%08x TQEM=%08x timestamp=0x%08x%08x",
				pass, bin, status, done, sys_read32(base + SY1XX_TSN_TQAV),
				sys_read32(base + SY1XX_TSN_TQEM), ts_hi, ts_lo);
			next_timestamp_log = now + SY1XX_PTP_TX_TS_LOG_MS;
		}

		if (completed && ((status & bit) == 0U || now >= deadline)) {
			if ((status & bit) != 0U) {
				LOG_WRN("PTP TX test pass %u bin %u STS wait timed out: "
					"STS=%08x DONE=%08x TQAV=%08x TQEM=%08x",
					pass, bin, status, done, sys_read32(base + SY1XX_TSN_TQAV),
					sys_read32(base + SY1XX_TSN_TQEM));
			}
			LOG_INF("PTP TX test pass %u bin %u succeeded", pass, bin);
			return 0;
		}

		if (now >= deadline) {
			const char *reason;

			if (!sent) {
				reason = "TX was never triggered";
			} else if ((status & bit) != 0U) {
				reason = "STS bit still pending and DONE bit not set after trigger";
			} else {
				reason = "DONE bit not set after trigger";
			}
			LOG_ERR("PTP TX test pass %u bin %u timed out: %s (STS=%08x DONE=%08x "
				"TQAV=%08x TQEM=%08x)",
				pass, bin, reason, status, done, sys_read32(base + SY1XX_TSN_TQAV),
				sys_read32(base + SY1XX_TSN_TQEM));
			return -ETIMEDOUT;
		}

		if (!sent) {
			uint8_t frame[ROUND_UP(NET_ETH_MINIMAL_FRAME_SIZE, sizeof(uint32_t))];
			int ret;

			sy1xx_mac_ptp_tx_test_frame(data, bin, frame);
			status = sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
			done = sy1xx_mac_ptp_tx_read_done(base, bit);
			LOG_DBG("PTP TX test pass %u bin %u before fill: STS=%08x DONE=%08x "
				"TQAV=%08x TQEM=%08x",
				pass, bin, status, done, sys_read32(base + SY1XX_TSN_TQAV),
				sys_read32(base + SY1XX_TSN_TQEM));
			ret = sy1xx_mac_ptp_tx_fill_bin(base, bin, frame,
						      NET_ETH_MINIMAL_FRAME_SIZE);
			if (ret == 0) {
				status = sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
				done = sy1xx_mac_ptp_tx_read_done(base, bit);
				LOG_DBG("PTP TX test pass %u bin %u before trigger: "
					"STS=%08x DONE=%08x TQAV=%08x TQEM=%08x",
					pass, bin, status, done, sys_read32(base + SY1XX_TSN_TQAV),
					sys_read32(base + SY1XX_TSN_TQEM));
				sys_write32(bit, base + SY1XX_TSYNC_PTP_TX_TRIG);
				sent = true;
				now = k_uptime_get();
				deadline = now + SY1XX_PTP_TX_TIMEOUT_MS;
				next_timestamp_log = now + SY1XX_PTP_TX_TS_LOG_MS;
			}
		}

		k_sleep(K_MSEC(SY1XX_PTP_TX_POLL_MS));
	}
}

static void sy1xx_mac_ptp_tx_bin_test(void *arg, void *unused1, void *unused2)
{
	struct sy1xx_ptp_tx_context *tx = arg;
	const struct sy1xx_mac_dev_data *data = tx->dev->data;

	ARG_UNUSED(unused1);
	ARG_UNUSED(unused2);

	while (true) {
		k_spinlock_key_t key;
		uint32_t completions = 0U;

		if (k_sem_take(&tx->test_start, K_FOREVER) != 0) {
			continue;
		}

		key = k_spin_lock(&tx->lock);
		if (!tx->running || !data->link_is_up || atomic_get(&tx->test_passed) != 0) {
			k_spin_unlock(&tx->lock, key);
			continue;
		}
		k_spin_unlock(&tx->lock, key);

		for (uint32_t pass = 1U; pass <= SY1XX_PTP_TX_TEST_PASSES; pass++) {
			for (uint32_t bin = 0U; bin < SY1XX_TSYNC_TX_BIN_COUNT; bin++) {
				if (sy1xx_mac_ptp_tx_test_bin(tx, pass, bin) == 0) {
					completions++;
				}
				k_sleep(K_SECONDS(1));
			}
		}

		key = k_spin_lock(&tx->lock);
		if (tx->running && data->link_is_up && completions == SY1XX_PTP_TX_TEST_COUNT) {
			atomic_set(&tx->test_passed, 1);
		}
		k_spin_unlock(&tx->lock, key);

		if (completions == SY1XX_PTP_TX_TEST_COUNT) {
			LOG_INF("PTP TX bin test passed on %s: %u completions",
				tx->dev->name, completions);
		} else {
			LOG_ERR("PTP TX bin test failed on %s: %u/%u completions",
				tx->dev->name, completions, SY1XX_PTP_TX_TEST_COUNT);
		}
	}
}
static void sy1xx_mac_ptp_tx_test_stop(struct sy1xx_ptp_tx_context *tx)
{
	k_spinlock_key_t key = k_spin_lock(&tx->lock);

	tx->running = false;
	atomic_clear(&tx->test_passed);
	k_spin_unlock(&tx->lock, key);
}
#endif /* CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST */

static void sy1xx_mac_configure_mxsdu(uintptr_t base)
{
	const uint32_t max_sdu_words = DIV_ROUND_UP(SY1XX_MAC_MAX_PACKET_LEN, 4U);

	for (uint32_t queue = 0U; queue < SY1XX_TSN_MXSDU_COUNT; queue++) {
		sys_write32(max_sdu_words, base + SY1XX_TSN_MXSDU(queue));
	}
}

static int sy1xx_mac_initialize(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *data = (struct sy1xx_mac_dev_data *)dev->data;
	uint32_t version;
	int ret;

	data->link_is_up = false;
	data->link_speed = -1;
	k_mutex_init(&data->dma_tx_lock);

	/* PAD config */
	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret) {
		LOG_ERR("failed to configure pins");
		return ret;
	}

	version = sys_read32(cfg->ctrl_addr + SY1XX_MAC_VERSION_REG);
	LOG_INF("MAC version: 0x%08x", version);

	version = sys_read32(cfg->ctrl_addr + SY1XX_TSN_VERSION);
	LOG_INF("TSN controller version: 0x%08x", version);

	sy1xx_mac_configure_mxsdu(cfg->ctrl_addr);

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
	data->ptp_tx.dev = dev;
	ret = k_sem_init(&data->ptp_tx.test_start, 0U, 1U);
	if (ret != 0) {
		return ret;
	}

	k_thread_create(&data->ptp_tx.test_thread, data->ptp_tx.test_stack,
			K_KERNEL_STACK_SIZEOF(data->ptp_tx.test_stack), sy1xx_mac_ptp_tx_bin_test,
			&data->ptp_tx, NULL, NULL, SY1XX_ETH_THREAD_PRIORITY, 0, K_NO_WAIT);
#endif

	/* create the receiver thread */
	k_thread_create(&data->rx_data_thread, (k_thread_stack_t *)data->rx_data_thread_stack,
			SY1XX_ETH_STACK_SIZE, sy1xx_mac_rx_thread_entry, (void *)dev, NULL, NULL,
			SY1XX_ETH_THREAD_PRIORITY, 0, K_NO_WAIT);

	/* start suspended and resume once we have link */
	k_thread_suspend(&data->rx_data_thread);

	k_thread_name_set(&data->rx_data_thread, "mac-rx-thread");

	return 0;
}

static int sy1xx_mac_set_promiscuous_mode(const struct device *dev, bool promiscuous_mode)
{
	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	uint32_t prom;

	/* set promiscuous mode */
	prom = sys_read32(cfg->ctrl_addr + SY1XX_MAC_ADDRESS_HIGH_REG);
	WRITE_BIT(prom, 16, promiscuous_mode);
	sys_write32(prom, cfg->ctrl_addr + SY1XX_MAC_ADDRESS_HIGH_REG);

	return 0;
}

static void sy1xx_mac_set_mac_addr(const struct device *dev)
{
	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *data = (struct sy1xx_mac_dev_data *)dev->data;
	uint32_t v_low, v_high;

	LOG_INF("%s set link address %02x:%02x:%02x:%02x:%02x:%02x", dev->name, data->mac_addr[0],
		data->mac_addr[1], data->mac_addr[2], data->mac_addr[3], data->mac_addr[4],
		data->mac_addr[5]);

	/* update mac in controller */
	v_low = sys_get_le32(&data->mac_addr[0]);
	sys_write32(v_low, cfg->ctrl_addr + SY1XX_MAC_ADDRESS_LOW_REG);

	v_high = sys_read32(cfg->ctrl_addr + SY1XX_MAC_ADDRESS_HIGH_REG);
	v_high = (v_high & 0xffff0000) | sys_get_le16(&data->mac_addr[4]);
	sys_write32(v_high, cfg->ctrl_addr + SY1XX_MAC_ADDRESS_HIGH_REG);
}

static int sy1xx_mac_start(const struct device *dev, struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *data = (struct sy1xx_mac_dev_data *)dev->data;

	extern void sy1xx_udma_disable_clock(sy1xx_udma_module_t module, uint32_t instance);
	uint32_t mac_ctrl;

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
	sy1xx_mac_ptp_tx_test_stop(&data->ptp_tx);
#endif

	/* UDMA clock reset and enable */
	sy1xx_udma_enable_clock(SY1XX_UDMA_MODULE_MAC, 0);
	sy1xx_udma_disable_clock(SY1XX_UDMA_MODULE_MAC, 0);
	sy1xx_udma_enable_clock(SY1XX_UDMA_MODULE_MAC, 0);

	/* Preserve the PHY link configuration across a MAC reset. */
	mac_ctrl = sys_read32(cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);
	sys_write32(BIT(SY1XX_MAC_CTRL_RESET_OFFS), cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);
	sys_write32(mac_ctrl & ~BIT(SY1XX_MAC_CTRL_RESET_OFFS),
		    cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);

	sy1xx_mac_configure_mxsdu(cfg->ctrl_addr);

	sy1xx_mac_set_mac_addr(dev);

	sy1xx_mac_set_promiscuous_mode(dev, cfg->promiscuous_mode);

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
	{
		struct sy1xx_ptp_tx_context *tx = &data->ptp_tx;
		uint32_t version = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_VERSION);
		uint32_t control = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_CR);
		uint32_t status = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_SR);
		uint32_t done;
		k_spinlock_key_t key;
		bool link_is_up;

		LOG_INF("PTP TimeSync init: VER=%08x CR=%08x SR=%08x", version, control, status);

		key = k_spin_lock(&tx->lock);
		link_is_up = data->link_is_up;

		sys_write32(0U, cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_TRIG);
		done = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_DONE) &
		       SY1XX_TSYNC_TX_BIN_MASK;
		sys_write32(done, cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_DONE);
		sys_clear_bits(cfg->ctrl_addr + SY1XX_TSYNC_CR, SY1XX_TSYNC_CR_TXIE);
		tx->running = true;
		k_spin_unlock(&tx->lock, key);
		if (link_is_up) {
			k_sem_give(&tx->test_start);
		}
	}
#endif

	k_thread_resume(&data->rx_data_thread);

	return 0;
}

static int sy1xx_mac_stop(const struct device *dev, struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_data *data = (struct sy1xx_mac_dev_data *)dev->data;

#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
	sy1xx_mac_ptp_tx_test_stop(&data->ptp_tx);
#endif
	k_thread_suspend(&data->rx_data_thread);
	return 0;
}

static void phy_link_state_changed(const struct device *pdev, struct phy_link_state *state,
				   void *user_data)
{
	const struct device *dev = (const struct device *)user_data;

	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_data *const data = dev->data;
	const struct sy1xx_mac_dev_config *const cfg = dev->config;
	bool is_up;
	enum phy_link_speed speed;
	uint32_t v, en;

	is_up = state->is_up;
	speed = state->speed;

	if (speed != data->link_speed) {
		data->link_speed = speed;

		/* configure mac, based on provided link information 1Gbs/100MBit/... */
		v = sys_read32(cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);

		/* mask out relevant bits */
		v &= ~(BIT(SY1XX_MAC_CTRL_GMII_OFFS) | BIT(SY1XX_MAC_CTRL_CLK_SEL_OFFS) |
		       (SY1XX_MAC_CTRL_CLK_DIV_MASK << SY1XX_MAC_CTRL_CLK_DIV_OFFS));

		switch (speed) {
		case LINK_FULL_10BASE:
			LOG_INF("link speed FULL_10BASE_T");
			/* 2.5MHz, MAC is clock source */
			v |= (SY1XX_MAC_CTRL_CLK_SEL_MII_CLK << SY1XX_MAC_CTRL_CLK_SEL_OFFS) |
			     (SY1XX_MAC_CTRL_CLK_DIV_10 << SY1XX_MAC_CTRL_CLK_DIV_OFFS);
			break;
		case LINK_FULL_100BASE:
			LOG_INF("link speed FULL_100BASE_T");
			/* 25MHz, MAC is clock source */
			v |= (SY1XX_MAC_CTRL_CLK_SEL_MII_CLK << SY1XX_MAC_CTRL_CLK_SEL_OFFS) |
			     (SY1XX_MAC_CTRL_CLK_DIV_1 << SY1XX_MAC_CTRL_CLK_DIV_OFFS);
			break;
		case LINK_FULL_1000BASE:
			LOG_INF("link speed FULL_1000BASE_T");
			/* 125MHz, Phy is clock source */
			v |= BIT(SY1XX_MAC_CTRL_GMII_OFFS) |
			     (SY1XX_MAC_CTRL_CLK_SEL_REF_CLK << SY1XX_MAC_CTRL_CLK_SEL_OFFS) |
			     (SY1XX_MAC_CTRL_CLK_DIV_1 << SY1XX_MAC_CTRL_CLK_DIV_OFFS);
			break;
		default:
			LOG_ERR("invalid link speed");
			return;
		}
		sys_write32(v, cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);
	}

	if (is_up != data->link_is_up) {
#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
		k_spinlock_key_t key = k_spin_lock(&data->ptp_tx.lock);

		data->link_is_up = is_up;
		if (!is_up) {
			atomic_clear(&data->ptp_tx.test_passed);
		}
		k_spin_unlock(&data->ptp_tx.lock, key);
#else
		data->link_is_up = is_up;
#endif

		if (is_up) {
			/* enable mac controller */
			en = sys_read32(cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);
			en |= BIT(SY1XX_MAC_CTRL_TX_EN_OFFS) | BIT(SY1XX_MAC_CTRL_RX_EN_OFFS);
			sys_write32(en, cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);

			/* Announce link up status */
			net_eth_carrier_on(data->iface);
#if defined(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)
			k_sem_give(&data->ptp_tx.test_start);
#endif

		} else {
			/* disable mac controller */
			en = sys_read32(cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);
			en &= ~(BIT(SY1XX_MAC_CTRL_TX_EN_OFFS) | BIT(SY1XX_MAC_CTRL_RX_EN_OFFS));
			sys_write32(en, cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);

			/* Announce link down status */
			net_eth_carrier_off(data->iface);
		}
	}
}

static void sy1xx_mac_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);

	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *const data = dev->data;

	LOG_INF("Interface init %s (%p)", net_if_get_device(iface)->name, iface);

	data->iface = iface;

	(void)net_eth_mac_load(&cfg->mcfg, data->mac_addr);

	(void)net_if_set_link_addr(data->iface, data->mac_addr, sizeof(data->mac_addr),
				   NET_LINK_ETHERNET);

	ethernet_init(iface);

	net_if_carrier_off(iface);

	if (device_is_ready(cfg->phy_dev)) {
		phy_link_callback_set(cfg->phy_dev, &phy_link_state_changed, (void *)dev);
	} else {
		LOG_ERR("PHY device not ready");
	}
}

static enum ethernet_hw_caps sy1xx_mac_get_caps(const struct device *dev __unused,
						struct net_if *iface __unused)
{
	enum ethernet_hw_caps supported = 0;

	/* basic implemented features */
	supported |= ETHERNET_PROMISC_MODE;
	supported |= ETHERNET_LINK_1000BASE;
	supported |= ETHERNET_PROMISC_MODE;

	return supported;
}

static int sy1xx_mac_set_config(const struct device *dev,
				struct net_if *iface __unused,
				enum ethernet_config_type type,
				const struct ethernet_config *config)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_data *data = (struct sy1xx_mac_dev_data *)dev->data;
	int ret = 0;

	switch (type) {

	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		ret = sy1xx_mac_set_promiscuous_mode(dev, config->promisc_mode);
		break;

	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
		memcpy(data->mac_addr, config->mac_address.addr, sizeof(data->mac_addr));
		sy1xx_mac_set_mac_addr(dev);
		break;
	default:
		return -ENOTSUP;
	}
	return ret;
}

static const struct device *sy1xx_mac_get_phy(const struct device *dev,
					      struct net_if *iface __unused)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct sy1xx_mac_dev_config *const cfg = dev->config;

	return cfg->phy_dev;
}

/*
 * rx ready status of eth is different to any other rx udma,
 * so we implement here
 */
static int32_t sy1xx_mac_udma_is_finished_rx(uint32_t base)
{
	uint32_t isBusy = SY1XX_UDMA_READ_REG(base, SY1XX_UDMA_CFG_REG + 0x00) & (BIT(17));

	return isBusy ? 0 : 1;
}

static int sy1xx_mac_low_level_send(const struct device *dev, uint8_t *tx, uint16_t len)
{
	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *const data = dev->data;

	if (len == 0) {
		return -EINVAL;
	}

	if (len > SY1XX_MAC_MAX_PACKET_LEN) {
		return -EINVAL;
	}

	if (!SY1XX_UDMA_IS_FINISHED_TX(cfg->base_addr)) {
		return -EBUSY;
	}

	/* udma is ready, double check if last transmission was successful */
	if (SY1XX_UDMA_GET_REMAINING_TX(cfg->base_addr)) {
		SY1XX_UDMA_CANCEL_TX(cfg->base_addr);
		LOG_ERR("tx - last transmission failed");
		return -EINVAL;
	}

	/* copy data to dma buffer */
	memcpy(data->dma_buffers->tx, tx, len);

	/* start dma transfer */
	SY1XX_UDMA_START_TX(cfg->base_addr, (uint32_t)data->dma_buffers->tx, len, 0);

	return 0;
}

static const char *sy1xx_mac_rx_status_description(uint8_t status)
{
	switch (status) {
	case 0x03U:
		return "ERR_CRC: Invalid frame CRC";
	case 0x05U:
		return "ERR_LENGTH: Frame length mismatch or oversized frame";
	case 0x07U:
		return "ERR_DST_ADR: Destination MAC address mismatch";
	case 0x09U:
		return "ERR_GMII_ER: GMII receiver reported an error";
	case 0x0bU:
		return "ERR_GMII_DV: Invalid or too-short frame";
	case 0x0dU:
		return "ERR_AVST_READY: RX buffer unavailable";
	case 0x0fU:
		return "ERR_PADDING: Excessive padding bytes";
	default:
		return "Unknown status";
	}
}

static int sy1xx_mac_low_level_receive(const struct device *dev, uint8_t *rx, uint16_t *len)
{
	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *const data = dev->data;
	int ret;
	uint32_t bytes_transferred;

	*len = 0;

	/* rx udma still busy */
	if (0 == sy1xx_mac_udma_is_finished_rx(cfg->base_addr)) {
		return -EBUSY;
	}

	/* rx udma is ready */
	bytes_transferred = SY1XX_UDMA_READ_REG(cfg->base_addr, SY1XX_UDMA_CFG_REG) & 0x0000ffff;
	if (bytes_transferred == 0) {
		/* no data, should never happen */
		SY1XX_UDMA_CANCEL_RX(cfg->base_addr);
		ret = -EINVAL;
	} else if (bytes_transferred > SY1XX_MAC_MAX_PACKET_LEN ||
		   bytes_transferred < SY1XX_MAC_RX_METADATA_SIZE + NET_ETH_MINIMAL_FRAME_SIZE) {
		LOG_ERR("Invalid RX frame size: %u", bytes_transferred);
		ret = -EINVAL;
	} else if (data->dma_buffers->rx[bytes_transferred - 1U] != 0U) {
		uint8_t status = data->dma_buffers->rx[bytes_transferred - 1U];

		LOG_DBG("RX status 0x%02x: %s", status, sy1xx_mac_rx_status_description(status));
		ret = -EBADMSG;
	} else {
		*len = bytes_transferred - SY1XX_MAC_RX_METADATA_SIZE;
		memcpy(rx, data->dma_buffers->rx, *len);
		ret = 0;
	}

	/* start new reception */
	SY1XX_UDMA_START_RX(cfg->base_addr, (uint32_t)data->dma_buffers->rx,
			   SY1XX_MAC_MAX_PACKET_LEN, 0);

	return ret;
}

static int sy1xx_mac_send(const struct device *dev, struct net_pkt *pkt)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *const data = dev->data;
	int ret;
	uint32_t retries_left;
	struct net_buf *frag;

	if (net_pkt_get_len(pkt) > SY1XX_MAC_MAX_PACKET_LEN) {
		LOG_ERR("tx buffer overflow");
		return -ENOMEM;
	}

	ret = k_mutex_lock(&data->dma_tx_lock, K_FOREVER);
	if (ret != 0) {
		return ret;
	}

	data->temp.tx_len = 0U;
	for (frag = pkt->buffer; frag != NULL; frag = frag->frags) {
		memcpy(&data->temp.tx[data->temp.tx_len], frag->data, frag->len);
		data->temp.tx_len += frag->len;
	}

	for (retries_left = SY1XX_MAC_MAX_TX_RETRIES; retries_left > 0U; retries_left--) {
		ret = sy1xx_mac_low_level_send(dev, data->temp.tx, data->temp.tx_len);
		if (ret != -EBUSY) {
			if (ret != 0) {
				LOG_ERR("tx error");
			}
			break;
		}
		k_sleep(K_MSEC(1));
	}
	k_mutex_unlock(&data->dma_tx_lock);

	return ret;
}

static int sy1xx_mac_receive_data(const struct device *dev, uint8_t *rx, uint16_t len)
{
	struct sy1xx_mac_dev_data *const data = dev->data;
	struct net_pkt *rx_pkt;
	int ret;

	rx_pkt = net_pkt_alloc_with_buffer(data->iface, len, NET_AF_UNSPEC, 0, K_FOREVER);
	if (rx_pkt == NULL) {
		LOG_ERR("rx packet allocation failed");
		return -EINVAL;
	}

	/* add data to the net_pkt */
	if (net_pkt_write(rx_pkt, rx, len)) {
		LOG_ERR("failed to write data to net_pkt");
		net_pkt_unref(rx_pkt);
		return -EINVAL;
	}

	/* register new packet in stack */
	ret = net_recv_data(data->iface, rx_pkt);
	if (ret) {
		LOG_ERR("rx packet registration failed");
		net_pkt_unref(rx_pkt);
		return ret;
	}

	return 0;
}

static void sy1xx_mac_rx_thread_entry(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;

	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_data *const data = dev->data;
	int ret;

	while (true) {
		ret = sy1xx_mac_low_level_receive(dev, data->temp.rx, &data->temp.rx_len);
		if (ret == 0) {
			/* register a new received frame */
			if (data->temp.rx_len) {
				sy1xx_mac_receive_data(dev, data->temp.rx, data->temp.rx_len);
			}
		} else {
			/*
			 * rx thread is running at higher prio, in case of error or busy,
			 * we could lock up the system partially.
			 */

			/* we wait and try again */
			k_sleep(K_MSEC(SY1XX_MAC_RX_GRACE_TIME_MS));
		}
	}
}

DEVICE_API(ethernet, sy1xx_mac_driver_api) = {
	.start = sy1xx_mac_start,
	.stop = sy1xx_mac_stop,
	.iface_api.init = sy1xx_mac_iface_init,
	.get_capabilities = sy1xx_mac_get_caps,
	.set_config = sy1xx_mac_set_config,
	.send = sy1xx_mac_send,
	.get_phy = sy1xx_mac_get_phy,
};

#define SY1XX_MAC_INIT(n)                                                                       \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static const struct sy1xx_mac_dev_config sy1xx_mac_dev_config_##n = {                      \
		.ctrl_addr = DT_INST_REG_ADDR_BY_NAME(n, ctrl),                                    \
		.base_addr = DT_INST_REG_ADDR_BY_NAME(n, data),                                    \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.promiscuous_mode = DT_INST_PROP_OR(n, promiscuous_mode, false),                   \
		.mcfg = NET_ETH_MAC_DT_INST_CONFIG_INIT(n),                                        \
		.phy_dev = DEVICE_DT_GET(DT_INST_PHANDLE(n, phy_handle))};                         \
                                                                                                   \
	static struct sy1xx_mac_dma_buffers __attribute__((section(".udma_access")))               \
	__aligned(4) sy1xx_mac_dma_buffers_##n;                                                    \
                                                                                                   \
	static struct sy1xx_mac_dev_data sy1xx_mac_dev_data##n = {                                 \
		.dma_buffers = &sy1xx_mac_dma_buffers_##n,                                         \
	};                                                                                         \
                                                                                                   \
	ETH_NET_DEVICE_DT_INST_DEFINE(n, &sy1xx_mac_initialize, NULL, &sy1xx_mac_dev_data##n,      \
				      &sy1xx_mac_dev_config_##n, CONFIG_ETH_INIT_PRIORITY,         \
				      &sy1xx_mac_driver_api, NET_ETH_MTU);

DT_INST_FOREACH_STATUS_OKAY(SY1XX_MAC_INIT)
