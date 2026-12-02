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
#if defined(CONFIG_PTP_CLOCK_SY1XX)
#include "../ptp_clock/ptp_clock_sy1xx.h"
#endif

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
#define SY1XX_MAC_RX_TIMESTAMP_SIZE 8
#define SY1XX_MAC_RX_STATUS_SIZE    1
#define SY1XX_MAC_RX_METADATA_SIZE  (SY1XX_MAC_RX_TIMESTAMP_SIZE + SY1XX_MAC_RX_STATUS_SIZE)
#define SY1XX_MAC_MAX_TX_RETRIES    5
#define SY1XX_MAC_RX_GRACE_TIME_MS  1

#define SY1XX_PTP_GENERAL_PORT     320U
#define SY1XX_PTP_HEADER_SIZE      34U
#define SY1XX_PTP_MSG_GENERAL      BIT(3)
#define SY1XX_PTP_VERSION_MASK     GENMASK(3, 0)
#define SY1XX_PTP_VERSION          2U

#define SY1XX_PTP_TX_TIMEOUT_MS    5000U
#define SY1XX_PTP_TX_POLL_MS       1U
#define SY1XX_PTP_TX_TEST_PASSES   10U
#define SY1XX_PTP_TX_TEST_PAUSE    K_SECONDS(2)
#define SY1XX_PTP_TX_TEST_ATTEMPTS (SY1XX_PTP_TX_TEST_PASSES * SY1XX_TSYNC_TX_BIN_COUNT)

#define SY1XX_ETH_STACK_SIZE      4096
#define SY1XX_ETH_THREAD_PRIORITY K_PRIO_PREEMPT(0)

#if defined(CONFIG_PTP_CLOCK_SY1XX)
struct sy1xx_ptp_tx_bin {
	struct net_pkt *pkt;
	bool diagnostic;
	union {
		int64_t deadline;
		uint64_t timestamp;
	};
};

struct sy1xx_ptp_tx_context {
	struct k_spinlock lock;
	struct k_work_delayable work;
	struct k_work_delayable test_work;
	const struct device *dev;
	uint32_t allocated;
	uint32_t completed;
	uint32_t test_next_attempt;
	int64_t test_busy_deadline;
	uint32_t test_completions;
	atomic_t test_passed;
	uint32_t test_status;
	uint32_t test_done;
	uint32_t test_bin_len;
	bool running;
	bool test_waiting;
	struct sy1xx_ptp_tx_bin bins[SY1XX_TSYNC_TX_BIN_COUNT];
};
#endif

struct sy1xx_mac_dev_config {
	/* address of controller configuration registers */
	uint32_t ctrl_addr;
	/* address of udma for data transfers */
	uint32_t base_addr;
	/* optional - enable promiscuous mode */
	bool promiscuous_mode;
#if defined(CONFIG_PTP_CLOCK)
	const struct device *ptp_clock;
#endif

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

#if defined(CONFIG_PTP_CLOCK_SY1XX)
	struct sy1xx_ptp_tx_context ptp_tx;
#endif

	struct net_if *iface;
};

static bool sy1xx_mac_traffic_allowed(struct sy1xx_mac_dev_data *data)
{
#if defined(CONFIG_PTP_CLOCK_SY1XX)
	return !IS_ENABLED(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST) ||
	       atomic_get(&data->ptp_tx.test_passed) != 0;
#else
	ARG_UNUSED(data);
	return true;
#endif
}

/* prototypes */
static int sy1xx_mac_set_promiscuous_mode(const struct device *dev, bool promiscuous_mode);
static int sy1xx_mac_set_config(const struct device *dev,
				struct net_if *iface,
				enum ethernet_config_type type,
				const struct ethernet_config *config);
static void sy1xx_mac_rx_thread_entry(void *p1, void *p2, void *p3);

#if defined(CONFIG_PTP_CLOCK)
static const struct device *sy1xx_mac_get_ptp_clock(const struct device *dev,
							   struct net_if *iface __unused)
{
	const struct sy1xx_mac_dev_config *cfg = dev->config;

	return cfg->ptp_clock;
}
#endif

#if defined(CONFIG_PTP_CLOCK_SY1XX)
static int sy1xx_mac_decode_timestamp(const struct device *dev, uint32_t seconds,
				      uint32_t nanoseconds, struct net_ptp_time *timestamp)
{
	const struct sy1xx_mac_dev_config *cfg = dev->config;

	if (!device_is_ready(cfg->ptp_clock)) {
		return -ENODEV;
	}

	timestamp->second = seconds;
	timestamp->nanosecond = nanoseconds;
	return sy1xx_ptp_clock_apply_offset(cfg->ptp_clock, timestamp);
}

/* Caller holds the TX lock. DONE also covers late or unowned completions. */
static void sy1xx_mac_ptp_tx_capture(struct sy1xx_ptp_tx_context *tx, uintptr_t base)
{
	uint32_t done = sys_read32(base + SY1XX_TSYNC_PTP_TX_DONE) & SY1XX_TSYNC_TX_BIN_MASK;

	for (uint32_t bin = 0U; bin < SY1XX_TSYNC_TX_BIN_COUNT; bin++) {
		struct sy1xx_ptp_tx_bin *slot = &tx->bins[bin];
		uint32_t bit = BIT(bin);

		if ((done & bit) == 0U) {
			continue;
		}

		if (slot->pkt != NULL && (tx->completed & bit) == 0U) {
			uint32_t lo = sys_read32(base + SY1XX_TSYNC_TX_BIN_TS_LO(bin));
			uint32_t hi = sys_read32(base + SY1XX_TSYNC_TX_BIN_TS_HI(bin));

			slot->timestamp = ((uint64_t)hi << 32U) | lo;
			if (slot->diagnostic) {
				tx->test_status = sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
				tx->test_done = done;
				tx->test_bin_len = sys_read32(base + SY1XX_TSYNC_TX_BIN_LEN(bin));
			}
			tx->completed |= bit;
		} else if (slot->pkt == NULL) {
			tx->allocated &= ~bit;
		}

		/* Order the timestamp reads before acknowledging DONE. */
		compiler_barrier();
		sys_write32(bit, base + SY1XX_TSYNC_PTP_TX_DONE);
	}
}

static void sy1xx_mac_dump_shaper(uintptr_t base)
{
	uint32_t hwcfg = sys_read32(base + 0x2004U);
	uint32_t tqc = (hwcfg >> 16U) & 0xFFU;
	uint32_t tqd = (hwcfg >> 8U) & 0xFFU;
	uint32_t dw = hwcfg & 0xFFU;

	LOG_INF("SHAPER: VER=%08x HWCFG=%08x", sys_read32(base + 0x2000U), hwcfg);
	LOG_INF("SHAPER: TQC=%u TQD=%u DW=%u", tqc, tqd, dw);
	LOG_INF("SHAPER: AVAIL=%02x EMPTY=%02x",
		sys_read32(base + 0x200CU), sys_read32(base + 0x2010U));
	LOG_INF("SHAPER: TAS=%08x GS=%08x",
		sys_read32(base + 0x3000U), sys_read32(base + 0x3010U));
	LOG_INF("TSN_CTRL: CTRL=%08x", sys_read32(base + SY1XX_TSN_CR));

	for (uint32_t i = 0U; i < MIN(tqc, 8U); i++) {
		LOG_INF("TQ%u: MXSDU=%u TXSEL=%08x IDSLP=%08x", i,
			sys_read32(base + 0x2100U + i * 4U),
			sys_read32(base + 0x2120U + i * 4U),
			sys_read32(base + 0x2140U + i * 4U));
	}
}

static void sy1xx_mac_ptp_tx_test_continue(struct sy1xx_ptp_tx_context *tx, uint32_t bin)
{
	struct sy1xx_mac_dev_data *data = tx->dev->data;
	k_timeout_t delay = bin == SY1XX_TSYNC_TX_BIN_COUNT - 1U ?
				    SY1XX_PTP_TX_TEST_PAUSE : K_NO_WAIT;
	k_spinlock_key_t key = k_spin_lock(&tx->lock);

	if (tx->running && data->link_is_up && tx->test_next_attempt != 0U) {
		(void)k_work_schedule(&tx->test_work, delay);
	}
	k_spin_unlock(&tx->lock, key);
}

static void sy1xx_mac_ptp_tx_work(struct k_work *work)
{
	struct sy1xx_ptp_tx_context *tx =
		CONTAINER_OF(k_work_delayable_from_work(work), struct sy1xx_ptp_tx_context, work);
	const struct sy1xx_mac_dev_config *cfg = tx->dev->config;
	int64_t now = k_uptime_get();
	uint32_t busy_bins = 0U;
	k_spinlock_key_t key = k_spin_lock(&tx->lock);

	if (tx->running) {
		sy1xx_mac_ptp_tx_capture(tx, cfg->ctrl_addr);
	}
	k_spin_unlock(&tx->lock, key);

	for (uint32_t bin = 0U; bin < SY1XX_TSYNC_TX_BIN_COUNT; bin++) {
		struct sy1xx_ptp_tx_bin *slot = &tx->bins[bin];
		struct net_ptp_time timestamp;
		struct net_pkt *pkt;
		uint64_t raw;
		uint32_t bit = BIT(bin);
		uint32_t test_status;
		uint32_t test_done;
		uint32_t test_bin_len;
		uint32_t status = 0U;
		bool complete;
		bool diagnostic;
		bool busy;

		key = k_spin_lock(&tx->lock);
		pkt = slot->pkt;
		if (pkt == NULL) {
			k_spin_unlock(&tx->lock, key);
			continue;
		}
		diagnostic = slot->diagnostic;
		if (diagnostic) {
			status = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_STS);
		}
		busy = (status & bit) != 0U;
		complete = (tx->completed & bit) != 0U;
		if ((!complete || busy) && slot->deadline > now) {
			busy_bins |= status & bit;
			k_spin_unlock(&tx->lock, key);
			continue;
		}

		slot->pkt = NULL;
		if (diagnostic) {
			tx->test_waiting = false;
		}
		if (!complete || busy) {
			uint32_t done = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_DONE);
			uint32_t allocated = tx->allocated;
			uint32_t completed = tx->completed;

			if (!diagnostic) {
				status = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_STS);
			}
			/* A captured completion leaves STS to guard reuse. */
			if (complete) {
				tx->completed &= ~bit;
				tx->allocated &= ~bit;
			}
			k_spin_unlock(&tx->lock, key);
			if (busy) {
				LOG_ERR("PTP TX test bin %u busy timeout: STS=%08x", bin, status);
			}
			LOG_ERR("PTP TX%s bin %u timed out: "
				"STS=%08x DONE=%08x ALLOC=%08x COMPLETED=%08x",
				diagnostic ? " test" : "", bin, status, done, allocated, completed);
			sy1xx_mac_dump_shaper(cfg->ctrl_addr);
			net_pkt_unref(pkt);
			if (diagnostic) {
				sy1xx_mac_ptp_tx_test_continue(tx, bin);
			}
			continue;
		}

		raw = slot->timestamp;
		if (diagnostic) {
			tx->test_completions++;
		}
		test_status = tx->test_status;
		test_done = tx->test_done;
		test_bin_len = tx->test_bin_len;
		tx->completed &= ~bit;
		tx->allocated &= ~bit;
		k_spin_unlock(&tx->lock, key);

		if (diagnostic) {
			LOG_INF("PTP TX test bin %u completed: LEN=%08x STS=%08x DONE=%08x "
				"TS_HI=%08x TS_LO=%08x",
				bin, test_bin_len, test_status, test_done, (uint32_t)(raw >> 32U),
				(uint32_t)raw);
		} else if (sy1xx_mac_decode_timestamp(tx->dev, (uint32_t)(raw >> 32U),
					       (uint32_t)raw, &timestamp) == 0) {
			net_pkt_set_timestamp(pkt, &timestamp);
			net_if_add_tx_timestamp(pkt);
		} else {
			LOG_ERR("Invalid PTP TX timestamp in bin %u", bin);
		}

		net_pkt_unref(pkt);
		if (diagnostic) {
			sy1xx_mac_ptp_tx_test_continue(tx, bin);
		}
	}

	key = k_spin_lock(&tx->lock);
	if (tx->running) {
		if ((tx->completed & ~busy_bins) != 0U) {
			(void)k_work_reschedule(&tx->work, K_NO_WAIT);
		} else if (tx->allocated != 0U) {
			(void)k_work_reschedule(&tx->work, K_MSEC(SY1XX_PTP_TX_POLL_MS));
		}
	}
	k_spin_unlock(&tx->lock, key);
}

static void sy1xx_mac_ptp_tx_flush(const struct device *dev, bool stop)
{
	struct sy1xx_mac_dev_data *data = dev->data;
	struct sy1xx_ptp_tx_context *tx = &data->ptp_tx;
	struct net_pkt *packets[SY1XX_TSYNC_TX_BIN_COUNT];
	k_spinlock_key_t key;

	key = k_spin_lock(&tx->lock);
	if (stop) {
		tx->running = false;
	}

	for (uint32_t bin = 0U; bin < SY1XX_TSYNC_TX_BIN_COUNT; bin++) {
		packets[bin] = tx->bins[bin].pkt;
		tx->bins[bin].pkt = NULL;
	}
	tx->allocated &= ~tx->completed;
	tx->completed = 0U;
	tx->test_next_attempt = 0U;
	tx->test_busy_deadline = 0;
	tx->test_completions = 0U;
	atomic_clear(&tx->test_passed);
	tx->test_waiting = false;
	if (IS_ENABLED(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)) {
		(void)k_work_cancel_delayable(&tx->test_work);
	}
	k_spin_unlock(&tx->lock, key);

	if (stop) {
		struct k_work_sync sync;

		(void)k_work_cancel_delayable_sync(&tx->work, &sync);
	}

	for (uint32_t bin = 0U; bin < SY1XX_TSYNC_TX_BIN_COUNT; bin++) {
		if (packets[bin] != NULL) {
			net_pkt_unref(packets[bin]);
		}
	}
}

/* Read from the current cursor and leave it at the UDP header on success. */
static bool sy1xx_mac_ipv4_udp(struct net_pkt *pkt)
{
	struct net_ipv4_hdr hdr;
	uint16_t frag;
	size_t header_len;

	if (net_pkt_read(pkt, &hdr, sizeof(hdr)) != 0 || hdr.proto != NET_IPPROTO_UDP) {
		return false;
	}

	frag = sys_get_be16(hdr.offset) & (NET_IPV4_MORE_FRAG_MASK | NET_IPV4_FRAGH_OFFSET_MASK);
	header_len = (hdr.vhl & 0x0fU) * sizeof(uint32_t);
	return frag == 0U && header_len >= sizeof(hdr) &&
	       net_pkt_skip(pkt, header_len - sizeof(hdr)) == 0;
}

static bool sy1xx_mac_ipv6_udp(struct net_pkt *pkt)
{
	struct net_ipv6_hdr hdr;
	uint8_t next_header;

	if (net_pkt_read(pkt, &hdr, sizeof(hdr)) != 0) {
		return false;
	}

	next_header = hdr.nexthdr;
	while (next_header == NET_IPV6_NEXTHDR_HBHO || next_header == NET_IPV6_NEXTHDR_ROUTING ||
	       next_header == NET_IPV6_NEXTHDR_DESTO) {
		uint8_t ext[2];
		size_t len;

		if (net_pkt_read(pkt, ext, sizeof(ext)) != 0) {
			return false;
		}

		len = ((size_t)ext[1] + 1U) * 8U;
		if (net_pkt_skip(pkt, len - sizeof(ext)) != 0) {
			return false;
		}

		next_header = ext[0];
	}

	return next_header == NET_IPPROTO_UDP;
}

static bool sy1xx_mac_ptp_general_header(struct net_pkt *pkt, size_t payload_len)
{
	uint8_t hdr[4];
	uint16_t message_len;

	if (net_pkt_read(pkt, hdr, sizeof(hdr)) != 0) {
		return false;
	}

	message_len = sys_get_be16(&hdr[2]);
	return (hdr[0] & SY1XX_PTP_MSG_GENERAL) != 0U &&
	       (hdr[1] & SY1XX_PTP_VERSION_MASK) == SY1XX_PTP_VERSION &&
	       message_len >= SY1XX_PTP_HEADER_SIZE && message_len <= payload_len;
}

static bool sy1xx_mac_ptp_general_at_cursor(struct net_pkt *pkt)
{
	struct net_eth_hdr eth;
	struct net_udp_hdr udp;
	uint16_t type;
	uint16_t udp_len;

	if (net_pkt_read(pkt, &eth, sizeof(eth)) != 0) {
		return false;
	}

	type = net_ntohs(eth.type);
	if (type == NET_ETH_PTYPE_VLAN) {
		uint8_t vlan[4];

		if (net_pkt_read(pkt, vlan, sizeof(vlan)) != 0) {
			return false;
		}
		type = sys_get_be16(&vlan[2]);
	}

	switch (type) {
	case NET_ETH_PTYPE_PTP:
		return sy1xx_mac_ptp_general_header(pkt, net_pkt_remaining_data(pkt));
	case NET_ETH_PTYPE_IP:
		if (!sy1xx_mac_ipv4_udp(pkt)) {
			return false;
		}
		break;
	case NET_ETH_PTYPE_IPV6:
		if (!sy1xx_mac_ipv6_udp(pkt)) {
			return false;
		}
		break;
	default:
		return false;
	}

	if (net_pkt_read(pkt, &udp, sizeof(udp)) != 0 ||
	    net_ntohs(udp.dst_port) != SY1XX_PTP_GENERAL_PORT) {
		return false;
	}

	udp_len = net_ntohs(udp.len);
	return udp_len >= sizeof(udp) + SY1XX_PTP_HEADER_SIZE &&
	       udp_len - sizeof(udp) <= net_pkt_remaining_data(pkt) &&
	       sy1xx_mac_ptp_general_header(pkt, udp_len - sizeof(udp));
}

static bool sy1xx_mac_ptp_general(struct net_pkt *pkt)
{
	struct net_pkt_cursor cursor;
	bool overwrite = net_pkt_is_being_overwritten(pkt);
	bool general;

	/* The PTP stack can request timestamps for general messages on its sockets. */
	net_pkt_cursor_backup(pkt, &cursor);
	net_pkt_cursor_init(pkt);
	/* Make net_pkt_skip() traverse only the existing frame bytes. */
	net_pkt_set_overwrite(pkt, true);
	general = sy1xx_mac_ptp_general_at_cursor(pkt);
	net_pkt_set_overwrite(pkt, overwrite);
	net_pkt_cursor_restore(pkt, &cursor);

	return general;
}

static int sy1xx_mac_ptp_send(const struct device *dev, struct net_pkt *pkt, uint32_t bin_mask)
{
	const struct sy1xx_mac_dev_config *cfg = dev->config;
	struct sy1xx_mac_dev_data *data = dev->data;
	struct sy1xx_ptp_tx_context *tx = &data->ptp_tx;
	size_t len = net_pkt_get_len(pkt);
	uintptr_t base = cfg->ctrl_addr;
	uint32_t word = 0U;
	uint32_t shift = 0U;
	uint32_t unavailable;
	uint32_t bin;
	bool diagnostic = bin_mask != SY1XX_TSYNC_TX_BIN_MASK;
	uintptr_t addr;
	k_spinlock_key_t key;

	if (len == 0U) {
		return -EINVAL;
	}
	if (len > SY1XX_TSYNC_TX_DATA_SIZE) {
		return -EMSGSIZE;
	}
	if (!device_is_ready(cfg->ptp_clock)) {
		return -ENOTSUP;
	}

	key = k_spin_lock(&tx->lock);
	if (!tx->running || !data->link_is_up) {
		k_spin_unlock(&tx->lock, key);
		return -ENETDOWN;
	}
	if (!diagnostic && !sy1xx_mac_traffic_allowed(data)) {
		k_spin_unlock(&tx->lock, key);
		return -EAGAIN;
	}
	if (diagnostic && (tx->test_next_attempt == 0U ||
			   (tx->test_next_attempt - 1U) % SY1XX_TSYNC_TX_BIN_COUNT + 1U !=
				   find_lsb_set(bin_mask))) {
		k_spin_unlock(&tx->lock, key);
		return -ECANCELED;
	}

	sy1xx_mac_ptp_tx_capture(tx, base);
	if (tx->completed != 0U) {
		(void)k_work_reschedule(&tx->work, K_NO_WAIT);
	}

	unavailable = tx->allocated | sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
	unavailable |= sys_read32(base + SY1XX_TSYNC_PTP_TX_DONE);
	bin = find_lsb_set(~unavailable & bin_mask);
	if (bin == 0U) {
		k_spin_unlock(&tx->lock, key);
		return -EBUSY;
	}
	bin--;

	tx->allocated |= BIT(bin);
	tx->bins[bin].pkt = net_pkt_ref(pkt);
	tx->bins[bin].diagnostic = diagnostic;
	if (diagnostic) {
		tx->test_waiting = true;
	}

	addr = base + SY1XX_TSYNC_TX_BIN_BASE(bin);
	for (const struct net_buf *frag = pkt->buffer; frag != NULL; frag = frag->frags) {
		for (size_t i = 0U; i < frag->len; i++) {
			word |= (uint32_t)frag->data[i] << shift;
			shift += 8U;
			if (shift == 32U) {
				sys_write32(word, addr);
				addr += sizeof(word);
				word = 0U;
				shift = 0U;
			}
		}
	}
	if (shift != 0U) {
		sys_write32(word, addr);
	}

	sys_write32((uint32_t)len, base + SY1XX_TSYNC_TX_BIN_LEN(bin));
	tx->bins[bin].deadline = k_uptime_get() + SY1XX_PTP_TX_TIMEOUT_MS;
	/* Read back from the PTP block before triggering transmission. */
	(void)sys_read32(base + SY1XX_TSYNC_PTP_TX_STS);
	sys_write32(BIT(bin), base + SY1XX_TSYNC_PTP_TX_TRIG);
	(void)k_work_schedule(&tx->work, K_MSEC(SY1XX_PTP_TX_POLL_MS));
	k_spin_unlock(&tx->lock, key);

	return 0;
}

static void sy1xx_mac_ptp_tx_bin_test(struct k_work *work)
{
	struct sy1xx_ptp_tx_context *tx =
		CONTAINER_OF(k_work_delayable_from_work(work), struct sy1xx_ptp_tx_context,
			     test_work);
	struct sy1xx_mac_dev_data *data = tx->dev->data;
	const struct sy1xx_mac_dev_config *cfg = tx->dev->config;
	uint8_t frame[NET_ETH_MINIMAL_FRAME_SIZE + 13U * (SY1XX_TSYNC_TX_BIN_COUNT - 1U)];
	const size_t header_len = sizeof(struct net_eth_hdr);
	k_spinlock_key_t key;
	uint32_t attempt;
	uint32_t completions;
	uint32_t bin;
	size_t len;
	struct net_pkt *pkt;
	int ret;

	memset(frame, 0xff, sizeof(data->mac_addr));
	memcpy(frame + sizeof(data->mac_addr), data->mac_addr, sizeof(data->mac_addr));
	/* Local experimental EtherType. */
	sys_put_be16(0x88B5U, &frame[header_len - sizeof(uint16_t)]);

	key = k_spin_lock(&tx->lock);
	if (!tx->running || !data->link_is_up || tx->test_waiting ||
	    tx->test_next_attempt > SY1XX_PTP_TX_TEST_ATTEMPTS) {
		k_spin_unlock(&tx->lock, key);
		return;
	}
	if (tx->test_busy_deadline != 0) {
		uint32_t status = sys_read32(cfg->ctrl_addr + SY1XX_TSYNC_PTP_TX_STS);
		bool busy;

		bin = (tx->test_next_attempt - 1U) % SY1XX_TSYNC_TX_BIN_COUNT;
		busy = (status & BIT(bin)) != 0U;
		if (busy && k_uptime_get() < tx->test_busy_deadline) {
			(void)k_work_schedule(&tx->test_work, K_MSEC(SY1XX_PTP_TX_POLL_MS));
			k_spin_unlock(&tx->lock, key);
			return;
		}
		tx->test_busy_deadline = 0;
		k_spin_unlock(&tx->lock, key);
		if (busy) {
			LOG_ERR("PTP TX test bin %u busy timeout: STS=%08x", bin, status);
		}
		sy1xx_mac_ptp_tx_test_continue(tx, bin);
		return;
	}
	attempt = tx->test_next_attempt++;
	completions = tx->test_completions;
	if (attempt == SY1XX_PTP_TX_TEST_ATTEMPTS && completions == SY1XX_PTP_TX_TEST_ATTEMPTS) {
		atomic_set(&tx->test_passed, 1);
	}
	k_spin_unlock(&tx->lock, key);

	if (attempt == SY1XX_PTP_TX_TEST_ATTEMPTS) {
		if (completions == SY1XX_PTP_TX_TEST_ATTEMPTS) {
			LOG_INF("PTP TX bin test passed on %s: %u completions",
				tx->dev->name, completions);
		} else {
			LOG_ERR("PTP TX bin test failed on %s: %u/%u completions",
				tx->dev->name, completions, SY1XX_PTP_TX_TEST_ATTEMPTS);
		}
		return;
	}
	bin = attempt % SY1XX_TSYNC_TX_BIN_COUNT;
	if (bin == 0U) {
		LOG_INF("PTP TX bin test starting on %s: pass %u/%u", tx->dev->name,
			attempt / SY1XX_TSYNC_TX_BIN_COUNT + 1U, SY1XX_PTP_TX_TEST_PASSES);
	}

	len = NET_ETH_MINIMAL_FRAME_SIZE + 13U * bin;
	pkt = net_pkt_alloc_with_buffer(data->iface, len, AF_UNSPEC, 0, K_NO_WAIT);
	if (pkt == NULL) {
		LOG_ERR("PTP TX test bin %u: packet allocation failed (%zu bytes)",
			bin, len);
		goto failed;
	}

	for (size_t i = header_len; i < len; i++) {
		frame[i] = (uint8_t)(bin * 31U + i * (bin + 1U));
	}

	ret = net_pkt_write(pkt, frame, len);
	if (ret == 0) {
		ret = sy1xx_mac_ptp_send(tx->dev, pkt, BIT(bin));
	}
	net_pkt_unref(pkt);

	if (ret == 0) {
		LOG_INF("PTP TX test bin %u queued: len=%zu payload=%02x %02x %02x",
			bin, len, frame[header_len], frame[header_len + 1U],
			frame[header_len + 2U]);
		return;
	}
	LOG_ERR("PTP TX test bin %u: submit failed (%d), len=%zu", bin, ret, len);
failed:
	key = k_spin_lock(&tx->lock);
	if (tx->running && data->link_is_up && tx->test_next_attempt == attempt + 1U) {
		tx->test_busy_deadline = k_uptime_get() + SY1XX_PTP_TX_TIMEOUT_MS;
		(void)k_work_schedule(&tx->test_work, K_NO_WAIT);
	}
	k_spin_unlock(&tx->lock, key);
}
#endif /* CONFIG_PTP_CLOCK_SY1XX */

static int sy1xx_mac_initialize(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *data = (struct sy1xx_mac_dev_data *)dev->data;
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

#if defined(CONFIG_PTP_CLOCK_SY1XX)
	data->ptp_tx.dev = dev;
	k_work_init_delayable(&data->ptp_tx.work, sy1xx_mac_ptp_tx_work);
	if (IS_ENABLED(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)) {
		k_work_init_delayable(&data->ptp_tx.test_work, sy1xx_mac_ptp_tx_bin_test);
	}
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

#if defined(CONFIG_PTP_CLOCK_SY1XX)
	sy1xx_mac_ptp_tx_flush(dev, true);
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

	/* Configure maximum frame size: 1600 bytes / 4 bytes. */
	for (uint32_t i = 0U; i < 4U; i++) {
		sys_write32(400U, cfg->ctrl_addr + 0x2100U + i * 4U);
	}

	sy1xx_mac_set_mac_addr(dev);

	sy1xx_mac_set_promiscuous_mode(dev, cfg->promiscuous_mode);

#if defined(CONFIG_PTP_CLOCK_SY1XX)
	{
		struct sy1xx_ptp_tx_context *tx = &data->ptp_tx;
		k_spinlock_key_t key = k_spin_lock(&tx->lock);
		uintptr_t base = cfg->ctrl_addr;
		uint32_t tsn_ctrl;

		sys_write32(SY1XX_TSYNC_TX_BIN_MASK, base + SY1XX_TSYNC_PTP_TX_DONE);
		tx->allocated = 0U;
		tx->running = true;
		sys_clear_bits(base + SY1XX_TSYNC_CR, SY1XX_TSYNC_CR_TXIE);
		k_spin_unlock(&tx->lock, key);

		tsn_ctrl = sys_read32(base + SY1XX_TSN_CR);
		LOG_INF("TSN VERSION:      %08x", sys_read32(base + SY1XX_TSN_VERSION));
		LOG_INF("TSN CTRL:         %08x", tsn_ctrl);
		LOG_INF("TimeSync VERSION: %08x", sys_read32(base + SY1XX_TSYNC_VERSION));
		LOG_INF("TimeSync CTRL:    %08x", sys_read32(base + SY1XX_TSYNC_CR));
		LOG_INF("TQ_TSYNC: %u", tsn_ctrl & SY1XX_TSN_CR_TQ_TSYNC);
		if (IS_ENABLED(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST) && data->link_is_up) {
			(void)k_work_schedule(&tx->test_work, K_NO_WAIT);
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

#if defined(CONFIG_PTP_CLOCK_SY1XX)
	sy1xx_mac_ptp_tx_flush(dev, true);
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
#if defined(CONFIG_PTP_CLOCK_SY1XX)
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
#if defined(CONFIG_PTP_CLOCK_SY1XX)
			if (IS_ENABLED(CONFIG_ETH_SY1XX_PTP_TX_BIN_TEST)) {
				(void)k_work_schedule(&data->ptp_tx.test_work, K_NO_WAIT);
			}
#endif

		} else {
			/* disable mac controller */
			en = sys_read32(cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);
			en &= ~(BIT(SY1XX_MAC_CTRL_TX_EN_OFFS) | BIT(SY1XX_MAC_CTRL_RX_EN_OFFS));
			sys_write32(en, cfg->ctrl_addr + SY1XX_MAC_CTRL_REG);

#if defined(CONFIG_PTP_CLOCK_SY1XX)
			sy1xx_mac_ptp_tx_flush(dev, false);
#endif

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

static int sy1xx_mac_low_level_receive(const struct device *dev, uint8_t *rx, uint16_t *len,
				      struct net_ptp_time *timestamp, bool *timestamp_valid)
{
	struct sy1xx_mac_dev_config *cfg = (struct sy1xx_mac_dev_config *)dev->config;
	struct sy1xx_mac_dev_data *const data = dev->data;
	int ret;
	uint32_t bytes_transferred;

	*len = 0;
	*timestamp_valid = false;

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
		uint32_t seconds;
		uint32_t nanoseconds;

		*len = bytes_transferred - SY1XX_MAC_RX_METADATA_SIZE;
		nanoseconds = sys_get_le32(&data->dma_buffers->rx[*len]);
		seconds = sys_get_le32(&data->dma_buffers->rx[*len + sizeof(uint32_t)]);
#if defined(CONFIG_PTP_CLOCK_SY1XX)
		*timestamp_valid = sy1xx_mac_decode_timestamp(dev, seconds, nanoseconds,
							      timestamp) == 0;
#else
		timestamp->nanosecond = nanoseconds;
		timestamp->second = seconds;
		*timestamp_valid = nanoseconds < NSEC_PER_SEC;
#endif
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

	if (!sy1xx_mac_traffic_allowed(data)) {
		return -EAGAIN;
	}

#if defined(CONFIG_PTP_CLOCK_SY1XX)
	if (net_pkt_is_tx_timestamping(pkt) && !sy1xx_mac_ptp_general(pkt)) {
		return sy1xx_mac_ptp_send(dev, pkt, SY1XX_TSYNC_TX_BIN_MASK);
	}
#else
	if (net_pkt_is_tx_timestamping(pkt)) {
		return -ENOTSUP;
	}
#endif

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
		if (!sy1xx_mac_traffic_allowed(data)) {
			ret = -EAGAIN;
			break;
		}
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

static int sy1xx_mac_receive_data(const struct device *dev, uint8_t *rx, uint16_t len,
				  const struct net_ptp_time *timestamp, bool timestamp_valid)
{
	struct sy1xx_mac_dev_data *const data = dev->data;
	struct net_pkt *rx_pkt;
	int ret;

	if (!sy1xx_mac_traffic_allowed(data)) {
		return 0;
	}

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

	if (timestamp_valid) {
		struct net_ptp_time rx_timestamp = *timestamp;

		net_pkt_set_timestamp(rx_pkt, &rx_timestamp);
		net_pkt_set_rx_timestamping(rx_pkt, true);
	}

	/* register new packet in stack */
	if (!sy1xx_mac_traffic_allowed(data)) {
		net_pkt_unref(rx_pkt);
		return 0;
	}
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
	struct net_ptp_time timestamp;
	bool timestamp_valid;
	int ret;

	while (true) {
		ret = sy1xx_mac_low_level_receive(dev, data->temp.rx, &data->temp.rx_len,
						  &timestamp, &timestamp_valid);
		if (ret == 0) {
			/* register a new received frame */
			if (data->temp.rx_len) {
				sy1xx_mac_receive_data(dev, data->temp.rx, data->temp.rx_len,
						       &timestamp, timestamp_valid);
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
	IF_ENABLED(CONFIG_PTP_CLOCK, (.get_ptp_clock = sy1xx_mac_get_ptp_clock,))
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
		IF_ENABLED(CONFIG_PTP_CLOCK,                                                      \
			   (.ptp_clock = DEVICE_DT_GET(DT_INST_PHANDLE(n, ptp_clock)),))              \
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
