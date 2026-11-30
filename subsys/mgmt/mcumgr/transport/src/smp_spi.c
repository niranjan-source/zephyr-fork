/*
 * Copyright (c) 2026 Zephyr Project Contributors
 * Copyright (c) 2026 Aerlync Labs Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/** @file
 * @brief SPI transport for the MCUmgr SMP protocol.
 */

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/mgmt/mcumgr/mgmt/handlers.h>
#include <zephyr/mgmt/mcumgr/smp/smp.h>
#include <zephyr/mgmt/mcumgr/transport/smp.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <mgmt/mcumgr/transport/smp_internal.h>
#include <mgmt/mcumgr/transport/smp_reassembly.h>

LOG_MODULE_DECLARE(mcumgr_smp, CONFIG_MCUMGR_TRANSPORT_LOG_LEVEL);

static bool smp_spi_empty_header(const uint8_t *data)
{
	for (size_t i = 0; i < sizeof(struct smp_hdr); i++) {
		if (data[i] != 0) {
			return false;
		}
	}

	return true;
}

static int smp_spi_reassembly_collect(struct smp_transport *smpt, const uint8_t *data, uint16_t len,
				      bool *pkt_completed)
{
	uint16_t chunk_len;
	int expected;
	int rc;

	if (pkt_completed != NULL) {
		*pkt_completed = false;
	}

	expected = smp_reassembly_expected(smpt);
	if (len == 0) {
		if (expected >= 0) {
			return smp_reassembly_drop(smpt);
		}

		return 0;
	}

	if (expected < 0) {
		const struct smp_hdr *hdr = (const struct smp_hdr *)data;
		uint32_t packet_len;

		if (len < sizeof(struct smp_hdr)) {
			LOG_ERR("Invalid SPI SMP packet length: %u", len);
			return -EINVAL;
		}

		if (smp_spi_empty_header(data)) {
			return 0;
		}

		packet_len = (uint32_t)sys_be16_to_cpu(hdr->nh_len) + sizeof(struct smp_hdr);
		if (packet_len > CONFIG_MCUMGR_TRANSPORT_NETBUF_SIZE) {
			LOG_ERR("SPI SMP packet length exceeds net_buf size: %u", packet_len);
			return -EMSGSIZE;
		}

		chunk_len = (uint16_t)MIN(packet_len, (uint32_t)len);
	} else {
		chunk_len = MIN((uint16_t)expected, len);
	}

	rc = smp_reassembly_collect(smpt, data, chunk_len);
	if (rc == 0) {
		rc = smp_reassembly_complete(smpt, false);
		if (rc) {
			LOG_ERR("SPI SMP reassembly complete failed: %d", rc);
		} else if (pkt_completed != NULL) {
			*pkt_completed = true;
		}
	} else if (rc < 0) {
		LOG_ERR("SPI SMP reassembly collect failed: %d", rc);
		if (smp_reassembly_expected(smpt) >= 0) {
			(void)smp_reassembly_drop(smpt);
		}
	} else {
		/* rc > 0: fragment collected, more bytes expected before completion. */
	}

	return rc;
}

#if defined(CONFIG_MCUMGR_TRANSPORT_SPI)

#define DT_DRV_COMPAT zephyr_smp_spi

#define SMP_SPI_NODE DT_DRV_INST(0)

#define SMP_SPI_OPERATION (SPI_OP_MODE_PERIPHERAL | SPI_WORD_SET(8) | SPI_TRANSFER_MSB)

static const struct spi_dt_spec smp_spi_spec = SPI_DT_SPEC_GET(SMP_SPI_NODE, SMP_SPI_OPERATION);
static const struct gpio_dt_spec data_ready_gpio =
	GPIO_DT_SPEC_GET(SMP_SPI_NODE, data_ready_gpios);

static uint8_t rx_buf[CONFIG_MCUMGR_TRANSPORT_SPI_MTU];
static uint8_t tx_buf[CONFIG_MCUMGR_TRANSPORT_SPI_MTU];
static uint8_t tx_packet[CONFIG_MCUMGR_TRANSPORT_NETBUF_SIZE];
static struct spi_buf rx_spi_buf = {
	.buf = rx_buf,
	.len = sizeof(rx_buf),
};
static struct spi_buf tx_spi_buf = {
	.buf = tx_buf,
	.len = sizeof(tx_buf),
};
static const struct spi_buf_set rx_spi_buf_set = {
	.buffers = &rx_spi_buf,
	.count = 1,
};
static const struct spi_buf_set tx_spi_buf_set = {
	.buffers = &tx_spi_buf,
	.count = 1,
};

/*
 * tx_done_sem serializes complete SMP responses: MCUmgr output takes it
 * before queuing a response and SPI completion gives it after the controller
 * drains the final response chunk. tx_lock protects the shared buffers, offsets,
 * and xfer_armed across MCUmgr output and completion handling; smp_spi_work_handler()
 * holds it across the whole completion so rx_buf cannot be overwritten early.
 */
static K_MUTEX_DEFINE(tx_lock);
static K_SEM_DEFINE(tx_done_sem, 1, 1);
static uint16_t tx_len;
static uint16_t tx_offset;
static uint16_t tx_chunk_len;
static int spi_completion_result;
static bool xfer_armed;
static atomic_t xfer_done;

/* Time to wait for a response before the server goes back to receiving. */
#define SMP_SPI_REARM_DELAY K_SECONDS(1)

static struct smp_transport smp_spi_transport;

static void smp_spi_callback(const struct device *dev, int result, void *userdata);
static void smp_spi_work_handler(struct k_work *work);
static void smp_spi_rx_timeout_handler(struct k_work *work);
static int smp_spi_arm_transfer(void);
static K_WORK_DEFINE(smp_spi_work, smp_spi_work_handler);
static K_WORK_DELAYABLE_DEFINE(rx_timeout_work, smp_spi_rx_timeout_handler);

static void smp_spi_rearm_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);

	if (k_work_delayable_remaining_get(dwork) != 0) {
		return;
	}

	(void)smp_spi_arm_transfer();
}

static K_WORK_DELAYABLE_DEFINE(rearm_work, smp_spi_rearm_handler);

static void smp_spi_data_ready_set(bool ready)
{
	int ret;

	ret = gpio_pin_set_dt(&data_ready_gpio, ready ? 1 : 0);
	if (ret < 0) {
		LOG_ERR("Failed to set SPI SMP data-ready GPIO: %d", ret);
	}
}

static int smp_spi_tx_pkt(struct net_buf *nb)
{
	int ret = 0;

	k_sem_take(&tx_done_sem, K_FOREVER);
	k_mutex_lock(&tx_lock, K_FOREVER);
	(void)k_work_cancel_delayable(&rearm_work);

	if (nb->len > sizeof(tx_packet)) {
		LOG_ERR("SPI SMP response too large: %u", nb->len);
		ret = -EMSGSIZE;
		(void)smp_spi_arm_transfer();
		goto out;
	}

	memcpy(tx_packet, nb->data, nb->len);
	tx_len = nb->len;
	tx_offset = 0;

	ret = smp_spi_arm_transfer();
	if (ret < 0) {
		LOG_ERR("Failed to arm SPI SMP response transfer: %d", ret);
		tx_len = 0;
		tx_offset = 0;
		tx_chunk_len = 0;
		goto out;
	}

	/* After a completion, the work handler arms this response and sets DATA_READY. */
	if (atomic_get(&xfer_done) == 0) {
		smp_spi_data_ready_set(true);
	}

out:
	k_mutex_unlock(&tx_lock);
	if (ret != 0) {
		k_sem_give(&tx_done_sem);
	}
	smp_packet_free(nb);

	return ret;
}

static uint16_t smp_spi_get_mtu(const struct net_buf *nb)
{
	ARG_UNUSED(nb);

	return CONFIG_MCUMGR_TRANSPORT_SPI_MTU;
}

/* The peripheral drives data-ready-gpios while response chunks are queued. */
static uint16_t smp_spi_prepare_tx_locked(void)
{
	uint16_t chunk_len = 0;

	memset(tx_buf, 0, sizeof(tx_buf));

	if (tx_offset < tx_len) {
		chunk_len = MIN((uint16_t)(tx_len - tx_offset), (uint16_t)sizeof(tx_buf));
		memcpy(tx_buf, &tx_packet[tx_offset], chunk_len);
	}

	return chunk_len;
}

static bool smp_spi_finish_tx(uint16_t rx_len, bool *drained_out)
{
	bool drained = false;
	bool tx_active;

	k_mutex_lock(&tx_lock, K_FOREVER);

	if (tx_chunk_len > 0) {
		tx_offset += MIN(tx_chunk_len, rx_len);
	}

	if (tx_offset >= tx_len) {
		tx_len = 0;
		tx_offset = 0;
		drained = tx_chunk_len > 0;
		tx_chunk_len = 0;
		tx_active = false;
		/* Keep DATA_READY asserted until the next RX transfer is armed. */
	} else {
		tx_active = true;
		/* Deassert DATA_READY so the next chunk creates a rising edge. */
		smp_spi_data_ready_set(false);
	}

	k_mutex_unlock(&tx_lock);

	if (drained_out != NULL) {
		*drained_out = drained;
	}

	return tx_active;
}

static int smp_spi_arm_transfer(void)
{
	int ret;

	k_mutex_lock(&tx_lock, K_FOREVER);

	if (xfer_armed) {
		/* The work handler sends the queued response when this transfer completes. */
		k_mutex_unlock(&tx_lock);
		return 0;
	}

	memset(rx_buf, 0, sizeof(rx_buf));
	tx_chunk_len = smp_spi_prepare_tx_locked();
	xfer_armed = true;

	ret = spi_transceive_cb(smp_spi_spec.bus, &smp_spi_spec.config, &tx_spi_buf_set,
				&rx_spi_buf_set, smp_spi_callback, NULL);
	if (ret < 0) {
		LOG_ERR("Failed to arm SPI SMP transfer: %d", ret);
		xfer_armed = false;
	}

	k_mutex_unlock(&tx_lock);

	return ret;
}

static void smp_spi_callback(const struct device *dev, int result, void *userdata)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(userdata);

	spi_completion_result = result;
	atomic_set(&xfer_done, 1);
	(void)k_work_submit(&smp_spi_work);
}

static void smp_spi_rx_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (k_work_delayable_remaining_get(&rx_timeout_work) == 0 &&
	    smp_reassembly_expected(&smp_spi_transport) >= 0) {
		LOG_WRN("SPI SMP incomplete request timed out, dropping");
		(void)smp_reassembly_drop(&smp_spi_transport);
	}
}

static void smp_spi_rx_timer_update(void)
{
	if (smp_reassembly_expected(&smp_spi_transport) >= 0) {
		(void)k_work_reschedule(&rx_timeout_work,
					K_MSEC(CONFIG_MCUMGR_TRANSPORT_SPI_REASSEMBLY_TIMEOUT_MS));
	} else {
		(void)k_work_cancel_delayable(&rx_timeout_work);
	}
}

static void smp_spi_work_handler(struct k_work *work)
{
	uint16_t rx_len;
	int ret;
	bool req_pending = false;
	bool tx_active = false;
	bool drained = false;
	bool schedule_rearm = false;

	ARG_UNUSED(work);

	k_mutex_lock(&tx_lock, K_FOREVER);
	(void)k_work_cancel_delayable(&rearm_work);
	atomic_clear(&xfer_done);
	xfer_armed = false;

	if (spi_completion_result < 0) {
		LOG_ERR("SPI SMP transfer failed: %d", spi_completion_result);
		tx_active = tx_len > 0;
		if (tx_active) {
			smp_spi_data_ready_set(false);
		}
	} else {
		rx_len = MIN((uint16_t)spi_completion_result, (uint16_t)sizeof(rx_buf));
		tx_active = smp_spi_finish_tx(rx_len, &drained);
		/* Completed requests will queue a response via smp_spi_tx_pkt(),
		 * which arms the transfer with response data and sets DATA_READY.
		 */
		(void)smp_spi_reassembly_collect(&smp_spi_transport, rx_buf, rx_len, &req_pending);
		smp_spi_rx_timer_update();
	}

	if (tx_active) {
		ret = smp_spi_arm_transfer();
		if (ret == 0) {
			smp_spi_data_ready_set(true);
		} else {
			LOG_ERR("Failed to re-arm SPI SMP response transfer: %d", ret);
			tx_len = 0;
			tx_offset = 0;
			tx_chunk_len = 0;
			drained = true;
		}
	} else if (!req_pending) {
		/* Re-arm RX before deasserting DATA_READY so the client knows we are ready. */
		ret = smp_spi_arm_transfer();
		if (ret < 0) {
			LOG_ERR("Failed to re-arm SPI SMP transfer: %d", ret);
		}
		smp_spi_data_ready_set(false);
	} else {
		if (tx_len == 0) {
			smp_spi_data_ready_set(false);
			schedule_rearm = !xfer_armed;
		}

		if (schedule_rearm) {
			(void)k_work_reschedule(&rearm_work, SMP_SPI_REARM_DELAY);
		}
	}

	k_mutex_unlock(&tx_lock);

	if (drained) {
		k_sem_give(&tx_done_sem);
	}
}

static void smp_spi_start(void)
{
	int rc;

	if (!spi_is_ready_dt(&smp_spi_spec)) {
		LOG_ERR("SPI device not ready");
		return;
	}

	if (!gpio_is_ready_dt(&data_ready_gpio)) {
		LOG_ERR("SPI SMP data-ready GPIO not ready");
		return;
	}

	rc = gpio_pin_configure_dt(&data_ready_gpio, GPIO_OUTPUT_INACTIVE);
	if (rc < 0) {
		LOG_ERR("Failed to configure SPI SMP data-ready GPIO: %d", rc);
		return;
	}

	smp_spi_transport.functions.output = smp_spi_tx_pkt;
	TOOLCHAIN_DISABLE_WARNING(TOOLCHAIN_WARNING_DEPRECATED_DECLARATIONS);
	smp_spi_transport.functions.get_mtu = smp_spi_get_mtu;
	TOOLCHAIN_ENABLE_WARNING(TOOLCHAIN_WARNING_DEPRECATED_DECLARATIONS);

	rc = smp_transport_init(&smp_spi_transport);
	if (rc != 0) {
		LOG_ERR("SPI SMP transport init failed: %d", rc);
		return;
	}

	LOG_INF("MCUmgr SPI Server initialized (Peripheral mode)");

	rc = smp_spi_arm_transfer();
	if (rc < 0) {
		LOG_ERR("Failed to arm SPI SMP transfer: %d", rc);
	}
}

MCUMGR_HANDLER_DEFINE(smp_spi, smp_spi_start);

#undef DT_DRV_COMPAT

#endif /* CONFIG_MCUMGR_TRANSPORT_SPI */

#if defined(CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT)

#define DT_DRV_COMPAT zephyr_smp_spi_client

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
	     "Only one zephyr,smp-spi-client node is supported");

#define SMP_SPI_CLIENT_OPERATION (SPI_OP_MODE_CONTROLLER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB)

static const struct spi_dt_spec cli_spi_spec =
	SPI_DT_SPEC_GET(DT_DRV_INST(0), SMP_SPI_CLIENT_OPERATION);
static const struct gpio_dt_spec cli_drdy_gpio = GPIO_DT_SPEC_INST_GET(0, data_ready_gpios);

static uint8_t cli_rx_buf[CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT_MTU];
static uint8_t cli_tx_buf[CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT_MTU];

static K_MUTEX_DEFINE(cli_tx_lock);
static K_MUTEX_DEFINE(cli_rx_lock);
static struct gpio_callback cli_drdy_cb;
static struct k_work cli_rx_work;
static K_SEM_DEFINE(cli_rx_done_sem, 0, 1);
static K_SEM_DEFINE(cli_drdy_low_sem, 0, 1);
static int cli_rx_err;

static struct smp_transport smp_spi_client_transport;

static struct smp_client_transport_entry smp_spi_client_entry = {
	.smpt = &smp_spi_client_transport,
	.smpt_type = SMP_SPI_CLIENT_TRANSPORT,
};

static void smp_spi_client_rx_work_handler(struct k_work *work);

static void smp_spi_client_gpio_isr(const struct device *dev, struct gpio_callback *cb,
				    uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	/* Any edge means DATA_READY was low, even if the pulse is already over. */
	k_sem_give(&cli_drdy_low_sem);

	if (gpio_pin_get_dt(&cli_drdy_gpio) > 0) {
		(void)k_work_submit(&cli_rx_work);
	}
}

/* Wait until DATA_READY drops so the server has re-armed (RX or next chunk). */
static int smp_spi_client_wait_drdy_low(k_timeout_t timeout)
{
	if (k_sem_take(&cli_drdy_low_sem, K_NO_WAIT) == 0) {
		return 0;
	}

	if (gpio_pin_get_dt(&cli_drdy_gpio) <= 0) {
		return 0;
	}

	if (k_sem_take(&cli_drdy_low_sem, timeout) != 0) {
		LOG_WRN("Timed out waiting for server DATA_READY deassertion");
		return -ETIMEDOUT;
	}

	return 0;
}

static void smp_spi_client_rx_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	while (gpio_pin_get_dt(&cli_drdy_gpio) > 0) {
		bool rsp_completed = false;
		bool empty_frame = false;
		int rc = 0;
		int ret;

		k_sem_reset(&cli_drdy_low_sem);

		k_mutex_lock(&cli_tx_lock, K_FOREVER);

		memset(cli_rx_buf, 0, sizeof(cli_rx_buf));
		memset(cli_tx_buf, 0, sizeof(cli_tx_buf));

		struct spi_buf rx_s = {
			.buf = cli_rx_buf,
			.len = sizeof(cli_rx_buf),
		};
		struct spi_buf_set rx_set = {
			.buffers = &rx_s,
			.count = 1,
		};
		struct spi_buf tx_s = {
			.buf = cli_tx_buf,
			.len = sizeof(cli_tx_buf),
		};
		struct spi_buf_set tx_set = {
			.buffers = &tx_s,
			.count = 1,
		};

		ret = spi_transceive_dt(&cli_spi_spec, &tx_set, &rx_set);
		k_mutex_unlock(&cli_tx_lock);

		if (ret < 0) {
			LOG_ERR("Client SPI transceive failed: %d", ret);
			cli_rx_err = ret;
			k_sem_give(&cli_rx_done_sem);
			break;
		}

		k_mutex_lock(&cli_rx_lock, K_FOREVER);
		empty_frame = (smp_reassembly_expected(&smp_spi_client_transport) < 0) &&
			      smp_spi_empty_header(cli_rx_buf);

		if (!empty_frame) {
			rc = smp_spi_reassembly_collect(&smp_spi_client_transport, cli_rx_buf,
							sizeof(cli_rx_buf), &rsp_completed);
			if (rc < 0) {
				LOG_ERR("Client SMP reassembly collect failed: %d", rc);
			}
		} else {
			LOG_DBG("Client read empty frame, waiting for server");
		}
		k_mutex_unlock(&cli_rx_lock);

		ret = smp_spi_client_wait_drdy_low(K_MSEC(50));
		if (ret < 0 && rc > 0) {
			/* The next chunk is not armed; reading now returns garbage. */
			rc = ret;
		}

		if (rsp_completed || rc < 0) {
			cli_rx_err = rsp_completed ? 0 : rc;
			k_sem_give(&cli_rx_done_sem);
			break;
		}

		if (empty_frame) {
			break;
		}
	}
}

static int smp_spi_client_tx_pkt(struct net_buf *nb)
{
	int ret = 0;
	uint16_t offset = 0;
	uint16_t total_len = nb->len;

	k_sem_reset(&cli_rx_done_sem);
	cli_rx_err = 0;

	/* Keep reads out until all chunks are sent so zeros cannot corrupt the request. */
	k_mutex_lock(&cli_tx_lock, K_FOREVER);

	while (offset < total_len) {
		uint16_t chunk_len =
			MIN((uint16_t)(total_len - offset), (uint16_t)sizeof(cli_tx_buf));
		struct spi_buf tx_s = {
			.buf = cli_tx_buf,
			.len = sizeof(cli_tx_buf),
		};
		struct spi_buf_set tx_set = {
			.buffers = &tx_s,
			.count = 1,
		};

		memset(cli_tx_buf, 0, sizeof(cli_tx_buf));
		memcpy(cli_tx_buf, &nb->data[offset], chunk_len);

		ret = spi_write_dt(&cli_spi_spec, &tx_set);
		if (ret < 0) {
			LOG_ERR("Client SPI write failed: %d", ret);
			break;
		}

		offset += chunk_len;
		if (offset < total_len && CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT_CHUNK_DELAY_MS > 0) {
			/* Allow server workqueue time to re-arm before the next chunk. */
			k_msleep(CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT_CHUNK_DELAY_MS);
		}
	}

	k_mutex_unlock(&cli_tx_lock);

	smp_packet_free(nb);

	if (ret == 0) {
		if (gpio_pin_get_dt(&cli_drdy_gpio) > 0) {
			(void)k_work_submit(&cli_rx_work);
		}
		/*
		 * Wait for the response (including server flash erase on offset 0)
		 * before returning to the SMP workqueue so retry timers cannot inject
		 * a premature SPI write while the server is still busy.
		 */
		if (k_sem_take(&cli_rx_done_sem,
			       K_MSEC(CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT_DRDY_TIMEOUT_MS)) != 0) {
			LOG_WRN("SPI client DRDY timeout after %d ms",
				CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT_DRDY_TIMEOUT_MS);
			ret = -ETIMEDOUT;
		} else {
			ret = cli_rx_err;
		}

		if (ret < 0) {
			k_mutex_lock(&cli_rx_lock, K_FOREVER);
			if (smp_reassembly_expected(&smp_spi_client_transport) >= 0) {
				(void)smp_reassembly_drop(&smp_spi_client_transport);
			}
			k_mutex_unlock(&cli_rx_lock);
		}
	}

	return ret;
}

static void smp_spi_client_start(void)
{
	int rc;

	if (!spi_is_ready_dt(&cli_spi_spec)) {
		LOG_ERR("SPI client device not ready");
		return;
	}

	if (!gpio_is_ready_dt(&cli_drdy_gpio)) {
		LOG_ERR("SPI client data-ready GPIO not ready");
		return;
	}

	k_work_init(&cli_rx_work, smp_spi_client_rx_work_handler);

	rc = gpio_pin_configure_dt(&cli_drdy_gpio, GPIO_INPUT);
	if (rc < 0) {
		LOG_ERR("Failed to configure SPI client data-ready GPIO: %d", rc);
		return;
	}

	gpio_init_callback(&cli_drdy_cb, smp_spi_client_gpio_isr, BIT(cli_drdy_gpio.pin));
	rc = gpio_add_callback(cli_drdy_gpio.port, &cli_drdy_cb);
	if (rc < 0) {
		LOG_ERR("Failed to add SPI client data-ready GPIO callback: %d", rc);
		return;
	}

	smp_spi_client_transport.functions.output = smp_spi_client_tx_pkt;

	rc = smp_transport_init(&smp_spi_client_transport);
	if (rc != 0) {
		LOG_ERR("SPI SMP client transport init failed: %d", rc);
		return;
	}

	rc = gpio_pin_interrupt_configure_dt(&cli_drdy_gpio, GPIO_INT_EDGE_BOTH);
	if (rc < 0) {
		LOG_ERR("Failed to configure SPI client data-ready GPIO interrupt: %d", rc);
		return;
	}

	smp_client_transport_register(&smp_spi_client_entry);

	LOG_INF("MCUmgr SPI Client initialized (Controller mode)");

	if (gpio_pin_get_dt(&cli_drdy_gpio) > 0) {
		(void)k_work_submit(&cli_rx_work);
	}
}

MCUMGR_HANDLER_DEFINE(smp_spi_client, smp_spi_client_start);

#undef DT_DRV_COMPAT

#endif /* CONFIG_MCUMGR_TRANSPORT_SPI_CLIENT */
