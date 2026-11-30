/*
 * Copyright (c) 2023 Cypress Semiconductor Corporation (an Infineon company) or
 * an affiliate of Cypress Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief AIROC Wi-Fi driver.
 */

#include <zephyr/logging/log.h>
#include <zephyr/net/conn_mgr/connectivity_wifi_mgmt.h>
#include <airoc_wifi.h>
#include <airoc_whd_hal_common.h>
#include <whd_wlioctl.h>
/* ATOCO radio reset: the pieces of the WHD shutdown that whd_wifi_off() cannot
 * reach once the chip has stopped answering (see airoc_wlan_teardown)
 */
#include <whd_int.h>
#include <whd_chip.h>
#include <whd_thread.h>
#include <whd_proto.h>
#include <bus_protocols/whd_bus_sdio_protocol.h>
/* implemented by airoc_whd_hal_sdio.c in this directory, declared nowhere public */
whd_result_t whd_bus_sdio_irq_enable(whd_driver_t whd_driver, whd_bool_t enable);
whd_result_t whd_bus_sdio_unregister_oob_intr(whd_driver_t whd_driver);

LOG_MODULE_REGISTER(infineon_airoc_wifi, CONFIG_WIFI_LOG_LEVEL);

#ifndef AIROC_WIFI_TX_PACKET_POOL_COUNT
#define AIROC_WIFI_TX_PACKET_POOL_COUNT (10)
#endif

#ifndef AIROC_WIFI_RX_PACKET_POOL_COUNT
#define AIROC_WIFI_RX_PACKET_POOL_COUNT (10)
#endif

#ifndef AIROC_WIFI_PACKET_POOL_SIZE
#define AIROC_WIFI_PACKET_POOL_SIZE     (1600)
#endif

#define AIROC_WIFI_PACKET_POOL_COUNT                                                               \
	(AIROC_WIFI_TX_PACKET_POOL_COUNT + AIROC_WIFI_RX_PACKET_POOL_COUNT)

#define AIROC_WIFI_WAIT_SEMA_MS    (30 * 1000)
#define AIROC_WIFI_SCAN_TIMEOUT_MS (12 * 1000)

/* AIROC private functions */
static whd_result_t airoc_wifi_host_buffer_get(whd_buffer_t *buffer, whd_buffer_dir_t direction,
					       uint16_t size, uint32_t timeout_ms);
static void airoc_wifi_buffer_release(whd_buffer_t buffer, whd_buffer_dir_t direction);
static uint8_t *airoc_wifi_buffer_get_current_piece_data_pointer(whd_buffer_t buffer);
static uint16_t airoc_wifi_buffer_get_current_piece_size(whd_buffer_t buffer);
static whd_result_t airoc_wifi_buffer_set_size(whd_buffer_t buffer, unsigned short size);
static whd_result_t airoc_wifi_buffer_add_remove_at_front(whd_buffer_t *buffer,
							  int32_t add_remove_amount);
static void airoc_wifi_network_process_ethernet_data(whd_interface_t interface,
						     whd_buffer_t buffer);
int airoc_wifi_init_primary(const struct device *dev, whd_interface_t *interface,
			    whd_netif_funcs_t *netif_funcs, whd_buffer_funcs_t *buffer_if);

/* Allocate network pool */
NET_BUF_POOL_FIXED_DEFINE(airoc_pool, AIROC_WIFI_PACKET_POOL_COUNT,
				AIROC_WIFI_PACKET_POOL_SIZE, 0, NULL);

/* AIROC globals */
static uint16_t ap_event_handler_index = 0xFF;

/* Use global iface pointer to support any Ethernet driver */
/* necessary for wifi callback functions */
static struct net_if *airoc_wifi_iface;

static whd_interface_t airoc_if;
static whd_interface_t airoc_sta_if;
static whd_interface_t airoc_ap_if;

static const whd_event_num_t sta_link_events[] = {
	WLC_E_LINK,    WLC_E_DEAUTH_IND,       WLC_E_DISASSOC_IND,
	WLC_E_PSK_SUP, WLC_E_CSA_COMPLETE_IND, WLC_E_NONE};

static const whd_event_num_t ap_link_events[] = {WLC_E_DISASSOC_IND, WLC_E_DEAUTH_IND,
						 WLC_E_ASSOC_IND,    WLC_E_REASSOC_IND,
						 WLC_E_AUTHORIZED,   WLC_E_NONE};

static uint16_t sta_event_handler_index = 0xFF;
static void airoc_event_task(void);
static struct airoc_wifi_data airoc_wifi_data = {0};

/*
 * Trace ring for the association path.
 *
 * On the Arduino Opta loader this driver's LOG output never reaches the USB
 * console, and a statically linked sketch cannot see WHD events at all. Every
 * event WHD delivers to the STA link handler, every join and every leave is
 * recorded here with the raw status/reason/flags and its duration; the sketch
 * reads the ring through airoc_trace_get() (exported by the loader). Writers
 * are the WHD thread and whoever calls connect()/disconnect(); a slot is
 * claimed atomically, so records never overwrite each other mid-write, and a
 * reader that sees seq move while copying simply retries.
 */
#define AIROC_TRACE_N 64
#define AIROC_TRACE_MAGIC 0x41545231 /* 'ATR1' */

enum airoc_trace_kind {
	AIROC_TRACE_EVENT = 1,     /* a=event_type  b=(status<<16)|reason  c=flags */
	AIROC_TRACE_CONNECT_BEGIN, /* a=is_sta_connected  b=ssid_length  c=security (zephyr) */
	AIROC_TRACE_JOIN_BEGIN,    /* a=security (whd, low 16 bits)  b=ssid_length  c=0 */
	AIROC_TRACE_CONNECT_END,   /* a=-ret  b=whd join result  c=ms since CONNECT_BEGIN */
	AIROC_TRACE_DISCONNECT,    /* a=-ret  b=whd leave result  c=ms taken by leave */
	AIROC_TRACE_FLAG_CLEARED,  /* a=event_type that cleared is_sta_connected */
	AIROC_TRACE_RADIO_RESET,   /* a=-ret (0 ok)  b=whd_deinit result  c=ms taken; why in a's high byte */
	AIROC_TRACE_RESET_STEP,    /* a=step (AIROC_RESET_STEP_*)  b=result  c=ms since the reset began */
};

enum airoc_reset_step {
	AIROC_RESET_STEP_OFF = 1,  /* whd_wifi_off(): WLC_DOWN, IRQ off, thread quit, bus deinit */
	AIROC_RESET_STEP_FORCED,   /* off failed: REG_ON low, IRQ off, OOB off, thread quit, proto detach, state OFF */
	AIROC_RESET_STEP_DEINIT,   /* whd_bus_sdio_detach() + whd_deinit() */
	AIROC_RESET_STEP_INIT,     /* airoc_wifi_init_primary(): REG_ON cycle, SDIO, whd_init, attach, wifi_on */
	AIROC_RESET_STEP_HANDLER,  /* STA link event handler registered again */
};

/* why a radio reset ran (AIROC_TRACE_RADIO_RESET, a >> 8) */
enum airoc_reset_why {
	AIROC_RESET_SUSPECT = 1, /* connect() after a leave or an AP-side deauth/disassoc */
	AIROC_RESET_JOIN_DEAD,   /* join failed inside the bus: RTOS timeout or no buffers */
	AIROC_RESET_REQUEST,     /* airoc_wifi_radio_reset() called by the application */
};

struct airoc_trace_rec {
	uint32_t ms; /* k_uptime_get_32() when written */
	uint16_t kind;
	uint16_t a;
	uint32_t b;
	uint32_t c;
};

struct airoc_trace {
	uint32_t magic;
	atomic_t seq; /* records written so far; rec[(seq - 1) % N] is the newest */
	struct airoc_trace_rec rec[AIROC_TRACE_N];
};

static struct airoc_trace airoc_trace_ring = {.magic = AIROC_TRACE_MAGIC};

static void airoc_trace_push(uint16_t kind, uint16_t a, uint32_t b, uint32_t c)
{
	uint32_t slot = (uint32_t)atomic_inc(&airoc_trace_ring.seq) % AIROC_TRACE_N;
	struct airoc_trace_rec *r = &airoc_trace_ring.rec[slot];

	r->ms = k_uptime_get_32();
	r->kind = kind;
	r->a = a;
	r->b = b;
	r->c = c;
}

const struct airoc_trace *airoc_trace_get(void)
{
	return &airoc_trace_ring;
}

/* radio reset state (see airoc_radio_reset_locked below): the event task sets
 * the flag on an AP-side deauth/disassoc, disconnect() on every leave,
 * connect() consumes it
 */
static bool airoc_radio_suspect;
static uint32_t airoc_radio_resets;

/* The radio reset frees the WHD interface and clears airoc_if while the network
 * stack's TX thread may be on its way into whd_network_send_ethernet_data()
 * with it (measured 2026-11-30: UsageFault in that call, r0 = NULL, 70 ms into
 * a reset). The reset holds this for its whole length; a send that cannot have
 * it at once is a send into a radio that is being rebuilt, and is dropped.
 */
static K_MUTEX_DEFINE(airoc_tx_lock);
uint32_t airoc_tx_dropped_in_reset; /* not static: read by address in diagnostic builds */

#if defined(SPI_DATA_IRQ_SHARED)
PINCTRL_DT_INST_DEFINE(0);
#endif

static struct airoc_wifi_config airoc_wifi_config = {
#if defined(CONFIG_AIROC_WIFI_BUS_SDIO)
	.bus_dev.bus_sdio = DEVICE_DT_GET(DT_INST_PARENT(0)),
#elif defined(CONFIG_AIROC_WIFI_BUS_SPI)
	.bus_dev.bus_spi = SPI_DT_SPEC_GET(DT_DRV_INST(0), AIROC_WIFI_SPI_OPERATION),
	.bus_select_gpio = GPIO_DT_SPEC_GET_OR(DT_DRV_INST(0), bus_select_gpios, {0}),
#if defined(SPI_DATA_IRQ_SHARED)
	.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(0),
#endif
#endif
	.wifi_reg_on_gpio = GPIO_DT_SPEC_GET_OR(DT_DRV_INST(0), wifi_reg_on_gpios, {0}),
	.wifi_host_wake_gpio = GPIO_DT_SPEC_GET_OR(DT_DRV_INST(0), wifi_host_wake_gpios, {0}),
	.wifi_dev_wake_gpio = GPIO_DT_SPEC_GET_OR(DT_DRV_INST(0), wifi_dev_wake_gpios, {0}),
};

static whd_buffer_funcs_t airoc_wifi_buffer_if_default = {
	.whd_host_buffer_get = airoc_wifi_host_buffer_get,
	.whd_buffer_release = airoc_wifi_buffer_release,
	.whd_buffer_get_current_piece_data_pointer =
		airoc_wifi_buffer_get_current_piece_data_pointer,
	.whd_buffer_get_current_piece_size = airoc_wifi_buffer_get_current_piece_size,
	.whd_buffer_set_size = airoc_wifi_buffer_set_size,
	.whd_buffer_add_remove_at_front = airoc_wifi_buffer_add_remove_at_front,
};

static whd_netif_funcs_t airoc_wifi_netif_if_default = {
	.whd_network_process_ethernet_data = airoc_wifi_network_process_ethernet_data,
};

K_MSGQ_DEFINE(airoc_wifi_msgq, sizeof(whd_event_header_t), 10, 4);
K_THREAD_STACK_DEFINE(airoc_wifi_event_stack, CONFIG_AIROC_WIFI_EVENT_TASK_STACK_SIZE);
static struct k_thread airoc_wifi_event_thread;

struct airoc_wifi_event_t {
	uint8_t is_ap_event;
	uint32_t event_type;
};

/*
 * AIROC Wi-Fi helper functions
 */
whd_interface_t airoc_wifi_get_whd_interface(void)
{
	return airoc_if;
}

static void airoc_wifi_scan_cb_search(whd_scan_result_t **result_ptr, void *user_data,
				      whd_scan_status_t status)
{
	if (status == WHD_SCAN_ABORTED) {
		k_sem_give(&airoc_wifi_data.sema_scan);
		return;
	}

	if (status == WHD_SCAN_COMPLETED_SUCCESSFULLY) {
		k_sem_give(&airoc_wifi_data.sema_scan);
	} else if ((status == WHD_SCAN_INCOMPLETE) && (user_data != NULL) &&
		   ((**result_ptr).SSID.length == ((whd_scan_result_t *)user_data)->SSID.length)) {
		if (strncmp(((whd_scan_result_t *)user_data)->SSID.value, (**result_ptr).SSID.value,
			    (**result_ptr).SSID.length) == 0) {
			memcpy(user_data, *result_ptr, sizeof(whd_scan_result_t));
		}
	}
}

static int convert_whd_security_to_zephyr(whd_security_t security)
{
	int zephyr_security = WIFI_SECURITY_TYPE_UNKNOWN;

	switch (security) {
	case WHD_SECURITY_OPEN:
		zephyr_security = WIFI_SECURITY_TYPE_NONE;
		break;

	case WHD_SECURITY_WEP_PSK:
	case WHD_SECURITY_WEP_SHARED:
		zephyr_security = WIFI_SECURITY_TYPE_WEP;
		break;

	case WHD_SECURITY_WPA2_WPA_MIXED_PSK:
	case WHD_SECURITY_WPA2_WPA_AES_PSK:
	case WHD_SECURITY_WPA3_WPA2_PSK:
		zephyr_security = WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL;
		break;

	case WHD_SECURITY_WPA2_AES_PSK:
		zephyr_security = WIFI_SECURITY_TYPE_PSK;
		break;

	case WHD_SECURITY_WPA2_AES_PSK_SHA256:
		zephyr_security = WIFI_SECURITY_TYPE_PSK_SHA256;
		break;

	case WHD_SECURITY_WPA3_SAE:
		zephyr_security = WIFI_SECURITY_TYPE_SAE;
		break;

	case WHD_SECURITY_WPA_TKIP_PSK:
	case WHD_SECURITY_WPA_MIXED_PSK:
	case WHD_SECURITY_WPA_AES_PSK:
		zephyr_security = WIFI_SECURITY_TYPE_WPA_PSK;
		break;

	default:
		if ((security & ENTERPRISE_ENABLED) != 0) {
			zephyr_security = WIFI_SECURITY_TYPE_EAP;
		}
		break;
	}
	return zephyr_security;
}

static whd_security_t convert_zephyr_security_to_whd(int security)
{
	whd_security_t whd_security = WIFI_SECURITY_TYPE_UNKNOWN;

	switch (security) {
	case WIFI_SECURITY_TYPE_NONE:
		whd_security = WHD_SECURITY_OPEN;
		break;

	case WIFI_SECURITY_TYPE_WEP:
		whd_security = WHD_SECURITY_WEP_PSK;
		break;

	case WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL:
		whd_security = WHD_SECURITY_WPA3_WPA2_PSK;
		break;

	case WIFI_SECURITY_TYPE_PSK:
		whd_security = WHD_SECURITY_WPA2_AES_PSK;
		break;

	case WIFI_SECURITY_TYPE_PSK_SHA256:
		whd_security = WIFI_SECURITY_TYPE_PSK_SHA256;
		break;

	case WIFI_SECURITY_TYPE_SAE:
		whd_security = WHD_SECURITY_WPA3_SAE;
		break;

	case WIFI_SECURITY_TYPE_WPA_PSK:
		whd_security = WHD_SECURITY_WPA_AES_PSK;
		break;

	default:
		break;
	}
	return whd_security;
}

static uint8_t convert_whd_band_to_zephyr(whd_802_11_band_t band)
{
	uint8_t zephyr_band = WIFI_FREQ_BAND_UNKNOWN;

	switch (band) {
	case WHD_802_11_BAND_2_4GHZ:
		zephyr_band = WIFI_FREQ_BAND_2_4_GHZ;
		break;

	case WHD_802_11_BAND_5GHZ:
		zephyr_band = WIFI_FREQ_BAND_5_GHZ;
		break;

	case WHD_802_11_BAND_6GHZ:
		zephyr_band = WIFI_FREQ_BAND_6_GHZ;
		break;
	}
	return zephyr_band;
}

static void parse_scan_result(whd_scan_result_t *p_whd_result, struct wifi_scan_result *p_zy_result)
{
	if (p_whd_result->SSID.length != 0) {
		p_zy_result->ssid_length = p_whd_result->SSID.length;
		strncpy(p_zy_result->ssid, p_whd_result->SSID.value, p_whd_result->SSID.length);
		p_zy_result->channel = p_whd_result->channel;
		p_zy_result->band = convert_whd_band_to_zephyr(p_whd_result->band);
		p_zy_result->security = convert_whd_security_to_zephyr(p_whd_result->security);
		p_zy_result->rssi = (int8_t)p_whd_result->signal_strength;
		p_zy_result->mac_length = 6;
		memcpy(p_zy_result->mac, &p_whd_result->BSSID, 6);
	}
}

static void scan_callback(whd_scan_result_t **result_ptr, void *user_data, whd_scan_status_t status)
{
	struct airoc_wifi_data *data = user_data;
	whd_scan_result_t whd_scan_result;
	struct wifi_scan_result zephyr_scan_result = {0};

	if (status == WHD_SCAN_COMPLETED_SUCCESSFULLY || status == WHD_SCAN_ABORTED) {
		data->scan_rslt_cb(data->iface, 0, NULL);
		data->scan_rslt_cb = NULL;
		/* NOTE: It is complete of scan packet, do not need to clean result_ptr,
		 * WHD will release result_ptr buffer
		 */
		return;
	}

	/* We received scan data so process it */
	if ((result_ptr != NULL) && (*result_ptr != NULL)) {
		memcpy(&whd_scan_result, *result_ptr, sizeof(whd_scan_result_t));
		parse_scan_result(&whd_scan_result, &zephyr_scan_result);
		data->scan_rslt_cb(data->iface, 0, &zephyr_scan_result);
	}
	memset(*result_ptr, 0, sizeof(whd_scan_result_t));
}

/*
 * Implement WHD network buffers functions
 */
static whd_result_t airoc_wifi_host_buffer_get(whd_buffer_t *buffer, whd_buffer_dir_t direction,
					       uint16_t size, uint32_t timeout_ms)
{
	ARG_UNUSED(direction);
	ARG_UNUSED(timeout_ms);
	struct net_buf *buf;

	buf = net_buf_alloc_len(&airoc_pool, size, K_NO_WAIT);
	if ((buf == NULL) || (buf->size < size)) {
		return WHD_BUFFER_ALLOC_FAIL;
	}
	*buffer = buf;

	/* Set buffer size */
	(void) airoc_wifi_buffer_set_size(*buffer, size);

	return WHD_SUCCESS;
}

static void airoc_wifi_buffer_release(whd_buffer_t buffer, whd_buffer_dir_t direction)
{
	CY_UNUSED_PARAMETER(direction);
	(void)net_buf_destroy((struct net_buf *)buffer);
}

static uint8_t *airoc_wifi_buffer_get_current_piece_data_pointer(whd_buffer_t buffer)
{
	CY_ASSERT(buffer != NULL);
	struct net_buf *buf = (struct net_buf *)buffer;

	return (uint8_t *)buf->data;
}

static uint16_t airoc_wifi_buffer_get_current_piece_size(whd_buffer_t buffer)
{
	CY_ASSERT(buffer != NULL);
	struct net_buf *buf = (struct net_buf *)buffer;

	return (uint16_t)buf->size;
}

static whd_result_t airoc_wifi_buffer_set_size(whd_buffer_t buffer, unsigned short size)
{
	CY_ASSERT(buffer != NULL);
	struct net_buf *buf = (struct net_buf *)buffer;

	buf->size = size;
	return CY_RSLT_SUCCESS;
}

static whd_result_t airoc_wifi_buffer_add_remove_at_front(whd_buffer_t *buffer,
							  int32_t add_remove_amount)
{
	CY_ASSERT(buffer != NULL);
	struct net_buf **buf = (struct net_buf **)buffer;

	if (add_remove_amount > 0) {
		(*buf)->len = (*buf)->size;
		(*buf)->data = net_buf_pull(*buf, add_remove_amount);
	} else {
		(*buf)->data = net_buf_push(*buf, -add_remove_amount);
		(*buf)->len = (*buf)->size;
	}
	return WHD_SUCCESS;
}

static int airoc_mgmt_send(const struct device *dev, struct net_pkt *pkt)
{
	struct airoc_wifi_data *data = dev->data;
	cy_rslt_t ret;
	size_t pkt_len = net_pkt_get_len(pkt);
	struct net_buf *buf = NULL;

	/* not while the radio is being reset, and not into an interface that is gone */
	if (k_mutex_lock(&airoc_tx_lock, K_NO_WAIT) != 0) {
		airoc_tx_dropped_in_reset++;
		return -EIO;
	}
	if (airoc_if == NULL) {
		airoc_tx_dropped_in_reset++;
		k_mutex_unlock(&airoc_tx_lock);
		return -EIO;
	}

	/* Read the packet payload */
	if (net_pkt_read(pkt, data->frame_buf, pkt_len) < 0) {
		LOG_ERR("net_pkt_read failed");
		k_mutex_unlock(&airoc_tx_lock);
		return -EIO;
	}

	/* Allocate Network Buffer from pool with Packet Length + Data Header */
	ret = airoc_wifi_host_buffer_get((whd_buffer_t *) &buf, WHD_NETWORK_TX,
					 pkt_len + sizeof(data_header_t), 0);
	if ((ret != WHD_SUCCESS) || (buf == NULL)) {
		k_mutex_unlock(&airoc_tx_lock);
		return -EIO;
	}

	/* Reserve the buffer Headroom for WHD Data header */
	net_buf_reserve(buf, sizeof(data_header_t));

	/* Copy the buffer to network Buffer pointer */
	(void)memcpy(buf->data, data->frame_buf, pkt_len);

	/* Call WHD API to send out the Packet */
	ret = whd_network_send_ethernet_data(airoc_if, (void *)buf);
	if (ret != CY_RSLT_SUCCESS) {
		LOG_ERR("whd_network_send_ethernet_data failed");
		/* WHD does not consume the buffer on a synchronous failure, so
		 * release it here to avoid leaking it from the TX pool.
		 */
		airoc_wifi_buffer_release((whd_buffer_t)buf, WHD_NETWORK_TX);
#if defined(CONFIG_NET_STATISTICS_WIFI)
		data->stats.errors.tx++;
#endif
		k_mutex_unlock(&airoc_tx_lock);
		return -EIO;
	}

#if defined(CONFIG_NET_STATISTICS_WIFI)
	data->stats.bytes.sent += pkt_len;
	data->stats.pkts.tx++;
#endif

	k_mutex_unlock(&airoc_tx_lock);
	return 0;
}

static void airoc_wifi_network_process_ethernet_data(whd_interface_t interface, whd_buffer_t buffer)
{
	struct net_pkt *pkt;
	uint8_t *data = whd_buffer_get_current_piece_data_pointer(interface->whd_driver, buffer);
	uint32_t len = whd_buffer_get_current_piece_size(interface->whd_driver, buffer);
	bool net_pkt_unref_flag = false;

	if ((airoc_wifi_iface != NULL) && net_if_flag_is_set(airoc_wifi_iface, NET_IF_UP)) {

		pkt = net_pkt_rx_alloc_with_buffer(airoc_wifi_iface, len,
						   NET_AF_UNSPEC, 0, K_NO_WAIT);

		if (pkt != NULL) {
			if (net_pkt_write(pkt, data, len) < 0) {
				LOG_ERR("Failed to write pkt");
				net_pkt_unref_flag = true;
			}

			if ((net_pkt_unref_flag) || (net_recv_data(airoc_wifi_iface, pkt) < 0)) {
				LOG_ERR("Failed to push received data");
				net_pkt_unref_flag = true;
			}
		} else {
			LOG_ERR("Failed to get net buffer");
		}
	}

	/* Release a packet buffer */
	airoc_wifi_buffer_release(buffer, WHD_NETWORK_RX);

#if defined(CONFIG_NET_STATISTICS_WIFI)
	airoc_wifi_data.stats.bytes.received += len;
	airoc_wifi_data.stats.pkts.rx++;
#endif

	if (net_pkt_unref_flag) {
		net_pkt_unref(pkt);
#if defined(CONFIG_NET_STATISTICS_WIFI)
		airoc_wifi_data.stats.errors.rx++;
#endif
	}
}

static enum ethernet_hw_caps airoc_get_capabilities(const struct device *dev)
{
	ARG_UNUSED(dev);

	return ETHERNET_HW_FILTERING;
}

static int airoc_set_config(const struct device *dev,
			    enum ethernet_config_type type,
			    const struct ethernet_config *config)
{
	ARG_UNUSED(dev);
	whd_mac_t whd_mac_addr;

	switch (type) {
	case ETHERNET_CONFIG_TYPE_FILTER:
		for (int i = 0; i < WHD_ETHER_ADDR_LEN; i++) {
			whd_mac_addr.octet[i] = config->filter.mac_address.addr[i];
		}
		if (config->filter.set) {
			whd_wifi_register_multicast_address(airoc_if, &whd_mac_addr);
		} else {
			whd_wifi_unregister_multicast_address(airoc_if, &whd_mac_addr);
		}
		return 0;
	default:
		break;
	}
	return -ENOTSUP;
}

static void *link_events_handler(whd_interface_t ifp, const whd_event_header_t *event_header,
				 const uint8_t *event_data, void *handler_user_data)
{
	ARG_UNUSED(ifp);
	ARG_UNUSED(event_data);
	ARG_UNUSED(handler_user_data);

	airoc_trace_push(AIROC_TRACE_EVENT, (uint16_t)event_header->event_type,
			 (event_header->status << 16) | (event_header->reason & 0xFFFF),
			 event_header->flags);
	k_msgq_put(&airoc_wifi_msgq, event_header, K_FOREVER);
	return NULL;
}

static void airoc_event_task(void)
{
	whd_event_header_t event_header;

	while (1) {
		k_msgq_get(&airoc_wifi_msgq, &event_header, K_FOREVER);

		switch ((whd_event_num_t)event_header.event_type) {
		case WLC_E_LINK:
			break;

		case WLC_E_DEAUTH_IND:
		case WLC_E_DISASSOC_IND:
			net_if_dormant_on(airoc_wifi_iface);
			/* The AP dropped this station. Forget the association here,
			 * or every later airoc_mgmt_connect() is refused with
			 * -EALREADY and the interface stays dormant until a reset.
			 * Upstream clears the flag on these events since the
			 * wpa_supplicant rework (1daa8ca447).
			 */
			if (airoc_wifi_data.is_sta_connected) {
				airoc_trace_push(AIROC_TRACE_FLAG_CLEARED,
						 (uint16_t)event_header.event_type, 0, 0);
			}
			airoc_wifi_data.is_sta_connected = false;
			airoc_radio_suspect = true;
			break;

		default:
			break;
		}
	}
}

static void airoc_mgmt_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct airoc_wifi_data *data = dev->data;
	struct ethernet_context *eth_ctx = net_if_l2_data(iface);

	eth_ctx->eth_if_type = L2_ETH_IF_TYPE_WIFI;
	data->iface = iface;
	airoc_wifi_iface = iface;

	/* Read WLAN MAC Address */
	if (whd_wifi_get_mac_address(airoc_sta_if, &airoc_sta_if->mac_addr) != WHD_SUCCESS) {
		LOG_ERR("Failed to get mac address");
	} else {
		(void)memcpy(&data->mac_addr, &airoc_sta_if->mac_addr,
			     sizeof(airoc_sta_if->mac_addr));
	}

	/* Assign link local address. */
	if (net_if_set_link_addr(iface, data->mac_addr, 6, NET_LINK_ETHERNET)) {
		LOG_ERR("Failed to set link addr");
	}

	/* Initialize Ethernet L2 stack */
	ethernet_init(iface);

	/* Not currently connected to a network */
	net_if_dormant_on(iface);

	/* L1 network layer (physical layer) is up */
	net_if_carrier_on(data->iface);
}

static int airoc_mgmt_scan(const struct device *dev, struct wifi_scan_params *params,
			   scan_result_cb_t cb)
{
	struct airoc_wifi_data *data = dev->data;
	enum wifi_scan_type scan_type = WIFI_SCAN_TYPE_ACTIVE;

	if (params != NULL) {
		scan_type = params->scan_type;
	}

	if (data->scan_rslt_cb != NULL) {
		LOG_INF("Scan callback in progress");
		return -EINPROGRESS;
	}

	if (k_sem_take(&data->sema_common, K_MSEC(AIROC_WIFI_WAIT_SEMA_MS)) != 0) {
		return -EAGAIN;
	}

	data->scan_rslt_cb = cb;

	/* Connect to the network */
	if (whd_wifi_scan(airoc_sta_if, scan_type, WHD_BSS_TYPE_ANY, &(data->ssid), NULL, NULL,
			  NULL, scan_callback, &(data->scan_result), data) != WHD_SUCCESS) {
		LOG_ERR("Failed to start scan");
		k_sem_give(&data->sema_common);
		return -EAGAIN;
	}

	k_sem_give(&data->sema_common);
	return 0;
}

static bool is_invalid_security(int security, uint8_t psk_length)
{
	return ((security == WIFI_SECURITY_TYPE_NONE) && (psk_length > 0));
}

/*
 * Runtime WLAN re-init ("radio reset").
 *
 * Measured on Arduino Opta (CYW4343W, WHD 3.3.3, 2026-09-18) with the trace
 * ring above: the first join after a whd_wifi_leave() completes at L2 (LINK up,
 * PSK_SUP keyed) but from then on the host cannot talk to the chip -- no DHCP,
 * ioctls stall, the next leave gets no event, later joins time out and finally
 * WHD_BUFFER_ALLOC_FAIL for ever. Power save off changes nothing. A cold init
 * works every time, so that is what this does: whd_deinit(), then the same
 * airoc_wifi_init_primary() the boot path runs (REG_ON off/on, SDIO, WHD,
 * firmware download), then the STA event handler again. About two seconds.
 *
 * It runs (a) before the next connect() once the association was torn down by
 * whd_wifi_leave() or by an AP-side DEAUTH/DISASSOC ("suspect"), (b) right
 * after a join that failed inside the bus (RTOS timeout, no buffers), and (c)
 * on request through airoc_wifi_radio_reset() -- for the case the driver
 * cannot see, an association that reports joined while nothing passes.
 */
static bool airoc_result_is_bus_dead(uint32_t r)
{
	return r == WHD_BUFFER_ALLOC_FAIL || r == WHD_TIMEOUT || r == WHD_SEMAPHORE_ERROR ||
	       CY_RSLT_GET_MODULE(r) == CY_RSLT_MODULE_ABSTRACTION_OS;
}

/*
 * Shut the WLAN down the way Infineon's reference (cybsp_wifi_deinit) does:
 * whd_wifi_off(), whd_bus_sdio_detach(), whd_deinit(). whd_deinit() refuses to
 * run (WHD_WLAN_NOTDOWN) unless the state is WLAN_OFF and the bus is detached.
 *
 * whd_wifi_off() begins with a WLC_DOWN ioctl and gives up when the chip does
 * not answer -- the very state this reset is for. Then: REG_ON low so anything
 * still waiting on the bus fails at once, and by hand the steps whd_wifi_off()
 * did not reach: SDIO IRQ off, OOB callback off (it points into the driver's
 * data struct and would be registered twice otherwise), WHD thread quit (only
 * if whd_wifi_off() did not already quit it), protocol detach, state OFF.
 * Returns whd_deinit()'s result.
 */
static whd_result_t airoc_wlan_teardown(const struct device *dev, uint32_t t0)
{
	struct airoc_wifi_data *data = dev->data;
	whd_driver_t drv = data->whd_drv;
	whd_result_t r_off, r_deinit;

	if (drv == NULL) {
		return WHD_SUCCESS;
	}

	r_off = (airoc_sta_if != NULL) ? whd_wifi_off(airoc_sta_if) : WHD_BADARG;
	airoc_trace_push(AIROC_TRACE_RESET_STEP, AIROC_RESET_STEP_OFF, r_off,
			 k_uptime_get_32() - t0);

	if (r_off != WHD_SUCCESS) {
#if DT_INST_NODE_HAS_PROP(0, wifi_reg_on_gpios)
		const struct airoc_wifi_config *config = dev->config;

		(void)gpio_pin_set_dt(&config->wifi_reg_on_gpio, 0);
		k_msleep(WLAN_CBUCK_DISCHARGE_MS);
#endif
		if (drv->bus_priv != NULL) {
			(void)whd_bus_sdio_irq_enable(drv, WHD_FALSE);
			(void)whd_bus_sdio_unregister_oob_intr(drv);
		}
		if (drv->thread_info.thread_quit_flag != WHD_TRUE) {
			whd_thread_quit(drv);
		}
		(void)whd_proto_detach(drv);
		drv->internal_info.whd_wlan_status.state = WLAN_OFF;
		airoc_trace_push(AIROC_TRACE_RESET_STEP, AIROC_RESET_STEP_FORCED, 0,
				 k_uptime_get_32() - t0);
	}

	whd_bus_sdio_detach(drv);
	r_deinit = (drv->iflist[0] != NULL) ? whd_deinit(drv->iflist[0]) : WHD_BADARG;
	airoc_trace_push(AIROC_TRACE_RESET_STEP, AIROC_RESET_STEP_DEINIT, r_deinit,
			 k_uptime_get_32() - t0);
	return r_deinit;
}

/* caller holds data->sema_common */
static int airoc_radio_reset_locked(const struct device *dev, enum airoc_reset_why why)
{
	struct airoc_wifi_data *data = dev->data;
	uint32_t t0 = k_uptime_get_32();
	whd_result_t r_deinit;
	int ret;

	/* the stack stops handing packets to an interface that is dormant; the lock
	 * waits out a send already inside WHD and keeps the next ones out
	 */
	if (data->iface != NULL) {
		net_if_dormant_on(data->iface);
	}
	k_mutex_lock(&airoc_tx_lock, K_FOREVER);

	r_deinit = airoc_wlan_teardown(dev, t0);
	airoc_sta_if = NULL;
	airoc_if = NULL;
	data->whd_drv = NULL;
	data->is_sta_connected = false;
	sta_event_handler_index = 0xFF;
	ap_event_handler_index = 0xFF;
	airoc_radio_suspect = false;

	ret = airoc_wifi_init_primary(dev, &airoc_sta_if, &airoc_wifi_netif_if_default,
				      &airoc_wifi_buffer_if_default);
	airoc_trace_push(AIROC_TRACE_RESET_STEP, AIROC_RESET_STEP_INIT, (uint32_t)(-ret),
			 k_uptime_get_32() - t0);
	if (ret == 0) {
		whd_result_t r_ev;

		airoc_if = airoc_sta_if;
		r_ev = whd_management_set_event_handler(airoc_sta_if, sta_link_events,
							link_events_handler, NULL,
							&sta_event_handler_index);
		airoc_trace_push(AIROC_TRACE_RESET_STEP, AIROC_RESET_STEP_HANDLER, r_ev,
				 k_uptime_get_32() - t0);
		if (r_ev != WHD_SUCCESS) {
			LOG_ERR("radio reset: event handler registration failed");
			ret = -EIO;
		}
	} else {
		LOG_ERR("radio reset: airoc_wifi_init_primary failed %d", ret);
	}
	if (data->iface != NULL) {
		net_if_dormant_on(data->iface);
	}
	airoc_radio_resets++;
	airoc_trace_push(AIROC_TRACE_RADIO_RESET, (uint16_t)(((uint16_t)why << 8) | ((-ret) & 0xFF)),
			 r_deinit, k_uptime_get_32() - t0);
	k_mutex_unlock(&airoc_tx_lock);
	return ret;
}

int airoc_wifi_radio_reset(const struct device *dev)
{
	struct airoc_wifi_data *data = dev->data;
	int ret;

	if (k_sem_take(&data->sema_common, K_MSEC(AIROC_WIFI_WAIT_SEMA_MS)) != 0) {
		return -EAGAIN;
	}
	ret = airoc_radio_reset_locked(dev, AIROC_RESET_REQUEST);
	k_sem_give(&data->sema_common);
	return ret;
}

uint32_t airoc_wifi_radio_resets(void)
{
	return airoc_radio_resets;
}

static int airoc_mgmt_connect(const struct device *dev, struct wifi_connect_req_params *params)
{
	struct airoc_wifi_data *data = (struct airoc_wifi_data *)dev->data;
	int ret = 0;
	whd_scan_result_t scan_result;
	whd_scan_result_t usr_result = {0};
	/* Try to scan ssid to define security */
	whd_scan_result_t tmp_result = {0};
	uint32_t join_res = WHD_SUCCESS;
	uint32_t t0;

	if (k_sem_take(&data->sema_common, K_MSEC(AIROC_WIFI_WAIT_SEMA_MS)) != 0) {
		return -EAGAIN;
	}

	t0 = k_uptime_get_32();
	airoc_trace_push(AIROC_TRACE_CONNECT_BEGIN, data->is_sta_connected, params->ssid_length,
			 params->security);

	if (data->is_sta_connected) {
		LOG_ERR("Already connected");
		ret = -EALREADY;
		goto error;
	}

	if (data->is_ap_up) {
		LOG_ERR("Network interface is busy AP. Please first disable AP.");
		ret = -EBUSY;
		goto error;
	}

	if (airoc_radio_suspect || airoc_sta_if == NULL) {
		if (airoc_radio_reset_locked(dev, AIROC_RESET_SUSPECT) != 0) {
			ret = -EIO;
			goto error;
		}
	}

	usr_result.SSID.length = params->ssid_length;
	memcpy(usr_result.SSID.value, params->ssid, params->ssid_length);
	usr_result.security = convert_zephyr_security_to_whd(params->security);

	if (is_invalid_security(params->security, params->psk_length)) {

		if (whd_wifi_scan(airoc_sta_if, WHD_SCAN_TYPE_ACTIVE, WHD_BSS_TYPE_ANY, NULL, NULL,
				  NULL, NULL, airoc_wifi_scan_cb_search, &scan_result,
				  &(tmp_result)) != WHD_SUCCESS) {
			LOG_ERR("Failed start scan");
			ret = -EAGAIN;
			goto error;
		}

		if (k_sem_take(&airoc_wifi_data.sema_scan, K_MSEC(AIROC_WIFI_SCAN_TIMEOUT_MS)) !=
		    0) {
			whd_wifi_stop_scan(airoc_sta_if);
			ret = -EAGAIN;
			goto error;
		}
	} else {
		/* Fallback to user input */
		if (tmp_result.security == WHD_SECURITY_UNKNOWN) {
			usr_result.security = tmp_result.security;
		}
	}

	if (usr_result.security == WHD_SECURITY_UNKNOWN) {
		ret = -EAGAIN;
		LOG_ERR("Could not scan device");
		goto error;
	}

	/* Connect to the network */
	airoc_trace_push(AIROC_TRACE_JOIN_BEGIN, (uint16_t)usr_result.security,
			 usr_result.SSID.length, 0);
	join_res = whd_wifi_join(airoc_sta_if, &usr_result.SSID, usr_result.security, params->psk,
				 params->psk_length);
	if (join_res != WHD_SUCCESS) {
		LOG_ERR("Failed to connect with network");
		if (airoc_result_is_bus_dead(join_res)) {
			/* the chip stopped answering: bring it back now, so the
			 * caller's next attempt starts from a working bus
			 */
			(void)airoc_radio_reset_locked(dev, AIROC_RESET_JOIN_DEAD);
		}

		ret = -EAGAIN;
		goto error;
	}

error:
	if (ret < 0) {
		net_if_dormant_on(data->iface);
	} else {
		net_if_dormant_off(data->iface);
		data->is_sta_connected = true;
#if defined(CONFIG_NET_DHCPV4)
		net_dhcpv4_restart(data->iface);
#endif /* defined(CONFIG_NET_DHCPV4) */
	}

	airoc_trace_push(AIROC_TRACE_CONNECT_END, (uint16_t)(-ret), join_res,
			 k_uptime_get_32() - t0);
	wifi_mgmt_raise_connect_result_event(data->iface, ret);
	k_sem_give(&data->sema_common);
	return ret;
}

static int airoc_mgmt_disconnect(const struct device *dev)
{
	int ret = 0;
	struct airoc_wifi_data *data = (struct airoc_wifi_data *)dev->data;

	if (k_sem_take(&data->sema_common, K_MSEC(AIROC_WIFI_WAIT_SEMA_MS)) != 0) {
		return -EAGAIN;
	}

	uint32_t t0 = k_uptime_get_32();
	uint32_t leave_res = whd_wifi_leave(airoc_sta_if);

	if (leave_res != WHD_SUCCESS) {
		ret = -EAGAIN;
	} else {
		data->is_sta_connected = false;
		net_if_dormant_on(data->iface);
	}
	/* whatever the leave reported, the next join must not run on this
	 * association's leftovers (see airoc_radio_reset_locked)
	 */
	airoc_radio_suspect = true;

	airoc_trace_push(AIROC_TRACE_DISCONNECT, (uint16_t)(-ret), leave_res,
			 k_uptime_get_32() - t0);
	wifi_mgmt_raise_disconnect_result_event(data->iface, ret);
	k_sem_give(&data->sema_common);

	return ret;
}

static void *airoc_wifi_ap_link_events_handler(whd_interface_t ifp,
					       const whd_event_header_t *event_header,
					       const uint8_t *event_data, void *handler_user_data)
{
	struct airoc_wifi_event_t airoc_event = {
		.is_ap_event = 1,
		.event_type = event_header->event_type
	};

	k_msgq_put(&airoc_wifi_msgq, &airoc_event, K_FOREVER);

	return NULL;
}

static int airoc_mgmt_ap_enable(const struct device *dev, struct wifi_connect_req_params *params)
{
	struct airoc_wifi_data *data = dev->data;
	whd_security_t security;
	whd_ssid_t ssid;
	uint16_t chanspec;
	int ret = 0;

	if (k_sem_take(&data->sema_common, K_MSEC(AIROC_WIFI_WAIT_SEMA_MS)) != 0) {
		return -EAGAIN;
	}

	if (data->is_sta_connected) {
		LOG_ERR("Network interface is busy in STA mode. Please first disconnect STA.");
		ret = -EBUSY;
		goto error;
	}

	if (data->is_ap_up) {
		LOG_ERR("Already AP is on - first disable");
		ret = -EAGAIN;
		goto error;
	}

	if (!data->second_interface_init) {
		if (whd_add_secondary_interface(data->whd_drv, NULL, &airoc_ap_if) !=
		    CY_RSLT_SUCCESS) {
			LOG_ERR("Error Unable to bring up the whd secondary interface");
			ret = -EAGAIN;
			goto error;
		}
		data->second_interface_init = true;
	}

	ssid.length = params->ssid_length;
	memcpy(ssid.value, params->ssid, ssid.length);

	/* make sure to set valid channels for 2G and 5G:
	 * - 2G channels from 1 to 11,
	 * - 5G channels from 36 to 165
	 */
	if ((params->channel > 0) && (params->channel < 12)) {
		chanspec = params->channel | GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BAND_2G);
	} else if ((params->channel > 35) && (params->channel < 166)) {
		chanspec = params->channel | GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BAND_5G);
	} else {
		chanspec = 1 | GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BAND_2G);
		LOG_WRN("Discard of setting unsupported channel: %u (will set 1)",
			params->channel);
	}

	switch (params->bandwidth) {
	case WIFI_FREQ_BANDWIDTH_20MHZ:
		chanspec |= GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BW_20);
		break;
	case WIFI_FREQ_BANDWIDTH_40MHZ:
		chanspec |= GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BW_40);
		break;
	case WIFI_FREQ_BANDWIDTH_80MHZ:
		chanspec |= GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BW_80);
		break;
	default:
		chanspec |= GET_C_VAR(airoc_ap_if->whd_driver, CHANSPEC_BW_20);
		LOG_WRN("Discard of setting unsupported bandwidth: %u (will set 20MHz)",
			params->bandwidth);
		break;
	}

	switch (params->security) {
	case WIFI_SECURITY_TYPE_NONE:
		security = WHD_SECURITY_OPEN;
		break;
	case WIFI_SECURITY_TYPE_PSK:
		security = WHD_SECURITY_WPA2_AES_PSK;
		break;
	case WIFI_SECURITY_TYPE_SAE:
		security = WHD_SECURITY_WPA3_SAE;
		break;
	default:
		goto error;
	}

	if (whd_wifi_init_ap(airoc_ap_if, &ssid, security, (const uint8_t *)params->psk,
			     params->psk_length, chanspec) != 0) {
		LOG_ERR("Failed to init whd ap interface");
		ret = -EAGAIN;
		goto error;
	}

	if (whd_wifi_start_ap(airoc_ap_if) != 0) {
		LOG_ERR("Failed to start whd ap interface");
		ret = -EAGAIN;
		goto error;
	}

	/* set event handler */
	if (whd_management_set_event_handler(airoc_ap_if, ap_link_events,
					     airoc_wifi_ap_link_events_handler, NULL,
					     &ap_event_handler_index) != 0) {
		whd_wifi_stop_ap(airoc_ap_if);
		ret = -EAGAIN;
		goto error;
	}

	data->is_ap_up = true;
	airoc_if = airoc_ap_if;
	net_if_dormant_off(data->iface);
error:

	k_sem_give(&data->sema_common);
	return ret;
}

#if defined(CONFIG_NET_STATISTICS_WIFI)
static int airoc_mgmt_wifi_stats(const struct device *dev, struct net_stats_wifi *stats)
{
	struct airoc_wifi_data *data = dev->data;

	stats->bytes.received = data->stats.bytes.received;
	stats->bytes.sent = data->stats.bytes.sent;
	stats->pkts.rx = data->stats.pkts.rx;
	stats->pkts.tx = data->stats.pkts.tx;
	stats->errors.rx = data->stats.errors.rx;
	stats->errors.tx = data->stats.errors.tx;
	stats->broadcast.rx = data->stats.broadcast.rx;
	stats->broadcast.tx = data->stats.broadcast.tx;
	stats->multicast.rx = data->stats.multicast.rx;
	stats->multicast.tx = data->stats.multicast.tx;
	stats->sta_mgmt.beacons_rx = data->stats.sta_mgmt.beacons_rx;
	stats->sta_mgmt.beacons_miss = data->stats.sta_mgmt.beacons_miss;

	return 0;
}
#endif

static int airoc_mgmt_ap_disable(const struct device *dev)
{
	cy_rslt_t whd_ret;
	struct airoc_wifi_data *data = dev->data;

	if (k_sem_take(&data->sema_common, K_MSEC(AIROC_WIFI_WAIT_SEMA_MS)) != 0) {
		return -EAGAIN;
	}

	if (whd_wifi_deregister_event_handler(airoc_ap_if, ap_event_handler_index)) {
		LOG_ERR("Can't whd_wifi_deregister_event_handler");
	}

	whd_ret = whd_wifi_stop_ap(airoc_ap_if);
	if (whd_ret == CY_RSLT_SUCCESS) {
		data->is_ap_up = false;
		airoc_if = airoc_sta_if;
		net_if_dormant_on(data->iface);
	} else {
		LOG_ERR("Can't stop wifi ap: %u", whd_ret);
	}

	k_sem_give(&data->sema_common);

	if (whd_ret != CY_RSLT_SUCCESS) {
		return -ENODEV;
	}

	return 0;
}

static int airoc_iface_status(const struct device *dev, struct wifi_iface_status *status)
{
	struct airoc_wifi_data *data = dev->data;
	whd_result_t result;
	wl_bss_info_t bss_info;
	whd_security_t security_info = 0;
	uint32_t wpa_data_rate_value = 0;
	uint32_t join_status;

	if (airoc_if == NULL) {
		return -ENOTSUP;
	}

	status->iface_mode =
		(data->is_ap_up ? WIFI_MODE_AP
				: (data->is_sta_connected ? WIFI_MODE_INFRA : WIFI_MODE_UNKNOWN));

	join_status = whd_wifi_is_ready_to_transceive(airoc_if);

	if (join_status == WHD_SUCCESS) {
		status->state = WIFI_STATE_COMPLETED;
	} else if (join_status == WHD_JOIN_IN_PROGRESS) {
		status->state = WIFI_STATE_ASSOCIATING;
	} else if (join_status == WHD_NOT_KEYED) {
		status->state = WIFI_STATE_AUTHENTICATING;
	} else {
		status->state = WIFI_STATE_DISCONNECTED;
	}

	result = whd_wifi_get_ap_info(airoc_if, &bss_info, &security_info);

	if (result == WHD_SUCCESS) {
		memcpy(&(status->bssid[0]), &(bss_info.BSSID), sizeof(whd_mac_t));

		whd_wifi_get_channel(airoc_if, (int *)&status->channel);

		status->band = (status->channel <= CH_MAX_2G_CHANNEL) ? WIFI_FREQ_BAND_2_4_GHZ
								      : WIFI_FREQ_BAND_5_GHZ;

		status->rssi = (int)bss_info.RSSI;

		status->ssid_len = bss_info.SSID_len;
		strncpy(status->ssid, bss_info.SSID, status->ssid_len);

		status->security = convert_whd_security_to_zephyr(security_info);

		status->beacon_interval = (unsigned short)bss_info.beacon_period;
		status->dtim_period = (unsigned char)bss_info.dtim_period;

		status->twt_capable = false;
	}

	whd_wifi_get_ioctl_value(airoc_if, WLC_GET_RATE, &wpa_data_rate_value);
	status->current_phy_tx_rate = wpa_data_rate_value;

	/* Unbelievably, this appears to be the only way to determine the phy mode with
	 *  the whd SDK that we're currently using. Note that the logic below is only valid on
	 *  devices that are limited to the 2.4Ghz band. Other versions of the SDK and chip
	 * evidently allow one to obtain a phy_mode value directly from bss_info
	 */
	if (wpa_data_rate_value > 54) {
		status->link_mode = WIFI_4;
	} else if (wpa_data_rate_value == 6 || wpa_data_rate_value == 9 ||
		   wpa_data_rate_value == 12 || wpa_data_rate_value == 18 ||
		   wpa_data_rate_value == 24 || wpa_data_rate_value == 36 ||
		   wpa_data_rate_value == 48 || wpa_data_rate_value == 54) {
		status->link_mode = WIFI_3;
	} else {
		status->link_mode = WIFI_1;
	}

	return 0;
}

static int airoc_init(const struct device *dev)
{
	int ret;
	cy_rslt_t whd_ret;
	struct airoc_wifi_data *data = dev->data;

	k_tid_t tid = k_thread_create(
		&airoc_wifi_event_thread, airoc_wifi_event_stack,
		CONFIG_AIROC_WIFI_EVENT_TASK_STACK_SIZE, (k_thread_entry_t)airoc_event_task, NULL,
		NULL, NULL, CONFIG_AIROC_WIFI_EVENT_TASK_PRIO, K_INHERIT_PERMS, K_NO_WAIT);

	if (!tid) {
		LOG_ERR("ERROR spawning tx thread");
		return -EAGAIN;
	}
	k_thread_name_set(tid, "airoc_event");

	whd_ret = airoc_wifi_init_primary(dev, &airoc_sta_if, &airoc_wifi_netif_if_default,
					  &airoc_wifi_buffer_if_default);
	if (whd_ret != CY_RSLT_SUCCESS) {
		LOG_ERR("airoc_wifi_init_primary failed ret = %d \r\n", whd_ret);
		return -EAGAIN;
	}
	airoc_if = airoc_sta_if;

	whd_ret = whd_management_set_event_handler(airoc_sta_if, sta_link_events,
				link_events_handler, NULL, &sta_event_handler_index);
	if (whd_ret != CY_RSLT_SUCCESS) {
		LOG_ERR("whd_management_set_event_handler failed ret = %d \r\n", whd_ret);
		return -EAGAIN;
	}

	ret = k_sem_init(&data->sema_common, 1, 1);
	if (ret != 0) {
		LOG_ERR("k_sem_init(sema_common) failure");
		return ret;
	}

	ret = k_sem_init(&data->sema_scan, 0, 1);
	if (ret != 0) {
		LOG_ERR("k_sem_init(sema_scan) failure");
		return ret;
	}

	return 0;
}

static const struct wifi_mgmt_ops airoc_wifi_mgmt = {
	.scan = airoc_mgmt_scan,
	.connect = airoc_mgmt_connect,
	.disconnect = airoc_mgmt_disconnect,
	.ap_enable = airoc_mgmt_ap_enable,
	.ap_disable = airoc_mgmt_ap_disable,
	.iface_status = airoc_iface_status,
#if defined(CONFIG_NET_STATISTICS_WIFI)
	.get_stats = airoc_mgmt_wifi_stats,
#endif
};

static const struct net_wifi_mgmt_offload airoc_api = {
	.wifi_iface.iface_api.init = airoc_mgmt_init,
	.wifi_iface.send = airoc_mgmt_send,
	.wifi_iface.get_capabilities = airoc_get_capabilities,
	.wifi_iface.set_config = airoc_set_config,
	.wifi_mgmt_api = &airoc_wifi_mgmt,
};

NET_DEVICE_DT_INST_DEFINE(0, airoc_init, NULL, &airoc_wifi_data, &airoc_wifi_config,
			  CONFIG_WIFI_INIT_PRIORITY, &airoc_api, ETHERNET_L2,
			  NET_L2_GET_CTX_TYPE(ETHERNET_L2), WHD_LINK_MTU);

CONNECTIVITY_WIFI_MGMT_BIND(Z_DEVICE_DT_DEV_ID(DT_DRV_INST(0)));
