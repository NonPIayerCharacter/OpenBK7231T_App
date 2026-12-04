#if PLATFORM_BEKEN_NEW

#include "../../new_common.h"
#include "../../new_pins.h"
#include "../../new_cfg.h"
#include "../hal_bt_proxy.h"
#include "../../logging/logging.h"
#include "../../driver/drv_esphome_api.h"
#include <string.h>
#include <stdio.h>

#include "include.h"

#if ENABLE_BT_PROXY

#include "ble_api.h"

#if !PLATFORM_BK7238
#include "common_bt_defines.h"
extern struct bd_addr common_default_bdaddr;
#endif

#if ENABLE_BT_PROXY_GATT
// implemented in the GATT section at the end of this file
static void hal_bt_gatt_notice(ble_notice_t notice, void* param);
static void hal_bt_gatt_init(void);
static void hal_bt_gatt_deinit(void);
static bool gatt_scan_blocked(void);
#endif

typedef struct
{
	bool init_done;
	bool scan_active;
	bool scan_wanted;	// GATT: scan is requested, only paused while a GATT link connects
	int scan_total_packets;
	int scan_dropped_packets;

	//QueueHandle_t cmd_queue;
	TaskHandle_t task_handle;
} hal_bt_state_t;

extern void WiFI_GetMacAddress(char* mac);
extern unsigned int g_timeMs;
static hal_bt_state_t g_bt_proxy = { 0 };

static int g_bleStackReady = 0;
static uint8_t g_bleScanActvIdx = 0xFF;
static uint16_t g_bleScanInterval = 100;
static uint16_t g_bleScanWindow = 30;
static bool scan_mode = false; // passive - false, active - true

static void hal_bt_gap_callback(ble_notice_t notice, void* param)
{
	if(!param) return;
#if ENABLE_BT_PROXY_GATT
	// connection / GATT notices go to the GATT state machine, everything else (TX_DONE,
	// PHY_IND, ATT_INFO_REQ, CREATE_DB ...) is left alone
	switch(notice)
	{
		case BLE_5_INIT_CONNECT_EVENT:
		case BLE_5_CONNECT_EVENT:
		case BLE_5_INIT_DISCONNECT_EVENT:
		case BLE_5_DISCONNECT_EVENT:
		case BLE_5_INIT_CONNECT_FAILED_EVENT:
		case BLE_5_INIT_CONN_PARAM_UPDATE_REQ_EVENT:
		case BLE_5_INIT_CONN_PARAM_UPDATE_IND_EVENT:
		case BLE_5_MTU_CHANGE:
		case BLE_5_READ_EVENT:
		case BLE_5_WRITE_EVENT:
		case BLE_5_SDP_REGISTER_FAILED:
		case BLE_5_GAP_CMD_CMP_EVENT:
			hal_bt_gatt_notice(notice, param);
			return;
	}
#endif
	if(notice == BLE_5_REPORT_ADV)
	{
		recv_adv_t* info = (recv_adv_t*)param;
		g_bt_proxy.scan_total_packets++;
		if(!ESPHome_API_PassScanResult(info->adv_addr, (int)(int8_t)info->rssi, info->adv_addr_type, info->data, info->data_len))
		{
			g_bt_proxy.scan_dropped_packets++;
		}
	}
}

static void HAL_BTScan_EnsureStackReady()
{
	if(g_bleStackReady)
	{
		return;
	}

	extern void ble_entry(void);
	ble_set_notice_cb(hal_bt_gap_callback);
	ble_entry();
	g_bleStackReady = 1;
	ADDLOG_INFO(LOG_FEATURE_GENERAL, "BLE scan stack initialized");
}

void HAL_BTProxy_StartScan()
{
	if(!g_bt_proxy.init_done) return;
#if ENABLE_BT_PROXY_GATT
	g_bt_proxy.scan_wanted = true;
	if(gatt_scan_blocked())
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: scan start deferred, a GATT link is connecting");
		return;
	}
#endif
	struct scan_param scan;
	ble_err_t ret;
	if(g_bt_proxy.scan_active)
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "Scan is processing, please stop it first");
	}
	else
	{
		HAL_BTScan_EnsureStackReady();
		memset(&scan, 0, sizeof(scan));
		//scan.filter_en = SCAN_FILT_DUPLIC_EN;
		scan.channel_map = 7;
		scan.interval = g_bleScanInterval;
		scan.window = g_bleScanWindow;
		scan.active = (uint8_t)scan_mode;

		g_bleScanActvIdx = app_ble_get_idle_actv_idx_handle(SCAN_ACTV);
		if(g_bleScanActvIdx == 0xFF)
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BLE scan failed - no idle activity");
			return;
		}

		ret = bk_ble_scan_start(g_bleScanActvIdx, &scan, NULL);
		if(ret != ERR_SUCCESS)
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BLE scan start failed (err %d)", ret);
			g_bleScanActvIdx = 0xFF;
			return;
		}

		g_bt_proxy.scan_active = true;
	}
}

void HAL_BTProxy_StopScan()
{
	if(!g_bt_proxy.init_done) return;
#if ENABLE_BT_PROXY_GATT
	g_bt_proxy.scan_wanted = false;	// explicit stop also cancels a deferred resume
#endif
	ble_err_t ret;
	if(g_bt_proxy.scan_active)
	{
		ret = bk_ble_scan_stop(g_bleScanActvIdx, NULL);
		if(ret != ERR_SUCCESS)
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BLE scan stop failed (err %d)", ret);
			return;
		}
		g_bleScanActvIdx = 0xFF;
		g_bt_proxy.scan_active = false;
	}
	else
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "There is no scan");
	}
}

void HAL_BTProxy_Init(void)
{
	if(g_bt_proxy.init_done)
	{
		return;
	}

	HAL_BTScan_EnsureStackReady();

#if ENABLE_BT_PROXY_GATT
	hal_bt_gatt_init();
#endif

	g_bt_proxy.init_done = true;
}

void HAL_BTProxy_Deinit(void)
{
#if ENABLE_BT_PROXY_GATT
	hal_bt_gatt_deinit();
#endif
	HAL_BTProxy_StopScan();

	//g_bt_proxy.init_done = false;
}

void HAL_BTProxy_GetMAC(uint8_t* mac)
{
	uint8_t* btmac = &common_default_bdaddr.addr[0];
	for(int i = 0; i < 6; i++)
	{
		mac[i] = btmac[5 - i];
	}
	uint8_t zero_mac[6] = { 0 };
	uint8_t ff_mac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	if(memcmp(mac, zero_mac, 6) == 0 || memcmp(mac, ff_mac, 6) == 0)
	{
		WiFI_GetMacAddress((char*)mac);
	}
}

void HAL_BTProxy_SetScanMode(bool isActive)
{
	scan_mode = isActive;
	HAL_BTProxy_StopScan();
	delay_ms(1);
	HAL_BTProxy_StartScan();
}

bool HAL_BTProxy_GetScanMode(void)
{
	return scan_mode;
}

void HAL_BTProxy_SetWindowInterval(uint16_t window, uint16_t interval)
{
	g_bleScanInterval = interval;
	g_bleScanWindow = window;
	HAL_BTProxy_StopScan();
	delay_ms(1);
	HAL_BTProxy_StartScan();
}

bool HAL_BTProxy_IsInit(void)
{
	return g_bt_proxy.init_done;
}

void HAL_BTProxy_OnEverySecond(void)
{
	// add check if there were no scan results in 60 seconds, if so - restart scan
}

int HAL_BTProxy_GetScanStats(int* init_done, int* scan_active, int* total_packets, int* dropped_packets)
{
	if(init_done) *init_done = g_bt_proxy.init_done;
	if(scan_active) *scan_active = g_bt_proxy.scan_active;
	if(total_packets) *total_packets = g_bt_proxy.scan_total_packets;
	if(dropped_packets) *dropped_packets = g_bt_proxy.scan_dropped_packets;
	return 1;
}

#if ENABLE_BT_PROXY_GATT

// =====================================================================================
// GATT - the active (connectable) BLE proxy: connect / discover / read / write / notify.
//
// On BK723x the whole GATT procedure runs inside the BLE stack, OBK only plays the
// *client* role (in SDK terms the "initing" activity):
//   connect : app_ble_get_idle_actv_idx_handle(INIT_ACTV) + bk_ble_create_init() +
//             bk_ble_init_set_connect_dev_addr() + bk_ble_init_start_conn()
//   read    : bk_ble_read_service_data_by_handle_req(conn, handle)   (SDP profile)
//   write   : bk_ble_write_service_data_req(conn, handle, len, data)
//   notify  : a write of the CCC descriptor - appc_write_service_ntf_cfg_req() on 5.1,
//             bk_ble_gattc_register_for_notify() / ..._unregister_for_notify_or_indicate()
//             on 5.2 (they are thin wrappers of the same write, ble_ui.c 891/903/915)
//   discover: the SDP profile reports characteristics through the app_sdp callbacks
// So this is the Realtek state machine (src/hal/realtek/rtl8720d/hal_bt_proxy_rtl8720d.c)
// mapped onto the Beken client API, split per stack version: BLE_VERSION_5_1 (BK7231N,
// SDP client) and BLE_VERSION_5_2 (BK7238, BLE_GATT_CLI). There is no client side
// GATT at all in the 4.2 stack.
//
// The public HAL_BTProxy_Gatt* entry points never touch the BLE stack: they allocate a
// command and post it to the 'BT_GATT' task created by HAL_BTProxy_Init(). That task
// performs every bk_ble_* call, runs the per link watchdogs and sends every
// ESPHome_API_BT_* report. Notices are delivered on the BLE stack task, so one mutex
// guards the link table; critical sections are short and never wait for something
// that could need the mutex again (the ESPHome report functions only encode a
// protobuf frame and queue it - drv_esphome_api.c).
// =====================================================================================

#if !( (CFG_BLE_VERSION == BLE_VERSION_5_1) || (CFG_BLE_VERSION == BLE_VERSION_5_2) )
#error "ENABLE_BT_PROXY_GATT on Beken requires CFG_BLE_VERSION = BLE_VERSION_5_1 or BLE_VERSION_5_2 (the 4.2 stack has no client role GATT)"
#endif

// BK7238: these two macros reach the OBK translation unit as undefined, because
// sys_config_bk7238.h keeps them inside the disabled '#if 0//BTPROXY' block (457-467) and
// ble_5_2/platform/bk7238/config/rwip_config.h only tests them (:80 / :97), it has no
// default. The library clearly has the INIT role compiled in (the SDK prints from
// app_ble_init.c at runtime), so mirror the numbers the library was built with; the
// #ifndef keeps the SDK values if that block ever gets enabled.
#ifndef CFG_BLE_INIT_NUM
#define CFG_BLE_INIT_NUM 1
#endif
#ifndef CFG_BLE_CONN_NUM
#define CFG_BLE_CONN_NUM 1
#endif

#if !CFG_BLE_INIT_NUM
#error "ENABLE_BT_PROXY_GATT on Beken requires CFG_BLE_INIT_NUM >= 1: it is what creates the BLE client (INIT) activity the GATT proxies need. Set it in sys_config_bk7231n.h; for BK7238 enable the '#if 0//BTPROXY' block in sys_config_bk7238.h"
#endif

// app_ble.c:182 answers app_ble_get_idle_conn_idx_handle() with BLE_CONNECTION_MAX
// when the pool is full, and BLE_CONNECTION_MAX = CFG_CON (rwip_config.h:177 / :318),
// 1+1 = 2 on BK7238. That value is a failure marker, never a usable index.
#define OBK_CON_MAX (CFG_BLE_CONN_NUM + CFG_BLE_INIT_NUM)

// ---------------------------------------------------------------------------
// SDK declarations mirrored here. ble_pub/ui/ble_ui.h and ble_pub/app/api/app_sdp.h are
// not part of the OBK include path; the symbols come from libble_pub.a, which
// application.mk builds from the SDK sources (see its 'ble_pub' rule), so declaring
// the prototypes locally is enough. Signatures follow ble_5_1/ble_pub/ui/ble_ui.h
// (33-55) + ble_5_1/ble_pub/app/api/app_sdp.h (24-78) and the 5.2 equivalents from
// ble_5_2/ble_pub/ui/ble_ui.h (85-98). 5.2 drifted: create_init drops the interval
// arguments, start_conn gains a connection timeout.
// ---------------------------------------------------------------------------

extern uint8_t app_ble_get_idle_conn_idx_handle(ACTV_TYPE type);	// app_ble.h:320, the INIT activity slot

// app_ble.h:328 (implemented in app_ble.c:99): the readiness gate every bk_ble_* entry
// in ble_ui.c tests before app_ble_run(). ble_status_t (app_ble.h:266-270) is
// APP_BLE_IDLE=0 / APP_BLE_READY=1 / APP_BLE_CMD_RUNNING=2; that header is not on the
// OBK include path, so the value is mirrored here and the function declared as int -
// same underlying type, the enum is int-sized.
#define OBK_APP_BLE_READY 1
extern int app_ble_env_state_get(void);

#if (CFG_BLE_VERSION == BLE_VERSION_5_1)
extern ble_err_t bk_ble_create_init(uint8_t con_idx, unsigned short con_interval, unsigned short con_latency, unsigned short sup_to, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_init_start_conn(uint8_t con_idx, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_init_stop_conn(uint8_t con_idx, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_delete_init(uint8_t actv_idx, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_init_set_connect_dev_addr(unsigned char connidx, struct bd_addr* bdaddr, unsigned char addr_type);
extern ble_err_t bk_ble_init_set_conn_dev_timeout(unsigned char con_idx, unsigned int n_10mS);
extern ble_err_t bk_ble_read_service_data_by_handle_req(uint8_t conidx, uint16_t handle);
extern ble_err_t bk_ble_write_service_data_req(uint8_t conidx, uint16_t handle, uint16_t data_len, uint8_t* data);
// the CCC (client characteristic configuration) write used for subscribe/unsubscribe:
// app_sdp.h:78 / app_sdp.c:182, ntf_cfg 1 = notify, 2 = indicate, 0 = unsubscribe.
extern uint8_t appc_write_service_ntf_cfg_req(uint8_t conidx, uint16_t handle, uint16_t ntf_cfg, uint16_t seq_num);
#endif

#if (CFG_BLE_VERSION == BLE_VERSION_5_2)
extern ble_err_t bk_ble_create_init(uint8_t con_idx, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_init_start_conn(uint8_t con_idx, uint16_t con_dev_time, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_init_stop_conn(uint8_t con_idx, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_delete_init(uint8_t actv_idx, ble_cmd_cb_t callback);
extern ble_err_t bk_ble_init_set_connect_dev_addr(unsigned char connidx, struct bd_addr* bdaddr, unsigned char addr_type);
extern ble_err_t bk_ble_read_service_data_by_handle_req(uint8_t conidx, uint16_t handle);
extern ble_err_t bk_ble_write_service_data_req(uint8_t conidx, uint16_t handle, uint16_t data_len, uint8_t* data);
extern ble_err_t bk_ble_gattc_register_for_notify(uint8_t conidx, uint16_t handle);
extern ble_err_t bk_ble_gattc_register_for_indicate(uint8_t conidx, uint16_t handle);
extern ble_err_t bk_ble_gattc_unregister_for_notify_or_indicate(uint8_t conidx, uint16_t handle);
#endif

// Service filtration is the only app_sdp.c entry the SDP client path still needs;
// the app_sdp_charac / app_sdp_characteristic callback pair is deliberately not
// declared any more: on ble_5_2 nothing ever calls those two (only the ble_5_1 profile
// and the BK7231N client build do), so registering them silently dropped every result.
extern void app_sdp_service_filtration(int en);

// ble_5_2 delivers everything - discovery results, characteristic values and
// notification events - through the SDP profile notices instead (app_sdp.h:55-64
// + :105-107, emitted by profiles/bk_sdp/src/sdp_common.c:231/250/322/364/392/396).
// The app_sdp_* callbacks above are only wired up by the ble_5_1 profile (sdp_comm_task.c:401,
// app_task.c:1427) and by the BK7231N client build (atsvr_ble.c:655), never by 5.2,
// which is why registering them alone produced an empty table.
enum OBK_SDP_NOTICE {
	SDP_CHARAC_NOTIFY_EVENT,
	SDP_CHARAC_INDICATE_EVENT,
	SDP_CHARAC_READ,
	SDP_CHARAC_READ_DONE,
	SDP_CHARAC_WRITE_DONE,
	SDP_DISCOVER_SVR,
	SDP_DISCOVER_SVR_DONE
};
// read-out request kinds (app_sdp.h:66-76); sdp_get_att_table() calls us back once
// per entry with these as the second argument (app_sdp.c:297-341).
enum OBK_SDP_ATT {
	SDP_ATT_GET_SVR_UUID_ALL,
	SDP_ATT_GET_SVR_UUID_BY_SVR_UUID,
	SDP_ATT_GET_ATT_UUID_ALL,
	SDP_ATT_GET_ATT_DESC_UUID_ALL,
	SDP_ATT_SVR_ATT_BY_SVR_UUID,
	SDP_ATT_SVR_ATT_DESC_BY_SVR_UUID,
	SDP_ATT_SVR_ATT_AND_DESC_BY_SVR_UUID,
	SDP_ATT_COMPLETE,
	SDP_ATT_ERROR
};
// payload shapes: sdp_event_t (app_sdp.h:90-103), one service of the SDP database
// (sdp_comm.h:44-57 -> struct db), and the attribute records copied out of it by
// sdp_get_att_table (prf_types.h:239-249 / :316-339 - note uuid_type:
// GATT_UUID_16 = 0 / 32 = 1 / 128 = 2, gatt_msg.h:262-272).
typedef struct {
	uint32_t con_idx;
	uint16_t hdl;
	uint16_t value_length;
	uint8_t* value;
	uint8_t status;
	uint16_t dummy;
} obk_sdp_event_t;
typedef struct {
	uint8_t uuid_type;
	uint16_t uuid[16];			// Beken keeps the array this wide for both types
	uint16_t val_hdl;
	uint8_t prop;
} obk_prf_char_def_t;
typedef struct {
	uint8_t uuid_type;
	uint16_t uuid[16];
	uint16_t desc_hdl;
	uint8_t prop;
} obk_prf_desc_def_t;
typedef struct {
	uint8_t uuid_type;
	uint8_t uuid[16];			// LSB first, the same order ESPHome keeps
	uint16_t start_hdl;
	uint16_t end_hdl;
} obk_prf_svc_t;
typedef struct {
	obk_prf_svc_t svc;
	uint8_t chars_nb;
	obk_prf_char_def_t* chars;
	uint8_t descs_nb;
	obk_prf_desc_def_t* descs;
} obk_sdp_db_t;
typedef void (*obk_sdp_notice_cb)(enum OBK_SDP_NOTICE notice, void* param);
typedef void (*obk_sdp_att_cb)(uint8_t con_idx, enum OBK_SDP_ATT type, void* param);
extern void sdp_set_notice_cb(obk_sdp_notice_cb func);
extern void sdp_set_discovery_svc_cb(obk_sdp_att_cb func);
// these three post a kernel message on the initing activity of that connection
// (app_sdp.c:347-379 -> sdp_get_att_infor), so they only work while a connection
// exists and only answer from the database the profile already filled over the air.
extern uint8_t sdp_get_all_service(uint8_t con_idx);
extern uint8_t sdp_get_all_char(uint8_t con_idx, uint16_t start_hdl, uint16_t end_hdl);
extern uint8_t sdp_get_all_desc(uint8_t con_idx, uint16_t start_hdl, uint16_t end_hdl);
// Two read-only helpers used to explain a rejected write, never to drive one:
// app_ble.h:346 returns the connection handle the stack holds on that index and it
// answers the placeholders while a connection is still coming up (app_ble.h:48/49),
// sdp_comm.h:79 finds the profile entry that owns a handle in the database the profile
// built over the air for that connection (sdp_common.c:63-108 - a hit must be an exact
// val_hdl / desc_hdl inside one service range). Neither posts a kernel message, so they
// are safe under our lock and outside a notice callback.
extern uint8_t app_ble_get_connhdl(int conn_idx);
extern void* sdp_get_db_use_handle(uint8_t con_idx, uint16_t handle, uint8_t* charac_type);
#define CONN_HDL_UNKNOWN 0xFF
#define CONN_HDL_USED    0xFE
#define SDP_ENTRY_VALUE  0x01
#define SDP_ENTRY_CCCD   0x02
// write masks the profile accepts, from enum gatt_att_info_bf (gatt_msg.h:329/332):
// WC = write without response 0x04, WR = write request 0x08.
#define SDP_PROP_WC      0x04
#define SDP_PROP_WR      0x08

// ---------------------------------------------------------------------------
// constants and small types
// ---------------------------------------------------------------------------
#ifndef GAP_BD_ADDR_LEN
#define GAP_BD_ADDR_LEN 6
#endif

#define LINK_QUEUE_LEN		8
#define GATT_CMD_QUEUE_LEN	12
#define DISC_MAX_CHARS		32
#define DISC_MAX_SERVICES		8
#define DISC_MAX_DESCS		32
#define CONNECT_TIMEOUT_MS	20000
#define CONNECT_GRACE_MS		4000
#define MTU_WAIT_MS			2000
#define OP_TIMEOUT_MS			10000
// a write the SDP profile will not accept yet is held and retried on this schedule; the
// profile of a freshly made connection fills its database about a second later, so the
// window has to be clearly longer than that but far shorter than OP_TIMEOUT_MS.
#define WRITE_WAIT_MS			400
#define WRITE_WAIT_ATTEMPTS	10
#define DISC_PASS_MS			4000
#define DISC_TOTAL_MS			25000
#define DISC_ARM_MS			1500
#define GATT_TICK_MS			500
#define GATT_LOCK_WAIT_MS		3000
#define IDX_NONE			0xFF

#define OBK_ATT_ERR_UNLIKELY	0x0e	// same code the ESPHome driver uses for this
#define BK_GATT_ERR_BUSY		0x0b    // conn limit / busy (what drv_esphome_api.c reports)
#define BK_GATT_ERR_TIMEOUT	0x08    // same value Realtek uses for a connect timeout
#define BK_GATT_ERR_UNKNOWN	0xFF

typedef enum {
	GATT_CMD_CONNECT = 1,
	GATT_CMD_DISCONNECT,
	GATT_CMD_DISCONNECT_ALL,
	GATT_CMD_SERVICES,
	GATT_CMD_READ,
	GATT_CMD_WRITE,
	GATT_CMD_NOTIFY
} gatt_cmd_bt_type_t;

typedef struct {
	uint8_t type;
	uint8_t addr_type;
	uint8_t enable;			// notify subscribe (1) / unsubscribe (0)
	uint8_t no_resp;			// ESPHome asked for a write without response
	uint64_t address;
	uint16_t handle;
	uint16_t len;
	uint8_t data[];
} gatt_cmd_bt_t;

typedef enum {
	LINK_FREE = 0,
	LINK_CONNECTING,
	LINK_WAIT_MTU,
	LINK_CONNECTED,
	LINK_DISCONNECTING
} link_state_t;

typedef struct {
	link_state_t state;
	uint64_t address;
	uint8_t bd[GAP_BD_ADDR_LEN];
	uint8_t bd_type;
	uint8_t init_idx;				// INIT activity slot we created (IDX_NONE = none)
	uint8_t conn_idx;				// connection index as reported by the stack
	uint8_t conn_phase;				// 0 = nothing sent, 1 = init activity created, 2 = start_conn sent
	uint16_t mtu;
	bool services_pending;
	bool op_delivered;			// a read/write result was already reported for the active op
	bool user_disconnect;
	uint8_t op_try;			// attempts already spent on the active write (0 = fresh)
	uint32_t op_retry_ms;		// when a deferred write becomes due again
	uint32_t state_ms;
	uint32_t active_ms;
	uint32_t services_ms;
	gatt_cmd_bt_t* active;
	gatt_cmd_bt_t* queue[LINK_QUEUE_LEN];
	int q_head;
	int q_count;
} gatt_link_t;

// Single owner discovery workspace. On BK there can only be one client connection
// at a time (CFG_BLE_INIT_NUM = 1), so one workspace is enough; a second request
// while it is busy reuses the same table when it belongs to the same link.
// The ble_5_2 read-out is a three pass conversation (service list -> characteristics
// of one handle range -> descriptors of that range), so the table also remembers
// which pass is running and which service the current pass belongs to.
enum DISC_STAGE {
	DISC_NONE = 0,	// nobody is discovering
	DISC_SVC,		// asked for the service list
	DISC_CHAR,		// asked for the characteristics of service g_disc.cur
	DISC_DESC,		// asked for the descriptors of service g_disc.cur
	DISC_DONE		// every pass reported, the table is complete
};
// read-out kinds for the pending query (values of enum OBK_SDP_ATT we actually use)
enum DISC_QUERY {
	DISC_Q_NONE = 0,
	DISC_Q_SVC,
	DISC_Q_CHAR,
	DISC_Q_DESC
};

typedef struct {
	uint8_t uuid[16];
	uint16_t start;
	uint16_t end;
	uint8_t char_first;		// index into g_disc.chars of this service's first char
	uint8_t char_count;
	uint8_t desc_first;		// index into g_disc.descs
	uint8_t desc_count;
} disc_service_ws_t;

typedef struct {
	int link;					// owning link index, -1 = nobody is discovering
	uint8_t n_svcs;
	disc_service_ws_t svcs[DISC_MAX_SERVICES];
	uint8_t n_chars;
	bt_gatt_char_t chars[DISC_MAX_CHARS];
	uint8_t n_descs;
	bt_gatt_desc_t descs[DISC_MAX_DESCS];
	uint8_t stage;
	uint8_t cur;				// service the running char/desc pass belongs to
	bool db_ready;				// SDP_DISCOVER_SVR_DONE arrived: the profile filled its db
	uint32_t db_ready_ms;			// when it filled: the SDK needs a moment more to close it
	bool q_pending;				// a read-out query is queued for the flush step
	uint8_t q_kind;			// DISC_Q_*
	uint8_t q_index;			// service index for DISC_Q_CHAR / DISC_Q_DESC
	bool q_open;				// a query went to the stack, its SDP_ATT_COMPLETE is pending
	uint32_t q_ms;			// when the open query was issued
	uint8_t q_fail;			// queries the stack refused, bounds the retry loop
	uint8_t svc_seen;			// services reported by the current service pass
	uint32_t last_change_ms;
} disc_ws_t;

static gatt_link_t g_links[BT_PROXY_GATT_MAX_LINKS];
static disc_ws_t g_disc;
static QueueHandle_t g_gatt_q = NULL;
static SemaphoreHandle_t g_gatt_mx = NULL;
static int g_sdp_idx_offset = -1;	// calibrated offset between SDP index space and conn_idx

// ---------------------------------------------------------------------------
// locking helpers
// ---------------------------------------------------------------------------
// Never portMAX_DELAY: every waiter here can live without the table for a while (the
// notice handler drops a notice, the public queries read unlocked, the task retries on
// the next tick). An unbounded wait is what let a stuck owner freeze the main thread.
static bool gatt_lock(void)
{
	if(!g_gatt_mx) return false;
	return xSemaphoreTake(g_gatt_mx, pdMS_TO_TICKS(GATT_LOCK_WAIT_MS)) == pdTRUE;
}

static void gatt_unlock(void)
{
	if(g_gatt_mx) xSemaphoreGive(g_gatt_mx);
}

// ---------------------------------------------------------------------------
// address helpers
// ---------------------------------------------------------------------------
// BLE MAC addresses travel LEB: gap's bd_addr.addr[0] is the least significant byte of the
// 48-bit identity (ble_api_5_x.h set_connect_dev_addr takes that gap struct, and the SDK
// compares it byte-for-byte against what the peer advertises). Filling it MSB-first hands
// GAPM a reversed identity: the create/start all succeed and the only thing that ends the
// attempt is the connection device timeout - which is what we were seeing.
// With LEB storage MAC2STRINV() prints the address the way ESPHome shows it
// (BE69AD198735), so the log line stays comparable with the RTL build.
static void bt_addr_to_bd(uint64_t address, uint8_t* bd)
{
	for(int i = 0; i < GAP_BD_ADDR_LEN; i++) bd[i] = (uint8_t)(address >> (8 * i));
}

static uint64_t bt_bd_to_addr(const uint8_t* bd)
{
	uint64_t a = 0;
	for(int i = GAP_BD_ADDR_LEN - 1; i >= 0; i--) a = (a << 8) | bd[i];
	return a;
}

// app_ble.c:182 answers with BLE_CONNECTION_MAX (= OBK_CON_MAX, 1+1 = 2 on BK7238)
// when the pool is full, so anything at or past it is the "no slot" marker rather than
// an index; 0xFF is our own sentinel.
static bool bt_idx_valid(uint8_t idx)
{
	return (idx != IDX_NONE) && (idx < OBK_CON_MAX);
}

static gatt_link_t* link_by_addr(uint64_t address)
{
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		if(g_links[i].state != LINK_FREE && g_links[i].address == address) return &g_links[i];
	}
	return NULL;
}

static gatt_link_t* link_by_conn_idx(uint8_t idx)
{
	if(!bt_idx_valid(idx)) return NULL;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		if(g_links[i].state != LINK_FREE && g_links[i].conn_idx == idx) return &g_links[i];
	}
	return NULL;
}

// with CFG_BLE_INIT_NUM = 1 at most one link can be in a transient state, so an
// index we cannot match is still attributable
static gatt_link_t* link_sole_state(link_state_t st)
{
	gatt_link_t* hit = NULL;
	int n = 0;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		if(g_links[i].state == st)
		{
			hit = &g_links[i];
			n++;
		}
	}
	return n == 1 ? hit : NULL;
}

static gatt_link_t* link_by_cb_index(uint8_t cb)
{
	// plain connection index first (that is what the 5.2 read/write path uses)
	gatt_link_t* l = link_by_conn_idx(cb);
	if(l) return l;
	if(g_sdp_idx_offset >= 0)
	{
		if(bt_idx_valid((uint8_t)((int)cb - g_sdp_idx_offset))) l = link_by_conn_idx((uint8_t)((int)cb - g_sdp_idx_offset));
		return l;
	}
	// first callback for the link that owns the workspace: learn the offset instead
	// of guessing it. On 5.1 the profile callbacks work on the *initing* activity
	// index (conn_idx + BLE_ACTIVITY_MAX), not on the plain connection index.
	if(g_disc.link >= 0 && bt_idx_valid(g_links[g_disc.link].conn_idx))
	{
		g_sdp_idx_offset = (int)cb - (int)g_links[g_disc.link].conn_idx;
		if(g_sdp_idx_offset) ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: SDP index space offset %+d calibrated on link %d", g_sdp_idx_offset, g_disc.link);
		return &g_links[g_disc.link];
	}
	return NULL;
}

static bool gatt_scan_blocked(void)
{
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		if(g_links[i].state == LINK_CONNECTING) return true;
	}
	return false;
}

// ---------------------------------------------------------------------------
// command / queue helpers
// ---------------------------------------------------------------------------
static void cmd_free(gatt_cmd_bt_t* c)
{
	if(c) vPortFree(c);
}

static gatt_cmd_bt_t* gatt_cmd_new(gatt_cmd_bt_type_t type, uint64_t address, uint16_t handle, uint16_t len, const uint8_t* data)
{
	gatt_cmd_bt_t* c = (gatt_cmd_bt_t*)pvPortMalloc(sizeof(gatt_cmd_bt_t) + (data && len ? len : 0));
	if(!c) return NULL;
	c->type = type;
	c->address = address;
	c->handle = handle;
	c->len = data && len ? len : 0;
	if(c->len) memcpy(c->data, data, c->len);
	return c;
}

static void link_free_cmds(gatt_link_t* l)
{
	for(int i = 0; i < LINK_QUEUE_LEN; i++)
	{
		if(l->queue[i])
		{
			cmd_free(l->queue[i]);
			l->queue[i] = NULL;
		}
	}
	l->q_head = 0;
	l->q_count = 0;
	if(l->active)
	{
		cmd_free(l->active);
		l->active = NULL;
	}
}

static void link_reset(gatt_link_t* l)
{
	link_free_cmds(l);
	memset(l, 0, sizeof(*l));
	l->state = LINK_FREE;
	l->init_idx = IDX_NONE;
	l->conn_idx = IDX_NONE;
}

// reports every pending operation of a link that just died
static void link_flush(gatt_link_t* l, int error)
{
	uint64_t address = l->address;
	if(l->active && !l->op_delivered) ESPHome_API_BT_OnError(address, l->active->handle, error);
	for(int i = 0; i < LINK_QUEUE_LEN; i++)
	{
		gatt_cmd_bt_t* c = l->queue[i];
		if(!c) continue;
		if(c->type == GATT_CMD_READ || c->type == GATT_CMD_WRITE || c->type == GATT_CMD_NOTIFY) ESPHome_API_BT_OnError(address, c->handle, error);
		l->queue[i] = NULL;
		cmd_free(c);
	}
	l->q_head = 0;
	l->q_count = 0;
	cmd_free(l->active);
	l->active = NULL;
}

static bool link_push(gatt_link_t* l, gatt_cmd_bt_t* c)
{
	if(l->q_count >= LINK_QUEUE_LEN) return false;
	int tail = (l->q_head + l->q_count) % LINK_QUEUE_LEN;
	l->queue[tail] = c;
	l->q_count++;
	return true;
}

static gatt_cmd_bt_t* link_pop(gatt_link_t* l)
{
	if(!l->q_count) return NULL;
	gatt_cmd_bt_t* c = l->queue[l->q_head];
	l->queue[l->q_head] = NULL;
	l->q_head = (l->q_head + 1) % LINK_QUEUE_LEN;
	l->q_count--;
	return c;
}

static void link_kick(gatt_link_t* l);

static void link_op_done(gatt_link_t* l)
{
	cmd_free(l->active);
	l->active = NULL;
	link_kick(l);
}

// ---------------------------------------------------------------------------
// discovery
// ---------------------------------------------------------------------------
static gatt_link_t* link_of_disc(void)
{
	if(g_disc.link < 0 || g_disc.link >= BT_PROXY_GATT_MAX_LINKS) return NULL;
	if(g_links[g_disc.link].state == LINK_FREE) return NULL;
	return &g_links[g_disc.link];
}

// On ble_5_2 the SDP profile discovers the table itself while the connection comes
// up (app_task.c:851 sdp_common_create, sdp_common.c:201 sdp_discover_cmp_cb), and
// sdp_get_all_service / sdp_get_all_char / sdp_get_all_desc read that database back
// to us one entry per callback (app_sdp.c:284-379 posts APP_INIT_GET_SDP_INFO which
// app_task.c:1439 answers with sdp_get_att_table). So a service arrives with a real
// UUID and handle range, a characteristic with a UUID, value handle and the GATT
// property bitmask, descriptors with their own handles. Short UUIDs are expanded
// through the Bluetooth base exactly like the Realtek build so ESPHome gets identical
// 16 byte values from either platform.
static const uint8_t BT_BASE_UUID[16] = {
	0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static void disc_uuid16(uint8_t* out, uint16_t u16)
{
	memcpy(out, BT_BASE_UUID, 16);
	out[12] = u16 & 0xFF;
	out[13] = u16 >> 8;
}

// Debug aid: the 16 bytes exactly as the driver will put them on the wire.
static void disc_to_hex(const uint8_t* u, char* out)
{
	for(int i = 0; i < 16; i++)
	{
		out[i*2] = "0123456789abcdef"[(u[i] >> 4) & 0x0F];
		out[i*2+1] = "0123456789abcdef"[u[i] & 0x0F];
	}
	out[32] = 0;
}

// bk_prf_char_def.uuid / bk_prf_desc_def.uuid are declared uint16_t[16] (prf_types.h:321,
// :334) but sdp_common.c:164 / :177 memcpy the 16 raw wire BYTES into them, so wire byte i
// sits in element i/2 (little-endian half), not in element i. The wire keeps UUIDs LSB first
// (gatt_msg.h:527), which is the same order ESPHome/Realtek use for a 128-bit UUID.
// bk_prf_svc.uuid really is uint8_t[16] (prf_types.h:244), so the service read-out is not
// affected. A 32-bit UUID (uuid_type 1) has no representation on this wire, same as Realtek.
static void disc_uuid_from_prf(const uint16_t* src, uint8_t uuid_type, uint8_t* out)
{
	if(uuid_type == 2)	// GATT_UUID_128 (gatt_msg.h:262-272)
	{
		memset(out, 0, 16);
		for(int i = 0; i < 16; i++) out[i] = (uint8_t)(src[i / 2] >> (8 * (i & 1)));
		return;
	}
	memset(out, 0, 16);
	disc_uuid16(out, (uint16_t)src[0]);
}

static void disc_reset_ws(void)
{
	g_disc.n_svcs = 0;
	g_disc.n_chars = 0;
	g_disc.n_descs = 0;
	g_disc.stage = DISC_NONE;
	g_disc.cur = 0;
	g_disc.db_ready = false;
	g_disc.q_pending = false;
	g_disc.q_kind = DISC_Q_NONE;
	g_disc.q_index = 0;
	g_disc.q_open = false;
	g_disc.q_ms = 0;
	g_disc.q_fail = 0;
	g_disc.svc_seen = 0;
	g_disc.db_ready_ms = 0;
	g_disc.last_change_ms = g_timeMs;
}

// Queue the next read-out pass. The call itself must not happen inside the link
// table lock (it goes into the BLE stack), the flush step in front of the task loop
// is where it actually runs.
static void disc_ask(uint8_t kind, uint8_t service_index)
{
	g_disc.q_pending = true;
	g_disc.q_kind = kind;
	g_disc.q_index = service_index;
	g_disc.last_change_ms = g_timeMs;
}

// Advance the read-out conversation one pass. Called from the task loop tick, so
// several ticks may run between two passes - which is exactly what the stack needs:
// sdp_get_att_infor() only accepts a query once the profile has closed its own
// discovery (app_sdp.c:202 tests sdp_end; while sdp_ing is still set the message is
// dropped without an error, so asking too early loses the query silently).
static void disc_step(gatt_link_t* l)
{
	if(g_disc.q_pending || g_disc.q_open) return;

	switch(g_disc.stage)
	{
		case DISC_NONE:
			// The SDP database is filled by the profile's own over-the-air discovery, which
			// usually finishes long before ESPHome asks for services - so the SDP_DISCOVER_SVR
			// _DONE notice is already gone by then and waiting for it would never start the
			// read-out. Asking while discovery is still running is harmless instead: the stack
			// drops the query quietly (app_sdp.c:217 tests sdp_ing) and the lost pass is retried,
			// so arm the first pass on a short delay and let the per pass timeout do the rest.
			if(!g_disc.db_ready && (uint32_t)(g_timeMs - l->services_ms) < DISC_ARM_MS) return;
			g_disc.stage = DISC_SVC;
			g_disc.svc_seen = 0;
			disc_ask(DISC_Q_SVC, 0);
			break;

		case DISC_SVC:
			if(!g_disc.n_svcs)
			{
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: SDP database holds no service for link %d", (int)(l - g_links));
				g_disc.stage = DISC_DONE;
				return;
			}
			g_disc.stage = DISC_CHAR;
			g_disc.cur = 0;
			disc_ask(DISC_Q_CHAR, 0);
			break;

		case DISC_CHAR:
			if(g_disc.cur + 1 < g_disc.n_svcs)
			{
				g_disc.cur++;
				disc_ask(DISC_Q_CHAR, g_disc.cur);
			}
			else
			{
				g_disc.stage = DISC_DESC;
				g_disc.cur = 0;
				disc_ask(DISC_Q_DESC, 0);
			}
			break;

		case DISC_DESC:
			if(g_disc.cur + 1 < g_disc.n_svcs)
			{
				g_disc.cur++;
				disc_ask(DISC_Q_DESC, g_disc.cur);
			}
			else g_disc.stage = DISC_DONE;
			break;

		case DISC_DONE:
			break;
	}
}

static void disc_slice(void);

// The report still has to close even when the table stayed empty, otherwise ESPHome
// keeps re-issuing the request forever.
static void disc_emit(gatt_link_t* l)
{
	disc_slice();
	if(!g_disc.n_svcs)
	{
		if(!g_disc.n_chars)
		{
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: no characteristics reported on link %d (stage %d, db %d)",
				(int)(l - g_links), g_disc.stage, g_disc.db_ready);
			ESPHome_API_BT_OnServicesDone(l->address);
			return;
		}
		// characteristics but no service line: report the handles we do have under
		// one nil-UUID service rather than throwing them away
		bt_gatt_service_t svc;
		memset(svc.uuid, 0, sizeof(svc.uuid));
		svc.handle = 0x0001;
		svc.end_handle = 0xFFFF;
		svc.char_count = g_disc.n_chars;
		svc.chars = g_disc.chars;
		svc.descs = g_disc.descs;
		ESPHome_API_BT_OnService(l->address, &svc);
		ESPHome_API_BT_OnServicesDone(l->address);
		return;
	}

	for(int i = 0; i < g_disc.n_svcs; i++)
	{
		const disc_service_ws_t* s = &g_disc.svcs[i];
		bt_gatt_service_t svc;
		char hx[33];
		memcpy(svc.uuid, s->uuid, 16);
		svc.handle = s->start;
		svc.end_handle = s->end;
		svc.char_count = s->char_count;
		svc.chars = &g_disc.chars[s->char_first];
		// descriptors live in one shared array, char desc_first is an absolute index
		svc.descs = g_disc.descs;
		disc_to_hex(svc.uuid, hx);
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: wire svc %d uuid %s handles %d..%d chars %d",
			i, hx, svc.handle, svc.end_handle, svc.char_count);
		for(int c = 0; c < s->char_count; c++)
		{
			const bt_gatt_char_t* ch = &svc.chars[c];
			disc_to_hex(ch->uuid, hx);
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy:   wire char hdl %d decl %d prop 0x%02X descs %d uuid %s",
				ch->handle, ch->decl_handle, ch->properties, ch->desc_count, hx);
		}
		ESPHome_API_BT_OnService(l->address, &svc);
	}
	for(int d = 0; d < g_disc.n_descs; d++)
	{
		char hx[33];
		disc_to_hex(g_disc.descs[d].uuid, hx);
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy:   wire desc %d hdl %d uuid %s",
			d, g_disc.descs[d].handle, hx);
	}
	ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: %d services / %d chars / %d descs reported on link %d",
		g_disc.n_svcs, g_disc.n_chars, g_disc.n_descs, (int)(l - g_links));
	ESPHome_API_BT_OnServicesDone(l->address);
}

static void disc_finish(gatt_link_t* l)
{
	if(l->services_pending)
	{
		l->services_pending = false;
		disc_emit(l);
		cmd_free(l->active);
		l->active = NULL;
	}
	g_disc.link = -1;
	disc_reset_ws();
	link_kick(l);
}

static disc_service_ws_t* disc_service_of(uint8_t srv_index)
{
	if(srv_index >= DISC_MAX_SERVICES)
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: service table full (%d), dropping the rest", DISC_MAX_SERVICES);
		return NULL;
	}
	if(srv_index + 1 > g_disc.n_svcs) g_disc.n_svcs = srv_index + 1;
	return &g_disc.svcs[srv_index];
}

// sdp_get_att_table walks the database service by service (app_sdp.c:291-338), so
// the service index is simply how many service lines this pass has already reported.
static void disc_add_svc(const obk_prf_svc_t* p_svc, uint8_t srv_index)
{
	disc_service_ws_t* s = disc_service_of(srv_index);
	if(!s) return;
	if(p_svc->uuid_type == 2) memcpy(s->uuid, p_svc->uuid, 16);
	else disc_uuid16(s->uuid, (uint16_t)p_svc->uuid[0] | ((uint16_t)p_svc->uuid[1] << 8));
	s->start = p_svc->start_hdl;
	s->end = p_svc->end_hdl;
	g_disc.last_change_ms = g_timeMs;
	{
		char hx[33];
		disc_to_hex(s->uuid, hx);
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: db svc idx %d type %d handles %d..%d u16 0x%04X uuid %s",
			(int)srv_index, p_svc->uuid_type, s->start, s->end,
			(unsigned)((uint16_t)p_svc->uuid[0] | ((uint16_t)p_svc->uuid[1] << 8)), hx);
	}
}

// Characteristics and descriptors come back one per callback, in database order;
// which service owns which entry is decided afterwards from the handle range, so
// the order the passes happen to run in does not matter.
static void disc_add_char(const uint16_t* uuid, uint8_t uuid_type, uint16_t val_hdl, uint8_t prop)
{
	for(int i = 0; i < g_disc.n_chars; i++)
	{
		if(g_disc.chars[i].handle == val_hdl)
		{
			g_disc.last_change_ms = g_timeMs;
			return;
		}
	}
	if(g_disc.n_chars >= DISC_MAX_CHARS)
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: discovery table full (%d chars), dropping the rest", DISC_MAX_CHARS);
		g_disc.last_change_ms = g_timeMs;
		return;
	}
	bt_gatt_char_t* ch = &g_disc.chars[g_disc.n_chars++];
	memset(ch, 0, sizeof(*ch));
	disc_uuid_from_prf(uuid, uuid_type, ch->uuid);
	ch->handle = val_hdl;
	// the SDP database keeps only the value handle; the profile numbers the attributes
	// of a characteristic in order (sdp_common.c:153-183: descriptor handle = service
	// start + attribute index), so the declaration sits immediately below the value.
	ch->decl_handle = val_hdl ? (uint16_t)(val_hdl - 1) : 0xFFFF;
	ch->properties = prop & 0xFF;
	g_disc.last_change_ms = g_timeMs;
	{
		char hx[33];
		disc_to_hex(ch->uuid, hx);
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: db char type %d val_hdl %d prop 0x%02X u16 0x%04X uuid %s",
			uuid_type, val_hdl, prop, (unsigned)uuid[0], hx);
	}
}

static void disc_add_desc(const uint16_t* uuid, uint8_t uuid_type, uint16_t desc_hdl)
{
	if(g_disc.n_descs >= DISC_MAX_DESCS)
	{
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: descriptor table full (%d), dropping the rest", DISC_MAX_DESCS);
		g_disc.last_change_ms = g_timeMs;
		return;
	}
	for(int i = 0; i < g_disc.n_descs; i++)
	{
		if(g_disc.descs[i].handle == desc_hdl)
		{
			g_disc.last_change_ms = g_timeMs;
			return;
		}
	}
	bt_gatt_desc_t* d = &g_disc.descs[g_disc.n_descs++];
	disc_uuid_from_prf(uuid, uuid_type, d->uuid);
	d->handle = desc_hdl;
	g_disc.last_change_ms = g_timeMs;
	{
		char hx[33];
		disc_to_hex(d->uuid, hx);
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: db desc type %d hdl %d u16 0x%04X uuid %s",
			uuid_type, desc_hdl, (unsigned)uuid[0], hx);
	}
}

// Split the flat tables over the services by handle range and attach every descriptor
// to the characteristic of the same service whose value handle is the closest one
// below it (atsvr_ble.c:547-555 walks the same gap between characteristics).
static void disc_slice(void)
{
	for(int i = 0; i < g_disc.n_svcs; i++)
	{
		disc_service_ws_t* s = &g_disc.svcs[i];
		s->char_first = 0;
		s->char_count = 0;
		s->desc_first = 0;
		s->desc_count = 0;
		for(int c = 0; c < g_disc.n_chars; c++)
		{
			if(g_disc.chars[c].handle < s->start || g_disc.chars[c].handle > s->end) continue;
			if(!s->char_count) s->char_first = c;
			s->char_count++;
		}
		for(int d = 0; d < g_disc.n_descs; d++)
		{
			if(g_disc.descs[d].handle < s->start || g_disc.descs[d].handle > s->end) continue;
			if(!s->desc_count) s->desc_first = d;
			s->desc_count++;
		}
	}

	// Owner = the characteristic of the same service with the highest value handle below
	// the descriptor (atsvr_ble.c:547-555 keeps descriptors in the gap above a value handle
	// and stops two attributes before the next characteristic).
	for(int d = 0; d < g_disc.n_descs; d++)
	{
		int owner = -1;
		for(int s = 0; s < g_disc.n_svcs; s++)
		{
			disc_service_ws_t* ws = &g_disc.svcs[s];
			if(g_disc.descs[d].handle < ws->start || g_disc.descs[d].handle > ws->end) continue;
			for(int c = 0; c < g_disc.n_chars; c++)
			{
				if(g_disc.chars[c].handle < ws->start || g_disc.chars[c].handle > ws->end) continue;
				if(g_disc.chars[c].handle >= g_disc.descs[d].handle) continue;
				if(owner < 0 || g_disc.chars[c].handle > g_disc.chars[owner].handle) owner = c;
			}
			break;
		}
		if(owner < 0) continue;
		bt_gatt_char_t* ch = &g_disc.chars[owner];
		if(!ch->desc_count)
		{
			ch->desc_first = d;
			ch->desc_count = 1;
		}
		else if(d == (int)(ch->desc_first + ch->desc_count)) ch->desc_count++;
	}
}


// ---------------------------------------------------------------------------
// scan pause / resume: initiating a connection and the passive scan compete for
// the same radio time, so the scan is stopped while a link comes up and resumed
// from the tick (a resume right after the connection lands can fail with
// ERR_INVALID_STATE while the controller settles).
// ---------------------------------------------------------------------------
static void gatt_scan_pause(void)
{
	if(!g_bt_proxy.scan_active) return;
	if(g_bleScanActvIdx == 0xFF)
	{
		g_bt_proxy.scan_active = false;
		return;
	}
	ble_err_t ret = bk_ble_scan_stop(g_bleScanActvIdx, NULL);
	if(ret != ERR_SUCCESS)
	{
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: scan pause failed (err %d)", ret);
		return;
	}
	g_bleScanActvIdx = 0xFF;
	g_bt_proxy.scan_active = false;
}

static void gatt_scan_resume(void)
{
	if(!g_bt_proxy.scan_wanted) return;
	if(g_bt_proxy.scan_active) return;
	if(gatt_scan_blocked()) return;
	HAL_BTProxy_StartScan();
}

// ---------------------------------------------------------------------------
// operations
// ---------------------------------------------------------------------------
static void link_report_connected(gatt_link_t* l)
{
	l->state = LINK_CONNECTED;
	l->state_ms = g_timeMs;
	l->op_delivered = false;
	ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: GATT link %02X%02X%02X%02X%02X%02X connected, mtu %d",
		MAC2STRINV(l->bd), l->mtu);
	ESPHome_API_BT_OnConnection(l->address, true, l->mtu, 0);
	ESPHome_API_BT_OnConnectionsFreeChanged();
	// Nobody but us can start the SDP profile discovery: app_sdp.c:217-229 sdp_get_att_infor
	// posts APP_INIT_START_SDP only when it is called and app_ble_env.connections[].sdp_ing is
	// still 0, and app_task.c:1413 turns that message into sdp_discover_all_service(). Until
	// that happens the connection has an empty profile database - app_task.c:1103 sdp_common_cleanup()
	// already wiped the previous one when the connection ended - so app_sdp.c:70 sdp_svc_write_characteristic
	// answers INVALID_PARAM for every handle, which is exactly the "refused (not in profile
	// database)" cycle. Home Assistant keeps its gateway service table and after a reconnect it
	// writes without ever asking for the services again, so the read-out is armed here for
	// every connection, not only on the ESPHome service request.
	if(!l->services_pending)
	{
		l->services_pending = true;
		l->services_ms = g_timeMs;
		g_disc.link = (int)(l - g_links);
		disc_reset_ws();
		g_disc.last_change_ms = g_timeMs;
	}
}

// Release an INIT activity we own so the connection slot returns to UNKNOW_CONN_HDL and a
// later connect can use it again; without this the 1+1 pool stays exhausted for good, which
// is what turned every retry into the SDK's "unknow conn_idx:2" (app_ble_init.c:32-35).
// Which command is correct depends on the phase: appm_delete_initing accepts only
// APP_INIT_STATE_CREATED (app_ble_init.c:259), and once start_conn has been sent the
// activity is connecting, so appm_stop_connencting is the one to use (:226).
// This only records the intent: every bk_ble_* command is answered by a notice dispatched
// on the BLE app task, and that handler wants our mutex, so a command issued while we hold
// it (or, worse, from inside the notice callback) parks the stack and freezes everyone
// behind it. gatt_flush_deferred() runs the queued commands outside the lock.
// one pending entry each matches CFG_BLE_INIT_NUM = 1 / one link at a time here
static uint8_t g_pend_init_idx = IDX_NONE;
// which command the init slot still needs: 0 = it must be stopped first (we had sent start_conn
// and the activity sits in APP_INIT_STATE_CONECTTING), 1 = the delete is the next step
static uint8_t g_pend_init_step = 0;
static uint8_t g_pend_init_try = 0;
static uint8_t g_pend_conn_idx = IDX_NONE;

static void gatt_release_init(gatt_link_t* l)
{
	if(!bt_idx_valid(l->init_idx)) return;
	if(l->conn_phase)
	{
		g_pend_init_idx = l->init_idx;
		// conn_phase >= 2 means start_conn went out, so the activity is CONECTTING and
		// appm_delete_initing would refuse the delete (app_ble_init.c:259) - stop it first.
		g_pend_init_step = (l->conn_phase >= 2) ? 0 : 1;
	}
	l->init_idx = IDX_NONE;
	l->conn_phase = 0;
}

// a connect that will never become a connection: free the link, its queued operations
// and its activity slot, and tell ESPHome about it
static void gatt_connect_failed(gatt_link_t* l, int err)
{
	uint64_t address = l->address;
	gatt_release_init(l);
	link_flush(l, err);
	link_reset(l);
	gatt_scan_resume();
	ESPHome_API_BT_OnConnection(address, false, 0, err);
	ESPHome_API_BT_OnConnectionsFreeChanged();
}

// create_init and start_conn must not go out back to back. bk_ble_create_init (ble_ui.c:764)
// posts GAPM_CREATE_INIT_ACTIVITY and app_ble_run (app_ble.c:292) leaves the app task in
// APP_BLE_CMD_RUNNING until that command lands on the cmp event and app_ble_reset (:300)
// restores APP_BLE_READY; any bk_ble_* taken before that prints the SDK's "ble is not ready"
// and returns ERR_BLE_STATUS (ble_ui.c:808-811). appm_start_connecting additionally needs
// APP_INIT_STATE_CREATED (:148), so waiting for the create is required, not just polite.
//
// This runs WITHOUT our mutex and sends one command per call: it snapshots what it needs
// under the lock, issues the SDK command, then re-takes the lock to record the answer,
// checking that the link is still the same attempt. gatt_on_tick() must never call it.
static void gatt_connect_advance(void)
{
	uint8_t i = 0, phase = 0, init_idx = IDX_NONE, bd_type = 0;
	uint8_t bd[GAP_BD_ADDR_LEN] = {0};
	bool found = false;
	static uint8_t norady = 0;

	if(!gatt_lock()) return;
	// A connect parked on no activity because the slot was still being released takes its
	// activity here, once the queued stop / delete has finished. Without this the link sits in
	// LINK_CONNECTING with init_idx invalid, every snapshot below skips it, and the only end of
	// the attempt is the connect watchdog.
	if(g_pend_init_idx == IDX_NONE)
	{
		for(int pi = 0; pi < BT_PROXY_GATT_MAX_LINKS; pi++)
		{
			gatt_link_t* wl = &g_links[pi];
			if(wl->state != LINK_CONNECTING || bt_idx_valid(wl->init_idx)) continue;
			uint8_t nidx = app_ble_get_idle_conn_idx_handle(INIT_ACTV);
			if(!bt_idx_valid(nidx)) break;
			wl->init_idx = nidx;
			wl->conn_phase = 0;
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: init slot %d taken by parked connect %02X%02X%02X%02X%02X%02X",
				nidx, MAC2STRINV(wl->bd));
			break;
		}
	}
	bool ready = (app_ble_env_state_get() == OBK_APP_BLE_READY);
	for(i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		if(l->state != LINK_CONNECTING || l->conn_phase >= 2 || !bt_idx_valid(l->init_idx)) continue;
		found = true;
		phase = l->conn_phase;
		init_idx = l->init_idx;
		memcpy(bd, l->bd, sizeof(bd));
		bd_type = l->bd_type;
		break;
	}
	gatt_unlock();

	if(!found) return;
	if(!ready) return;
	if(app_ble_env_state_get() != OBK_APP_BLE_READY)
	{
		// The snapshot can go stale between the check and the call: the command we posted
		// last tick may still be running in the app task (status 2 CMD_RUNNING). Re-checking
		// here keeps us from getting the SDK's ERR_BLE_STATUS, and staying in this phase lets
		// the next tick try again; the connect watchdog still bounds the whole attempt.
		if((norady++ % 8) == 0) ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: BLE app busy, connect paused");
		return;
	}

	ble_err_t ret;
	if(phase == 0)
	{
		struct bd_addr peer;
		memset(peer.addr, 0, sizeof(peer.addr));
		memcpy(peer.addr, bd, GAP_BD_ADDR_LEN);
		// not an app-task command (ble_ui.c:785 has no readiness gate, appm_set_connect_dev_addr
		// only range-checks the index at app_ble_init.c:40-46): it still has to precede the create
		if(bk_ble_init_set_connect_dev_addr(init_idx, &peer, bd_type) != ERR_SUCCESS)
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: cannot keep peer address on init slot %d", init_idx);
			if(gatt_lock())
			{
				if(g_links[i].state == LINK_CONNECTING && g_links[i].init_idx == init_idx) gatt_connect_failed(&g_links[i], BK_GATT_ERR_BUSY);
				gatt_unlock();
			}
			return;
		}
#if (CFG_BLE_VERSION == BLE_VERSION_5_1)
		// 5.1 sets the connection parameters in the create: interval 96ms / latency 80ms /
		// supervision 500ms
		ret = bk_ble_create_init(init_idx, 0x60, 0x50, 500, NULL);
#else
		ret = bk_ble_create_init(init_idx, NULL);
#endif
	}
	else
	{
#if (CFG_BLE_VERSION == BLE_VERSION_5_1)
		bk_ble_init_set_conn_dev_timeout(init_idx, CONNECT_TIMEOUT_MS / 10);   // 10ms units
		ret = bk_ble_init_start_conn(init_idx, NULL);
#else
		// 5.2 carries the connection device timeout in start_conn itself
		ret = bk_ble_init_start_conn(init_idx, CONNECT_TIMEOUT_MS, NULL);
#endif
	}

	if(!gatt_lock()) return;
	gatt_link_t* l = &g_links[i];
	// the attempt may already have been dropped or replaced while the command was in flight
	if(l->state != LINK_CONNECTING || l->conn_phase != phase || l->init_idx != init_idx)
	{
		gatt_unlock();
		return;
	}
	if(ret == ERR_SUCCESS)
	{
		l->conn_phase = phase + 1;
		gatt_unlock();
		return;
	}
	if(ret == ERR_BLE_STATUS)
	{
		// ble_ui printed "ble is not ready": the app task was busy, nothing was consumed, so
		// retry the same phase on the next tick instead of failing the connect.
		if((norady++ % 8) == 0) ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: BLE app busy, connect paused");
		gatt_unlock();
		return;
	}
	ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: connect phase %d failed (err %d)", phase, ret);
	gatt_connect_failed(l, ret != ERR_CMD_RUN ? (int)ret : BK_GATT_ERR_BUSY);
	gatt_unlock();
}

static bool gatt_do_connect(gatt_cmd_bt_t* c)
{
	gatt_link_t* l = link_by_addr(c->address);
	if(l)
	{
		if(l->state == LINK_CONNECTED) ESPHome_API_BT_OnConnection(l->address, true, l->mtu, 0);
		else ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: connect already in progress for that address");
		return true;
	}
	if(gatt_scan_blocked())
	{
		ESPHome_API_BT_OnConnection(c->address, false, 0, BK_GATT_ERR_BUSY);
		return false;
	}
	l = NULL;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS && !l; i++) if(g_links[i].state == LINK_FREE) l = &g_links[i];
	if(!l)
	{
		ESPHome_API_BT_OnConnection(c->address, false, 0, BK_GATT_ERR_BUSY);
		return false;
	}

	link_reset(l);
	l->address = c->address;
	bt_addr_to_bd(c->address, l->bd);
	// ESPHome's address_type (api.proto BluetoothDeviceRequest field 4, max_value 4) is
	// 0 unset / 1 random / 2 static / 3 public / 4 connected; GAP takes GAP_REMOTE_ADDR_LE_*
	// (random 0, static 1, public 2, connected 3) - for the values we act on that is minus one.
	// A wrong ACL makes GAPM build a peer BD the phone can never answer, so the only thing that
	// ends the attempt is the connection device timeout.
	// The RTL build maps unset to PUBLIC; on Beken GAPM refuses that (the connect operation
	// comes back conidx:4,operation:0x64,status:0x40 and the app task is then left busy, which
	// is what produced the following "ble is not ready"). Unset therefore stays random - the
	// type the one attempt GAPM accepted was using.
	l->bd_type = (c->addr_type >= 2 && c->addr_type <= 4) ? (uint8_t)(c->addr_type - 1) : 0;
	l->state = LINK_CONNECTING;
	l->state_ms = g_timeMs;

	gatt_scan_pause();

	uint8_t idx = app_ble_get_idle_conn_idx_handle(INIT_ACTV);
	if(!bt_idx_valid(idx))
	{
		if(g_pend_init_idx != IDX_NONE)
		{
			// the slot is exactly the one our own disconnect is still freeing: the queued
			// stop_conn / delete pair runs on the task loop in gatt_flush_deferred() and lands
			// within a tick or two. Refusing the request here turned every reconnect attempt HA
			// made into a busy answer, and since the answers arrive faster than the release
			// finishes, HA gave up on the device. Park the attempt on no activity at all instead
			// (gatt_connect_advance() takes the slot as soon as it is idle); the connect
			// watchdog in gatt_on_tick() still bounds it because state_ms is left at the request.
			l->init_idx = IDX_NONE;
			l->conn_phase = 0;
			if(((uint32_t)(g_timeMs - l->state_ms)) < 2 * GATT_TICK_MS)
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: connect parked, init slot %d still being released",
					g_pend_init_idx);
			return true;
		}
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: no idle BLE INIT activity, CFG_BLE_INIT_NUM too small?");
		link_reset(l);
		gatt_scan_resume();
		ESPHome_API_BT_OnConnection(c->address, false, 0, BK_GATT_ERR_BUSY);
		return false;
	}
	l->init_idx = idx;
	l->conn_phase = 0;

	ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: connecting to %02X%02X%02X%02X%02X%02X (init slot %d)",
		MAC2STRINV(l->bd), idx);
	ESPHome_API_BT_OnConnectionsFreeChanged();
	// the peer address, the create and the start all go out through gatt_connect_advance():
	// no bk_ble_* command may be issued from this locked region, let alone from a notice
	// callback, and none of them belongs on the caller's thread either
	return true;
}

static void gatt_abort_conn(gatt_link_t* l)
{
	if(bt_idx_valid(l->conn_idx))
	{
		g_pend_conn_idx = l->conn_idx;
		return;
	}
	gatt_release_init(l);
}

// The single place bk_ble_* commands leave our code, always on the BT_GATT task and never
// under the mutex: a command issued while we hold the lock, or from inside a notice callback
// (the SDK dispatches notices on the app task, which then waits for that same lock and
// waits for its own queue), parks the BLE stack permanently and freezes the main thread
// behind HAL_BTProxy_GattGetAllocated.
static void gatt_flush_deferred(void)
{
	if(g_pend_conn_idx != IDX_NONE)
	{
		uint8_t ci = g_pend_conn_idx;
		g_pend_conn_idx = IDX_NONE;
		bk_ble_disconnect(ci);
	}

	if(g_pend_init_idx != IDX_NONE && app_ble_env_state_get() == OBK_APP_BLE_READY)
	{
		// Freeing the slot takes two commands in this order, and only the second one actually
		// frees it: stop_conn puts the initing activity back into APP_INIT_STATE_CREATED
		// (app_task.c:594) while actv_cnt.init_actv - the counter app_ble_get_idle_conn_idx_handle
		// (app_ble.c:182) checks - only drops on GAPM_DELETE_ACTIVITY (app_task.c:626). Clearing
		// the pending entry after the stop therefore leaks the INIT slot for good: every later
		// connect is refused with "no idle BLE INIT activity". So a stop success moves on to the
		// delete instead of finishing. Our state guess is not authoritative either way: the SDK's
		// own connection-device timeout handler can already have reset the activity to CREATED
		// (the rejected stop in the log: "BLE_INIT_STOP_CONN actv_idx:0,init_state:APP_INIT_STATE
		// _CREATED"), and a wrong command is refused outright ("conidx [0] is not created",
		// app_ble_init.c:275) - a refused step switches to the other command on the next tick.
		uint8_t ii = g_pend_init_idx;
		bool other = (g_pend_init_try >= 2);
		bool issue_stop = (g_pend_init_step == 0) != other;
		ble_err_t ret = issue_stop ? bk_ble_init_stop_conn(ii, NULL) : bk_ble_delete_init(ii, NULL);

		if(ret == ERR_SUCCESS)
		{
			if(issue_stop)
			{
				g_pend_init_step = 1;
				g_pend_init_try = 0;
			}
			else
			{
				g_pend_init_idx = IDX_NONE;
				g_pend_init_step = 0;
				g_pend_init_try = 0;
			}
		}
		else if(++g_pend_init_try < 4)
		{
			// leave it pending; the next tick asks again once the app task is idle
		}
		else
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: could not release init slot %d (err %d)", ii, (int)ret);
			g_pend_init_idx = IDX_NONE;
			g_pend_init_step = 0;
			g_pend_init_try = 0;
		}
	}

	if(g_disc.q_pending)
	{
		// the SDP read-out passes go into the BLE stack as well, so they run here and not
		// under the link table lock; everything the call needs is copied out first
		uint8_t ci = IDX_NONE;
		uint8_t kind = DISC_Q_NONE;
		uint16_t lo = 0;
		uint16_t hi = 0;
		bool issue = false;

		gatt_lock();
		g_disc.q_pending = false;
		gatt_link_t* l = link_of_disc();
		if(l && l->state == LINK_CONNECTED && l->services_pending && bt_idx_valid(l->conn_idx))
		{
			kind = g_disc.q_kind;
			if(kind == DISC_Q_SVC) ci = l->conn_idx;
			else
			{
				uint8_t svc = g_disc.q_index;
				if(svc < g_disc.n_svcs)
				{
					lo = g_disc.svcs[svc].start;
					hi = g_disc.svcs[svc].end;
					ci = l->conn_idx;
				}
				else kind = DISC_Q_NONE;
			}
			if(kind != DISC_Q_NONE)
			{
				g_disc.q_open = true;
				g_disc.q_ms = g_timeMs;
				issue = true;
			}
		}
		gatt_unlock();

		if(issue)
		{
			uint8_t err = kind == DISC_Q_SVC ? sdp_get_all_service(ci)
				: (kind == DISC_Q_CHAR ? sdp_get_all_char(ci, lo, hi) : sdp_get_all_desc(ci, lo, hi));
			if(err)
			{
				ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: SDP read-out %d refused on conn %d (err %d)", kind, ci, err);
				gatt_lock();
				g_disc.q_open = false;
				g_disc.q_fail++;
				gatt_unlock();
			}
		}
	}

	gatt_connect_advance();
}

// A write or a CCC subscription only reaches the phone when the profile accepts it by
// handle: app_sdp.c:70-131 first checks the connection handle and then looks the handle
// up in the database the profile built over the air for that connection; anything it does
// not recognise answers COMMON_BUF_ERR_INVALID_PARAM (= 1, common_buf.h:64) and no GATT
// command is posted at all - the caller sees an error, HA sees nothing because HA's
// write-without-response call already returned, and the value silently never changes.
// This tri-state gate names the reason and lets the transient ones wait instead of
// burning the request: 0 = accepted, 1 = transient, retry, 2 = no such handle on this
// connection, 3 = handle found but not writable with the property the profile has.
static int sdp_write_gate(gatt_link_t* l, uint16_t handle)
{
	uint8_t conhdl = app_ble_get_connhdl((int)l->conn_idx);
	if(conhdl == CONN_HDL_UNKNOWN || conhdl == CONN_HDL_USED) return 1;
	uint8_t ctype = 0;
	void* p = sdp_get_db_use_handle(l->conn_idx, handle, &ctype);
	if(!p)
	{
		// our own read-out of that database is still running, so the table of this
		// connection is not complete yet and the handle may simply not be in it so far
		if(l->services_pending) return 1;
		return 2;
	}
	if(ctype == SDP_ENTRY_VALUE)
	{
		const obk_prf_char_def_t* ch = (const obk_prf_char_def_t*)p;
		if(ch->val_hdl != handle) return 2;
		if(!(ch->prop & (SDP_PROP_WR | SDP_PROP_WC))) return 3;
	}
	return 0;
}

static bool gatt_do_op(gatt_link_t* l, gatt_cmd_bt_t* c)
{
	if(!bt_idx_valid(l->conn_idx))
	{
		ESPHome_API_BT_OnError(l->address, c->handle, BK_GATT_ERR_UNKNOWN);
		return false;
	}

	if(c->type == GATT_CMD_SERVICES)
	{
		// On 5.2 the profile discovers the table itself while the connection comes up and
		// keeps it in its SDP database; asking for it means reading that database back
		// through sdp_get_all_service / _char / _desc (app_sdp.c:347-379). Those calls
		// only work once the profile has closed discovery (app_sdp.c:202 tests sdp_end),
		// so the workspace is armed here and the passes run from the task loop tick.
		l->services_pending = true;
		l->services_ms = g_timeMs;
		g_disc.link = (int)(l - g_links);
		disc_reset_ws();
		g_disc.last_change_ms = g_timeMs;
		return true;
	}

	if(c->type == GATT_CMD_READ)
	{
		l->op_delivered = false;
#if (CFG_BLE_VERSION == BLE_VERSION_5_1)
		ble_err_t ret = bk_ble_read_service_data_by_handle_req(l->conn_idx, c->handle);
#else
		ble_err_t ret = bk_ble_read_service_data_by_handle_req(l->conn_idx, c->handle);
#endif
		if(ret != ERR_SUCCESS)
		{
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: read by handle %d failed (err %d)", c->handle, ret);
			ESPHome_API_BT_OnError(l->address, c->handle, ret != ERR_CMD_RUN ? (int)ret : BK_GATT_ERR_BUSY);
			return false;
		}
		return true;
	}

	if(c->type == GATT_CMD_WRITE)
	{
		l->op_delivered = false;
		int gate = sdp_write_gate(l, c->handle);
		// Home Assistant keeps the service / characteristic table it discovered once (its
		// gateway data) and right after a reconnect it writes straight away, before the SDP
		// profile of the new connection has finished its own over-the-air discovery: in a good
		// cycle the push db / app_init_end_sdp_handler lines land about a second after the
		// connection is made, and app_task.c:1103 sdp_common_cleanup() wiped that database
		// when the previous connection ended. Until then the handle simply is not in the
		// database yet, so holding the command is correct - it is the same write that lands a
		// moment later. Only a handle that is still unknown when the profile is done is a
		// real refusal.
		if((gate == 1 || gate == 2) && l->op_try < WRITE_WAIT_ATTEMPTS)
		{
			l->op_try++;
			l->op_retry_ms = g_timeMs;
			if(l->op_try == 1)
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: write to handle %d deferred, %s on conn %d",
					c->handle, gate == 1 ? "connection handle not settled" : "profile database not ready",
					l->conn_idx);
			return true;
		}
		if(gate == 2 || gate == 3)
		{
			l->op_try = 0;
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: write to handle %d refused (%s) on conn %d", c->handle,
				gate == 2 ? "not in profile database" : "no write permission", l->conn_idx);
			ESPHome_API_BT_OnError(l->address, c->handle, OBK_ATT_ERR_UNLIKELY);
			return false;
		}
		l->op_try = 0;
		// the SDP write request has no response / no-response variant, the ESPHome
		// flag only decides whether we may report the write back
		ble_err_t ret = bk_ble_write_service_data_req(l->conn_idx, c->handle, c->len, (uint8_t*)c->data);
		if(ret != ERR_SUCCESS)
		{
			l->op_try = 0;
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: write by handle %d failed (err %d)", c->handle, ret);
			ESPHome_API_BT_OnError(l->address, c->handle, ret != ERR_CMD_RUN ? (int)ret : BK_GATT_ERR_BUSY);
			return false;
		}
		l->op_delivered = true;
		if(!c->no_resp) ESPHome_API_BT_OnWrite(l->address, c->handle);
		return true;
	}

	if(c->type == GATT_CMD_NOTIFY)
	{
		l->op_delivered = false;
#if (CFG_BLE_VERSION == BLE_VERSION_5_1)
		// ntf_cfg: 1 = notify, 2 = indicate, 0 = unsubscribe. ESPHome has no
		// indicate/notify distinction, so subscribe always asks for notify.
		uint8_t accepted = appc_write_service_ntf_cfg_req(l->conn_idx, c->handle, c->enable ? 1 : 0, 0);
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: CCC write handle %d -> %d", c->handle, accepted);
		if(accepted)
		{
			l->op_delivered = true;
			if(c->enable) ESPHome_API_BT_OnNotifyAck(l->address, c->handle);
			return true;
		}
		ESPHome_API_BT_OnError(l->address, c->handle, OBK_ATT_ERR_UNLIKELY);
		return false;
#else
		ble_err_t ret = c->enable ? bk_ble_gattc_register_for_notify(l->conn_idx, c->handle)
			: bk_ble_gattc_unregister_for_notify_or_indicate(l->conn_idx, c->handle);
		if(ret != ERR_SUCCESS)
		{
			// the 5.2 wrappers report ERR_CMD_RUN when the CCC write itself failed
			ESPHome_API_BT_OnError(l->address, c->handle, ret != ERR_CMD_RUN ? (int)ret : BK_GATT_ERR_BUSY);
			return false;
		}
		l->op_delivered = true;
		if(c->enable) ESPHome_API_BT_OnNotifyAck(l->address, c->handle);
		return true;
#endif
	}

	return false;
}

static void link_kick(gatt_link_t* l)
{
	if(l->state != LINK_CONNECTED) return;
	if(l->active) return;
	gatt_cmd_bt_t* c = link_pop(l);
	if(!c) return;
	l->active = c;
	l->active_ms = g_timeMs;
	l->op_delivered = false;
	l->op_try = 0;
	if(!gatt_do_op(l, c)) link_op_done(l);
}

// ---------------------------------------------------------------------------
// tick / watchdogs
// ---------------------------------------------------------------------------
static void gatt_on_tick(void)
{
	if(!gatt_lock()) return;

	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		if(l->state == LINK_FREE) continue;
		uint32_t age = (uint32_t)(g_timeMs - l->state_ms);

		if(l->state == LINK_CONNECTING)
		{
			// commands are sent by gatt_flush_deferred() outside this lock; here we only
			// watch whether the sequence made progress. The grace is deliberate: the SDK
			// starts the same 20 s connection-device timeout in start_conn, and its own
			// timeout handler (app_init_con_dev_timerout_handler) plus the INIT_CONNECT_FAILED
			// notice arrive first, which is the path that can release the activity correctly.
			if(age < CONNECT_TIMEOUT_MS + CONNECT_GRACE_MS) continue;
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: connect timeout on %02X%02X%02X%02X%02X%02X", MAC2STRINV(l->bd));
			if(bt_idx_valid(l->conn_idx))
			{
				// the connection exists, tear it down and let the disconnect notice finish it
				gatt_abort_conn(l);
				l->state_ms = g_timeMs;
				l->state = LINK_DISCONNECTING;
				l->user_disconnect = true;
			}
			else
			{
				uint64_t address = l->address;
				// the initing activity may already exist without a connection: release it,
				// otherwise the slot stays occupied and no later connect can get one
				gatt_release_init(l);
				link_flush(l, BK_GATT_ERR_TIMEOUT);
				link_reset(l);
				gatt_scan_resume();
				ESPHome_API_BT_OnConnection(address, false, 0, BK_GATT_ERR_TIMEOUT);
				ESPHome_API_BT_OnConnectionsFreeChanged();
			}
			continue;
		}

		if(l->state == LINK_WAIT_MTU)
		{
			// Home Assistant waits for the connection response before it does anything else;
			// waiting for its connection-params request instead makes that wait about two seconds
			// and HA gives up, which is what the fast reason 0x3e (COMMON_ERROR_CONN_FAILED_TO_BE_EST)
			// reconnect churn looked like. The MTU of a fresh master connect is readable right
			// away, so ask on the first tick after the establishment notice and report; the
			// MTU_WAIT_MS fallback only covers a query that keeps failing.
			if(age >= GATT_TICK_MS)
			{
				uint16_t mtu = 0;
				if(bt_idx_valid(l->conn_idx) &&
				   bk_ble_get_con_mtu(l->conn_idx, &mtu) == ERR_SUCCESS && mtu >= 23)
				{
					l->mtu = mtu;
					link_report_connected(l);
					continue;
				}
			}
			if(age < MTU_WAIT_MS) continue;
			l->mtu = 23;
			uint16_t mtu = 0;
			if(bt_idx_valid(l->conn_idx))
			{
				if(bk_ble_get_con_mtu(l->conn_idx, &mtu) == ERR_SUCCESS && mtu >= 23) l->mtu = mtu;
			}
			link_report_connected(l);
			continue;
		}

		if(l->state == LINK_CONNECTED)
		{
			if(l->services_pending && g_disc.link == i)
			{
				// a pass that never reported means the stack dropped the query (the profile
				// was still discovering) or refused it: forget the open query so the next tick
				// can ask again, and bound the retries
				if(g_disc.q_open && (uint32_t)(g_timeMs - g_disc.q_ms) > DISC_PASS_MS)
				{
					ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: SDP read-out pass %d on link %d never reported",
						g_disc.q_kind, i);
					g_disc.q_open = false;
					g_disc.q_fail++;
				}
				disc_step(l);
				bool late = (uint32_t)(g_timeMs - l->services_ms) > DISC_TOTAL_MS;
				if(late || g_disc.q_fail >= 6 || g_disc.stage == DISC_DONE) disc_finish(l);
			}
			else if(l->active && !l->op_delivered && (uint32_t)(g_timeMs - l->active_ms) > OP_TIMEOUT_MS)
			{
				ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: operation %d timed out on link %d", l->active->type, i);
				if(l->active->type == GATT_CMD_SERVICES)
				{
					l->services_pending = false;
					disc_reset_ws();
					g_disc.link = -1;
					ESPHome_API_BT_OnError(l->address, 0, OBK_ATT_ERR_UNLIKELY);
				}
				else
				{
					ESPHome_API_BT_OnError(l->address, l->active->handle, OBK_ATT_ERR_UNLIKELY);
				}
				cmd_free(l->active);
				l->active = NULL;
			}
			// a write the profile gate told us to hold becomes due one tick later; re-running
			// the same command is what keeps an occasional write from silently not happening,
			// and WRITE_WAIT_ATTEMPTS plus the operation timeout above bound the loop.
			if(l->active && l->op_try && ((uint32_t)(g_timeMs - l->op_retry_ms)) >= WRITE_WAIT_MS)
			{
				if(!gatt_do_op(l, l->active)) link_op_done(l);
			}
			// also retries operations that hit a busy stack
			link_kick(l);
			continue;
		}

		if(l->state == LINK_DISCONNECTING)
		{
			if(age < CONNECT_TIMEOUT_MS) continue;
			uint64_t address = l->address;
			// no disconnect notice ever came for this link, so release the initing activity
			// ourselves; link_reset() drops init_idx and the slot would never be reusable again
			gatt_release_init(l);
			link_flush(l, OBK_ATT_ERR_UNLIKELY);
			link_reset(l);
			gatt_scan_resume();
			ESPHome_API_BT_OnConnection(address, false, 0, 0);
			ESPHome_API_BT_OnConnectionsFreeChanged();
			continue;
		}
	}

	gatt_unlock();
	gatt_scan_resume();
}

// ---------------------------------------------------------------------------
// BLE stack notices (they arrive on the BLE app task)
// ---------------------------------------------------------------------------
static void hal_bt_gatt_notice(ble_notice_t notice, void* param)
{
	if(!gatt_lock())
	{
		ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: dropping notice %d, link table busy", notice);
		return;
	}

	switch(notice)
	{
		case BLE_5_INIT_CONNECT_EVENT:
		case BLE_5_CONNECT_EVENT:
		{
			conn_ind_t* ci = (conn_ind_t*)param;
			gatt_link_t* l = link_by_addr(bt_bd_to_addr(ci->peer_addr));
			if(!l) l = link_by_conn_idx(ci->conn_idx);
			if(!l) l = link_sole_state(LINK_CONNECTING);
			if(!l)
			{
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: connect notice for an address we did not ask for");
				break;
			}
			if(l->state != LINK_CONNECTING) break;
			// for a master connect this notice carries the INIT slot index, not a separate
			// connection index: app_task.c:806-818 converts the GAPM task index back with
			// BLE_APP_INITING_GET_INDEX() and stores the connection in connections[init_idx],
			// so init_idx and conn_idx are the same slot. Do NOT release the initing activity
			// here even though the connect succeeded - the delete would end the connection that
			// was created through it (that is how reason 0x16 appeared). The release belongs to
			// the disconnect notice, where the connection is already gone.
			l->conn_idx = ci->conn_idx;
			l->state = LINK_WAIT_MTU;
			l->state_ms = g_timeMs;
			if(g_disc.link < 0)
			{
				g_disc.link = (int)(l - g_links);
				disc_reset_ws();
			}
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: GATT connection to %02X%02X%02X%02X%02X%02X established (conn %d)",
				MAC2STRINV(l->bd), l->conn_idx);
			break;
		}

		case BLE_5_INIT_DISCONNECT_EVENT:
		case BLE_5_DISCONNECT_EVENT:
		{
			discon_ind_t* di = (discon_ind_t*)param;
			gatt_link_t* l = link_by_conn_idx(di->conn_idx);
			if(!l && di->conn_idx != IDX_NONE) l = link_sole_state(LINK_DISCONNECTING);
			if(!l) l = link_sole_state(LINK_CONNECTING);
			if(!l)
			{
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: disconnect notice for a link we do not track (reason %d)", di->reason);
				break;
			}
			int err = l->user_disconnect ? 0 : (di->reason ? (int)di->reason : BK_GATT_ERR_UNKNOWN);
			uint64_t address = l->address;
			// on Beken a master-role connect is owned by its initing activity: the connection
			// lands in connections[init_idx] (app_task.c:818), so that activity is the only handle
			// we have on the slot and it stays occupied for the whole life of the connection.
			// Releasing it here, once the connection is gone, is what frees the INIT slot for the
			// next connect; releasing it while the connection is alive is what made GAPM end it
			// with reason 0x16 (COMMON_ERROR_CON_TERM_BY_LOCAL_HOST).
			gatt_release_init(l);
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: GATT link %02X%02X%02X%02X%02X%02X lost (reason %d)",
				MAC2STRINV(l->bd), di->reason);
			link_flush(l, OBK_ATT_ERR_UNLIKELY);
			if(g_disc.link == (int)(l - g_links))
			{
				g_disc.link = -1;
				disc_reset_ws();
			}
			link_reset(l);
			gatt_scan_resume();
			// HA routes a non-zero error field in BluetoothDeviceConnectionResponse to its
			// failed-connect path (that is what the INIT_CONNECT_FAILED notice below is for), and
			// then stops tracking the device, so a connection that simply dropped - GAPM reason 8,
			// peer removed - never reached HA as a lost connection. ESPHome's own proxy reports
			// every dropped connection with error 0 and lets the reconnect request restart the
			// cycle, so keep the GAPM reason in our log only.
			(void)err;
			ESPHome_API_BT_OnConnection(address, false, 0, 0);
			ESPHome_API_BT_OnConnectionsFreeChanged();
			break;
		}

		case BLE_5_INIT_CONNECT_FAILED_EVENT:
		{
			discon_ind_t* di = (discon_ind_t*)param;
			gatt_link_t* l = link_by_conn_idx(di->conn_idx);
			if(!l) l = link_sole_state(LINK_CONNECTING);
			if(!l)
			{
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: connect failed notice with no matching link");
				break;
			}
			uint64_t address = l->address;
			int err = di->reason ? (int)di->reason : BK_GATT_ERR_UNKNOWN;
			if(!bt_idx_valid(l->conn_idx)) gatt_release_init(l);
			link_flush(l, BK_GATT_ERR_TIMEOUT);
			link_reset(l);
			gatt_scan_resume();
			ESPHome_API_BT_OnConnection(address, false, 0, err);
			ESPHome_API_BT_OnConnectionsFreeChanged();
			break;
		}

		case BLE_5_MTU_CHANGE:
		{
			mtu_change_t* mc = (mtu_change_t*)param;
			gatt_link_t* l = link_by_conn_idx(mc->conn_idx);
			if(!l) l = link_sole_state(LINK_WAIT_MTU);
			if(!l) l = link_sole_state(LINK_CONNECTED);
			if(!l) break;
			l->mtu = mc->mtu_size;
			if(l->state == LINK_WAIT_MTU) link_report_connected(l);
			else ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: mtu of link %d is now %d", (int)(l - g_links), l->mtu);
			break;
		}

		case BLE_5_INIT_CONN_PARAM_UPDATE_REQ_EVENT:
		{
			conn_param_req_t* rq = (conn_param_req_t*)param;
			gatt_link_t* l = link_by_conn_idx(rq->conn_idx);
			if(!l) l = link_sole_state(LINK_CONNECTED);
			if(!l) l = link_sole_state(LINK_WAIT_MTU);
			if(!l) break;
			// 5.1 has no API to answer that request; the stack accepts its own parameters
			// on our behalf, so we only remember what the remote side asked for.
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: conn params requested on link %d: %d..%d latency %d supv %d",
				(int)(l - g_links), rq->intv_min, rq->intv_max, rq->latency, rq->time_out);
			break;
		}

		case BLE_5_INIT_CONN_PARAM_UPDATE_IND_EVENT:
			break;

		case BLE_5_READ_EVENT:
		{
			read_req_t* rr = (read_req_t*)param;
			gatt_link_t* l = link_by_conn_idx(rr->conn_idx);
			if(!l) l = link_of_disc();
			if(!l || !l->active || l->active->type != GATT_CMD_READ || l->op_delivered) break;
			if(rr->value && rr->length)
			{
				ESPHome_API_BT_OnRead(l->address, l->active->handle, rr->value, rr->length);
				l->op_delivered = true;
			}
			break;
		}

		case BLE_5_WRITE_EVENT:
		{
			write_req_t* wr = (write_req_t*)param;
			gatt_link_t* l = link_by_conn_idx(wr->conn_idx);
			if(!l) l = link_of_disc();
			if(!l || !l->active || l->active->type != GATT_CMD_WRITE) break;
			l->op_delivered = true;
			break;
		}

		case BLE_5_SDP_REGISTER_FAILED:
		{
			gatt_link_t* l = link_of_disc();
			if(!l)
			{
				l = link_sole_state(LINK_CONNECTED);
				if(!l) l = link_sole_state(LINK_WAIT_MTU);
			}
			if(!l) break;
			// the SDP profile could not be registered on the stack: the read-out is dead
			ADDLOG_ERROR(LOG_FEATURE_GENERAL, "BTProxy: SDP registration failed");
			if(l->services_pending) disc_finish(l);
			else g_disc.link = -1;
			link_kick(l);
			break;
		}

		case BLE_5_GAP_CMD_CMP_EVENT:
		{
			ble_cmd_cmp_evt_t* ce = (ble_cmd_cmp_evt_t*)param;
			if(ce->status)
			{
				gatt_link_t* l = link_by_conn_idx(ce->conn_idx);
				if(!l) break;
				ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: gap command %d on link %d finished with status %d",
					ce->cmd, (int)(l - g_links), ce->status);
			}
			break;
		}
	}

	gatt_unlock();
}

// ---------------------------------------------------------------------------
// SDP profile callbacks (also on the BLE app task)
// ---------------------------------------------------------------------------
// ble_5_2 reports value reads, notification events and discovery results through the
// SDP notices (app_sdp.c:60 stores this, sdp_common.c:231/250/322/364/392/396 call it).
// The app_sdp_charac / app_sdp_char pair we used before are only invoked by the ble_5_1
// profile and by the BK7231N client build, which is why no value ever reached ESPHome.
static void bt_sdp_notice_cb(enum OBK_SDP_NOTICE notice, void* param)
{
	if(notice == SDP_DISCOVER_SVR_DONE)
	{
		if(!gatt_lock()) return;
		if(g_disc.link >= 0 && !g_disc.db_ready)
		{
			g_disc.db_ready = true;
			g_disc.db_ready_ms = g_timeMs;
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: SDP database ready for link %d", g_disc.link);
		}
		gatt_unlock();
		return;
	}

	const obk_sdp_event_t* ev = (const obk_sdp_event_t*)param;
	if(!ev) return;

	if(!gatt_lock()) return;

	gatt_link_t* l = link_by_cb_index((uint8_t)ev->con_idx);
	if(!l)
	{
		gatt_unlock();
		return;
	}

	switch(notice)
	{
		case SDP_CHARAC_READ:
			if(l->active && l->active->type == GATT_CMD_READ)
			{
				ESPHome_API_BT_OnRead(l->address, ev->hdl, ev->value, ev->value_length);
				l->op_delivered = true;
			}
			else
			{
				// the profile re-reads values on its own (sdp_att_val_cb, sdp_common.c:342)
				ESPHome_API_BT_OnRead(l->address, ev->hdl, ev->value, ev->value_length);
			}
			break;

		case SDP_CHARAC_NOTIFY_EVENT:
		case SDP_CHARAC_INDICATE_EVENT:
			ESPHome_API_BT_OnNotifyData(l->address, ev->hdl, ev->value, ev->value_length);
			break;

		case SDP_CHARAC_READ_DONE:
			if(l->active && l->active->type == GATT_CMD_READ)
			{
				if(!l->op_delivered) ESPHome_API_BT_OnRead(l->address, l->active->handle, NULL, 0);
				l->op_delivered = true;
			}
			break;

		case SDP_CHARAC_WRITE_DONE:
			l->op_delivered = true;
			break;

		case SDP_DISCOVER_SVR:
			g_disc.last_change_ms = g_timeMs;
			break;
	}

	if(l->active && l->op_delivered && l->active->type != GATT_CMD_SERVICES) link_op_done(l);

	gatt_unlock();
}

// The database read-out comes back here: one call per service / characteristic /
// descriptor of the handle range we asked for, closed by SDP_ATT_COMPLETE
// (app_sdp.c:284-345). con_idx is the index we passed to sdp_get_all_*, so it belongs
// to the single link that owns the table; no further lookup is needed.
static void bt_sdp_disc_cb(uint8_t con_idx, enum OBK_SDP_ATT type, void* param)
{
	(void)con_idx;

	if(!gatt_lock()) return;

	if(!link_of_disc())
	{
		gatt_unlock();
		return;
	}

	switch(type)
	{
		case SDP_ATT_GET_SVR_UUID_ALL:
		{
			// param is the whole database entry, the service is its first member
			const obk_sdp_db_t* db = (const obk_sdp_db_t*)param;
			if(db) disc_add_svc(&db->svc, g_disc.svc_seen++);
			break;
		}
		case SDP_ATT_GET_ATT_UUID_ALL:
		{
			const obk_prf_char_def_t* ch = (const obk_prf_char_def_t*)param;
			if(ch) disc_add_char(ch->uuid, ch->uuid_type, ch->val_hdl, ch->prop);
			break;
		}
		case SDP_ATT_GET_ATT_DESC_UUID_ALL:
		{
			const obk_prf_desc_def_t* de = (const obk_prf_desc_def_t*)param;
			if(de) disc_add_desc(de->uuid, de->uuid_type, de->desc_hdl);
			break;
		}
		case SDP_ATT_COMPLETE:
			g_disc.q_open = false;
			g_disc.last_change_ms = g_timeMs;
			break;
		case SDP_ATT_ERROR:
			g_disc.q_open = false;
			if(++g_disc.q_fail >= 6) g_disc.stage = DISC_DONE;
			break;
		default:
			break;
	}

	gatt_unlock();
}

// ---------------------------------------------------------------------------
// the GATT task
// ---------------------------------------------------------------------------
static void gatt_handle_cmd(gatt_cmd_bt_t* c)
{
	if(!gatt_lock())
	{
		cmd_free(c);
		return;
	}

	switch(c->type)
	{
		case GATT_CMD_CONNECT:
			gatt_do_connect(c);
			break;

		case GATT_CMD_DISCONNECT:
		{
			gatt_link_t* l = link_by_addr(c->address);
			if(!l)
			{
				ESPHome_API_BT_OnConnection(c->address, false, 0, 0);
				break;
			}
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: disconnect requested by the driver for %02X%02X%02X%02X%02X%02X (state %d, services %d)",
				MAC2STRINV(l->bd), l->state, l->services_pending);
			l->user_disconnect = true;
			l->state = LINK_DISCONNECTING;
			l->state_ms = g_timeMs;
			gatt_abort_conn(l);
			break;
		}

		case GATT_CMD_DISCONNECT_ALL:
		{
			ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: disconnect-all requested by the driver");
			for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
			{
				gatt_link_t* l = &g_links[i];
				if(l->state == LINK_FREE) continue;
				l->user_disconnect = true;
				l->state = LINK_DISCONNECTING;
				l->state_ms = g_timeMs;
				gatt_abort_conn(l);
			}
			break;
		}

		case GATT_CMD_SERVICES:
		case GATT_CMD_READ:
		case GATT_CMD_WRITE:
		case GATT_CMD_NOTIFY:
		{
			gatt_link_t* l = link_by_addr(c->address);
			if(!l)
			{
				ESPHome_API_BT_OnError(c->address, c->handle, 0);
				break;
			}
			if(l->state != LINK_CONNECTED)
			{
				if(!link_push(l, c))
				{
					c = NULL;
					ESPHome_API_BT_OnError(l->address, 0, BK_GATT_ERR_BUSY);
					break;
				}
				c = NULL;
				link_kick(l);
				break;
			}
			if(!link_push(l, c))
			{
				c = NULL;
				ESPHome_API_BT_OnError(l->address, 0, BK_GATT_ERR_BUSY);
				break;
			}
			c = NULL;
			link_kick(l);
			break;
		}
	}

	gatt_unlock();
}

static void hal_gatt_task(void* arg)
{
	(void)arg;
	for(;;)
	{
		gatt_cmd_bt_t* c = NULL;
		if(xQueueReceive(g_gatt_q, &c, pdMS_TO_TICKS(GATT_TICK_MS)))
		{
			if(c) gatt_handle_cmd(c);
		}
		gatt_on_tick();
		// outside the mutex: this is where the queued SDK commands and the next connect
		// phase actually go out
		gatt_flush_deferred();
	}
}

static void hal_bt_gatt_init(void)
{
	g_disc.link = -1;
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		link_reset(&g_links[i]);
	}
	if(!g_gatt_mx) g_gatt_mx = xSemaphoreCreateMutex();
	if(!g_gatt_q) g_gatt_q = xQueueCreate(GATT_CMD_QUEUE_LEN, sizeof(gatt_cmd_bt_t*));
	if(!g_bt_proxy.task_handle)
	{
		xTaskCreate(hal_gatt_task, "BT_GATT", 2048, NULL, 1, &g_bt_proxy.task_handle);
	}

	// the SDP profile is what carries discovery, reads and notifications on BK:
	// filtration off means "report every service", not just the filtered table.
	app_sdp_service_filtration(0);
	sdp_set_notice_cb(bt_sdp_notice_cb);
	sdp_set_discovery_svc_cb(bt_sdp_disc_cb);
}

static void hal_bt_gatt_deinit(void)
{
	gatt_cmd_bt_t* c = gatt_cmd_new(GATT_CMD_DISCONNECT_ALL, 0, 0, 0, NULL);
	if(c && g_gatt_q && xQueueSend(g_gatt_q, &c, 0) != pdTRUE) cmd_free(c);
}

static bool gatt_post(gatt_cmd_bt_t* c)
{
	if(!c) return false;
	if(!g_gatt_q)
	{
		cmd_free(c);
		return false;
	}
	if(xQueueSend(g_gatt_q, &c, 0) == pdTRUE) return true;
	cmd_free(c);
	return false;
}

// ---------------------------------------------------------------------------
// public entry points - they only build a command and hand it to the task
// ---------------------------------------------------------------------------
bool HAL_BTProxy_GattConnect(uint64_t address, uint8_t address_type)
{
	if(!g_gatt_q) return false;
	gatt_cmd_bt_t* c = gatt_cmd_new(GATT_CMD_CONNECT, address, 0, 0, NULL);
	if(!c) return false;
	c->addr_type = address_type;
	return gatt_post(c);
}

bool HAL_BTProxy_GattDisconnect(uint64_t address)
{
	if(!g_gatt_q) return false;
	return gatt_post(gatt_cmd_new(GATT_CMD_DISCONNECT, address, 0, 0, NULL));
}

bool HAL_BTProxy_GattGetServices(uint64_t address)
{
	if(!g_gatt_q) return false;
	return gatt_post(gatt_cmd_new(GATT_CMD_SERVICES, address, 0, 0, NULL));
}

bool HAL_BTProxy_GattRead(uint64_t address, uint16_t handle)
{
	if(!g_gatt_q) return false;
	return gatt_post(gatt_cmd_new(GATT_CMD_READ, address, handle, 0, NULL));
}

bool HAL_BTProxy_GattWrite(uint64_t address, uint16_t handle, bool response, const uint8_t* data, uint16_t len)
{
	if(!g_gatt_q) return false;
	gatt_cmd_bt_t* c = gatt_cmd_new(GATT_CMD_WRITE, address, handle, len, data);
	if(!c) return false;
	c->no_resp = response ? 0 : 1;
	return gatt_post(c);
}

bool HAL_BTProxy_GattNotify(uint64_t address, uint16_t handle, bool enable)
{
	if(!g_gatt_q) return false;
	gatt_cmd_bt_t* c = gatt_cmd_new(GATT_CMD_NOTIFY, address, handle, 0, NULL);
	if(!c) return false;
	c->enable = enable ? 1 : 0;
	return gatt_post(c);
}

void HAL_BTProxy_GattDisconnectAll(void)
{
	gatt_cmd_bt_t* c = gatt_cmd_new(GATT_CMD_DISCONNECT_ALL, 0, 0, 0, NULL);
	if(c && g_gatt_q && xQueueSend(g_gatt_q, &c, 0) != pdTRUE) cmd_free(c);
}

int HAL_BTProxy_GattGetAllocated(uint64_t* allocated, int max, int* limit)
{
	int n = 0;
	if(!gatt_lock())
	{
		for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS && n < max; i++)
		{
			if(g_links[i].state != LINK_FREE) allocated[n++] = g_links[i].address;
		}
	}
	else
	{
		for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS && n < max; i++)
		{
			if(g_links[i].state != LINK_FREE) allocated[n++] = g_links[i].address;
		}
		gatt_unlock();
	}
	if(limit) *limit = BT_PROXY_GATT_MAX_LINKS;
	return n;
}

int HAL_BTProxy_GattGetLinkState(void)
{
	int st = 0;
	if(gatt_lock())
	{
		for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
		{
			if(g_links[i].state == LINK_CONNECTED) st = 2;
			else if(g_links[i].state != LINK_FREE && st < 2) st = 1;
		}
		gatt_unlock();
	}
	return st;
}

// Diagnostics (BTProxyStatus). Values may be a tick stale, this never blocks.
void HAL_BTProxy_LogStatus(void)
{
	ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: init %d scan want %d running %d pkts %d drop %d disc %d chars %d",
		g_bt_proxy.init_done, g_bt_proxy.scan_wanted, g_bt_proxy.scan_active,
		g_bt_proxy.scan_total_packets, g_bt_proxy.scan_dropped_packets, g_disc.link, g_disc.n_chars);
	ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: sdp index offset %d", g_sdp_idx_offset);
	for(int i = 0; i < BT_PROXY_GATT_MAX_LINKS; i++)
	{
		gatt_link_t* l = &g_links[i];
		ADDLOG_INFO(LOG_FEATURE_GENERAL, "BTProxy: link %d state %d init %d conn %d addr %02X%02X%02X%02X%02X%02X mtu %d q %d active %d age %d",
			i, l->state, l->init_idx, l->conn_idx, MAC2STRINV(l->bd), l->mtu, l->q_count,
			l->active ? (int)l->active->type : 0, (int)(g_timeMs - l->state_ms));
	}
}

#endif // ENABLE_BT_PROXY_GATT

#endif

#endif
