/*
 * Step 9 of the PCIe survey (pcie=9): the exchange with the WCN7850 firmware's service (WLFW, QMI service 69)
 * that ath12k's qmi.c makes before the rest of the driver touches the chip, in its order and with its values for
 * this chip. A STAND-IN: it is here to learn from the
 * phone whether this firmware takes ath12k's messages, which board data file is this phone's and what memory the
 * firmware asks for, before ath12k's own qmi.c is made to run.
 *
 *   - the PHY capability (number of radios, board id), the indications wanted, the host capability;
 *   - the memory the firmware asks for (REQUEST_MEM): the region types ath12k serves, from the memory below 4 GB;
 *   - once it says FW_MEM_READY: the target capability (chip, board id, firmware build), the regulatory database
 *     (fw/regdb.bin), the board data (fw/bdwlan.eNN, NN the board id in hex, or fw/bdwlan.elf when the firmware
 *     gives none: Android's cnss2 names them so) and the M3 image (fw/phy_ucode20.elf, Android's phy_ucode for
 *     hardware 2.0) placed in that memory;
 *   - with pcie_qdss=1 the QDSS trace configuration (fw/qdss_trace_config_v2.cfg), which cnss2 sends right after
 *     the M3 information: with cnss2's feature list (pcie_features=6) the firmware sends FW_READY only after it.
 *   - FW_READY awaited. With pcie_mission=1 also what ath12k_qmi_firmware_start() sends then: the logging, the
 *     configuration (copy engines and services, without the shadow registers, which ath12k works out from its
 *     rings) and the mode "mission". With pcie_mission=7 instead the first half of Android cnss2's cold-boot
 *     calibration: the calibration report, the mode "calibration", the CAL_DONE indication awaited, the mode "off".
 *
 * pcie_sleep_clock=internal sends the bits ath12k sends for this chip on laptops (internal sleep clock, host C
 * state, PCIe global reset); without it the host capability says nothing about the sleep clock, as on a
 * Qualcomm platform. The message descriptions are ath12k's, put into the build by tools/mk-wlfw-ath12k.sh; without
 * them this compiles to a line that says so.
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <machine/limits.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/annibale_qmi.h>
#include <sys/systm.h>
#include "mhi_pcie_private.h"

#define printf mhi_pcie_say

#if !__has_include("annibale_wlfw_ath12k.h")

void
mhi_pcie_wlfw(void)
{
	printf("pcie: step 9: not built in: ath12k's message descriptions were not there when this kernel was built "
	    "(tools/mk-wlfw-ath12k.sh, then build again)\n");
}

/* No wlfw header: mhi_pcie_fw.c still references this, so provide an empty fallback. */
unsigned
mhi_pcie_fw_segments(struct mhi_fw_segment *out, unsigned max)
{
	(void)out;
	(void)max;
	return 0;
}

#else

#define ANNIBALE_QMI_NO_KERNEL_CONNECT
#include "annibale_wlfw_ath12k.h"

extern const uint8_t *annibale_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

#define ATH12K_FIRMWARE_MODE_NORMAL     0       /* core.h: the mode "mission" */
#define WLFW_MODE_OFF                   4
#define WLFW_MODE_CALIBRATION           7

/* the host iova window cnss2 declares on this phone (sm8750-cnss.dtsi) and the one mhi_pcie_fw.c's
 * stage-1 translation maps the card's memory into with pcie_iova=1 */
#define WCN_HOST_DDR_START      0x18000000ULL
#define WCN_HOST_DDR_SIZE       0x98010000ULL

/* cnss2's cold-boot calibration messages, which ath12k does not have (the WLFW interface's calibration report and
 * CAL_DONE indication): of the report only the download size is sent, the size of the CALDB segment given to the
 * firmware, as cnss2 sends it (8454144 bytes on this phone, the segment of type 4) */
#define WLFW_CAL_REPORT_REQ             0x0026
#define WLFW_CAL_REPORT_REQ_MAX_LEN     43
#define WLFW_CAL_DONE_IND               0x003e
#define WLFW_QDSS_CONFIG_REQ            0x0044
#define WLFW_QDSS_CONFIG_REQ_MAX_LEN    6167
#define WLFW_MAX_DATA_SIZE              6144

struct cal_report_req {
	uint32_t meta_data_len;
	uint32_t meta_data[5];
	uint8_t download_size_valid;
	uint64_t download_size;
};
struct qdss_config_req {
	uint8_t total_size_valid;
	uint32_t total_size;
	uint8_t seg_id_valid;
	uint32_t seg_id;
	uint8_t data_valid;
	uint32_t data_len;
	uint8_t data[WLFW_MAX_DATA_SIZE];
	uint8_t end_valid;
	uint8_t end;
};
struct result_only {
	struct qmi_response_type_v01 resp;
};
struct cal_done_ind {
	char unused;
};

static const struct qmi_elem_info cal_report_req_ei[] = {
	{ .data_type = QMI_DATA_LEN, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY, .tlv_type = 0x01,
	  .offset = offsetof(struct cal_report_req, meta_data_len) },
	{ .data_type = QMI_SIGNED_4_BYTE_ENUM, .elem_len = 5, .elem_size = sizeof(uint32_t), .array_type = VAR_LEN_ARRAY,
	  .tlv_type = 0x01, .offset = offsetof(struct cal_report_req, meta_data) },
	{ .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY, .tlv_type = 0x12,
	  .offset = offsetof(struct cal_report_req, download_size_valid) },
	{ .data_type = QMI_UNSIGNED_8_BYTE, .elem_len = 1, .elem_size = sizeof(uint64_t), .array_type = NO_ARRAY,
	  .tlv_type = 0x12, .offset = offsetof(struct cal_report_req, download_size) },
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};
static const struct qmi_elem_info qdss_config_req_ei[] = {
	{ .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY, .tlv_type = 0x10,
	  .offset = offsetof(struct qdss_config_req, total_size_valid) },
	{ .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
	  .tlv_type = 0x10, .offset = offsetof(struct qdss_config_req, total_size) },
	{ .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY, .tlv_type = 0x11,
	  .offset = offsetof(struct qdss_config_req, seg_id_valid) },
	{ .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
	  .tlv_type = 0x11, .offset = offsetof(struct qdss_config_req, seg_id) },
	{ .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY, .tlv_type = 0x12,
	  .offset = offsetof(struct qdss_config_req, data_valid) },
	{ .data_type = QMI_DATA_LEN, .elem_len = 1, .elem_size = sizeof(uint16_t), .array_type = NO_ARRAY, .tlv_type = 0x12,
	  .offset = offsetof(struct qdss_config_req, data_len) },
	{ .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = WLFW_MAX_DATA_SIZE, .elem_size = sizeof(uint8_t),
	  .array_type = VAR_LEN_ARRAY, .tlv_type = 0x12, .offset = offsetof(struct qdss_config_req, data) },
	{ .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY, .tlv_type = 0x13,
	  .offset = offsetof(struct qdss_config_req, end_valid) },
	{ .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
	  .tlv_type = 0x13, .offset = offsetof(struct qdss_config_req, end) },
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};
static const struct qmi_elem_info result_only_ei[] = {
	{ .data_type = QMI_STRUCT, .elem_len = 1, .elem_size = sizeof(struct qmi_response_type_v01), .array_type = NO_ARRAY,
	  .tlv_type = 0x02, .offset = offsetof(struct result_only, resp), .ei_array = qmi_response_type_v01_ei },
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};
static const struct qmi_elem_info cal_done_ind_ei[] = {
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};

static bool pgshap_on;
static struct qmi_handle handle;
static struct {
	volatile bool server, gone, mem_requested, mem_ready, ready, cal_done;
	uint64_t began;
	uint32_t segments;
	struct qmi_wlanfw_mem_seg_s_v01 segment[ATH12K_QMI_WLANFW_MAX_NUM_MEM_SEG_V01];
} wlfw;

static uint64_t
now_ms(void)
{
	uint64_t nanoseconds;

	absolutetime_to_nanoseconds(mach_absolute_time(), &nanoseconds);
	return nanoseconds / NSEC_PER_MSEC;
}

static bool
wait_for(volatile bool *flag, uint32_t ms)
{
	for (uint64_t start = now_ms(); !*flag && !wlfw.gone && now_ms() - start < ms;) {
		assert_wait_timeout((event_t)&wlfw, THREAD_UNINT, 5, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
	}
	return *flag;
}

static int
wlfw_new_server(struct qmi_handle *qmi, struct qmi_service *service)
{
	int error = annibale_qmi_connect(qmi->sock, service->node, service->port);

	printf("pcie: step 9: the service is at node %u port %u (version %u, instance %u)%s\n", service->node, service->port,
	    service->version, service->instance, error ? ": cannot be connected to" : "");
	wlfw.server = error == 0;
	return error;
}

static void
wlfw_del_server(__unused struct qmi_handle *qmi, struct qmi_service *service)
{
	printf("pcie: step 9: the service at node %u port %u has gone\n", service->node, service->port);
	wlfw.gone = true;
}

static void
wlfw_request_mem(__unused struct qmi_handle *qmi, __unused struct sockaddr_qrtr *sq, __unused struct qmi_txn *txn,
    const void *decoded)
{
	const struct qmi_wlanfw_request_mem_ind_msg_v01 *message = decoded;

	wlfw.segments = MIN(message->mem_seg_len, ATH12K_QMI_WLANFW_MAX_NUM_MEM_SEG_V01);
	memcpy(wlfw.segment, message->mem_seg, sizeof(wlfw.segment[0]) * wlfw.segments);
	printf("pcie: step 9: +%llu ms: the firmware asks for %u memory segments\n", now_ms() - wlfw.began, wlfw.segments);
	wlfw.mem_requested = true;
}

static void
wlfw_mem_ready(__unused struct qmi_handle *qmi, __unused struct sockaddr_qrtr *sq, __unused struct qmi_txn *txn,
    __unused const void *decoded)
{
	printf("pcie: step 9: +%llu ms: the firmware indicates FW_MEM_READY\n", now_ms() - wlfw.began);
	wlfw.mem_ready = true;
}

static void
wlfw_ready(__unused struct qmi_handle *qmi, __unused struct sockaddr_qrtr *sq, __unused struct qmi_txn *txn,
    __unused const void *decoded)
{
	printf("pcie: step 9: +%llu ms: the firmware indicates FW_READY\n", now_ms() - wlfw.began);
	wlfw.ready = true;
}

static void
wlfw_cal_done(__unused struct qmi_handle *qmi, __unused struct sockaddr_qrtr *sq, __unused struct qmi_txn *txn,
    __unused const void *decoded)
{
	printf("pcie: step 9: +%llu ms: the firmware indicates CAL_DONE\n", now_ms() - wlfw.began);
	wlfw.cal_done = true;
}

static const struct qmi_ops wlfw_ops = { .new_server = wlfw_new_server, .del_server = wlfw_del_server };
/*
 * cnss2 enables the pin connect result indication too, and the firmware reports it right after
 * it takes the mode calibration (Android: 176 ms later). Its arrival is the visible sign that
 * the calibration really started; without the indication enabled that sign is lost.
 */
struct pin_result_ind {
    uint8_t pwr_pin_result_valid;
    uint32_t pwr_pin_result;
    uint8_t phy_io_pin_result_valid;
    uint32_t phy_io_pin_result;
    uint8_t rf_pin_result_valid;
    uint32_t rf_pin_result;
};

static const struct qmi_elem_info pin_result_ind_ei[] = {
    { .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x01, .offset = offsetof(struct pin_result_ind, pwr_pin_result_valid) },
    { .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
      .tlv_type = 0x01, .offset = offsetof(struct pin_result_ind, pwr_pin_result) },
    { .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x02, .offset = offsetof(struct pin_result_ind, phy_io_pin_result_valid) },
    { .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
      .tlv_type = 0x02, .offset = offsetof(struct pin_result_ind, phy_io_pin_result) },
    { .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x03, .offset = offsetof(struct pin_result_ind, rf_pin_result_valid) },
    { .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
      .tlv_type = 0x03, .offset = offsetof(struct pin_result_ind, rf_pin_result) },
    { .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};

static void
wlfw_pin_result(__unused struct qmi_handle *qmi, __unused struct sockaddr_qrtr *sq, __unused struct qmi_txn *txn,
    __unused const void *message)
{
	if (pgshap_on) {
		printf("CALTRACE pin_result t=%llu\n", now_ms());
	}
    printf("pcie: step 9: +%llu ms: the firmware reports the pin connect result\n", now_ms() - wlfw.began);
}

static const struct qmi_msg_handler wlfw_handlers[] = {
	{ QMI_INDICATION, QMI_WLFW_REQUEST_MEM_IND_V01, qmi_wlanfw_request_mem_ind_msg_v01_ei,
	  sizeof(struct qmi_wlanfw_request_mem_ind_msg_v01), wlfw_request_mem },
	{ QMI_INDICATION, QMI_WLFW_FW_MEM_READY_IND_V01, qmi_wlanfw_mem_ready_ind_msg_v01_ei,
	  sizeof(struct qmi_wlanfw_fw_mem_ready_ind_msg_v01), wlfw_mem_ready },
	{ QMI_INDICATION, QMI_WLFW_FW_READY_IND_V01, qmi_wlanfw_fw_ready_ind_msg_v01_ei,
	  sizeof(struct qmi_wlanfw_fw_ready_ind_msg_v01), wlfw_ready },
	{ QMI_INDICATION, WLFW_CAL_DONE_IND, cal_done_ind_ei, sizeof(struct cal_done_ind), wlfw_cal_done },
    { QMI_INDICATION, 0x002C, pin_result_ind_ei, sizeof(struct pin_result_ind), wlfw_pin_result },
	{ 0 },
};

/* One request and its reply, the way each of qmi.c's goes; `reply` starts with the result. True: success. */
static bool
ask(const char *what, int message, size_t largest, const struct qmi_elem_info *request_ei, const void *request,
    const struct qmi_elem_info *reply_ei, void *reply, bool quiet)
{
	const struct qmi_response_type_v01 *result = reply;
	struct qmi_txn txn;
	uint64_t began = now_ms();
	int ret;

	ret = qmi_txn_init(&handle, &txn, reply_ei, reply);
	if (ret >= 0) {
		ret = qmi_send_request(&handle, NULL, &txn, message, largest, request_ei, request);
		if (pgshap_on && message == QMI_WLANFW_WLAN_MODE_REQ_V01) {
			printf("CALTRACE send t=%llu %s rc=%d\n", now_ms(), what, ret);
		}
		if (ret < 0) {
			qmi_txn_cancel(&txn);
		} else {
			ret = annibale_qmi_txn_wait_ms(&txn, ATH12K_QMI_WLANFW_TIMEOUT_MS);
		}
	}
	if (ret >= 0 && result->result == QMI_RESULT_SUCCESS_V01) {
		if (!quiet) {
			printf("pcie: step 9: %s (message %#x): success after %llu ms\n", what, message, now_ms() - began);
		}
		return true;
	}
	if (ret < 0) {
		printf("pcie: step 9: %s (message %#x): no answer that can be read: %d after %llu ms\n", what, message, ret,
		    now_ms() - began);
	} else {
		printf("pcie: step 9: %s (message %#x): refused, result %u error %u after %llu ms\n", what, message,
		    result->result, result->error, now_ms() - began);
	}
	return false;
}

/* a file of fw/ to the firmware in pieces, as ath12k_qmi_load_file_target_mem() sends one */
static bool
send_file(const char *what, const char *name, uint8_t type, uint32_t board_id)
{
	static struct qmi_wlanfw_bdf_download_req_msg_v01 request;
	struct qmi_wlanfw_bdf_download_resp_msg_v01 reply;
	uint64_t size = 0, began = now_ms();
	int disk = 0;
	const uint8_t *data = annibale_image_file("fw", name, &size, &disk);
	uint32_t left, pieces = 0;

	if (data == NULL || size == 0 || size > 1024 * 1024) {
		printf("pcie: step 9: %s: no fw/%s in the RAM disk (%llu bytes)\n", what, name, size);
		return false;
	}
	if (type == ATH12K_QMI_BDF_TYPE_ELF && (size < 4 || memcmp(data, "\177ELF", 4) != 0)) {
		type = ATH12K_QMI_BDF_TYPE_BIN;
	}
	bzero(&request, sizeof(request));
	for (left = (uint32_t)size; left > 0; pieces++) {
		request.valid = 1;
		request.file_id_valid = 1;
		request.file_id = board_id;
		request.total_size_valid = 1;
		request.total_size = left;
		request.seg_id_valid = 1;
		request.data_valid = 1;
		request.bdf_type = type;
		request.bdf_type_valid = 1;
		request.end_valid = 1;
		request.end = left <= QMI_WLANFW_MAX_DATA_SIZE_V01;
		request.data_len = request.end ? left : QMI_WLANFW_MAX_DATA_SIZE_V01;
		memcpy(request.data, data, request.data_len);
		bzero(&reply, sizeof(reply));
		if (!ask(what, QMI_WLANFW_BDF_DOWNLOAD_REQ_V01, QMI_WLANFW_BDF_DOWNLOAD_REQ_MSG_V01_MAX_LEN,
		    qmi_wlanfw_bdf_download_req_msg_v01_ei, &request, qmi_wlanfw_bdf_download_resp_msg_v01_ei, &reply, true)) {
			printf("pcie: step 9: %s: refused at piece %u, %u bytes still to go\n", what, pieces, left);
			return false;
		}
		left -= request.data_len;
		data += request.data_len;
		request.seg_id++;
	}
	printf("pcie: step 9: %s: fw/%s (%llu bytes, type %u) accepted in %u pieces, %llu ms\n", what, name, size, type,
	    pieces, now_ms() - began);
	return true;
}

/* cnss2's QDSS trace configuration download, in pieces the way send_file() sends the board data */
static bool
send_qdss_named(const char *name)
{
	static struct qdss_config_req request;
	struct result_only reply;
	uint64_t size = 0;
	int disk = 0;
	const uint8_t *data = annibale_image_file("fw", name, &size, &disk);
	uint32_t left, pieces = 0;

	if (data == NULL || size == 0 || size > 1024 * 1024) {
		printf("pcie: step 9: no fw/%s in the RAM disk (%llu bytes)\n", name, size);
		return false;
	}
	bzero(&request, sizeof(request));
	for (left = (uint32_t)size; left > 0; pieces++) {
		request.total_size_valid = 1;
		request.total_size = left;
		request.seg_id_valid = 1;
		request.data_valid = 1;
		request.end_valid = 1;
		request.end = left <= WLFW_MAX_DATA_SIZE;
		request.data_len = request.end ? left : WLFW_MAX_DATA_SIZE;
		memcpy(request.data, data, request.data_len);
		bzero(&reply, sizeof(reply));
		if (!ask("the QDSS configuration", WLFW_QDSS_CONFIG_REQ, WLFW_QDSS_CONFIG_REQ_MAX_LEN, qdss_config_req_ei,
		    &request, result_only_ei, &reply, false)) {
			printf("pcie: step 9: fw/%s was refused at piece %u\n", name, pieces);
			return false;
		}
		left -= request.data_len;
		data += request.data_len;
		request.seg_id++;
	}
	printf("pcie: step 9: fw/%s (%llu bytes) accepted in %u pieces\n", name, size, pieces);
	return true;
}

/*
 * The trace is the instrument, not the goal: a refused configuration must not cost the run.
 * pcie_qdss_cfg=NAME picks the file to try first; the vendor's own qdss_trace_config_v2.cfg, which this
 * phone's Android loads (ueventd, 7.676 s), is the fallback when that one is refused.
 */
static bool
send_qdss(void)
{
	char name[64], second[64];
	const char *fallback = "qdss_trace_config_v2.cfg";

	bzero(name, sizeof(name));
	bzero(second, sizeof(second));
	/* pcie_qdss_cfg2= picks what to fall back to; without it, the vendor's own file */
	if (PE_parse_boot_argn("pcie_qdss_cfg2", second, sizeof(second)) && second[0] != '\0') {
		fallback = second;
	}
	if (PE_parse_boot_argn("pcie_qdss_cfg", name, sizeof(name)) && name[0] != '\0' &&
	    send_qdss_named(name)) {
		return true;
	}
	return send_qdss_named(fallback);
}

/*
 * ath12k's description of the host capability leaves the DDR range's members undescribed (a QMI_STRUCT without an
 * ei_array: ath12k never sends the range, and the encoder refuses it with EINVAL), so the message goes out through
 * a copy of that description that has them.
 */
static const struct qmi_elem_info ddr_range_ei[] = {
	{ .data_type = QMI_UNSIGNED_8_BYTE, .elem_len = 1, .elem_size = sizeof(uint64_t), .array_type = NO_ARRAY,
	  .offset = offsetof(struct qmi_wlanfw_host_ddr_range, start) },
	{ .data_type = QMI_UNSIGNED_8_BYTE, .elem_len = 1, .elem_size = sizeof(uint64_t), .array_type = NO_ARRAY,
	  .offset = offsetof(struct qmi_wlanfw_host_ddr_range, size) },
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};
static struct qmi_elem_info host_cap_ei[sizeof(qmi_wlanfw_host_cap_req_msg_v01_ei) / sizeof(qmi_wlanfw_host_cap_req_msg_v01_ei[0])];

static uint32_t cal_done_override = UINT32_MAX;   /* the cold-boot calibration drives it; UINT32_MAX keeps the boot argument */

static bool
host_capability(void)
{
	static struct qmi_wlanfw_host_cap_req_msg_v01 request;
	struct qmi_wlanfw_host_cap_resp_msg_v01 reply = { 0 };
	char clock[16] = "";
	uint64_t low = 0, mb = 0, size = 0, features = 0;
	uint32_t range = 0, mlo = 0;

	bzero(&request, sizeof(request));
	request.num_clients_valid = 1;
	request.num_clients = 1;
	request.mem_cfg_mode_valid = 1;
	request.mem_cfg_mode = 0;
	request.bdf_support_valid = 1;
	request.bdf_support = 1;
	request.m3_support_valid = 1;
	request.m3_support = 1;
	request.m3_cache_support_valid = 1;
	request.m3_cache_support = 1;
	request.cal_done_valid = 1;
	{
		uint32_t cal_done = 0;

		if (cal_done_override == UINT32_MAX) {
			(void)PE_parse_boot_argn("pcie_cal_done", &cal_done, sizeof(cal_done));
		} else {
			cal_done = cal_done_override;
		}
		request.cal_done = cal_done ? 1 : 0;
		printf("pcie: step 9: cal_done %u\n", request.cal_done);
	}
	request.feature_list_valid = 1;
	printf("pcie: step 9: host cap req: num_clients %u cal_done %u(valid %u) feature_list %#llx ddr_valid %u ddr %#llx/%#llx wake_msi %u(valid %u) nm_modem %#x\n", request.num_clients, (unsigned)request.cal_done, request.cal_done_valid, (unsigned long long)request.feature_list, request.ddr_range_valid, (unsigned long long)request.ddr_range[0].start, (unsigned long long)request.ddr_range[0].size, request.wake_msi, request.wake_msi_valid, request.nm_modem);
	request.feature_list = BIT(CNSS_QDSS_CFG_MISS_V01) | BIT(CNSS_PCIE_PERST_NO_PULL_V01);
	/* pcie_features=6: cnss2's list on this phone (driver support, WLAN_EN support), in place of ath12k's */
	if (PE_parse_boot_argn("pcie_features", &features, sizeof(features))) {
		request.feature_list = features;
	}
	/* cnss2 advertises AUX UC support (bit 6) on this phone. pcie_aux_uc=0 turns the whole path off. */
	{
		uint32_t aux_uc = 1;

		(void)PE_parse_boot_argn("pcie_aux_uc", &aux_uc, sizeof(aux_uc));
		if (aux_uc) {
			request.feature_list |= BIT(CNSS_AUX_UC_SUPPORT_V01);
		}
		printf("pcie: step 9: feature list %#llx, AUX UC %s\n", request.feature_list,
		    aux_uc ? "on" : "off");
	}
	/*
	 * pcie_mlo=1: the single-chip MLO fields, with the values cnss2 sends for this chip (KIWI). In
	 * WLAN.HMT.2.0-02977 max_mlo_peer (offset 0x142 of this message) is copied, through the word at 0x15610f0, to
	 * the count the location service's start (0x189f7d8) sizes two pools by, min(n, 3) and n - 3. Without the
	 * fields n stays 0 and the second request overflows: fatal 386 in the ROM's pool allocator. ath12k sends
	 * them only when the PHY capability reports single_chip_mlo_support, and this firmware reports 0.
	 */
	/* cnss2 also tells the firmware the wake MSI vector, its build type and a platform name.
	 * Android sends wake MSI 13 and build type primary on this phone. All three are behind
	 * boot arguments so that they can be compared one at a time. */
	{
		uint32_t wake_msi = 13, build_type = 1;
		char platform[16] = "";

		if (PE_parse_boot_argn("pcie_wake_msi", &wake_msi, sizeof(wake_msi)) && wake_msi != 0) {
			request.wake_msi_valid = 1;
			request.wake_msi = wake_msi;
			printf("pcie: step 9: wake MSI %u\n", wake_msi);
		}
		if (PE_parse_boot_argn("pcie_build_type", &build_type, sizeof(build_type))) {
			request.host_build_type_valid = 1;
			request.host_build_type = (enum qmi_wlanfw_host_build_type)build_type;
			printf("pcie: step 9: host build type %u\n", build_type);
		}
		if (PE_parse_boot_argn("pcie_platform", platform, sizeof(platform)) && platform[0] != 0) {
			request.platform_name_valid = 1;
			strlcpy(request.platform_name, platform, sizeof(request.platform_name));
			printf("pcie: step 9: platform name \"%s\"\n", platform);
		}
	}
	if (PE_parse_boot_argn("pcie_mlo", &mlo, sizeof(mlo)) && mlo) {
		request.mlo_capable_valid = request.mlo_capable = 1;
		request.mlo_chip_id_valid = 1;
		request.mlo_group_id_valid = 1;
		request.max_mlo_peer_valid = 1;
		request.max_mlo_peer = 32;
		request.mlo_num_chips_valid = 1;
		request.mlo_num_chips = 1;
		request.mlo_chip_info_valid = 1;
		request.mlo_chip_info[0].num_local_links = 2;
		request.mlo_chip_info[0].hw_link_id[1] = 1;
		request.mlo_chip_info[0].valid_mlo_link_id[0] = 1;
		request.mlo_chip_info[0].valid_mlo_link_id[1] = 1;
		printf("pcie: step 9: single-chip MLO sent: max_mlo_peer %u, 1 chip, 2 links\n", request.max_mlo_peer);
	}
	(void)PE_parse_boot_argn("pcie_sleep_clock", clock, sizeof(clock));
	if (strcmp(clock, "internal") == 0) {
		request.nm_modem_valid = 1;
		request.nm_modem = HOST_CSTATE_BIT | SLEEP_CLOCK_SELECT_INTERNAL_BIT | PLATFORM_CAP_PCIE_GLOBAL_RESET;
	}
	/*
	 * The host's DMA window, which cnss2 sends ("Sending iova starting 0x98000000 with size 0x18010000", its SMMU
	 * window; the memory it gives the firmware lies inside) and ath12k never does. pcie_ddr_range=1 sends the
	 * loader's memory below 4 GB, where everything the card is given lies; WLAN.HMT.2.0-02977 takes the message
	 * and then stops at the memory reply (fatal 3268, code at 0x185dccc): when a range is sent, the highest end
	 * of its entries must be 0xb0010000, the end of cnss2's window. pcie_ddr_range=2 sends cnss2's window as it is.
	 */
	(void)PE_parse_boot_argn("pcie_ddr_range", &range, sizeof(range));
	{
		uint32_t iova = 0;

		/* pcie_iova=1: the card's DMA addresses are iova inside the window Android's cnss2 declares,
		 * so the firmware is told that same window (mhi_pcie_fw.c's stage-1 translation). */
		if (range == 0 && PE_parse_boot_argn("pcie_iova", &iova, sizeof(iova)) && iova != 0) {
			range = 5;
		}
	}
	if (range == 5) {
		low = WCN_HOST_DDR_START;
		size = WCN_HOST_DDR_SIZE;
	} else if (range == 2) {
		/* miro (handoff 14.59): cnss2 sends "iova starting 0x18000000 with size 0x98010000"
		 * (0x18000000..0xb0010000); the two values were swapped here. */
		low = 0x18000000;
		size = 0x98010000;
	} else if (range == 1 && PE_parse_boot_argn("lowdma", &low, sizeof(low)) && PE_parse_boot_argn("lowdma_mb", &mb, sizeof(mb))) {
		size = mb << 20;
	} else if (range == 4) {
		uint64_t wpa = 0, wsize = 0;

		if (mhi_pcie_fw_dma_window(&wpa, &wsize) && wpa != 0 && wpa < 0xb0010000ULL) {
			low = wpa;
			size = 0xb0010000ULL - wpa;
			printf("pcie: step 9: the firmware window declared: %#llx, %#llx bytes\n", low, size);
		}
	}
	if (size != 0) {
		request.ddr_range_valid = 1;
		request.ddr_range[0].start = low;
		request.ddr_range[0].size = size;
		printf("pcie: step 9: the host's DMA window sent: %#llx, %#llx bytes%s\n", low, size,
		    range == 5 ? " (cnss2's iova window, pcie_iova=1)" : "");
	}
	memcpy(host_cap_ei, qmi_wlanfw_host_cap_req_msg_v01_ei, sizeof(host_cap_ei));
	for (size_t i = 0; i < sizeof(host_cap_ei) / sizeof(host_cap_ei[0]); i++) {
		if (host_cap_ei[i].data_type == QMI_STRUCT &&
		    host_cap_ei[i].offset == offsetof(struct qmi_wlanfw_host_cap_req_msg_v01, ddr_range)) {
			host_cap_ei[i].ei_array = ddr_range_ei;
		}
	}
	return ask(request.nm_modem_valid ? "host capability, internal sleep clock" : "host capability",
	           QMI_WLANFW_HOST_CAP_REQ_V01, QMI_WLANFW_HOST_CAP_REQ_MSG_V01_MAX_LEN, host_cap_ei,
	           &request, qmi_wlanfw_host_cap_resp_msg_v01_ei, &reply, false);
}

	/* Android cnss2 sends the TME-L patch information (message 0x5B) between the target capability and
	 * the BDF; this firmware refuses it (result 1, error 83 = hardware restricted) but the message is
	 * made, and it is the only phase-1 message ath12k never sends. A zero-filled buffer stands in for
	 * tmel_peach_20.elf; the firmware refuses the file itself either way. */
	struct miro_tme_lite {
		uint32_t tme_file;
		uint64_t addr;
		uint32_t size;
	};

	static const struct qmi_elem_info miro_tme_lite_ei[] = {
		{ .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
		  .tlv_type = 0x01, .offset = offsetof(struct miro_tme_lite, tme_file) },
		{ .data_type = QMI_UNSIGNED_8_BYTE, .elem_len = 1, .elem_size = sizeof(uint64_t), .array_type = NO_ARRAY,
		  .tlv_type = 0x02, .offset = offsetof(struct miro_tme_lite, addr) },
		{ .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
		  .tlv_type = 0x03, .offset = offsetof(struct miro_tme_lite, size) },
		{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
	};

	/* the TME-L patch information: a zero buffer where cnss2 puts tmel_peach_20.elf */
	static void
	miro_send_tme(void)
	{
		struct miro_tme_lite request = { 0 };
		struct result_only reply = { 0 };
		uint32_t size = 56752, enabled = 1;
		void *buffer;

		(void)PE_parse_boot_argn("pcie_tme", &enabled, sizeof(enabled));
		if (!enabled) {
			printf("pcie: step 9: the TME-L patch information is off (pcie_tme=0)\n");
			return;
		}
		buffer = mhi_pcie_dma_alloc(size, &request.addr);
		if (buffer == NULL) {
			printf("pcie: step 9: no memory for the TME-L patch information\n");
			return;
		}
		bzero(buffer, size);
		request.tme_file = 0;
		request.size = size;
		if (ask("the TME-L patch information", 0x005B, 25, miro_tme_lite_ei, &request, result_only_ei, &reply, false)) {
			printf("pcie: step 9: the TME-L patch information was taken at %#llx, %u bytes\n", request.addr, size);
		} else {
			printf("pcie: step 9: the TME-L patch information was refused; carrying on\n");
		}
	}

static struct mhi_fw_segment fw_segs[MHI_FW_SEGS];
static unsigned fw_seg_count;

/* miro 14.130: the phase-1 (calibration) segment table, kept so the driver's mission boot can
 * give the firmware the same memory its calibration data was written into. */
static uint64_t cal_seg_pa[MHI_FW_SEGS];
static uint32_t cal_seg_size[MHI_FW_SEGS];
static uint32_t cal_seg_type[MHI_FW_SEGS];
static unsigned cal_seg_n;

unsigned
mhi_pcie_cal_segments(uint64_t *pa, uint32_t *size, uint32_t *type, unsigned max)
{
	unsigned n = cal_seg_n < max ? cal_seg_n : max;

	for (unsigned i = 0; i < n; i++) {
		pa[i] = cal_seg_pa[i];
		size[i] = cal_seg_size[i];
		type[i] = cal_seg_type[i];
	}
	return n;
}

static void
save_cal_segments(void)
{
	extern void lx_cal_save(unsigned i, uint64_t pa, uint32_t size, uint32_t type);
	extern void lx_cal_set_count(unsigned n);

	cal_seg_n = fw_seg_count;
	for (unsigned i = 0; i < fw_seg_count; i++) {
		cal_seg_pa[i] = fw_segs[i].pa;
		cal_seg_size[i] = fw_segs[i].size;
		cal_seg_type[i] = fw_segs[i].type;
		lx_cal_save(i, fw_segs[i].pa, fw_segs[i].size, fw_segs[i].type);
		if (fw_segs[i].type == 4) {
			extern void lx_cal_type4_save(uint64_t pa, uint32_t size);
			extern void lx_cal_type4_va_save(uint8_t *va, uint32_t len);
			extern void lx_cal_type4_sum_save(uint32_t sum);
			uint8_t *t4va = (uint8_t *)(uintptr_t)fw_segs[i].va;
			uint32_t t4sum = 0;

			for (uint32_t off = 0; off + 4 <= fw_segs[i].size; off += 4) {
				uint32_t v;

				memcpy(&v, t4va + off, 4);
				t4sum += v;
			}
			lx_cal_type4_save(fw_segs[i].pa, fw_segs[i].size);
			lx_cal_type4_va_save(t4va, fw_segs[i].size);
			lx_cal_type4_sum_save(t4sum);
			printf("pcie: step 9: cal type4 sum32 %#x (kernel phase1)\n", t4sum);
			printf("pcie: step 9: cal type4 saved: %u bytes at %#llx\n",
			    fw_segs[i].size, (unsigned long long)fw_segs[i].pa);
		}
	}
	lx_cal_set_count(cal_seg_n);
	printf("pcie: step 9: cal segments saved: %u segments\\012", cal_seg_n);
}


/* miro 14.133: full first-4K hexdump of one segment, for the kernel-vs-driver type1 comparison. */
static void
dump_segment_4k(const char *tag, uint32_t type, uint8_t *va, uint32_t size, uint64_t pa)
{
	uint32_t n = size < 4096 ? size : 4096;

	if (va == NULL || n == 0)
		return;
	printf("pcidump %s type %u paddr %#llx first4k %u bytes\n", tag, type,
	    (unsigned long long)pa, n);
	for (uint32_t off = 0; off < n; off += 32) {
		uint32_t k = n - off < 32 ? n - off : 32;

		printf("pcidump %s %04x:", tag, off);
		for (uint32_t i = 0; i < k; i++)
			printf(" %02x", va[off + i]);
		printf("\n");
	}
}

/* forensics: first words, non-zero 4K pages, 32-bit sum of each kept segment */
static void
dump_cal_segments(const char *tag)
{
	for (unsigned s = 0; s < fw_seg_count; s++) {
		uint8_t *va = (uint8_t *)(uintptr_t)fw_segs[s].va;
		uint32_t size = fw_segs[s].size;
		uint32_t pages = 0, sum = 0;

		if (va == NULL || size == 0)
			continue;
		for (uint32_t off = 0; off + 4096 <= size; off += 4096) {
			bool nz = false;

			for (uint32_t j = 0; j < 4096; j++) {
				if (va[off + j] != 0) {
					nz = true;
					break;
				}
			}
			if (nz)
				pages++;
		}
		for (uint32_t off = 0; off + 4 <= size; off += 4) {
			uint32_t v;

			memcpy(&v, va + off, 4);
			sum += v;
		}
		printf("pcie: step 9: cal dump %s seg %u type %u size %u nonzeropages %u sum32 %#x first: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\012",
		    tag, s, fw_segs[s].type, size, pages, sum,
		    va[0], va[1], va[2], va[3], va[4], va[5], va[6], va[7],
		    va[8], va[9], va[10], va[11], va[12], va[13], va[14], va[15]);
	}
}

static bool hexdump_on;

/* handoff 14.75: changed-page forensics. Store per-page hashes at S0, capture page 0 of type1
 * at S0/S1/S2, then at S3 dump the pages that changed (64-byte samples), the type4 CALDB page in
 * full, and page 0 in all four snapshots. Gated by pcie_cbc_hexdump=1. */
#define HEX_MAX_PAGES 4096
static uint32_t hex_base[HEX_MAX_PAGES];
static uint16_t hex_seg[HEX_MAX_PAGES];
static uint16_t hex_page[HEX_MAX_PAGES];
static unsigned hex_n;
static uint8_t hex_pg0_s0[4096], hex_pg0_s1[4096], hex_pg0_s2[4096];
static bool hexdump_on;

static unsigned
hex_pages(uint8_t **vas, uint32_t *sizes, uint32_t *hash, uint16_t *seg, uint16_t *page, unsigned max)
{
	unsigned n = 0;

	for (unsigned s = 0; s < 2; s++) {
		uint8_t *p = vas[s];
		uint32_t pages = sizes[s] >> 12;

		if (p == NULL) {
			continue;
		}
		for (uint32_t pg = 0; pg < pages && n < max; pg++) {
			uint32_t h = 2166136261u;
			const uint8_t *q = p + ((uintptr_t)pg << 12);

			for (uint32_t i = 0; i < 4096; i++) {
				h ^= q[i];
				h *= 16777619u;
			}
			if (hash != NULL) {
				hash[n] = h;
				seg[n] = (uint16_t)s;
				page[n] = (uint16_t)pg;
			}
			n++;
		}
	}
	return n;
}

static void
hex_segments(uint8_t **vas, uint32_t *sizes)
{
	unsigned k = 0;

	for (unsigned s = 0; s < fw_seg_count && k < 2; s++) {
		if (fw_segs[s].type == 1 || fw_segs[s].type == 4) {
			vas[k] = (uint8_t *)(uintptr_t)fw_segs[s].va;
			sizes[k] = fw_segs[s].size;
			k++;
		}
	}
}

static void
hex_page_lines(const char *tag, const uint8_t *p, unsigned page)
{
	for (unsigned off = 0; off < 4096; off += 32) {
		printf("%s %u %04x %04x %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x"
		    "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n", tag, page >> 16,
		    page >> 16 ? 0 : page, off, p[off], p[off+1], p[off+2], p[off+3], p[off+4], p[off+5], p[off+6],
		    p[off+7], p[off+8], p[off+9], p[off+10], p[off+11], p[off+12], p[off+13], p[off+14], p[off+15],
		    p[off+16], p[off+17], p[off+18], p[off+19], p[off+20], p[off+21], p[off+22], p[off+23], p[off+24],
		    p[off+25], p[off+26], p[off+27], p[off+28], p[off+29], p[off+30], p[off+31]);
	}
}

static void
hex_snap(int which)
{
	uint8_t *vas[2] = { NULL, NULL };
	uint32_t sizes[2] = { 0, 0 };

	if (!hexdump_on) {
		return;
	}
	hex_segments(vas, sizes);
	if (which == 0) {
		hex_n = hex_pages(vas, sizes, hex_base, hex_seg, hex_page, HEX_MAX_PAGES);
		/* find the type1 page 0 for the later comparisons */
		for (unsigned s = 0; s < fw_seg_count; s++) {
			if (fw_segs[s].type == 1 && fw_segs[s].va != 0) {
				memcpy(hex_pg0_s0, (const void *)(uintptr_t)fw_segs[s].va, 4096);
				break;
			}
		}
		printf("HEXSNAP S0 pages %u\n", hex_n);
	} else if (which == 1) {
		for (unsigned s = 0; s < fw_seg_count; s++) {
			if (fw_segs[s].type == 1 && fw_segs[s].va != 0) {
				memcpy(hex_pg0_s1, (const void *)(uintptr_t)fw_segs[s].va, 4096);
				break;
			}
		}
		printf("HEXSNAP S1\n");
	} else if (which == 2) {
		for (unsigned s = 0; s < fw_seg_count; s++) {
			if (fw_segs[s].type == 1 && fw_segs[s].va != 0) {
				memcpy(hex_pg0_s2, (const void *)(uintptr_t)fw_segs[s].va, 4096);
				break;
			}
		}
		printf("HEXSNAP S2\n");
	} else {
		static uint32_t now[HEX_MAX_PAGES];
		static uint16_t seg[HEX_MAX_PAGES], page[HEX_MAX_PAGES];
		unsigned n = hex_pages(vas, sizes, now, seg, page, HEX_MAX_PAGES);
		unsigned changed = 0;

		for (unsigned i = 0; i < n && i < hex_n; i++) {
			uint8_t *p;
			unsigned s = 0;

			if (now[i] == hex_base[i]) {
				continue;
			}
			changed++;
			p = vas[seg[i]] + ((uintptr_t)page[i] << 12);
			if (seg[i] == 0 && page[i] == 0) {
				continue;     /* page 0 is printed separately, all snapshots */
			}
			for (unsigned off = 0; off < 64; off += 32) {
				printf("PH3 %u %04x %04x %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x"
				    "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n", seg[i], page[i], off,
				    p[off], p[off+1], p[off+2], p[off+3], p[off+4], p[off+5], p[off+6], p[off+7], p[off+8],
				    p[off+9], p[off+10], p[off+11], p[off+12], p[off+13], p[off+14], p[off+15], p[off+16],
				    p[off+17], p[off+18], p[off+19], p[off+20], p[off+21], p[off+22], p[off+23], p[off+24],
				    p[off+25], p[off+26], p[off+27], p[off+28], p[off+29], p[off+30], p[off+31]);
			}
		}
		printf("HEXDIFF changed %u of %u pages\n", changed, n);
		/* the type4 CALDB page in full */
		for (unsigned s = 0; s < fw_seg_count; s++) {
			if (fw_segs[s].type == 4 && fw_segs[s].va != 0 && fw_segs[s].size > (0x35aUL << 12)) {
				hex_page_lines("PHFULL", (const uint8_t *)(uintptr_t)fw_segs[s].va + (0x35aUL << 12), 0x35a);
				break;
			}
		}
		/* page 0 of type1 in all four snapshots */
		for (unsigned s = 0; s < fw_seg_count; s++) {
			if (fw_segs[s].type == 1 && fw_segs[s].va != 0) {
				uint8_t *p = (uint8_t *)(uintptr_t)fw_segs[s].va;

				hex_page_lines("PHP0S0", hex_pg0_s0, 0);
				hex_page_lines("PHP0S1", hex_pg0_s1, 0);
				hex_page_lines("PHP0S2", hex_pg0_s2, 0);
				hex_page_lines("PHP0S3", p, 0);
				break;
			}
		}
	}
}

/* handoff 14.74: the loader's oem stage window is boot_args->physBase/memSize; print it and a
 * page-hash snapshot table (PGSHAP) that needs no loader export at all. */
static void
win_base_print(void)
{
	{
		uint32_t on = 0;

		if (PE_parse_boot_argn("pcie_cbc_pgshap", &on, sizeof(on)) && on != 0) {
			pgshap_on = true;
			printf("PGSHAPON %u\n", on);
		}
	{
		uint32_t hx = 0;

		if (PE_parse_boot_argn("pcie_cbc_hexdump", &hx, sizeof(hx)) && hx != 0) {
			hexdump_on = true;
			printf("HEXDUMPON %u\n", hx);
		}
	}
	}
	boot_args *ba = (boot_args *)PE_state.bootArgs;

	if (ba == NULL) {
		printf("WINBASE none (no boot_args)\n");
		return;
	}
	printf("WINBASE %#llx %#llx (physBase, memSize; memSizeActual %#llx topOfKernelData %#llx)\n",
	    (uint64_t)ba->physBase, (uint64_t)ba->memSize, (uint64_t)ba->memSizeActual, (uint64_t)ba->topOfKernelData);
}

static void
pgshap(const char *snap)
{
	for (unsigned s = 0; s < fw_seg_count; s++) {
		const uint8_t *p = (const uint8_t *)(uintptr_t)fw_segs[s].va;
		uint32_t pages = fw_segs[s].size >> 12;

		if (p == NULL || fw_segs[s].type == 11) {
			continue;
		}
		for (uint32_t pg = 0; pg < pages; pg++) {
			uint32_t h = 2166136261u;
			const uint8_t *q = p + ((uintptr_t)pg << 12);

			for (uint32_t i = 0; i < 4096; i++) {
				h ^= q[i];
				h *= 16777619u;
			}
			printf("PGSHAP %s %u %04x %08x\n", snap, fw_segs[s].type, pg, h);
		}
	}
}



/* for rddm_collect()'s pcie_rddm=5 */
unsigned
mhi_pcie_fw_segments(struct mhi_fw_segment *out, unsigned max)
{
	unsigned n = fw_seg_count < max ? fw_seg_count : max;

	for (unsigned i = 0; i < n; i++) {
		out[i] = fw_segs[i];
	}
	return n;
}

/* ath12k_qmi_alloc_target_mem_chunk(): the region types it serves get memory, the others none */
static bool
respond_memory(void)
{
	static struct qmi_wlanfw_respond_mem_req_msg_v01 request;
	struct qmi_wlanfw_respond_mem_resp_msg_v01 reply = { 0 };
	uint64_t given = 0;

	bzero(&request, sizeof(request));
	fw_seg_count = 0;
	request.mem_seg_len = wlfw.segments;
	for (uint32_t i = 0; i < wlfw.segments; i++) {
		uint32_t type = wlfw.segment[i].type, size = wlfw.segment[i].size;
		uint64_t pa = 0;
		void *va = NULL;

		if (type == HOST_DDR_REGION_TYPE || type == M3_DUMP_REGION_TYPE || type == PAGEABLE_MEM_REGION_TYPE ||
		    type == CALDB_MEM_REGION_TYPE || type == LPASS_SHARED_V01_REGION_TYPE || type == MLO_GLOBAL_MEM_REGION_TYPE) {
			va = mhi_pcie_fw_dma_alloc(size, &pa);
			if (va == NULL) {
				va = mhi_pcie_dma_alloc(size, &pa);
			}
			if (va == NULL) {
				printf("pcie: step 9: no memory below 4 GB for segment %u (%u bytes, type %u)\n", i, size, type);
				return false;
			}
			given += size;

			/* miro (handoff 14.54): the mission image reads its calibration data from this
			 * segment, which Android's calibration boot fills before it powers the card off
			 * and boots the mission image.  With pcie_caldb_inject=1 the CALDB content that
			 * was captured from Android is copied in here, before the firmware is told the
			 * address, so the single mission boot has calibration data to read. */
			if (type == CALDB_MEM_REGION_TYPE) {
				uint32_t inject = 0;

				(void)PE_parse_boot_argn("pcie_caldb_inject", &inject, sizeof(inject));
				if (inject) {
					uint64_t calsize = 0;
					int caldisk = 0;
					const uint8_t *cal = annibale_image_file("fw", "caldb.bin", &calsize, &caldisk);

					if (cal != NULL && calsize > 0) {
						uint32_t n = calsize < size ? (uint32_t)calsize : size;

						memcpy(va, cal, n);
						printf("pcie: step 9: caldb injected: %u of %u bytes from fw/caldb.bin; first %02x %02x %02x %02x\n",
						    n, size, cal[0], cal[1], cal[2], cal[3]);
					} else {
						printf("pcie: step 9: pcie_caldb_inject=1 but no fw/caldb.bin (%llu bytes)\n", calsize);
					}
				}
			}
		}
		request.mem_seg[i].addr = pa;
		request.mem_seg[i].size = size;
		request.mem_seg[i].type = type;
		if (i < MHI_FW_SEGS) {
			fw_segs[i].va = (vm_offset_t)va;
			fw_segs[i].pa = pa;
			fw_segs[i].size = size;
			fw_segs[i].type = type;
			fw_seg_count = i + 1;
		}
		printf("pcie: step 9: segment %u: type %u, %u bytes at %#llx\n", i, type, size, pa);
	}
	printf("pcie: step 9: %llu bytes given to the firmware\n", given);
	if (cal_done_override == 1) {
		for (unsigned i = 0; i < fw_seg_count; i++) {
			if (fw_segs[i].type == 1)
				dump_segment_4k("phase2-alloc-t1", 1,
				    (uint8_t *)(uintptr_t)fw_segs[i].va,
				    fw_segs[i].size, fw_segs[i].pa);
		}
	}
	return ask("the memory asked for", QMI_WLANFW_RESPOND_MEM_REQ_V01, QMI_WLANFW_RESPOND_MEM_REQ_MSG_V01_MAX_LEN,
	           qmi_wlanfw_respond_mem_req_msg_v01_ei, &request, qmi_wlanfw_respond_mem_resp_msg_v01_ei, &reply, false);
}

/* cnss2/ath12k's AUX UC information (message 0x005A), sent right after the M3 information
 * (ath12k_qmi_event_load_bdf() sends it when hw_params->fw.download_aux_ucode is set). The image is
 * copied into memory below 4 GB and its address and size are given to the firmware. Android's cnss2
 * loads peach/aux_ucode20.elf on this phone; the upstream wcn7850 hw2.0 entry does not, but
 * WLAN.GNG.1.0 leaves the AUX/PHY block unready and asserts at cmnos line#192 in mission mode.
 * A missing file or a refusal must not cost the run; pcie_aux_uc=0 turns the whole path off. */
static bool
send_aux_uc(void)
{
	struct qmi_wlanfw_aux_uc_info_req_msg_v01 request = { 0 };
	struct qmi_wlanfw_aux_uc_info_resp_msg_v01 reply = { 0 };
	uint64_t size = 0;
	uint32_t enabled = 1;
	int disk = 0;
	const uint8_t *image;
	uint8_t *copy;

	(void)PE_parse_boot_argn("pcie_aux_uc", &enabled, sizeof(enabled));
	if (!enabled) {
		printf("pcie: step 9: AUX UC is off (pcie_aux_uc=0)\n");
		return true;
	}
	image = annibale_image_file("fw", "aux_ucode20.elf", &size, &disk);
	copy = image != NULL && size != 0 ? mhi_pcie_dma_alloc(size, &request.addr) : NULL;
	if (copy == NULL) {
		printf("pcie: step 9: no fw/aux_ucode20.elf, or no memory for it (%llu bytes); carrying on\n", size);
		return true;
	}
	memcpy(copy, image, (size_t)size);
	request.size = (uint32_t)size;
	printf("pcie: step 9: AUX UC image fw/aux_ucode20.elf, %llu bytes at %#llx\n", size, request.addr);
	if (!ask("AUX UC information", QMI_WLANFW_AUX_UC_INFO_REQ_V01,
	    QMI_WLANFW_AUX_UC_INFO_REQ_MSG_V01_MAX_MSG_LEN, qmi_wlanfw_aux_uc_info_req_msg_v01_ei, &request,
	    qmi_wlanfw_aux_uc_info_resp_msg_v01_ei, &reply, false)) {
		printf("pcie: step 9: AUX UC information was refused; carrying on\n");
	}
	return true;
}

/* ath12k_qmi_event_load_bdf(): target capability, regulatory database, board data, M3 */
static bool
load_board(void)
{
	static struct qmi_wlanfw_cap_resp_msg_v01 cap;
	struct qmi_wlanfw_cap_req_msg_v01 cap_request = { 0 };
	struct qmi_wlanfw_m3_info_req_msg_v01 m3 = { 0 };
	struct qmi_wlanfw_m3_info_resp_msg_v01 m3_reply = { 0 };
	uint32_t board_id = ATH12K_BOARD_ID_DEFAULT;
	uint64_t size = 0;
	int disk = 0;
	const uint8_t *image;
	uint8_t *copy;
	char name[24];

	bzero(&cap, sizeof(cap));
	if (!ask("target capability", QMI_WLANFW_CAP_REQ_V01, QMI_WLANFW_CAP_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_cap_req_msg_v01_ei, &cap_request, qmi_wlanfw_cap_resp_msg_v01_ei, &cap, false)) {
		return false;
	}
	if (cap.board_info_valid) {
		board_id = cap.board_info.board_id;
	}
	printf("pcie: step 9: chip %#x family %#x, board id %#x%s, SoC %#x; firmware %#x built %s, %s\n",
	    cap.chip_info.chip_id, cap.chip_info.chip_family, board_id, cap.board_info_valid ? "" : " (not said)",
	    cap.soc_info.soc_id, cap.fw_version_info.fw_version, cap.fw_version_info.fw_build_timestamp, cap.fw_build_id);
	{
		/* handoff 14.62: Android sends its OL CPR voltages right after the target capability */
		extern void mhi_pcie_power_aop_cpr(void);
		uint32_t on = 0;

		if (PE_parse_boot_argn("pcie_aop_cpr", &on, sizeof(on)) && on != 0) {
			printf("pcie: step 9: the OL CPR voltages to AOP (pcie_aop_cpr=1)\n");
			mhi_pcie_power_aop_cpr();
		}
	}
	miro_send_tme();

	/* pcie_regdb=NAME picks the regulatory database; Android's cnss2 uses regdb_xiaomi.bin,
	 * which has the same size but different contents on this phone. Default stays regdb.bin. */
	char regdb[32] = "regdb.bin";

	(void)PE_parse_boot_argn("pcie_regdb", regdb, sizeof(regdb));
	if (!send_file("regulatory database", regdb, ATH12K_QMI_BDF_TYPE_REGDB, board_id)) {
		return false;
	}
	/* cnss2's names: bdwlan.elf when the firmware gives no board id (0xff), else bdwlan.eNN; pcie_bdf=NAME picks one */
	if (!PE_parse_boot_argn("pcie_bdf", name, sizeof(name))) {
		snprintf(name, sizeof(name), board_id == ATH12K_BOARD_ID_DEFAULT ? "bdwlan.elf" : "bdwlan.e%02x",
		    board_id & 0xff);
	}
	if (!send_file("board data", name, ATH12K_QMI_BDF_TYPE_ELF, board_id)) {
		return false;
	}
	image = annibale_image_file("fw", "phy_ucode20.elf", &size, &disk);
	copy = image != NULL && size != 0 ? mhi_pcie_dma_alloc(size, &m3.addr) : NULL;
	if (copy == NULL) {
		printf("pcie: step 9: no fw/phy_ucode20.elf, or no memory for it (%llu bytes)\n", size);
		return false;
	}
	memcpy(copy, image, (size_t)size);
	m3.size = (uint32_t)size;
	printf("pcie: step 9: M3 image fw/phy_ucode20.elf, %llu bytes at %#llx\n", size, m3.addr);
	if (!ask("M3 information", QMI_WLANFW_M3_INFO_REQ_V01, QMI_WLANFW_M3_INFO_REQ_MSG_V01_MAX_MSG_LEN,
	         qmi_wlanfw_m3_info_req_msg_v01_ei, &m3, qmi_wlanfw_m3_info_resp_msg_v01_ei, &m3_reply, false)) {
		return false;
	}
	/* cnss2 on miro downloads the AUX ucode right after the M3 image; keep going if it is not there. */
	(void)send_aux_uc();
	return true;
}

/* ath12k_qmi_firmware_start(), mode "mission", without the shadow registers */
static void
mission(void)
{
	static struct qmi_wlanfw_wlan_cfg_req_msg_v01 cfg;
	struct qmi_wlanfw_wlan_cfg_resp_msg_v01 cfg_reply = { 0 };
	struct qmi_wlanfw_wlan_ini_req_msg_v01 ini = { 0 };
	struct qmi_wlanfw_wlan_ini_resp_msg_v01 ini_reply = { 0 };
	struct qmi_wlanfw_wlan_mode_req_msg_v01 mode = { 0 };
	struct qmi_wlanfw_wlan_mode_resp_msg_v01 mode_reply = { 0 };

	ini.enable_fwlog_valid = 1;
	ini.enable_fwlog = 1;
	if (!ask("the firmware's logging", ATH12K_QMI_WLANFW_WLAN_INI_REQ_V01, QMI_WLANFW_WLAN_INI_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_wlan_ini_req_msg_v01_ei, &ini, qmi_wlanfw_wlan_ini_resp_msg_v01_ei, &ini_reply, false)) {
		return;
	}
	bzero(&cfg, sizeof(cfg));
	cfg.host_version_valid = 1;
	strlcpy(cfg.host_version, ATH12K_HOST_VERSION_STRING, sizeof(cfg.host_version));
	cfg.tgt_cfg_valid = 1;
	cfg.tgt_cfg_len = WLFW_PIPE_COUNT;
	for (uint32_t i = 0; i < WLFW_PIPE_COUNT; i++) {
		cfg.tgt_cfg[i].pipe_num = WLFW_PIPES[i].pipenum;
		cfg.tgt_cfg[i].pipe_dir = WLFW_PIPES[i].pipedir;
		cfg.tgt_cfg[i].nentries = WLFW_PIPES[i].nentries;
		cfg.tgt_cfg[i].nbytes_max = WLFW_PIPES[i].nbytes_max;
		cfg.tgt_cfg[i].flags = WLFW_PIPES[i].flags;
	}
	cfg.svc_cfg_valid = 1;
	cfg.svc_cfg_len = WLFW_SERVICE_COUNT;
	for (uint32_t i = 0; i < WLFW_SERVICE_COUNT; i++) {
		cfg.svc_cfg[i].service_id = WLFW_SERVICES[i].service_id;
		cfg.svc_cfg[i].pipe_dir = WLFW_SERVICES[i].pipedir;
		cfg.svc_cfg[i].pipe_num = WLFW_SERVICES[i].pipenum;
	}
	/*
	 * The SRNG shadow registers, worked out the way ath12k's hal_wcn7850 srng config and
	 * ath12k_ce_get_shadow_config() do it (HAL_OFFSET_FROM_HP_TO_TP = 4 for every destination ring):
	 * each ring's host pointer register, in the order the HAL walks the ring types (the CE rings last).
	 * miro's firmware, WLAN.GNG.1.0, asserts at cmnos_assert_patched.c:604 in the mission mode with the
	 * shadow registers left out (2026-12-09); WLAN.HMT.2.0 on the K90 took the message without them.
	 */
	static const uint32_t shadow_regs[] = {
		/* REO destination rings 0..7 */
		0xa3b04c, 0xa3b054, 0xa3b05c, 0xa3b064, 0xa3b06c, 0xa3b074, 0xa3b07c, 0xa3b084,
		/* the REO exception, reinject, command and status rings */
		0xa3b08c, 0xa3b028, 0xa3b020, 0xa3b0ac,
		/* the TCL data rings 0..4, then its command and status rings */
		0xa46000, 0xa46008, 0xa46010, 0xa46018, 0xa46020, 0xa46028, 0xa4604c,
		/* the WBM idle link and SW release rings, then WBM2SW release rings 0..7 */
		0xa370b8, 0xa37010,
		0xa370cc, 0xa370d4, 0xa370dc, 0xa370e4, 0xa370ec, 0xa370f4, 0xa370fc, 0xa37104,
		/* the copy engines: CE0 source, CE1/CE2 destination and their status rings, CE3/CE4 sources */
		0x1b80400, 0x1b83400, 0x1b83408, 0x1b85400, 0x1b85408, 0x1b86400, 0x1b88400,
	};

	cfg.shadow_reg_v3_valid = 1;
	cfg.shadow_reg_v3_len = sizeof(shadow_regs) / sizeof(shadow_regs[0]);
	for (uint32_t i = 0; i < cfg.shadow_reg_v3_len; i++) {
		cfg.shadow_reg_v3[i].addr = shadow_regs[i];
	}
	printf("pcie: step 9: %u SRNG shadow registers sent\n", cfg.shadow_reg_v3_len);
	if (!ask("the configuration", QMI_WLANFW_WLAN_CFG_REQ_V01, QMI_WLANFW_WLAN_CFG_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_wlan_cfg_req_msg_v01_ei, &cfg, qmi_wlanfw_wlan_cfg_resp_msg_v01_ei, &cfg_reply, false)) {
		return;
	}
	mode.mode = ATH12K_FIRMWARE_MODE_NORMAL;
	mode.hw_debug_valid = 1;
	printf("pcie: step 9: mode req (mission): mode %u hw_debug %u(valid %u), request max len %u\n", mode.mode, mode.hw_debug, mode.hw_debug_valid, QMI_WLANFW_WLAN_MODE_REQ_MSG_V01_MAX_LEN);
	ask("the mode: mission", QMI_WLANFW_WLAN_MODE_REQ_V01, QMI_WLANFW_WLAN_MODE_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_wlan_mode_req_msg_v01_ei, &mode, qmi_wlanfw_wlan_mode_resp_msg_v01_ei, &mode_reply, false);
}

/*
 * cnss2 sends an antenna switch request before the calibration report (cnss_wlfw_antenna_switch_send_sync);
 * the request carries no fields there, and on miro the firmware refuses it (result 1, error 94) -- but it is
 * made, and it may be the state move the calibration mode needs before it answers. The reply is not needed.
 */
static const struct qmi_elem_info miro_empty_ei[] = {
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};

static void
miro_send_only(const char *what, int message, size_t largest, const struct qmi_elem_info *request_ei, const void *request)
{
	struct qmi_txn txn;
	struct result_only reply = { 0 };
	int ret;

	ret = qmi_txn_init(&handle, &txn, result_only_ei, &reply);
	if (ret < 0) {
		printf("pcie: step 9: %s: no transaction (%d)\n", what, ret);
		return;
	}
	ret = qmi_send_request(&handle, NULL, &txn, message, largest, request_ei, request);
	if (ret < 0) {
		qmi_txn_cancel(&txn);
		printf("pcie: step 9: %s: could not be sent (%d)\n", what, ret);
		return;
	}
	(void)annibale_qmi_txn_wait_ms(&txn, 1000);
	printf("pcie: step 9: %s (message %#x) sent\n", what, message);
}

/*
 * A request that was answered before the calibration mode: does the address still answer after it? If it
 * does, the firmware merely ignores the calibration mode; if it does not, the service (or the firmware
 * behind it) went away when the mode was sent.
 */
static bool
wlfw_phy_probe(void)
{
	struct qmi_wlanfw_phy_cap_req_msg_v01 phy = {};
	struct qmi_wlanfw_phy_cap_resp_msg_v01 reply = { 0 };
	bool ok;

	ok = ask("PHY capability after the calibration mode", QMI_WLANFW_PHY_CAP_REQ_V01,
	    QMI_WLANFW_PHY_CAP_REQ_MSG_V01_MAX_LEN, qmi_wlanfw_phy_cap_req_msg_v01_ei, &phy,
	    qmi_wlanfw_phy_cap_resp_msg_v01_ei, &reply, false);
	printf("pcie: step 9: after the calibration mode the service %s\n", ok ? "still answers" : "does not answer");
	return ok;
}

/* cnss2's own wlfw_wlan_mode_req_msg_v01 carries more than ath12k's: the cold-boot calibration
 * flag (do_coldboot_cal) is what asks the firmware to calibrate itself in the mode calibration;
 * ath12k never sets it because its firmware does not take that mode. */
#define MIRO_MODE_REQ_MAX_LEN 26

struct miro_mode_req {
    uint32_t mode;
    uint8_t hw_debug_valid;
    uint8_t hw_debug;
    uint8_t do_coldboot_cal_valid;
    uint8_t do_coldboot_cal;
};

static struct qmi_elem_info miro_mode_req_ei[] = {
    /* QCA IDL optional TLVs start at 0x10: hw_debug, xo_cal_data, wlan_en_delay, do_coldboot_cal */
    { .data_type = QMI_UNSIGNED_4_BYTE, .elem_len = 1, .elem_size = sizeof(uint32_t), .array_type = NO_ARRAY,
      .tlv_type = 0x01, .offset = offsetof(struct miro_mode_req, mode) },
    { .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x10, .offset = offsetof(struct miro_mode_req, hw_debug_valid) },
    { .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x10, .offset = offsetof(struct miro_mode_req, hw_debug) },
    { .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x13, .offset = offsetof(struct miro_mode_req, do_coldboot_cal_valid) },
    { .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
      .tlv_type = 0x13, .offset = offsetof(struct miro_mode_req, do_coldboot_cal) },
    { .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};

/* cnss2's cnss_wlfw_cal_report_req_send_sync(), mode "calibration", CAL_DONE awaited (cnss2 allows 130 s), mode "off" */
static void
calibrate(void)
{
	struct cal_report_req report = { 0 };
	struct result_only report_reply = { 0 };
	struct qmi_wlanfw_wlan_mode_req_msg_v01 mode = { 0 };
	struct qmi_wlanfw_wlan_mode_resp_msg_v01 mode_reply = { 0 };
	static struct miro_mode_req miro_mode;
	uint64_t began;

	report.download_size_valid = 1;
	for (uint32_t i = 0; i < wlfw.segments; i++) {
		if ((uint32_t)wlfw.segment[i].type == CALDB_MEM_REGION_TYPE) {
			report.download_size = wlfw.segment[i].size;
		}
	}
	{
		uint32_t ant = 1;
		uint8_t nothing[4] = { 0 };

		(void)PE_parse_boot_argn("pcie_cbc_ant", &ant, sizeof(ant));
		if (ant != 0) {
			miro_send_only("the antenna switch", 0x0047, 16, miro_empty_ei, nothing);
		}
	}
	printf("pcie: step 9: the calibration report says %llu bytes\n", report.download_size);
	(void)ask("the calibration report", WLFW_CAL_REPORT_REQ, WLFW_CAL_REPORT_REQ_MAX_LEN, cal_report_req_ei, &report,
	    result_only_ei, &report_reply, false);
	if (pgshap_on) {
		pgshap("S2");
	}
	hex_snap(2);

	mode.mode = WLFW_MODE_CALIBRATION;
	{
		/* miro (handoff 14.58): Android's cnss2 sends the mode calibration with hw_debug = 0 and
		 * no do_coldboot_cal TLV at all (cnss_wlfw_wlan_mode_send_sync sets only mode and
		 * hw_debug = 0).  Our old request (hw_debug = 1 plus TLV 0x13) got no reply and the
		 * WLFW service died; match Android exactly.  The boot arguments can still turn both on. */
		uint32_t hwdebug = 0, coldboot = 0;

		(void)PE_parse_boot_argn("pcie_cbc_hwdebug", &hwdebug, sizeof(hwdebug));

		(void)PE_parse_boot_argn("pcie_cbc_coldboot", &coldboot, sizeof(coldboot));
		bzero(&miro_mode, sizeof(miro_mode));
		miro_mode.mode = WLFW_MODE_CALIBRATION;
		miro_mode.hw_debug_valid = hwdebug ? 1 : 0;
		if (coldboot != 0) {
			uint32_t caltlv = 0x13;

			(void)PE_parse_boot_argn("pcie_cbc_caltlv", &caltlv, sizeof(caltlv));
			miro_mode_req_ei[3].tlv_type = caltlv;
			miro_mode_req_ei[4].tlv_type = caltlv;
			printf("pcie: step 9: do_coldboot_cal on TLV %#x\n", caltlv);
			miro_mode.do_coldboot_cal_valid = 1;
			miro_mode.do_coldboot_cal = 1;
			printf("pcie: step 9: the mode calibration asks for the cold boot calibration itself\n");
		}
	}
	/* Android cnss2 waits only for the CAL_DONE indication (8.3 s on miro): the mode reply itself
	 * may come late or not at all, so it is reported and the indication awaited regardless. */
	if (pgshap_on) {
		mhi_pcie_trace_calibration_start();
	}
	(void)ask("the mode: calibration", QMI_WLANFW_WLAN_MODE_REQ_V01, MIRO_MODE_REQ_MAX_LEN,
	    miro_mode_req_ei, &miro_mode, qmi_wlanfw_wlan_mode_resp_msg_v01_ei, &mode_reply, false);
	if (pgshap_on) {
		uint64_t t0 = now_ms();

		pgshap("S3");
		hex_snap(3);
		while (now_ms() - t0 < 100) {
			;
		}
		pgshap("S4");
		while (now_ms() - t0 < 600) {
			;
		}
		pgshap("S5");
	}

	/* handoff 14.73: run the export probe right after the mode-7 answer, before the 30 s wait */
	{
		extern void mhi_pcie_rddm_after_hang(void);
		uint32_t on = 0;

		printf("pcie: dbg: mode-7 ask returned, checking pcie_cbc_export\n");
		if (PE_parse_boot_argn("pcie_cbc_export", &on, sizeof(on)) && on != 0) {
			mhi_pcie_rddm_after_hang();
		}
	}
	(void)wlfw_phy_probe();
	began = now_ms();
	if (!wait_for(&wlfw.cal_done, 30000)) {
		printf("pcie: step 9: no CAL_DONE within %llu ms of the mode calibration%s\n", now_ms() - began,
		    wlfw.gone ? " (the service went away)" : "");
	} else {
		printf("pcie: step 9: the calibration took %llu ms\n", now_ms() - began);
	}
	if (pgshap_on) {
		pgshap("S6");
	}
	{
		/* handoff 14.61: CAL_DONE did not come; dump the card/Host state for the failure analysis */
		extern void mhi_pcie_state_dump(void);
		uint32_t dump_on = 1;

		if (PE_parse_boot_argn("pcie_cbc_dump", &dump_on, sizeof(dump_on)) && dump_on != 0) {
			mhi_pcie_state_dump();
		}
	}
	mode.mode = WLFW_MODE_OFF;
	bzero(&mode_reply, sizeof(mode_reply));
	ask("the mode: off", QMI_WLANFW_WLAN_MODE_REQ_V01, QMI_WLANFW_WLAN_MODE_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_wlan_mode_req_msg_v01_ei, &mode, qmi_wlanfw_wlan_mode_resp_msg_v01_ei, &mode_reply, false);
}


/* one WLFW session: the indications, the host, the firmware memory, the board and the FW_READY wait */
/* handoff 14.66: Android's cnss_send_subsys_restart_level_msg(): WLFW message 0x55, TLV 0x10 =
 * the recovery level (1 = PCSS).  Sent after FW_READY, before the calibration messages. */
struct subsys_restart_level_req {
	uint8_t restart_level_type_valid;
	uint8_t restart_level_type;
};
static const struct qmi_elem_info subsys_restart_level_req_ei[] = {
	{ .data_type = QMI_OPT_FLAG, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
	  .tlv_type = 0x10, .offset = offsetof(struct subsys_restart_level_req, restart_level_type_valid) },
	{ .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = sizeof(uint8_t), .array_type = NO_ARRAY,
	  .tlv_type = 0x10, .offset = offsetof(struct subsys_restart_level_req, restart_level_type) },
	{ .data_type = QMI_EOTI, .array_type = NO_ARRAY, .tlv_type = QMI_COMMON_TLV_TYPE },
};

static bool
send_subsys_restart_level(void)
{
	struct subsys_restart_level_req req = { .restart_level_type_valid = 1, .restart_level_type = 1 };
	struct result_only reply = { 0 };

	return ask("the pcss recovery status", 0x0055, 32, subsys_restart_level_req_ei, &req,
	    result_only_ei, &reply, false);
}

static bool
wlfw_session(bool first)
{
	static struct qmi_wlanfw_ind_register_req_msg_v01 ind;
	struct qmi_wlanfw_ind_register_resp_msg_v01 ind_reply = { 0 };
	uint32_t want_qdss = 0;

	if (first) {
		struct qmi_wlanfw_phy_cap_req_msg_v01 phy = {};
		struct qmi_wlanfw_phy_cap_resp_msg_v01 phy_reply = { 0 };

		if (ask("PHY capability", QMI_WLANFW_PHY_CAP_REQ_V01, QMI_WLANFW_PHY_CAP_REQ_MSG_V01_MAX_LEN,
		    qmi_wlanfw_phy_cap_req_msg_v01_ei, &phy, qmi_wlanfw_phy_cap_resp_msg_v01_ei, &phy_reply, false)) {
			printf("pcie: step 9: %u radios%s, board id %#x%s, single chip MLO %u\n", phy_reply.num_phy,
			    phy_reply.num_phy_valid ? "" : " (not said)", phy_reply.board_id,
			    phy_reply.board_id_valid ? "" : " (not said)", phy_reply.single_chip_mlo_support);
		}
	}
	bzero(&ind, sizeof(ind));
	ind.client_id_valid = 1;
	ind.client_id = 0x4b4e454c;   /* cnss2 WLFW_CLIENT_ID */
	ind.fw_ready_enable_valid = ind.fw_ready_enable = 1;
	ind.request_mem_enable_valid = ind.request_mem_enable = 1;
	ind.fw_mem_ready_enable_valid = ind.fw_mem_ready_enable = 1;
	ind.cal_done_enable_valid = ind.cal_done_enable = 1;
    ind.pin_connect_result_enable_valid = ind.pin_connect_result_enable = 1;
	ind.fw_init_done_enable_valid = ind.fw_init_done_enable = 1;
	if (!ask("the indications wanted", QMI_WLANFW_IND_REGISTER_REQ_V01, QMI_WLANFW_IND_REGISTER_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_ind_register_req_msg_v01_ei, &ind, qmi_wlanfw_ind_register_resp_msg_v01_ei, &ind_reply, false) ||
	    !host_capability()) {
		return false;
	}
	if (!wait_for(&wlfw.mem_requested, 10000) || !respond_memory()) {
		printf("pcie: step 9: stopped at the firmware memory (asked for: %s)\n", wlfw.mem_requested ? "yes" : "no");
		return false;
	}
	if (pgshap_on) {
		pgshap("S0");
	}
	hex_snap(0);
	if (!wait_for(&wlfw.mem_ready, 10000) || !load_board()) {
		printf("pcie: step 9: stopped at the board data (FW_MEM_READY: %s)\n", wlfw.mem_ready ? "yes" : "no");
		return false;
	}
	(void)PE_parse_boot_argn("pcie_qdss", &want_qdss, sizeof(want_qdss));
	if (want_qdss && !send_qdss()) {
		printf("pcie: step 9: no QDSS configuration was accepted; carrying on without the trace\n");
	}
	if (!wait_for(&wlfw.ready, 10000)) {
		printf("pcie: step 9: no FW_READY within 10 s of the %s\n", want_qdss ? "QDSS configuration" : "M3 information");
		return false;
	}
	if (pgshap_on) {
		pgshap("S1");
	}
	hex_snap(1);
	{
		uint32_t pcss = 0;

		if (PE_parse_boot_argn("pcie_pcss", &pcss, sizeof(pcss)) && pcss != 0) {
			printf("pcie: step 9: the pcss recovery status (message 0x55, pcie_pcss=1)\n");
			(void)send_subsys_restart_level();
		}
	}
	return true;
}

/*
 * Android cnss2 cold-boot calibration: phase 1 brings the firmware up with calibration done 0, has it
 * calibrate itself (8.3 s on miro) and sends the mode off; the MHI is then reset (cnss_pci power cycle)
 * and phase 2 brings the firmware up again with calibration done 1, after which the mode mission is what
 * the driver needs. Only with pcie_cbc=1.
 */
static void
mhi_pcie_wlfw_cbc(void)
{
	win_base_print();
	int error;
	uint64_t began;

	began = now_ms();
	error = qmi_handle_init(&handle, ATH12K_QMI_RESP_LEN_MAX, &wlfw_ops, wlfw_handlers);
	if (error == 0) {
		error = qmi_add_lookup(&handle, ATH12K_QMI_WLFW_SERVICE_ID_V01, ATH12K_QMI_WLFW_SERVICE_VERS_V01,
		    WLFW_SERVICE_INSTANCE);
	}
	if (error != 0 || !wait_for(&wlfw.server, 5000)) {
		printf("pcie: step 9: no WLFW service to talk to (error %d)\n", error);
		return;
	}
	printf("pcie: step 9: cold-boot calibration, phase 1 (calibration done 0)\n");
	cal_done_override = 0;
	if (!wlfw_session(true)) {
		return;
	}
	calibrate();
	{
		uint64_t at = now_ms();

		while (now_ms() - at < 500) {
			;
		}
	}
	save_cal_segments();
	dump_cal_segments("phase1");
	printf("pcie: step 9: cold-boot calibration: power cycling the card for phase 2\n");
	wlfw.server = false;
	wlfw.gone = false;
	wlfw.mem_requested = false;
	wlfw.mem_ready = false;
	wlfw.ready = false;
	wlfw.cal_done = false;
	/*
	 * handoff 14.78: the QMI handle and its QRTR port are from the first boot; its four lookup
	 * slots are still asked, so the second qmi_add_lookup would find no fresh slot and the WLFW
	 * service re-announced after the power cycle would never reach the client (14.77). Release it
	 * while the card is still off (no callback can run afterwards), then init a new one after the
	 * second IPCR is up.
	 */
	qmi_handle_release(&handle);
	printf("pcie: step 9: the WLFW client released; it is made again after the second boot\n");
	if (!mhi_pcie_cold_boot_cycle()) {
		printf("pcie: step 9: the power cycle or the second firmware boot failed; phase 2 skipped\n");
		return;
	}
	error = qmi_handle_init(&handle, ATH12K_QMI_RESP_LEN_MAX, &wlfw_ops, wlfw_handlers);
	if (error == 0) {
		error = qmi_add_lookup(&handle, ATH12K_QMI_WLFW_SERVICE_ID_V01, ATH12K_QMI_WLFW_SERVICE_VERS_V01,
		    WLFW_SERVICE_INSTANCE);
	}
	if (error != 0) {
		printf("pcie: step 9: the WLFW client could not be made again (error %d)\n", error);
		return;
	}
	printf("pcie: step 9: the WLFW client is made again; waiting for the service\n");
	if (!wait_for(&wlfw.server, 20000)) {
		printf("pcie: step 9: no WLFW service re-announced after the MHI restart\n");
		return;
	}
	printf("pcie: step 9: cold-boot calibration, phase 2 (calibration done 1)\n");
	cal_done_override = 1;
	if (!wlfw_session(false)) {
		return;
	}
	{
		for (unsigned i = 0; i < fw_seg_count; i++) {
			if (fw_segs[i].type == 1)
				dump_segment_4k("phase2-before-t1", 1,
				    (uint8_t *)(uintptr_t)fw_segs[i].va,
				    fw_segs[i].size, fw_segs[i].pa);
		}
	}
	dump_cal_segments("phase2-before-mission");
	mission();
	dump_cal_segments("phase2-after-mission");
	printf("pcie: step 9: cold-boot calibration over after %llu ms\n", now_ms() - began);
	{
		uint32_t inplace = 0, boot = 0;

		if (PE_parse_boot_argn("wifi_driver_attach_inplace", &inplace, sizeof(inplace)) && inplace != 0) {
			printf("pcie: step 9: wifi_driver_attach_inplace=1: the firmware stays in mission and the driver attaches in place\n");
			if (!mhi_pcie_attach_driver_inplace()) {
				printf("pcie: step 9: the driver attach stopped\n");
			}
		} else if (PE_parse_boot_argn("wifi_driver_after_cbc", &boot, sizeof(boot)) && boot != 0) {
			printf("pcie: step 9: wifi_driver_after_cbc=1: power cycle, then the driver boots the firmware and runs its normal QMI\n");
			/* one WLFW client only: the driver's own, as on Android */
			printf("pcie: step 9: the kernel WLFW client is released before the driver starts (one WLFW client)\n");
			qmi_handle_release(&handle);
			if (!mhi_pcie_handoff_to_driver()) {
				printf("pcie: step 9: the driver handoff stopped\n");
			}
		}
	}
}

void
mhi_pcie_wlfw(void)
{
	struct qmi_wlanfw_phy_cap_req_msg_v01 phy = {};
	struct qmi_wlanfw_phy_cap_resp_msg_v01 phy_reply = { 0 };
	static struct qmi_wlanfw_ind_register_req_msg_v01 ind;
	struct qmi_wlanfw_ind_register_resp_msg_v01 ind_reply = { 0 };
	uint32_t want_mission = 0, want_qdss = 0, want_cbc = 0;
	int error;

	if (PE_parse_boot_argn("pcie_cbc", &want_cbc, sizeof(want_cbc)) && want_cbc != 0) {
		mhi_pcie_wlfw_cbc();
		return;
	}
	wlfw.began = now_ms();
	error = qmi_handle_init(&handle, ATH12K_QMI_RESP_LEN_MAX, &wlfw_ops, wlfw_handlers);
	if (error == 0) {
		error = qmi_add_lookup(&handle, ATH12K_QMI_WLFW_SERVICE_ID_V01, ATH12K_QMI_WLFW_SERVICE_VERS_V01,
		    WLFW_SERVICE_INSTANCE);
	}
	if (error != 0 || !wait_for(&wlfw.server, 5000)) {
		printf("pcie: step 9: no WLFW service to talk to (error %d)\n", error);
		return;
	}
	if (ask("PHY capability", QMI_WLANFW_PHY_CAP_REQ_V01, QMI_WLANFW_PHY_CAP_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_phy_cap_req_msg_v01_ei, &phy, qmi_wlanfw_phy_cap_resp_msg_v01_ei, &phy_reply, false)) {
		printf("pcie: step 9: %u radios%s, board id %#x%s, single chip MLO %u\n", phy_reply.num_phy,
		    phy_reply.num_phy_valid ? "" : " (not said)", phy_reply.board_id, phy_reply.board_id_valid ? "" : " (not said)",
		    phy_reply.single_chip_mlo_support);
	}
	ind.client_id_valid = 1;
	ind.client_id = QMI_WLANFW_CLIENT_ID;
	ind.fw_ready_enable_valid = ind.fw_ready_enable = 1;
	ind.request_mem_enable_valid = ind.request_mem_enable = 1;
	ind.fw_mem_ready_enable_valid = ind.fw_mem_ready_enable = 1;
	ind.cal_done_enable_valid = ind.cal_done_enable = 1;
	ind.fw_init_done_enable_valid = ind.fw_init_done_enable = 1;
	if (!ask("the indications wanted", QMI_WLANFW_IND_REGISTER_REQ_V01, QMI_WLANFW_IND_REGISTER_REQ_MSG_V01_MAX_LEN,
	    qmi_wlanfw_ind_register_req_msg_v01_ei, &ind, qmi_wlanfw_ind_register_resp_msg_v01_ei, &ind_reply, false) ||
	    !host_capability()) {
		return;
	}
	if (!wait_for(&wlfw.mem_requested, 10000) || !respond_memory()) {
		printf("pcie: step 9: stopped at the firmware's memory (asked for: %s)\n", wlfw.mem_requested ? "yes" : "no");
		return;
	}
	if (!wait_for(&wlfw.mem_ready, 10000) || !load_board()) {
		printf("pcie: step 9: stopped at the board data (FW_MEM_READY: %s)\n", wlfw.mem_ready ? "yes" : "no");
		return;
	}
	(void)PE_parse_boot_argn("pcie_qdss", &want_qdss, sizeof(want_qdss));
	if (want_qdss && !send_qdss()) {
		printf("pcie: step 9: no QDSS configuration was accepted; carrying on without the trace\n");
	}
	if (!wait_for(&wlfw.ready, 10000)) {
		printf("pcie: step 9: no FW_READY within 10 s of the %s\n", want_qdss ? "QDSS configuration" : "M3 information");
		return;
	}
	(void)PE_parse_boot_argn("pcie_mission", &want_mission, sizeof(want_mission));
	if (want_mission == WLFW_MODE_CALIBRATION) {
		calibrate();
	} else if (want_mission) {
		mission();
	}
	printf("pcie: step 9: the end, %llu ms after the lookup%s\n", now_ms() - wlfw.began,
	    want_mission ? "" : "; the mode is left unsent (pcie_mission=1 sends it)");
}

#endif
