/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Minimal view of the MediaTek WMT/STP exported ABI used by vortex_btstp.
 *
 * These prototypes mirror stp_exp.h / wmt_exp.h from the MediaTek connsys
 * driver (the same family as the mt6750/mt6755 tree ported for Wi-Fi).
 * They are re-declared here, with plain C types, so this module can be built
 * without dragging in the vendor osal headers.
 *
 * Checked by reading against stp_exp.h, wmt_exp.h and osal_typedef.h of the
 * tree kernel-patches/vortex-v3/wireless applies to (mt6750-connsys).  The
 * compiler cannot check it: repeat the comparison when that tree changes.
 * Enum parameters are declared as int here, which is ABI-compatible on arm64
 * Linux (enums are int-sized, no -fshort-enums).
 *
 * Vendor typedefs: INT32=int, UINT8=unsigned char, UINT32=unsigned int,
 * MTK_WCN_BOOL=int (TRUE=1, FALSE=0).
 */
#ifndef VORTEX_CONNSYS_STP_API_H
#define VORTEX_CONNSYS_STP_API_H

/* STP channel ("task") indices: stp_exp.h */
#define BT_TASK_INDX		0

/* WMT driver types: wmt_exp.h ENUM_WMTDRV_TYPE_T */
enum vortex_wmtdrv_type {
	VX_WMTDRV_TYPE_BT  = 0,
	VX_WMTDRV_TYPE_WMT = 4,
};

/* wmt_exp.h ENUM_WMTMSG_TYPE_T / ENUM_WMTRSTMSG_TYPE_T */
#define VX_WMTMSG_TYPE_RESET		2
#define VX_WMTRSTMSG_RESET_START	0
#define VX_WMTRSTMSG_RESET_END		1
#define VX_WMTRSTMSG_RESET_END_FAIL	2

typedef void (*vx_stp_event_cb_t)(void);
typedef void (*vx_wmt_msg_cb_t)(int src, int dst, int type, void *buf,
			      unsigned int sz);

/* STP core */
extern int mtk_wcn_stp_send_data(const unsigned char *buf, unsigned int len,
				 unsigned char type);
extern int mtk_wcn_stp_receive_data(unsigned char *buf, unsigned int len,
				    unsigned char type);
extern int mtk_wcn_stp_is_rxqueue_empty(unsigned char type);
extern int mtk_wcn_stp_is_ready(void);
extern void mtk_wcn_stp_set_bluez(int enable);
extern int mtk_wcn_stp_register_event_cb(int type, vx_stp_event_cb_t func);

/* WMT core */
extern int mtk_wcn_wmt_func_on(int type);
extern int mtk_wcn_wmt_func_off(int type);
extern int mtk_wcn_wmt_msgcb_reg(int type, vx_wmt_msg_cb_t cb);
extern int mtk_wcn_wmt_msgcb_unreg(int type);
extern int mtk_wcn_wmt_assert(int type, unsigned int reason);

#endif /* VORTEX_CONNSYS_STP_API_H */
