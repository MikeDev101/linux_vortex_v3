/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _VORTEX_CCCI_COEX_H
#define _VORTEX_CCCI_COEX_H
#include <linux/types.h>
/* Native callback representation. On-wire pointers are never dereferenced. */
struct local_para {
	u8 ref_count;
	u8 reserved;
	u16 msg_len;
	u8 data[];
};
struct ipc_ilm {
	u32 src_mod_id, dest_mod_id, sap_id, msg_id;
	struct local_para *local_para_ptr;
	void *peer_buff_ptr;
};
struct conn_md_bridge_ops { int (*rx_cb)(struct ipc_ilm *ilm); };
#define AP_MOD_WMT 0x80000003U
#define MD_MOD_EL1 5U
#define MD_MOD_GMMGR 13U
#define IPC_L4C_MSG_ID_BEGIN 0x80000000U
#define IPC_L4C_MSG_ID_RANGE 0x40U
#define IPC_EL1_MSG_ID_BEGIN 0x80000040U
#define IPC_EL1_MSG_ID_RANGE 0x20U
int mtk_conn_md_bridge_reg(u32 id, struct conn_md_bridge_ops *ops);
int mtk_conn_md_bridge_unreg(u32 id);
int mtk_conn_md_bridge_send_msg(struct ipc_ilm *ilm);
#endif
